//! Optional debug.v1 group sessions. Only the server selects the app types.
use super::*;
use crate::app::CuDistributedReplayApplication;
use crate::distributed_replay::{
    Coverage, DistributedDebugSession, DistributedReplayBuilder, Participant,
};
use cu29_traits::MatchingTasks;
use cu29_unifiedlog::{NoopLogger, NoopSectionStorage};

pub(crate) type RecordedInspector = fn(&DistributedDebugSession, &Participant) -> CuResult<Value>;
pub(crate) type TaskInspector = fn(&dyn std::any::Any) -> CuResult<Value>;

pub(crate) fn inspect_recorded<P: CopperListTuple + 'static>(
    session: &DistributedDebugSession,
    name: &Participant,
) -> CuResult<Value> {
    let cl = session.recorded::<P>(name)?;
    copperlist_snapshot(
        &cl,
        &crate::simulation::recorded_copperlist_timestamp,
        true,
        true,
        false,
        false,
        None,
    )
}

pub(crate) fn inspect_tasks<App>(app: &dyn std::any::Any) -> CuResult<Value>
where
    App: CuDistributedReplayApplication<NoopSectionStorage, NoopLogger>
        + ReflectTaskIntrospection
        + 'static,
{
    let app = app
        .downcast_ref::<App>()
        .ok_or(CuError::from("Unexpected replay app type"))?;
    let mut registry = TypeRegistry::default();
    populate_debug_type_registry::<App>(&mut registry);
    let mut tasks = Map::new();
    for id in App::RecordedDataSet::get_all_task_ids() {
        if let Some(value) = app.with_debug_state(id, |task| reflect_value_to_json(task, &registry))
        {
            tasks.insert(id.to_string(), value);
        }
    }
    Ok(Value::Object(tasks))
}

pub(super) const METHODS: &[&str] = &[
    "distributed.open",
    "distributed.list",
    "distributed.timeline",
    "distributed.frontier",
    "distributed.goto_cl",
    "distributed.seek_local_time",
    "distributed.step",
    "distributed.focus",
    "distributed.goto_origin",
    "distributed.inspect",
    #[cfg(feature = "clock-sync")]
    "distributed.seek_time",
];

fn capabilities(limits: SessionLifecycleLimits) -> Value {
    let mut caps = capabilities_json(limits);
    caps["supports_methods"] = json!(
        METHODS
            .iter()
            .copied()
            .chain([
                "session.close",
                "session.capabilities",
                "health.ping",
                "process.describe"
            ])
            .collect::<Vec<_>>()
    );
    caps.as_object_mut().unwrap().remove("handle_contents");
    caps.as_object_mut()
        .unwrap()
        .remove("max_replay_batch_limit");
    caps
}

/// One complete application-rendered Rerun subtree and explicit pick targets.
/// Paths are absolute. Unmapped geometry is decorative.
#[derive(serde::Serialize, serde::Deserialize)]
pub struct SystemSnapshot {
    pub rrd: RrdPayload,
    pub picks: std::collections::BTreeMap<String, Participant>,
}

/// A view offered by a distributed replay server.
#[derive(serde::Serialize, serde::Deserialize, Clone)]
pub struct SystemView {
    pub id: String,
    pub label: String,
    pub root: String,
    pub view_class: String,
}

pub(super) type Render = fn(&mut SystemScene) -> CuResult<()>;

type Factory = Box<dyn Fn(&Path) -> CuResult<DistributedReplayBuilder> + Send + Sync>;

// The transport and attachment collection are shared. Only the typed replay
// state changes when the selected participant belongs to a different graph.
pub(super) type Dispatch = Box<dyn FnMut(&DebugRpcRequest, WireCodec) -> DebugRpcResponse>;
pub(super) type OpenLocal =
    Box<dyn Fn(&Participant, &DebugRpcRequest, u64, bool) -> (DebugRpcResponse, Dispatch)>;

pub(super) struct LocalSession {
    pub(super) id: String,
    pub(super) touched: Instant,
    pub(super) dispatch: Dispatch,
}

#[derive(Default)]
pub(crate) struct Groups {
    pub(super) create_index: Option<bool>,
    pub(super) local: HashMap<String, OpenLocal>,
    pub(super) log_root: Option<PathBuf>,
    pub(super) replays: HashMap<String, String>,
    pub(super) views: Vec<(SystemView, Render)>,
    pub(super) factory: Option<Factory>,
    pub(super) sessions: HashMap<String, Group>,
}

pub(super) struct Group {
    participant: Option<LocalSession>,
    session: DistributedDebugSession,
    inventory: Value,
    pub(super) touched: Instant,
}

#[derive(Deserialize)]
struct Open {
    log_root: PathBuf,
    #[serde(default)]
    allow_partial: bool,
}

impl Group {
    fn resolve_local<'a, 'b>(
        &'a self,
        params: &Value,
        local: &'b HashMap<String, OpenLocal>,
    ) -> Option<(&'a Participant, &'b OpenLocal)> {
        let path = Path::new(params.get("log_base")?.as_str()?);
        let (participant, _) = self.session.replay_logs().find(|(_, log)| *log == path)?;
        Some((participant, local.get(&participant.subsystem_id)?))
    }
}

impl Groups {
    pub(super) fn cleanup_expired(&mut self, limits: SessionLifecycleLimits, now: Instant) {
        self.sessions.retain(|_, group| {
            if group
                .participant
                .as_ref()
                .is_some_and(|p| limits.is_expired(p.touched, now))
            {
                group.participant = None;
            }
            !limits.is_expired(group.touched, now)
        });
    }

    pub(super) fn dispatch_local(
        &mut self,
        request: &DebugRpcRequest,
        codec: WireCodec,
        next_id: &mut u64,
    ) -> Option<DebugRpcResponse> {
        // MAX_ACTIVE_SESSIONS permits a single group. It owns the child so
        // closing or expiring the group also drops the selected application.
        let group = self.sessions.values_mut().next()?;
        if let Some(active) = &mut group.participant
            && request.session_id.as_ref() == Some(&active.id)
        {
            let response = (active.dispatch)(request, codec);
            active.touched = Instant::now();
            group.touched = active.touched;
            if request.method == "session.close" {
                group.participant = None;
            }
            return Some(response);
        }
        if request.method != "session.open" || self.local.is_empty() {
            return None;
        }
        if group.participant.is_some() {
            return Some(err_response(
                request.request_id.clone(),
                "SessionBusy",
                "Close the current participant replay first",
            ));
        }
        let Some((participant, open)) = group.resolve_local(&request.params, &self.local) else {
            return Some(err_response(
                request.request_id.clone(),
                "InvalidParams",
                "Expected a registered participant log from the active group",
            ));
        };
        let next = *next_id;
        *next_id += 1;
        let (response, dispatch) = open(
            participant,
            request,
            next,
            self.create_index.unwrap_or_default(),
        );
        // Indexing blocks this same RPC loop, including group heartbeats.
        group.touched = Instant::now();
        if response.ok {
            group.participant = Some(LocalSession {
                id: format!("s{next}"),
                touched: group.touched,
                dispatch,
            });
        }
        Some(response)
    }

    pub(super) fn describe(&self, process: &mut Value) {
        if self.factory.is_some() {
            process["distributed_methods"] = json!(self.methods());
            if let Some(root) = &self.log_root {
                process["log_root"] = json!(root);
            }
        }
    }

    fn methods(&self) -> Vec<&'static str> {
        let mut methods = METHODS.to_vec();
        if !self.views.is_empty() {
            methods.push("distributed.representation");
        }
        methods
    }

    fn capabilities(&self, limits: SessionLifecycleLimits) -> Value {
        let mut caps = capabilities(limits);
        if !self.views.is_empty() {
            caps["supports_methods"]
                .as_array_mut()
                .unwrap()
                .push(json!("distributed.representation"));
        }
        caps
    }

    pub(super) fn handles(&self, request: &DebugRpcRequest) -> bool {
        self.factory.is_some()
            && ((!self.views.is_empty() && request.method == "distributed.representation")
                || METHODS.contains(&request.method.as_str())
                || (request.method == "session.capabilities"
                    && request
                        .session_id
                        .as_ref()
                        .is_some_and(|sid| self.sessions.contains_key(sid))))
    }

    pub(super) fn dispatch(
        &mut self,
        request: &DebugRpcRequest,
        limits: SessionLifecycleLimits,
        single_count: usize,
        next_id: &mut u64,
        progress: impl FnMut(crate::debug::LogIndexProgress),
    ) -> DebugRpcResponse {
        let id = request.request_id.clone();
        let method = request.method.as_str();
        if method == "distributed.open"
            && let Some(factory) = &self.factory
        {
            let params: Open = match from_params(&request.params) {
                Ok(p) => p,
                Err(e) => return param_err_response(id, e),
            };
            if !limits.can_open(self.sessions.len() + single_count) {
                return err_response(id, "SessionBusy", "Another replay session is active");
            }
            let coverage = if params.allow_partial {
                Coverage::AllowPartial
            } else {
                Coverage::Strict
            };
            let session = match factory(&params.log_root).and_then(|builder| {
                let builder = match self.create_index {
                    Some(enabled) => builder.create_index(enabled),
                    None => builder,
                };
                builder.open_debug_with_progress(coverage, progress)
            }) {
                Ok(session) => session,
                Err(e) => return err_response(id, "SessionOpenFailed", &e.to_string()),
            };
            let sid = format!("s{next_id}");
            *next_id += 1;
            let mut inventory = inventory(&session);
            inventory["views"] = json!(self.views.iter().map(|v| &v.0).collect::<Vec<_>>());
            inventory["replays"] = json!(
                session
                    .replay_logs()
                    .filter_map(|(participant, log)| {
                        let base = self.replays.get(&participant.subsystem_id)?;
                        Some(json!({"participant":participant,"debug_base":base,"log_base":log}))
                    })
                    .collect::<Vec<_>>()
            );
            let mut result = inventory.clone();
            result["session_id"] = json!(sid);
            result["capabilities"] = self.capabilities(limits);
            self.sessions.insert(
                sid,
                Group {
                    participant: None,
                    session,
                    inventory,
                    touched: Instant::now(),
                },
            );
            return ok_response(id, result, Some(0), None);
        }
        let Some(sid) = request.session_id.as_ref() else {
            return err_response(id, "MissingSession", "session_id is required");
        };
        let session_caps = (method == "session.capabilities").then(|| self.capabilities(limits));
        let Some(group) = self.sessions.get_mut(sid) else {
            return err_response(id, "SessionNotFound", "session not found");
        };
        let session = &mut group.session;
        let revision = session.frontier().map_or(0, |f| f.revision);
        if let Some(expected) = request.params.get("revision")
            && expected.as_u64() != Some(revision)
        {
            return err_response(id, "StaleRevision", "Refresh the distributed frontier");
        }
        let result = match method {
            "session.capabilities" => Ok(session_caps.unwrap()),
            "distributed.representation" => {
                let Some((view, render)) = self
                    .views
                    .iter()
                    .find(|(v, _)| Some(v.id.as_str()) == request.params["id"].as_str())
                else {
                    return err_response(id, "UnknownView", "Unknown system view");
                };
                if revision == 0 || request.params["revision"].as_u64() != Some(revision) {
                    return err_response(
                        id,
                        "StaleRevision",
                        "Seek and supply the current revision",
                    );
                }
                let snapshot = match view.render(session, *render) {
                    Ok(snapshot) => snapshot,
                    Err(e) => return err_response(id, "DistributedDebugFailed", &e.to_string()),
                };
                // Keep the RRD in the CBOR byte string field. Passing it through
                // serde_json::Value would allocate a separate value per byte.
                let mut response = ok_response(
                    id,
                    json!({"id":view.id,"revision":revision,"picks":snapshot.picks}),
                    Some(revision),
                    None,
                );
                response.representation = Some(snapshot.rrd);
                return response;
            }
            "distributed.list" => Ok(group.inventory.clone()),
            "distributed.frontier" => Ok(frame(session)),
            _ => {
                let key = method.trim_start_matches("distributed.");
                let action: Action = match serde_json::from_value(json!({(key): &request.params})) {
                    Ok(a) => a,
                    Err(e) => return param_err_response(id, e.to_string()),
                };
                action.apply(session)
            }
        };
        match result {
            Ok(value) => ok_response(
                id,
                value,
                Some(session.frontier().map_or(0, |f| f.revision)),
                None,
            ),
            Err(e) => err_response(id, "DistributedDebugFailed", &e.to_string()),
        }
    }
}

#[derive(Deserialize)]
#[serde(rename_all = "snake_case")]
enum Action {
    Timeline {
        participant: Participant,
        #[serde(default)]
        offset: usize,
        limit: usize,
    },
    GotoCl {
        participant: Participant,
        cl: u64,
    },
    SeekLocalTime {
        participant: Participant,
        time_ns: u64,
    },
    #[cfg(feature = "clock-sync")]
    SeekTime {
        time_ns: u64,
    },
    Step {
        delta: isize,
    },
    Focus {
        participant: Participant,
    },
    GotoOrigin {
        output: usize,
        sample: usize,
    },
    Inspect {
        #[serde(default)]
        tasks: bool,
    },
}

impl Action {
    fn apply(self, session: &mut DistributedDebugSession) -> CuResult<Value> {
        match self {
            Self::Timeline {
                participant,
                offset,
                limit,
            } => {
                let (ids, times) = session.timeline(&participant)?;
                let end = ids
                    .len()
                    .min(offset.saturating_add(limit.clamp(1, MAX_PAGE_LIMIT as usize)));
                let rows = (offset..end)
                    .map(|i| json!({"cl":ids[i],"time_ns":times[i]}))
                    .collect::<Vec<_>>();
                return Ok(json!({"participant":participant,"total":ids.len(),"rows":rows}));
            }
            Self::GotoCl { participant, cl } => session.goto_cl(&participant, cl)?,
            Self::SeekLocalTime {
                participant,
                time_ns,
            } => session.seek_local_time(&participant, CuTime::from_nanos(time_ns))?,
            #[cfg(feature = "clock-sync")]
            Self::SeekTime { time_ns } => session.seek_time(CuTime::from_nanos(time_ns))?,
            Self::Step { delta } => session.step(delta)?,
            Self::Focus { participant } => session.focus(&participant)?,
            Self::GotoOrigin { output, sample } => {
                let focus = &session
                    .frontier()
                    .ok_or(CuError::from("Seek before following a sample"))?
                    .focus;
                session.goto_origin(session.origin(focus, output, sample)?)?;
            }
            Self::Inspect { tasks } => {
                let data = session.inspect_focus(tasks)?;
                let f = session.frontier().expect("inspected focus");
                return Ok(
                    json!({"focus":f.focus,"cursor":f.participants[&f.focus].cursor,"data":data}),
                );
            }
        }
        Ok(frame(session))
    }
}

fn inventory(session: &DistributedDebugSession) -> Value {
    let participants = session
        .participants()
        .map(|(name, tasks)| {
            let (ids, times) = session.timeline(name).expect("indexed participant");
            #[cfg(feature = "clock-sync")]
            let clock = session.latest_reference(name).map(
                |(epoch, status, time)| json!({"epoch": epoch, "status": status, "time_ns": time}),
            );
            #[cfg(not(feature = "clock-sync"))]
            let clock = Value::Null;
            json!({
                "participant": name,
                "entries": ids.len(),
                "first_cl": ids.first(),
                "last_cl": ids.last(),
                "first_time_ns": times.first(),
                "last_time_ns": times.last(),
                "tasks": tasks,
                "reference": clock,
            })
        })
        .collect::<Vec<_>>();
    json!({
        "participants": participants,
        "missing": session.missing(),
        "allow_partial": session.coverage == Coverage::AllowPartial,
        "unresolved": session.unresolved().count(),
    })
}

fn frame(session: &DistributedDebugSession) -> Value {
    let Some(f) = session.frontier() else {
        return Value::Null;
    };
    let participants = f
        .participants
        .iter()
        .map(|(name, state)| json!({"participant":name,"state":state}))
        .collect::<Vec<_>>();
    json!({"revision":f.revision,"focus":f.focus,"anchor":f.anchor,"complete":f.complete,"participants":participants})
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn discovery_only_advertises_configured_systems() {
        let mut groups = Groups::default();
        let mut process = json!({});
        groups.describe(&mut process);
        assert_eq!(process, json!({}));
        groups.factory = Some(Box::new(crate::distributed_replay::tests::debug_pair));
        groups.describe(&mut process);
        assert!(process["distributed_methods"].is_array());
        assert!(process.get("log_root").is_none());
        groups.log_root = Some("recordings".into());
        groups.replays.insert("ping".into(), "test/endpoint".into());
        groups.describe(&mut process);
        assert_eq!(process["log_root"], "recordings");
    }

    #[test]
    fn participant_replay_belongs_to_the_group_and_can_switch_logs() {
        let dir = tempfile::tempdir().unwrap();
        let mut groups = Groups {
            factory: Some(Box::new(crate::distributed_replay::tests::debug_pair)),
            ..Groups::default()
        };
        groups.replays.insert("ping".into(), "system".into());
        groups.local.insert(
            "ping".into(),
            Box::new(|participant, request, id, create_index| {
                assert!(!create_index);
                let instance = participant.instance_id;
                (
                    ok_response(
                        request.request_id.clone(),
                        json!({"session_id":format!("s{id}")}),
                        None,
                        None,
                    ),
                    Box::new(move |request, _| {
                        ok_response(request.request_id.clone(), json!(instance), None, None)
                    }),
                )
            }),
        );
        let request = |method: &str, sid: Option<&str>, params| DebugRpcRequest {
            api: API_VERSION.into(),
            request_id: "test".into(),
            reply_to: "reply".into(),
            session_id: sid.map(str::to_owned),
            method: method.into(),
            params,
        };
        let mut next = 1;
        let limits = SessionLifecycleLimits::default();
        let open = request("distributed.open", None, json!({"log_root":dir.path()}));
        let inventory = groups
            .dispatch(&open, limits, 0, &mut next, |_| {})
            .result
            .unwrap();
        let logs = &inventory["replays"];
        let mut call = |method, sid, params| {
            groups.dispatch_local(&request(method, sid, params), WireCodec::Cbor, &mut next)
        };
        let invalid = call("session.open", None, json!({"log_base":"unrelated"})).unwrap();
        assert_eq!(invalid.error.unwrap().code, "InvalidParams");
        assert_eq!(
            call("session.open", None, logs[0].clone())
                .unwrap()
                .result
                .unwrap()["session_id"],
            "s2"
        );
        assert_eq!(
            call("session.open", None, logs[1].clone())
                .unwrap()
                .error
                .unwrap()
                .code,
            "SessionBusy"
        );
        assert!(call("health.ping", Some("s1"), json!({})).is_none());
        assert_eq!(
            call("session.close", Some("s2"), json!({}))
                .unwrap()
                .result
                .unwrap(),
            0
        );
        assert_eq!(
            call("session.open", None, logs[1].clone())
                .unwrap()
                .result
                .unwrap()["session_id"],
            "s3"
        );
        assert!(call("health.ping", Some("s2"), json!({})).is_none());
        assert_eq!(
            call("health.ping", Some("s3"), json!({}))
                .unwrap()
                .result
                .unwrap(),
            1
        );
        let group = groups.sessions.get_mut("s1").unwrap();
        group.participant.as_mut().unwrap().touched -= limits.lease_timeout;
        groups.cleanup_expired(limits, Instant::now());
        assert!(groups.sessions["s1"].participant.is_none());
    }

    #[test]
    fn distributed_rpc_is_optional_and_scopes_inspection_by_focus_and_revision() {
        let dir = tempfile::tempdir().unwrap();
        let mut groups = Groups::default();
        let mut next = 1;
        let request = |method: &str, params| DebugRpcRequest {
            api: API_VERSION.into(),
            request_id: "test".into(),
            reply_to: "reply".into(),
            session_id: (method != "distributed.open").then(|| "s1".into()),
            method: method.into(),
            params,
        };
        let open = request("distributed.open", json!({"log_root":dir.path()}));
        assert!(!groups.handles(&open));
        groups.factory = Some(Box::new(crate::distributed_replay::tests::debug_pair));
        let render = request("distributed.representation", json!({}));
        assert!(!groups.handles(&render));
        groups.views.push((
            SystemView {
                id: "assembly".into(),
                label: "Assembly".into(),
                root: "/parts".into(),
                view_class: "3D".into(),
            },
            |scene| {
                scene.each("ping", |instance| {
                    instance.log("joint", &cu_rerun::rerun::Points3D::new([[0., 0., 0.]]))
                })
            },
        ));
        groups.replays.insert("ping".into(), "test/endpoint".into());
        assert!(groups.handles(&render));
        let limits = SessionLifecycleLimits::default();
        assert!(groups.handles(&open));
        assert_eq!(
            groups.handles(&request("distributed.seek_time", json!({}))),
            cfg!(feature = "clock-sync")
        );
        assert_eq!(
            groups
                .dispatch(&open, limits, 1, &mut next, |_| unreachable!())
                .error
                .unwrap()
                .code,
            "SessionBusy"
        );
        let mut updates = Vec::new();
        let result = groups
            .dispatch(&open, limits, 0, &mut next, |p| updates.push(p))
            .result
            .unwrap();
        let last = updates.last().unwrap();
        assert_eq!(updates[0].scanned_bytes, 0);
        assert!(updates.iter().any(|p| p.indexed_entries == 2
            && p.scanned_bytes > 0
            && p.scanned_bytes < last.total_bytes));
        assert!(updates.iter().all(|p| p.total_bytes == last.total_bytes));
        assert!(
            updates
                .windows(2)
                .all(|p| p[0].scanned_bytes <= p[1].scanned_bytes
                    && p[0].indexed_entries <= p[1].indexed_entries)
        );
        assert_eq!(last.scanned_bytes, last.total_bytes);
        assert_eq!(last.indexed_entries, 4);
        assert_eq!(result["views"][0]["id"], "assembly");
        assert_eq!(result["participants"].as_array().unwrap().len(), 2);
        assert_eq!(
            result["capabilities"]["supports_methods"]
                .as_array()
                .unwrap()
                .contains(&json!("distributed.seek_time")),
            cfg!(feature = "clock-sync")
        );
        let mut call = |method, params| {
            let req = request(method, params);
            assert!(groups.handles(&req));
            let response = groups.dispatch(&req, limits, 0, &mut next, |_| unreachable!());
            decode_response(
                &encode_payload(&response, WireCodec::Cbor, "test").unwrap(),
                WireCodec::Cbor,
            )
            .unwrap()
        };
        let a = Participant::new("ping", 0);
        let b = Participant::new("ping", 1);
        let page = call(
            "distributed.timeline",
            json!({"participant":b,"limit":1,"offset":1}),
        )
        .result
        .unwrap();
        assert_eq!(page["rows"], json!([{"cl":1,"time_ns":1}]));
        let seek = call("distributed.goto_cl", json!({"participant":b,"cl":1}));
        assert_eq!(seek.cursor_rev, Some(1));
        let params = json!({"id":"assembly","revision":1});
        let response = call("distributed.representation", params.clone());
        assert!(!response.representation.unwrap().bytes.is_empty());
        let snapshot = response.result.unwrap();
        assert_eq!(snapshot["id"], "assembly");
        assert!(snapshot.get("snapshot").is_none());
        assert_eq!(snapshot["revision"], 1);
        assert_eq!(snapshot["picks"]["/parts/ping/1/joint"], json!(b));
        assert_eq!(snapshot["picks"]["/parts/ping/0/joint"], json!(a));
        assert_eq!(result["replays"].as_array().unwrap().len(), 2);
        assert_eq!(result["replays"][0]["debug_base"], "test/endpoint");
        assert_eq!(
            call(
                "distributed.representation",
                json!({"id":"other","revision":1})
            )
            .error
            .unwrap()
            .code,
            "UnknownView"
        );
        assert_eq!(
            call("distributed.inspect", json!({})).result.unwrap()["data"]["messages"][0]["payload"],
            11
        );
        assert_eq!(
            call("distributed.inspect", json!({"tasks":true}))
                .result
                .unwrap()["data"]["ping"],
            11
        );
        assert_eq!(
            call("distributed.focus", json!({"participant":a})).cursor_rev,
            Some(2)
        );
        assert_eq!(
            call("distributed.representation", params)
                .error
                .unwrap()
                .code,
            "StaleRevision"
        );
        assert_eq!(
            call("distributed.inspect", json!({"revision":1}))
                .error
                .unwrap()
                .code,
            "StaleRevision"
        );
        let state = call("distributed.inspect", json!({"revision":2}))
            .result
            .unwrap();
        assert_eq!(state["cursor"]["cl_id"], 1);
        assert_eq!(state["data"]["messages"][0]["payload"], 10);
        assert_eq!(
            call("distributed.inspect", json!({"tasks":true}))
                .result
                .unwrap()["data"]["ping"],
            10
        );
        assert_eq!(
            call("distributed.focus", json!({"participant":b})).cursor_rev,
            Some(3)
        );
        assert_eq!(
            call("distributed.goto_origin", json!({"output":1,"sample":0}))
                .result
                .unwrap()["focus"],
            json!(a)
        );
        assert_eq!(
            call("distributed.step", json!({"delta":-1})).cursor_rev,
            Some(5)
        );
        assert!(!call("distributed.step", json!({"delta":-1})).ok);
        assert_eq!(call("distributed.frontier", json!({})).cursor_rev, Some(5));
        assert_eq!(
            call(
                "distributed.seek_local_time",
                json!({"participant":b,"time_ns":1})
            )
            .cursor_rev,
            Some(6)
        );
    }
}
