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

type Factory = Box<dyn Fn(&Path) -> CuResult<DistributedReplayBuilder> + Send + Sync>;

#[derive(Default)]
pub(crate) struct Groups {
    pub(super) factory: Option<Factory>,
    pub(super) sessions: HashMap<String, Group>,
}

pub(super) struct Group {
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

impl Groups {
    pub(super) fn handles(&self, request: &DebugRpcRequest) -> bool {
        self.factory.is_some()
            && (METHODS.contains(&request.method.as_str())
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
            let session = match factory(&params.log_root).and_then(|b| b.open_debug(coverage)) {
                Ok(session) => session,
                Err(e) => return err_response(id, "SessionOpenFailed", &e.to_string()),
            };
            let sid = format!("s{next_id}");
            *next_id += 1;
            let inventory = inventory(&session);
            let mut result = inventory.clone();
            result["session_id"] = json!(sid);
            result["capabilities"] = capabilities(limits);
            self.sessions.insert(
                sid,
                Group {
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
            "session.capabilities" => Ok(capabilities(limits)),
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
        let limits = SessionLifecycleLimits::default();
        assert!(groups.handles(&open));
        assert_eq!(
            groups.handles(&request("distributed.seek_time", json!({}))),
            cfg!(feature = "clock-sync")
        );
        assert_eq!(
            groups
                .dispatch(&open, limits, 1, &mut next)
                .error
                .unwrap()
                .code,
            "SessionBusy"
        );
        let result = groups.dispatch(&open, limits, 0, &mut next).result.unwrap();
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
            let response = groups.dispatch(&req, limits, 0, &mut next);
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
