//! Offline navigation. The replay scheduler orders concurrent work too, so its
//! execution prefix cannot determine what a selected CopperList depended on.
use super::*;
use crate::debug::{
    LogIndexPlan, LogIndexProgress, RunSelection, index_planned_log, plan_log_index,
};
use cu29_clock::CuTime;
use cu29_traits::CuMsgOrigin;
use std::any::{Any, TypeId};

/// How a positioned participant can reconstruct task state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "remote-debug", derive(serde::Serialize))]
pub enum Recovery {
    Continue,
    RestoreKeyframe(u64),
    ReplayFromStart,
    RecordedOnly,
    Unavailable,
}

/// An absent log and an unrelated participant both have no cursor. Only the
/// former is missing from the recording.
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "remote-debug", derive(serde::Serialize))]
pub struct ParticipantFrame {
    pub cursor: Option<DistributedReplayCursor>,
    pub local_time: Option<CuTime>,
    /// Plan at selection time, before any subsequent materialization.
    pub recovery: Recovery,
    pub missing_log: bool,
}

/// Local selections follow causes. Synchronized selections independently
/// sample each timeline and can exclude a recorded cause.
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "remote-debug", derive(serde::Serialize))]
pub enum DistributedAnchor {
    Local(DistributedReplayCursor),
    #[cfg(feature = "clock-sync")]
    Synchronized {
        domain: cu29_clock::sync::ClockDomain,
        epoch: cu29_clock::ClockEpoch,
        time: CuTime,
        /// Deliveries inside the slice whose recorded send is outside it.
        outside: Vec<UnresolvedDelivery>,
    },
}

impl DistributedAnchor {
    pub fn local(&self) -> Option<&DistributedReplayCursor> {
        match self {
            Self::Local(cursor) => Some(cursor),
            #[cfg(feature = "clock-sync")]
            Self::Synchronized { .. } => None,
        }
    }
}

/// Participant positions at one selection.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DistributedFrame {
    pub anchor: DistributedAnchor,
    pub focus: Participant,
    pub revision: u64,
    pub participants: BTreeMap<Participant, ParticipantFrame>,
    /// False when required history or a delivery origin could not be resolved.
    pub complete: bool,
}

/// A received sample whose sender is unresolved or outside the selection.
#[derive(Clone, Debug, PartialEq, Eq)]
#[cfg_attr(feature = "remote-debug", derive(serde::Serialize))]
pub struct UnresolvedDelivery {
    pub receiver: DistributedReplayCursor,
    pub output: usize,
    pub sample: usize,
    pub origin: Option<CuMsgOrigin>,
}

struct Delivery {
    receiver: usize,
    output: usize,
    sample: usize,
    origin: Option<CuMsgOrigin>,
}

type ProjectionExtractor = dyn Fn(&dyn Any) -> Option<Box<dyn Any + Send + Sync>> + Send + Sync;
type StartReplay = fn(&Track) -> CuResult<Box<dyn LocalReplay>>;
pub(super) type DebugFactory = fn(
    DistributedReplayAssignment,
    LogIndexPlan,
    &mut dyn FnMut(LogIndexProgress),
) -> CuResult<Track>;

#[derive(Clone)]
pub(super) struct Projection {
    dataset: TypeId,
    extract: Arc<ProjectionExtractor>,
}
pub(super) struct Track {
    projected: Vec<(usize, Box<dyn Any + Send + Sync>)>,
    assignment: DistributedReplayAssignment,
    sections: Arc<[SectionIndexEntry]>,
    recovery: Arc<ReplayRecovery>,
    dataset: TypeId,
    ids: Vec<u64>,
    times: Vec<Option<CuTime>>,
    ordered_times: bool,
    #[cfg(feature = "clock-sync")]
    clocks: Vec<crate::clock_sync::ClockSyncRecord>,
    deliveries: Vec<Delivery>,
    #[cfg(feature = "remote-debug")]
    inspect_recorded: crate::remote_debug::RecordedInspector,
    start: StartReplay,
    replay: Option<Box<dyn LocalReplay>>,
}

trait LocalReplay: DistributedReplaySession {
    fn current(&self) -> Option<usize>;
    fn app(&self) -> &dyn Any;
}

impl<App, P> LocalReplay for RecordedReplaySession<App, P, NoopSectionStorage, NoopLogger>
where
    App: CuDistributedReplayApplication<NoopSectionStorage, NoopLogger, RecordedDataSet = P>
        + 'static,
    P: CopperListTuple + 'static,
{
    fn current(&self) -> Option<usize> {
        self.current_idx
    }
    fn app(&self) -> &dyn Any {
        &self.app
    }
}

fn start<App>(track: &Track) -> CuResult<Box<dyn LocalReplay>>
where
    App: CuDistributedReplayApplication<NoopSectionStorage, NoopLogger> + 'static,
{
    let assignment = &track.assignment;
    let (clock, mock) = RobotClock::mock();
    let app = App::build_distributed_replay(
        clock,
        Arc::new(Mutex::new(NoopLogger::new())),
        assignment.instance_id,
        recorded_config(assignment)?,
    )?;
    Ok(Box::new(RecordedReplaySession::from_index(
        assignment.clone(),
        app,
        mock,
        track.sections.clone(),
        track.recovery.clone(),
    )?))
}

pub(super) fn index_participant<App>(
    assignment: DistributedReplayAssignment,
    plan: LogIndexPlan,
    progress: &mut dyn FnMut(LogIndexProgress),
) -> CuResult<Track>
where
    App: CuDistributedReplayApplication<NoopSectionStorage, NoopLogger> + 'static,
{
    let mut ids = Vec::new();
    let mut times = Vec::new();
    let mut deliveries = Vec::new();
    let mut projected = Vec::new();
    if let Some(project) = &assignment.registration.projection
        && project.dataset != TypeId::of::<App::RecordedDataSet>()
    {
        return Err("Projection dataset does not match registered subsystem".into());
    }
    if !assignment.log.effective_config_ron.is_empty() {
        crate::logcodec::set_effective_config_ron::<App::RecordedDataSet>(
            &assignment.log.effective_config_ron,
        );
    }
    let (sections, recovery) = index_planned_log::<App::RecordedDataSet, _, _>(
        &assignment.log.base_path,
        |cl| {
            let receiver = ids.len();
            if let Some(project) = &assignment.registration.projection
                && let Some(value) = (project.extract)(cl)
            {
                projected.push((receiver, value));
            }
            ids.push(cl.id);
            let time = recorded_copperlist_timestamp(cl);
            times.push(time);
            cl.visit_batch_samples(&mut |output, sample, origin| {
                deliveries.push(Delivery {
                    receiver,
                    output,
                    sample,
                    origin: origin.cloned(),
                });
            });
            for (output, msg) in cl.cumsgs().into_iter().enumerate() {
                if let Some(origin) = msg.metadata().origin() {
                    deliveries.push(Delivery {
                        receiver,
                        output,
                        sample: 0,
                        origin: Some(origin.clone()),
                    });
                }
            }
            time
        },
        plan,
        progress,
    )?;
    if ids.windows(2).any(|pair| pair[0] >= pair[1]) {
        return Err(format!(
            "Non-increasing CopperList IDs in {}",
            assignment.log.base_path.display()
        )
        .into());
    }
    Ok(Track {
        projected,
        #[cfg(feature = "clock-sync")]
        clocks: crate::clock_sync::load_clock_sync_records(&assignment.log.base_path)?,
        assignment,
        sections: sections.into(),
        recovery: Arc::new(recovery),
        dataset: TypeId::of::<App::RecordedDataSet>(),
        ids,
        ordered_times: times.iter().all(Option::is_some) && times.is_sorted(),
        times,
        deliveries,
        #[cfg(feature = "remote-debug")]
        inspect_recorded: crate::remote_debug::inspect_recorded::<App::RecordedDataSet>,
        start: start::<App>,
        replay: None,
    })
}

impl Track {
    fn at_or_before(&self, time: CuTime) -> Option<usize> {
        let eligible = |t: &Option<CuTime>| t.is_some_and(|t| t <= time);
        if self.ordered_times {
            self.times.partition_point(eligible).checked_sub(1)
        } else {
            // Clock corrections and missing timestamps must preserve log order.
            self.times.iter().rposition(eligible)
        }
    }

    fn find_index(&self, cl: u64) -> Option<usize> {
        // Most histories are contiguous, including retained suffixes. Check the
        // actual ID before trusting the offset because recordings can have gaps.
        let offset = cl.checked_sub(*self.ids.first()?)?;
        if let Ok(index) = usize::try_from(offset)
            && self.ids.get(index) == Some(&cl)
        {
            return Some(index);
        }
        self.ids.binary_search(&cl).ok()
    }

    fn index(&self, cl: u64) -> CuResult<usize> {
        self.find_index(cl).ok_or_else(|| {
            CuError::from(format!(
                "CopperList {cl} is absent from {}/{}",
                self.assignment.subsystem_id, self.assignment.instance_id
            ))
        })
    }

    fn cursor(&self, index: usize) -> DistributedReplayCursor {
        DistributedReplayCursor::new(
            self.assignment.instance_id,
            self.assignment.subsystem_id.clone(),
            self.assignment.log.subsystem_code(),
            self.ids[index],
        )
    }

    fn recovery_at(&self, index: usize) -> Recovery {
        let current = self.replay.as_ref().and_then(|session| session.current());
        match self.recovery.plan(index, current, false) {
            Err(_) => Recovery::RecordedOnly,
            Ok(plan) => match plan.keyframe {
                Some(frame) => Recovery::RestoreKeyframe(frame.culistid),
                None if plan.start == 0 => Recovery::ReplayFromStart,
                None => Recovery::Continue,
            },
        }
    }

    fn stop(&mut self) -> CuResult<()> {
        if let Some(mut replay) = self.replay.take() {
            replay.shutdown()?;
        }
        Ok(())
    }
}

impl Drop for Track {
    fn drop(&mut self) {
        let _ = self.stop();
    }
}

// Dense indices follow the immutable participant order in session.tracks.
type Sources<'a> = HashMap<(u16, u32), (usize, &'a Track)>;

fn indexed_sources(tracks: &BTreeMap<Participant, Track>) -> Sources<'_> {
    tracks
        .iter()
        .enumerate()
        .map(|(i, (peer, track))| {
            (
                (track.assignment.log.subsystem_code(), peer.instance_id),
                (i, track),
            )
        })
        .collect()
}

impl Delivery {
    fn source(&self, sources: &Sources<'_>) -> Option<(usize, usize)> {
        let origin = self.origin.as_ref()?;
        let &(sender, source) = sources.get(&(origin.subsystem_code, origin.instance_id))?;
        Some((sender, source.find_index(origin.cl_id)?))
    }
}

// Save the sender prefix lengths after each block of N deliveries for N
// participants. This bounds the index to one usize per delivery and lets a
// seek read one contiguous checkpoint plus a short tail in either direction.
struct Causes {
    checkpoints: Vec<usize>,
    first_unresolved: Option<usize>,
}

impl Causes {
    fn index(tracks: &BTreeMap<Participant, Track>) -> Vec<Self> {
        let sources = indexed_sources(tracks);
        let mut causes = Vec::with_capacity(tracks.len());
        for track in tracks.values() {
            let mut first_unresolved = None;
            let mut checkpoints = Vec::with_capacity(track.deliveries.len());
            let mut lengths = vec![0; tracks.len()];
            for (i, delivery) in track.deliveries.iter().enumerate() {
                if let Some((sender, index)) = delivery.source(&sources) {
                    lengths[sender] = lengths[sender].max(index + 1);
                } else {
                    first_unresolved.get_or_insert(delivery.receiver);
                }
                if (i + 1).is_multiple_of(tracks.len()) {
                    checkpoints.extend_from_slice(&lengths);
                }
            }
            causes.push(Self {
                checkpoints,
                first_unresolved,
            });
        }
        causes
    }

    fn required(&self, deliveries: &[Delivery], sources: &Sources<'_>, lengths: &mut [usize]) {
        let n = lengths.len();
        let base = deliveries.len() / n * n;
        if base == 0 {
            lengths.fill(0);
        } else {
            lengths.copy_from_slice(&self.checkpoints[base - n..base]);
        }
        for delivery in &deliveries[base..] {
            if let Some((sender, index)) = delivery.source(sources) {
                lengths[sender] = lengths[sender].max(index + 1);
            }
        }
    }
}

/// Browse recorded participants without requiring clock sync or running
/// their apps. Only [materialize](Self::materialize) starts local replay.
#[cfg_attr(
    not(feature = "clock-sync"),
    doc = r#"
```compile_fail,E0599
use cu29_runtime::distributed_replay::DistributedDebugSession;
fn seek(session: &mut DistributedDebugSession) {
    session.seek_time(cu29_clock::CuTime::default()).unwrap();
}
```
"#
)]
pub struct DistributedDebugSession {
    #[cfg(any(feature = "clock-sync", feature = "remote-debug"))]
    pub(crate) coverage: Coverage,
    #[cfg(feature = "clock-sync")]
    reference: Option<(cu29_clock::sync::ClockDomain, cu29_clock::ClockEpoch)>,
    tracks: BTreeMap<Participant, Track>,
    causes: Vec<Causes>,
    senders: BTreeMap<(u16, u32), Participant>,
    missing: Vec<Participant>,
    frame: Option<DistributedFrame>,
    active: VecDeque<Participant>,
}

impl DistributedReplayBuilder {
    /// Validate the inventory and index local times and deliveries in log order.
    pub fn open_debug(self, coverage: Coverage) -> CuResult<DistributedDebugSession> {
        self.open_debug_with_progress(coverage, |_| {})
    }

    pub(crate) fn open_debug_with_progress(
        self,
        coverage: Coverage,
        progress: impl FnMut(LogIndexProgress),
    ) -> CuResult<DistributedDebugSession> {
        let session = DistributedDebugSession::open(self.resolve(coverage)?, coverage, progress)?;
        if coverage == Coverage::Strict
            && let Some(delivery) = session.unresolved().next()
        {
            return Err(format!("Unresolved recorded delivery: {delivery:?}").into());
        }
        Ok(session)
    }
}

impl DistributedDebugSession {
    fn open(
        selection: DistributedReplaySelection,
        _coverage: Coverage,
        mut progress: impl FnMut(LogIndexProgress),
    ) -> CuResult<Self> {
        let mut tracks = BTreeMap::new();
        let mut senders = BTreeMap::new();
        let assignments = selection.plan.assignments;
        let plans = assignments
            .iter()
            .map(|a| plan_log_index(&a.log.base_path, RunSelection::All))
            .collect::<CuResult<Vec<_>>>()?;
        let total_bytes = plans
            .iter()
            .fold(0u64, |sum, p| sum.saturating_add(p.total_bytes));
        let mut bytes = 0u64;
        let mut entries = 0;
        for (assignment, plan) in assignments.into_iter().zip(plans) {
            let name = Participant::new(&assignment.subsystem_id, assignment.instance_id);
            let key = (assignment.log.subsystem_code(), assignment.instance_id);
            senders.insert(key, name.clone());
            let size = plan.total_bytes;
            let track = (assignment.registration.debug_factory)(assignment, plan, &mut |local| {
                progress(LogIndexProgress {
                    scanned_bytes: bytes.saturating_add(local.scanned_bytes),
                    total_bytes,
                    indexed_entries: entries + local.indexed_entries,
                });
            })?;
            bytes = bytes.saturating_add(size);
            entries += track.ids.len();
            tracks.insert(name, track);
        }
        Ok(Self {
            #[cfg(any(feature = "clock-sync", feature = "remote-debug"))]
            coverage: _coverage,
            #[cfg(feature = "clock-sync")]
            reference: None,
            causes: Causes::index(&tracks),
            tracks,
            senders,
            missing: selection.missing,
            frame: None,
            active: VecDeque::new(),
        })
    }

    /// Participants absent from the expected inventory's recordings.
    pub fn missing(&self) -> &[Participant] {
        &self.missing
    }

    /// Inspect unresolved deliveries across all recordings without starting replay.
    pub fn unresolved(&self) -> impl Iterator<Item = UnresolvedDelivery> + '_ {
        // Resolve the participant names once for the full validation pass.
        let sources: HashMap<_, _> = self
            .senders
            .iter()
            .map(|(&key, name)| (key, &self.tracks[name]))
            .collect();
        self.tracks
            .values()
            .flat_map(|track| {
                track
                    .deliveries
                    .iter()
                    .map(move |delivery| (track, delivery))
            })
            .filter_map(move |(track, delivery)| {
                if let Some(origin) = &delivery.origin
                    && let Some(source) = sources.get(&(origin.subsystem_code, origin.instance_id))
                    && source.find_index(origin.cl_id).is_some()
                {
                    return None;
                }
                Some(UnresolvedDelivery {
                    receiver: track.cursor(delivery.receiver),
                    output: delivery.output,
                    sample: delivery.sample,
                    origin: delivery.origin.clone(),
                })
            })
    }

    /// No frame exists until the first successful seek.
    pub fn frontier(&self) -> Option<&DistributedFrame> {
        self.frame.as_ref()
    }

    fn track(&self, name: &Participant) -> CuResult<&Track> {
        self.tracks.get(name).ok_or_else(|| {
            CuError::from(format!(
                "No log for {}/{}",
                name.subsystem_id, name.instance_id
            ))
        })
    }

    fn position(&self, name: &Participant) -> CuResult<usize> {
        let cursor = self
            .frontier()
            .and_then(|f| f.participants.get(name))
            .and_then(|p| p.cursor.as_ref())
            .ok_or(CuError::from("Participant has no cursor"))?;
        self.track(name)?.index(cursor.cl_id)
    }

    /// Select the last eligible entry in local log order, including tied times.
    pub fn seek_local_time(&mut self, name: &Participant, time: CuTime) -> CuResult<()> {
        let track = self.track(name)?;
        let index = track.at_or_before(time).ok_or(CuError::from(
            "No CopperList at or before the requested local time",
        ))?;
        self.select(name, index)
    }

    /// Pin an exact recorded ID. Failed seeks preserve the previous selection.
    pub fn goto_cl(&mut self, name: &Participant, cl: u64) -> CuResult<()> {
        self.select(name, self.track(name)?.index(cl)?)
    }

    /// Change the active timeline without changing any cursor or the anchor.
    pub fn focus(&mut self, name: &Participant) -> CuResult<()> {
        self.track(name)?;
        let frame = self
            .frame
            .as_mut()
            .ok_or(CuError::from("Seek before changing focus"))?;
        frame.focus = name.clone();
        frame.revision += 1;
        Ok(())
    }

    /// Move by signed entries in the focused participant's recorded log.
    pub fn step(&mut self, delta: isize) -> CuResult<()> {
        let name = self
            .frontier()
            .ok_or(CuError::from("Seek before stepping"))?
            .focus
            .clone();
        let index = self
            .position(&name)?
            .checked_add_signed(delta)
            .filter(|&i| i < self.tracks[&name].ids.len())
            .ok_or(CuError::from("Step outside recorded history"))?;
        self.select(&name, index)
    }

    /// Read the sender at a flattened output and zero-based batch position.
    /// Use sample zero for a scalar message. The sender log may be absent.
    pub fn origin(
        &self,
        name: &Participant,
        output: usize,
        sample: usize,
    ) -> CuResult<CuMsgOrigin> {
        let index = self.position(name)?;
        let deliveries = &self.track(name)?.deliveries;
        let first = deliveries.partition_point(|d| d.receiver < index);
        deliveries[first..]
            .iter()
            .take_while(|d| d.receiver == index)
            .find(|d| d.output == output && d.sample == sample)
            .and_then(|d| d.origin.clone())
            .ok_or(CuError::from(
                "No recorded origin at this output and sample",
            ))
    }

    fn sender(&self, origin: &CuMsgOrigin) -> Option<&Participant> {
        self.senders
            .get(&(origin.subsystem_code, origin.instance_id))
    }

    #[cfg(feature = "clock-sync")]
    fn resolve_delivery(&self, delivery: &Delivery) -> Option<(&Participant, usize)> {
        let origin = delivery.origin.as_ref()?;
        let sender = self.sender(origin)?;
        let index = self.tracks[sender].find_index(origin.cl_id)?;
        Some((sender, index))
    }

    /// Follow a recorded delivery to its exact source.
    pub fn goto_origin(&mut self, origin: CuMsgOrigin) -> CuResult<()> {
        let name = self
            .sender(&origin)
            .ok_or(CuError::from("Sender log unavailable"))?
            .clone();
        self.goto_cl(&name, origin.cl_id)
    }

    fn select(&mut self, name: &Participant, index: usize) -> CuResult<()> {
        // Compute the causal closure from the indexed prefixes in either
        // direction. A sender needs revisiting only if another path extends it.
        let anchor = self
            .tracks
            .keys()
            .position(|peer| peer == name)
            .expect("known track");
        let sources = indexed_sources(&self.tracks);
        let tracks: Vec<_> = self.tracks.values().collect();
        let mut lengths = vec![0; tracks.len()];
        let mut required = vec![0; tracks.len()];
        let mut queued = vec![false; tracks.len()];
        let mut pending = VecDeque::from([anchor]);
        lengths[anchor] = index + 1;
        let mut complete = true;
        while let Some(peer) = pending.pop_front() {
            queued[peer] = false;
            let end = lengths[peer];
            let causes = &self.causes[peer];
            complete &= causes.first_unresolved.is_none_or(|first| first >= end);
            let deliveries = &tracks[peer].deliveries;
            let count = deliveries.partition_point(|d| d.receiver < end);
            if count == 0 {
                continue;
            }
            causes.required(&deliveries[..count], &sources, &mut required);
            for (sender, &length) in required.iter().enumerate() {
                if lengths[sender] >= length {
                    continue;
                }
                if sender == anchor {
                    return Err("Causal history requires a later CL than the anchor".into());
                }
                lengths[sender] = length;
                if !queued[sender] {
                    queued[sender] = true;
                    pending.push_back(sender);
                }
            }
        }
        let mut required = BTreeMap::new();
        for ((peer, track), length) in self.tracks.iter().zip(lengths) {
            if let Some(end) = length.checked_sub(1) {
                // Strictly increasing IDs imply any offset is a missing prefix or gap.
                complete &= track.ids[end] == end as u64;
                required.insert(peer, end);
            }
        }

        self.frame = Some(self.make_frame(
            DistributedAnchor::Local(self.tracks[name].cursor(index)),
            name,
            &required,
            complete,
        ));
        Ok(())
    }

    fn make_frame(
        &self,
        anchor: DistributedAnchor,
        name: &Participant,
        required: &BTreeMap<&Participant, usize>,
        complete: bool,
    ) -> DistributedFrame {
        let mut participants = BTreeMap::new();
        for peer in self.tracks.keys().chain(&self.missing) {
            let mut entry = ParticipantFrame {
                cursor: None,
                local_time: None,
                recovery: Recovery::Unavailable,
                missing_log: !self.tracks.contains_key(peer),
            };
            if let Some(&i) = required.get(peer) {
                let track = &self.tracks[peer];
                entry.cursor = Some(track.cursor(i));
                entry.local_time = track.times[i];
                entry.recovery = track.recovery_at(i);
            }
            participants.insert(peer.clone(), entry);
        }
        DistributedFrame {
            anchor,
            focus: name.clone(),
            revision: self.frontier().map_or(1, |f| f.revision + 1),
            participants,
            complete,
        }
    }

    /// Reconstruct the selected local state and borrow the registered app.
    /// Use `downcast_ref::<App>()` to inspect its typed tasks.
    pub fn materialize(&mut self, name: &Participant) -> CuResult<&dyn Any> {
        let index = self.position(name)?;
        let recovery = self.tracks[name].recovery_at(index);
        if recovery == Recovery::RecordedOnly || recovery == Recovery::Unavailable {
            return Err("Task state unavailable across a recording gap".into());
        }

        // Bound live application instances and their decoded section caches.
        const MAX_ACTIVE_APPS: usize = 8;
        self.active.retain(|peer| peer != name);
        if self.active.len() == MAX_ACTIVE_APPS {
            let oldest = self.active.pop_front().expect("full cache");
            self.tracks.get_mut(&oldest).expect("cached log").stop()?;
        }
        self.active.push_back(name.clone());
        let track = self.tracks.get_mut(name).expect("positioned log");
        if recovery == Recovery::ReplayFromStart {
            track.stop()?;
        }
        if track.replay.is_none() {
            track.replay = Some((track.start)(track)?);
        }
        let replay = track.replay.as_mut().expect("initialized replay");
        replay.goto_cl(track.ids[index])?;
        Ok(replay.app())
    }

    /// Decode the selected recorded CopperList even when task recovery is impossible.
    pub fn recorded<P: CopperListTuple + 'static>(
        &self,
        name: &Participant,
    ) -> CuResult<Arc<CopperList<P>>> {
        let index = self.position(name)?;
        let track = self.track(name)?;
        if track.dataset != TypeId::of::<P>() {
            return Err("Wrong recorded dataset type".into());
        }
        if !track.assignment.log.effective_config_ron.is_empty() {
            crate::logcodec::set_effective_config_ron::<P>(
                &track.assignment.log.effective_config_ron,
            );
        }
        let section = &track.sections[track.sections.partition_point(|s| s.start_idx <= index) - 1];
        let mut reader = build_read_logger(&track.assignment.log.base_path)?;
        let (_, data) = read_section_at(&mut reader, section.pos)?;
        let (entries, _) = decode_copperlists::<P, _>(&data, &recorded_copperlist_timestamp::<P>)?;
        entries
            .get(index - section.start_idx)
            .filter(|cl| cl.id == track.ids[index])
            .cloned()
            .ok_or(CuError::from("Recorded section no longer matches index"))
    }
}

#[cfg(feature = "clock-sync")]
impl Track {
    fn reference_at(
        &self,
        index: usize,
        time: CuTime,
    ) -> Option<(cu29_clock::sync::ClockDomain, cu29_clock::ClockEpoch)> {
        use cu29_clock::{ClockEpoch, sync::SyncState};
        let end = self
            .clocks
            .partition_point(|r| r.culistid <= self.ids[index]);
        let snapshot = self.clocks[..end].last()?.snapshot;
        let epoch = snapshot.origin().epoch;
        if matches!(epoch, ClockEpoch::Local | ClockEpoch::Unknown) {
            return None;
        }
        // Both the selected execution and the requested instant must be
        // covered. A long idle interval can outlive the last good sample.
        let usable = |instant| {
            let status = snapshot.status_at_execution(instant)?;
            (matches!(status.state, SyncState::Locked | SyncState::Holdover)
                && status.estimated_error <= status.max_error)
                .then_some(status.domain)
        };
        usable(self.times[index]?)?;
        Some((usable(time)?, epoch))
    }
}

#[cfg(feature = "clock-sync")]
impl DistributedDebugSession {
    /// Sample recorded execution times independently, without expanding the
    /// slice to include earlier causes. The first successful seek pins the
    /// reference of the first usable participant in inventory key order.
    /// Partial coverage leaves incompatible or expired tracks unavailable.
    pub fn seek_time(&mut self, time: CuTime) -> CuResult<()> {
        let mut reference = self.reference;
        let mut selected = BTreeMap::new();
        for (name, track) in &self.tracks {
            if let Some(i) = track.at_or_before(time)
                && let Some(candidate) = track.reference_at(i, time)
            {
                let (domain, epoch) = *reference.get_or_insert(candidate);
                if domain == candidate.0 && epoch.same_timeline(candidate.1) {
                    selected.insert(name, i);
                    continue;
                }
            }
            if self.coverage == Coverage::Strict {
                return Err(format!(
                    "No matching synchronized time for {}/{}",
                    name.subsystem_id, name.instance_id
                )
                .into());
            }
        }
        let first = selected
            .keys()
            .next()
            .ok_or(CuError::from("No usable clock reference at requested time"))?;
        let focus = self
            .frontier()
            .map(|f| &f.focus)
            .filter(|name| selected.contains_key(*name))
            .unwrap_or(first);
        let (domain, epoch) = reference.expect("selected participant has a reference");
        let mut complete = self.missing.is_empty() && selected.len() == self.tracks.len();
        let mut outside = Vec::new();
        for (&name, &end) in &selected {
            let track = &self.tracks[name];
            complete &= track.ids[end] == end as u64;
            for delivery in track.deliveries.iter().take_while(|d| d.receiver <= end) {
                let Some((sender, index)) = self.resolve_delivery(delivery) else {
                    complete = false;
                    continue;
                };
                if selected.get(sender).is_some_and(|&limit| index > limit) {
                    complete = false;
                    outside.push(UnresolvedDelivery {
                        receiver: track.cursor(delivery.receiver),
                        output: delivery.output,
                        sample: delivery.sample,
                        origin: delivery.origin.clone(),
                    });
                }
            }
        }
        let anchor = DistributedAnchor::Synchronized {
            domain,
            epoch,
            time,
            outside,
        };
        self.frame = Some(self.make_frame(anchor, focus, &selected, complete));
        self.reference = reference;
        Ok(())
    }
}

#[cfg(feature = "remote-debug")]
impl DistributedReplayBuilder {
    /// Register a subsystem with reflected task inspection for distributed debug.
    /// Plain registrations still support navigation and recorded messages.
    pub fn register_debug<App>(self, subsystem_id: &str) -> CuResult<Self>
    where
        App: CuDistributedReplayApplication<NoopSectionStorage, NoopLogger>
            + CuDistributedReplayApplication<MmapSectionStorage, UnifiedLoggerWrite>
            + crate::reflect::ReflectTaskIntrospection
            + 'static,
    {
        let mut builder = self.register::<App>(subsystem_id)?;
        let registration = builder
            .registrations
            .get_mut(subsystem_id)
            .expect("just registered");
        registration.inspect_tasks = Some(crate::remote_debug::inspect_tasks::<App>);
        Ok(builder)
    }
}

#[cfg(feature = "remote-debug")]
impl DistributedDebugSession {
    pub(crate) fn replay_logs(&self) -> impl Iterator<Item = (&Participant, &std::path::Path)> {
        self.tracks
            .iter()
            .map(|(p, t)| (p, t.assignment.log.base_path.as_path()))
    }

    pub(crate) fn participants(&self) -> impl Iterator<Item = (&Participant, bool)> {
        self.tracks
            .iter()
            .map(|(name, track)| (name, track.assignment.registration.inspect_tasks.is_some()))
    }

    pub(crate) fn timeline(&self, name: &Participant) -> CuResult<(&[u64], &[Option<CuTime>])> {
        let track = self.track(name)?;
        Ok((&track.ids, &track.times))
    }

    #[cfg(feature = "clock-sync")]
    pub(crate) fn latest_reference(
        &self,
        name: &Participant,
    ) -> Option<(cu29_clock::ClockEpoch, cu29_clock::sync::SyncStatus, CuTime)> {
        let track = self.tracks.get(name)?;
        let first = track.clocks.first()?.culistid;
        let start = track.ids.partition_point(|&id| id < first);
        (start..track.ids.len()).rev().find_map(|index| {
            let time = track.times[index]?;
            let (_, epoch) = track.reference_at(index, time)?;
            let end = track
                .clocks
                .partition_point(|r| r.culistid <= track.ids[index]);
            let snapshot = track.clocks[end - 1].snapshot;
            Some((epoch, snapshot.status_at_execution(time)?, time))
        })
    }

    pub(crate) fn inspect_focus(&mut self, tasks: bool) -> CuResult<serde_json::Value> {
        let name = self
            .frontier()
            .ok_or(CuError::from("Seek before inspection"))?
            .focus
            .clone();
        let track = self.track(&name)?;
        if tasks {
            let inspect = track
                .assignment
                .registration
                .inspect_tasks
                .ok_or(CuError::from("Task inspection unavailable for subsystem"))?;
            inspect(self.materialize(&name)?)
        } else {
            (track.inspect_recorded)(self, &name)
        }
    }
}

impl DistributedReplayBuilder {
    /// Extract a compact, application-defined value per recorded sample during
    /// offline indexing. A subsystem can project a struct of several signals.
    pub fn project<P: CopperListTuple + 'static, T: Send + Sync + 'static>(
        mut self,
        subsystem: &str,
        extract: fn(&CopperList<P>) -> Option<T>,
    ) -> CuResult<Self> {
        let reg = self
            .registrations
            .get_mut(subsystem)
            .ok_or(CuError::from("Register subsystem before projection"))?;
        if reg.projection.is_some() {
            return Err("Duplicate subsystem projection".into());
        }
        reg.projection = Some(Projection {
            dataset: TypeId::of::<P>(),
            extract: Arc::new(move |cl| {
                extract(cl.downcast_ref::<CopperList<P>>()?)
                    .map(|v| Box::new(v) as Box<dyn Any + Send + Sync>)
            }),
        });
        Ok(self)
    }
}

impl DistributedDebugSession {
    /// Read a projected sample at or before the participant's current cursor.
    /// The caller specifies the maximum age in local execution nanoseconds.
    pub fn latest_projected<T: 'static>(&self, name: &Participant, max_age_ns: u64) -> Option<&T> {
        let track = self.tracks.get(name)?;
        let end = self.position(name).ok()?;
        let slot = track
            .projected
            .partition_point(|(i, _)| *i <= end)
            .checked_sub(1)?;
        let (index, v) = &track.projected[slot];
        if track.ids[end] - track.ids[*index] != (end - *index) as u64 {
            return None;
        }
        let age = track.times[end]?
            .as_nanos()
            .checked_sub(track.times[*index]?.as_nanos())?;
        (age <= max_age_ns).then(|| v.downcast_ref())?
    }
}
