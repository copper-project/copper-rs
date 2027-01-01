//! Offline navigation. The replay scheduler orders concurrent work too, so its
//! execution prefix cannot determine what a selected CopperList depended on.
use super::*;
use crate::debug::{
    LogIndexPlan, LogIndexProgress, RunSelection, plan_log_index,
    sidecar::{self, Delivery, RecordedIndex, Sidecar},
};
use cu29_clock::CuTime;
use cu29_traits::CuMsgOrigin;
use std::any::{Any, TypeId};
use std::sync::mpsc;
use std::thread;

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

type ProjectedValue = Box<dyn Any + Send + Sync>;
type ProjectedSample = (usize, ProjectedValue);
type ProjectionExtractor = dyn Fn(&dyn Any) -> Option<ProjectedValue> + Send + Sync;
type StartReplay = fn(&Track) -> CuResult<Box<dyn LocalReplay>>;
// The live replay app in Track can be !Send. Move just the decoded index
// across threads and attach the empty replay slot on the caller.
type FinishTrack = Box<dyn FnOnce() -> Track + Send>;
pub(super) type DebugFactory = fn(
    DistributedReplayAssignment,
    LogIndexPlan,
    &mut dyn FnMut(LogIndexProgress),
) -> CuResult<FinishTrack>;

#[derive(Clone)]
pub(super) struct Projection {
    dataset: TypeId,
    extract: Arc<ProjectionExtractor>,
    cache: Option<ProjectionCodec>,
}

#[derive(Clone)]
struct ProjectionCodec {
    version: &'static str,
    encode_sample: fn(&ProjectedSample, &mut Vec<u8>) -> Option<()>,
    decode_sample: fn(&[u8]) -> Option<(ProjectedSample, usize)>,
}

impl ProjectionCodec {
    fn new<T: bincode::Encode + bincode::Decode<()> + Send + Sync + 'static>(
        version: &'static str,
    ) -> Self {
        Self {
            version,
            encode_sample: |(index, value), bytes| {
                let sample = (*index, value.downcast_ref::<T>()?);
                bincode::encode_into_std_write(sample, bytes, bincode::config::standard()).ok()?;
                Some(())
            },
            decode_sample: |bytes| {
                let config = bincode::config::standard().with_limit::<1_048_576>();
                let ((index, value), used) =
                    bincode::decode_from_slice::<(usize, T), _>(bytes, config).ok()?;
                Some(((index, Box::new(value)), used))
            },
        }
    }

    fn encode(&self, projected: &[ProjectedSample]) -> Option<Vec<u8>> {
        let mut bytes =
            bincode::encode_to_vec(projected.len(), bincode::config::standard()).ok()?;
        for sample in projected {
            (self.encode_sample)(sample, &mut bytes)?;
        }
        Some(bytes)
    }

    fn decode(&self, bytes: &[u8], len: usize) -> Option<Vec<ProjectedSample>> {
        let (count, used) =
            bincode::decode_from_slice::<usize, _>(bytes, bincode::config::standard()).ok()?;
        let mut remaining = bytes.get(used..)?;
        // Each sample has at least one byte for its index, even for empty values.
        if count > len || count > remaining.len() {
            return None;
        }
        let mut samples = Vec::new();
        let mut next = 0;
        for _ in 0..count {
            let (sample, used) = (self.decode_sample)(remaining)?;
            if !(next..len).contains(&sample.0) {
                return None;
            }
            next = sample.0 + 1;
            samples.push(sample);
            remaining = remaining.get(used..)?;
        }
        remaining.is_empty().then_some(samples)
    }
}

pub(super) struct Track {
    projected: Vec<ProjectedSample>,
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

fn participant_data<P: CopperListTuple + 'static>(
    base: &std::path::Path,
    plan: LogIndexPlan,
    projection: Option<&Projection>,
    progress: &mut dyn FnMut(LogIndexProgress),
) -> CuResult<(RecordedIndex, Vec<ProjectedSample>)> {
    let codec = projection.and_then(|p| p.cache.as_ref());
    let cache = if projection.is_none() || codec.is_some() {
        Sidecar::new::<P>(base, &plan)
    } else {
        None
    };
    if let Some((index, extra)) = cache.as_ref().and_then(|c| c.load(base, &plan)) {
        let samples = match codec {
            None => Some(Vec::new()),
            Some(codec) => extra
                .strip_prefix(blake3::hash(codec.version.as_bytes()).as_bytes())
                .and_then(|data| codec.decode(data, index.ids.len())),
        };
        if let Some(samples) = samples {
            plan.report_cached(index.ids.len(), progress);
            return Ok((index, samples));
        }
    }
    let create = plan.create_index;
    let mut projected = Vec::new();
    let index = sidecar::scan::<P>(
        base,
        plan,
        |receiver, cl| {
            if let Some(project) = projection
                && let Some(value) = (project.extract)(cl)
            {
                projected.push((receiver, value));
            }
        },
        progress,
    )?;
    if create && let Some(cache) = cache {
        let mut extra = Vec::new();
        if let Some(codec) = codec {
            let Some(samples) = codec.encode(&projected) else {
                return Ok((index, projected));
            };
            extra.extend(blake3::hash(codec.version.as_bytes()).as_bytes());
            extra.extend(samples);
        }
        let _ = cache.save(base, &index, &extra);
    }
    Ok((index, projected))
}

pub(super) fn index_participant<App>(
    assignment: DistributedReplayAssignment,
    plan: LogIndexPlan,
    progress: &mut dyn FnMut(LogIndexProgress),
) -> CuResult<FinishTrack>
where
    App: CuDistributedReplayApplication<NoopSectionStorage, NoopLogger> + 'static,
{
    if let Some(project) = &assignment.registration.projection
        && project.dataset != TypeId::of::<App::RecordedDataSet>()
    {
        return Err("Projection dataset does not match registered subsystem".into());
    }
    // Only registered log codecs consume the global configuration. Those
    // registrations always use the serial path.
    if !assignment.registration.parallel_index && !assignment.log.effective_config_ron.is_empty() {
        crate::logcodec::set_effective_config_ron::<App::RecordedDataSet>(
            &assignment.log.effective_config_ron,
        );
    }
    let (
        RecordedIndex {
            sections,
            recovery,
            ids,
            times,
            deliveries,
            #[cfg(feature = "clock-sync")]
            clocks,
        },
        projected,
    ) = participant_data::<App::RecordedDataSet>(
        &assignment.log.base_path,
        plan,
        assignment.registration.projection.as_ref(),
        progress,
    )?;
    if ids.windows(2).any(|pair| pair[0] >= pair[1]) {
        return Err(format!(
            "Non-increasing CopperList IDs in {}",
            assignment.log.base_path.display()
        )
        .into());
    }
    #[cfg(feature = "clock-sync")]
    let clocks = match clocks {
        Some(records) => records,
        None => crate::clock_sync::load_clock_sync_records(&assignment.log.base_path)?,
    };
    Ok(Box::new(move || Track {
        projected,
        #[cfg(feature = "clock-sync")]
        clocks,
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
    }))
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
        find_id(&self.ids, cl)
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

fn find_id(ids: &[u64], cl: u64) -> Option<usize> {
    // Most histories are contiguous, including retained suffixes. Check the
    // actual ID before trusting the offset because recordings can have gaps.
    let offset = cl.checked_sub(*ids.first()?)?;
    if let Ok(index) = usize::try_from(offset)
        && ids.get(index) == Some(&cl)
    {
        return Some(index);
    }
    ids.binary_search(&cl).ok()
}

// Dense indices follow the immutable participant order in session.tracks.
type Sources<'a> = HashMap<(u16, u32), (usize, &'a [u64])>;

fn indexed_sources(tracks: &BTreeMap<Participant, Track>) -> Sources<'_> {
    tracks
        .iter()
        .enumerate()
        .map(|(i, (peer, track))| {
            (
                (track.assignment.log.subsystem_code(), peer.instance_id),
                (i, track.ids.as_slice()),
            )
        })
        .collect()
}

impl Delivery {
    fn source(&self, sources: &Sources<'_>) -> Option<(usize, usize)> {
        let origin = self.origin.as_ref()?;
        let &(sender, source) = sources.get(&(origin.subsystem_code, origin.instance_id))?;
        Some((sender, find_id(source, origin.cl_id)?))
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
    fn index(tracks: &BTreeMap<Participant, Track>, workers: usize) -> Vec<Self> {
        let sources = indexed_sources(tracks);
        let inputs: Vec<_> = tracks.values().map(|t| t.deliveries.as_slice()).collect();
        let n = inputs.len();
        let build = |deliveries: &&[Delivery]| {
            let mut first_unresolved = None;
            let mut checkpoints = Vec::with_capacity(deliveries.len());
            let mut lengths = vec![0; n];
            for (i, delivery) in deliveries.iter().enumerate() {
                if let Some((sender, index)) = delivery.source(&sources) {
                    lengths[sender] = lengths[sender].max(index + 1);
                } else {
                    first_unresolved.get_or_insert(delivery.receiver);
                }
                if (i + 1).is_multiple_of(n) {
                    checkpoints.extend_from_slice(&lengths);
                }
            }
            Self {
                checkpoints,
                first_unresolved,
            }
        };
        // Sidecars are local to each log. Revalidate origins against the
        // current inventory, sharing only IDs and deliveries between workers.
        if workers <= 1 || inputs.iter().map(|d| d.len()).sum::<usize>() < 65536 {
            return inputs.iter().map(build).collect();
        }
        thread::scope(|scope| {
            let jobs: Vec<_> = inputs
                .chunks(n.div_ceil(workers))
                .map(|chunk| scope.spawn(move || chunk.iter().map(build).collect::<Vec<_>>()))
                .collect();
            jobs.into_iter()
                .flat_map(|job| job.join().expect("causal index worker panicked"))
                .collect()
        })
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
    /// Allow the debugger to persist missing or stale replay indexes beside the logs.
    ///
    /// Creation is off by default. Valid indexes are reused either way.
    /// If a sidecar cannot be written, the in-memory index remains usable.
    pub fn create_index(mut self, enabled: bool) -> Self {
        self.create_index = enabled;
        self
    }

    /// Validate the inventory and index local times and deliveries in log order.
    /// Independent participants can be indexed by up to four workers. Any
    /// registration with a custom log codec keeps the entire scan serial.
    pub fn open_debug(self, coverage: Coverage) -> CuResult<DistributedDebugSession> {
        self.open_debug_with_progress(coverage, |_| {})
    }

    pub(crate) fn open_debug_with_progress(
        self,
        coverage: Coverage,
        progress: impl FnMut(LogIndexProgress),
    ) -> CuResult<DistributedDebugSession> {
        let available = thread::available_parallelism().map_or(1, usize::from);
        let session =
            DistributedDebugSession::open(self.resolve(coverage)?, coverage, available, progress)?;
        if coverage == Coverage::Strict
            && let Some(delivery) = session.unresolved().next()
        {
            return Err(format!("Unresolved recorded delivery: {delivery:?}").into());
        }
        Ok(session)
    }
}

fn index_workers(assignments: &[DistributedReplayAssignment], available: usize) -> usize {
    if assignments.iter().all(|a| a.registration.parallel_index) {
        available.min(assignments.len()).clamp(1, 4)
    } else {
        1
    }
}

enum IndexEvent {
    Progress(LogIndexProgress),
    Finished(CuResult<FinishTrack>),
}

fn index_queue(
    queue: Vec<(DistributedReplayAssignment, LogIndexPlan)>,
    tx: mpsc::SyncSender<IndexEvent>,
) {
    for (assignment, plan) in queue {
        // A later log can have thousands of sections while the caller is
        // reading an earlier log. Coalesce updates under pressure, retaining
        // the final one before delivering this participant's result.
        let mut pending = None;
        let result = (assignment.registration.debug_factory)(assignment, plan, &mut |local| {
            pending = tx
                .try_send(IndexEvent::Progress(local))
                .err()
                .map(|_| local);
        });
        if let Some(last) = pending
            && tx.send(IndexEvent::Progress(last)).is_err()
        {
            return;
        }
        let failed = result.is_err();
        if tx.send(IndexEvent::Finished(result)).is_err() || failed {
            return;
        }
    }
}

fn index_tracks(
    assignments: Vec<DistributedReplayAssignment>,
    workers: usize,
    create_index: bool,
    mut progress: impl FnMut(LogIndexProgress),
) -> CuResult<Vec<Track>> {
    let plans = assignments
        .iter()
        .map(|a| {
            let mut plan = plan_log_index(&a.log.base_path, RunSelection::All)?;
            plan.create_index = create_index;
            Ok(plan)
        })
        .collect::<CuResult<Vec<_>>>()?;
    let total_bytes = plans
        .iter()
        .fold(0u64, |sum, p| sum.saturating_add(p.total_bytes));
    let mut bytes = 0u64;
    let mut entries = 0;
    let mut tracks = Vec::with_capacity(assignments.len());
    let mut jobs = assignments.into_iter().zip(plans);
    thread::scope(|scope| {
        let mut receivers = Vec::new();
        let count = jobs.len();
        if workers > 1 {
            // Each worker owns its queue. Even when later participants fill their
            // channels the next expected participant can always make progress.
            let mut queues: Vec<Vec<_>> = (0..workers).map(|_| Vec::new()).collect();
            for (i, job) in jobs.by_ref().enumerate() {
                queues[i % workers].push(job);
            }
            for queue in queues {
                let (tx, rx) = mpsc::sync_channel(64);
                receivers.push(rx);
                thread::Builder::new()
                    .name("cu-log-index".into())
                    // Generated radio batches can exceed the default thread stack.
                    .stack_size(32 * 1024 * 1024)
                    .spawn_scoped(scope, move || index_queue(queue, tx))
                    .map_err(|err| CuError::new_with_cause("Cannot start log index worker", err))?;
            }
        }
        // Consume section updates and errors in the same order as a serial scan.
        // The progress callback stays on the caller and need not be Send.
        for i in 0..count {
            let mut size = 0;
            let mut report = |local: LogIndexProgress| {
                size = local.total_bytes;
                progress(LogIndexProgress {
                    scanned_bytes: bytes.saturating_add(local.scanned_bytes),
                    total_bytes,
                    indexed_entries: entries + local.indexed_entries,
                });
            };
            let finish = if workers == 1 {
                let (assignment, plan) = jobs.next().expect("one job per participant");
                (assignment.registration.debug_factory)(assignment, plan, &mut report)?
            } else {
                loop {
                    match receivers[i % workers]
                        .recv()
                        .map_err(|_| CuError::from("Log index worker stopped"))?
                    {
                        IndexEvent::Progress(local) => report(local),
                        IndexEvent::Finished(result) => break result?,
                    }
                }
            };
            let track = finish();
            bytes = bytes.saturating_add(size);
            entries += track.ids.len();
            tracks.push(track);
        }
        Ok(tracks)
    })
}

impl DistributedDebugSession {
    pub(super) fn open(
        selection: DistributedReplaySelection,
        _coverage: Coverage,
        available: usize,
        progress: impl FnMut(LogIndexProgress),
    ) -> CuResult<Self> {
        let mut tracks = BTreeMap::new();
        let mut senders = BTreeMap::new();
        let assignments = selection.plan.assignments;
        let workers = index_workers(&assignments, available);
        for track in index_tracks(assignments, workers, selection.create_index, progress)? {
            let assignment = &track.assignment;
            let name = Participant::new(&assignment.subsystem_id, assignment.instance_id);
            let key = (assignment.log.subsystem_code(), assignment.instance_id);
            senders.insert(key, name.clone());
            tracks.insert(name, track);
        }
        Ok(Self {
            #[cfg(any(feature = "clock-sync", feature = "remote-debug"))]
            coverage: _coverage,
            #[cfg(feature = "clock-sync")]
            reference: None,
            causes: Causes::index(&tracks, workers),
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
            .zip(&self.causes)
            .filter(|(_, causes)| causes.first_unresolved.is_some())
            .flat_map(|(track, _)| {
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
    /// Different participants may call the extractor concurrently. Each log is
    /// visited in order, so keep the projection independent of other logs.
    pub fn project<P: CopperListTuple + 'static, T: Send + Sync + 'static>(
        self,
        subsystem: &str,
        extract: fn(&CopperList<P>) -> Option<T>,
    ) -> CuResult<Self> {
        self.register_projection(subsystem, extract, None)
    }

    /// Allow the replay index to store and reuse a deterministic [projection](Self::project).
    /// A cache hit skips the extractor. Use a unique version per projection and
    /// change it whenever the extraction logic or encoded value layout changes.
    /// Each sample has a 1 MiB decode budget. Use [`Self::project`] for larger values.
    /// Registration alone never enables writing index files.
    pub fn project_cached<P, T>(
        self,
        subsystem: &str,
        version: &'static str,
        extract: fn(&CopperList<P>) -> Option<T>,
    ) -> CuResult<Self>
    where
        P: CopperListTuple + 'static,
        T: bincode::Encode + bincode::Decode<()> + Send + Sync + 'static,
    {
        if version.is_empty() {
            return Err("Cached projection requires a version".into());
        }
        self.register_projection(subsystem, extract, Some(ProjectionCodec::new::<T>(version)))
    }

    fn register_projection<P: CopperListTuple + 'static, T: Send + Sync + 'static>(
        mut self,
        subsystem: &str,
        extract: fn(&CopperList<P>) -> Option<T>,
        cache: Option<ProjectionCodec>,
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
            cache,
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

#[cfg(test)]
mod projection_tests {
    use super::{ProjectedSample, ProjectionCodec};

    #[test]
    fn test_sparse_projection_codec() {
        let codec = ProjectionCodec::new::<u64>("test/v1");
        let samples: [ProjectedSample; 2] = [(0, Box::new(40u64)), (3, Box::new(41u64))];
        let mut bytes = codec.encode(&samples).unwrap();
        let decoded = codec.decode(&bytes, 4).unwrap();
        assert_eq!(decoded.len(), 2);
        assert_eq!(decoded[1].0, 3);
        assert_eq!(decoded[1].1.downcast_ref::<u64>(), Some(&41));
        assert!(codec.decode(&bytes, 3).is_none());
        assert!(codec.decode(&bytes[..bytes.len() - 1], 4).is_none());
        bytes.push(0);
        assert!(codec.decode(&bytes, 4).is_none());
        for second in [0, 1] {
            let invalid: [ProjectedSample; 2] = [(1, Box::new(40u64)), (second, Box::new(41u64))];
            assert!(codec.decode(&codec.encode(&invalid).unwrap(), 4).is_none());
        }
        assert!(
            codec
                .decode(&codec.encode(&[]).unwrap(), 0)
                .unwrap()
                .is_empty()
        );
    }
}
