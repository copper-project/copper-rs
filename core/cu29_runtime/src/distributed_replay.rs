//! Discovery, validation, planning, and causal execution helpers for
//! distributed deterministic replay.
//!
//! The distributed replay flow is:
//! - discover Copper logs and recover runtime identity from lifecycle metadata
//! - validate those logs against a strict multi-Copper topology
//! - register the generated replayable app type for each subsystem
//! - build one replay session per `(instance_id, subsystem_id)` assignment
//! - stitch sessions together through recorded message provenance
//! - replay the fleet in a stable causal order

use crate::app::{
    CuDistributedReplayApplication, CuRecordedReplayApplication, CuSimApplication, Subsystem,
};
use crate::config::{MultiCopperConfig, read_configuration_str, read_multi_configuration};
use crate::copperlist::CopperList;
use crate::curuntime::{
    KeyFrame, RuntimeLifecycleConfigSource, RuntimeLifecycleEvent, RuntimeLifecycleRecord,
    RuntimeLifecycleStackInfo,
};
use crate::debug::{
    ReplayPlan, ReplayRecovery, SectionIndexEntry, build_read_logger, decode_copperlists,
    index_log, read_section_at,
};
use crate::simulation::recorded_copperlist_timestamp;
use cu29_clock::{RobotClock, RobotClockMock};
use cu29_traits::{CopperListTuple, CuError, CuResult, ErasedCuStampedDataSet, UnifiedLogType};
use cu29_unifiedlog::memmap::MmapSectionStorage;
use cu29_unifiedlog::{
    NoopLogger, NoopSectionStorage, SectionStorage, UnifiedLogWrite, UnifiedLogger,
    UnifiedLoggerBuilder, UnifiedLoggerRead, UnifiedLoggerWrite,
};
use std::any::type_name;
use std::collections::{BTreeMap, BTreeSet, HashMap, VecDeque};
use std::fmt::{Debug, Display, Formatter, Result as FmtResult};
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};

mod navigation;
pub use navigation::{
    DistributedAnchor, DistributedDebugSession, DistributedFrame, ParticipantFrame, Recovery,
    UnresolvedDelivery,
};

/// One discovered Copper log that can participate in distributed replay.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DistributedReplayLog {
    pub base_path: PathBuf,
    pub stack: RuntimeLifecycleStackInfo,
    pub config_source: RuntimeLifecycleConfigSource,
    pub effective_config_ron: String,
    pub mission: Option<String>,
}

impl DistributedReplayLog {
    // Instance overlays may change parameters while retaining the same typed graph.
    fn validate_graph(&self, expected: &crate::config::CuConfig) -> CuResult<()> {
        let recorded = read_configuration_str(self.effective_config_ron.clone(), None)?;
        let mission = self.mission.as_deref();
        if !expected
            .get_graph(mission)?
            .same_replay_layout(recorded.get_graph(mission)?)
        {
            return Err("recorded tasks or connections differ from the manifest".into());
        }
        Ok(())
    }

    /// Discover a single Copper log from either its base path (`foo.copper`) or
    /// one of its slab paths (`foo_0.copper`, `foo_1.copper`, ...).
    pub fn discover(path: impl AsRef<Path>) -> CuResult<Self> {
        let requested_path = path.as_ref();
        let normalized_path = normalize_candidate_log_base(requested_path);
        match Self::discover_from_base_path(requested_path) {
            Ok(log) => Ok(log),
            Err(_) if normalized_path != requested_path => {
                Self::discover_from_base_path(&normalized_path)
            }
            Err(err) => Err(err),
        }
    }

    fn discover_from_base_path(base_path: &Path) -> CuResult<Self> {
        let UnifiedLogger::Read(read_logger) = UnifiedLoggerBuilder::new()
            .file_base_name(base_path)
            .build()
            .map_err(|err| {
                CuError::new_with_cause(
                    &format!(
                        "Failed to open Copper log '{}' for distributed replay discovery",
                        base_path.display()
                    ),
                    err,
                )
            })?
        else {
            return Err(CuError::from(
                "Expected a readable unified logger during distributed replay discovery",
            ));
        };

        let mut reader = read_logger;
        let metadata = reader
            .application_metadata()?
            .ok_or(CuError::from("Log has no application metadata"))?;
        let effective_config_ron = metadata.effective_config_ron.clone();
        let mut context = None;
        let mut config_source = RuntimeLifecycleConfigSource::BundledDefault;
        loop {
            let (header, content) = reader.read_section_view()?;
            if header.entry_type == UnifiedLogType::LastEntry {
                break;
            }
            if header.context.run_id == 0 {
                continue;
            }
            let previous = context.get_or_insert(header.context);
            if *previous != header.context {
                return Err(CuError::from(format!(
                    "Ambiguous run identity in '{}': {previous:?} and {:?}",
                    base_path.display(),
                    header.context
                )));
            }
            if header.entry_type == UnifiedLogType::RuntimeLifecycle {
                let mut remaining = content.as_ref();
                while !remaining.is_empty() {
                    let (record, used) = bincode::decode_from_slice::<RuntimeLifecycleRecord, _>(
                        remaining,
                        bincode::config::standard(),
                    )
                    .map_err(|e| CuError::new_with_cause("Invalid lifecycle record", e))?;
                    if let RuntimeLifecycleEvent::Instantiated {
                        config_source: source,
                    } = record.event
                    {
                        config_source = source;
                    }
                    remaining = &remaining[used..];
                }
            }
        }
        let context = context.ok_or(CuError::from("Log has no recorded run"))?;
        let mission = metadata
            .missions
            .get(context.mission_index as usize)
            .ok_or(CuError::from("Invalid mission index"))?
            .clone();
        let stack = RuntimeLifecycleStackInfo {
            app_name: metadata.app_name,
            app_version: metadata.app_version,
            git_commit: metadata.git_commit,
            git_dirty: metadata.git_dirty,
            subsystem_id: metadata.subsystem_id,
            subsystem_code: metadata.subsystem_code,
            instance_id: context.instance_id,
        };

        Ok(Self {
            base_path: base_path.to_path_buf(),
            stack,
            config_source,
            effective_config_ron,
            mission: Some(mission),
        })
    }

    #[inline]
    pub fn instance_id(&self) -> u32 {
        self.stack.instance_id
    }

    #[inline]
    pub fn subsystem_code(&self) -> u16 {
        self.stack.subsystem_code
    }

    #[inline]
    pub fn subsystem_id(&self) -> Option<&str> {
        self.stack.subsystem_id.as_deref()
    }
}

/// Discovery error recorded for one log candidate.
#[derive(Debug, Clone)]
pub struct DistributedReplayDiscoveryFailure {
    pub candidate_path: PathBuf,
    pub error: String,
}

impl Display for DistributedReplayDiscoveryFailure {
    fn fmt(&self, f: &mut Formatter<'_>) -> FmtResult {
        write!(
            f,
            "{}: {}",
            self.candidate_path.display(),
            self.error.as_str()
        )
    }
}

/// Result of scanning one or more paths for distributed replay logs.
#[derive(Debug, Clone, Default)]
pub struct DistributedReplayCatalog {
    pub logs: Vec<DistributedReplayLog>,
    pub failures: Vec<DistributedReplayDiscoveryFailure>,
}

impl DistributedReplayCatalog {
    /// Discover logs from a list of files and/or directories.
    ///
    /// Directories are traversed recursively. Any physical slab file
    /// (`*_0.copper`, `*_1.copper`, ...) is normalized back to its base log path.
    pub fn discover<I, P>(inputs: I) -> CuResult<Self>
    where
        I: IntoIterator<Item = P>,
        P: AsRef<Path>,
    {
        let mut candidates = BTreeSet::new();
        for input in inputs {
            collect_candidate_base_paths(input.as_ref(), &mut candidates)?;
        }

        let mut logs = Vec::new();
        let mut failures = Vec::new();

        for candidate in candidates {
            match DistributedReplayLog::discover(&candidate) {
                Ok(log) => logs.push(log),
                Err(err) => failures.push(DistributedReplayDiscoveryFailure {
                    candidate_path: candidate,
                    error: err.to_string(),
                }),
            }
        }

        logs.sort_by(|left, right| {
            (
                left.instance_id(),
                left.subsystem_code(),
                left.subsystem_id(),
                left.base_path.as_os_str(),
            )
                .cmp(&(
                    right.instance_id(),
                    right.subsystem_code(),
                    right.subsystem_id(),
                    right.base_path.as_os_str(),
                ))
        });
        failures.sort_by(|left, right| left.candidate_path.cmp(&right.candidate_path));

        Ok(Self { logs, failures })
    }

    /// Convenience wrapper for recursive discovery rooted at one directory.
    pub fn discover_under(root: impl AsRef<Path>) -> CuResult<Self> {
        Self::discover([root])
    }
}

type DistributedReplaySessionFactory = fn(
    &DistributedReplayAssignment,
    &DistributedReplaySessionConfig,
) -> CuResult<DistributedReplaySessionBuild>;

const DEFAULT_SECTION_CACHE_CAP: usize = 8;
const DEFAULT_REPLAY_LOG_SIZE_BYTES: usize = 64 * 1024 * 1024;

#[derive(Debug, Clone, Default)]
struct DistributedReplaySessionConfig {
    output_root: Option<PathBuf>,
}

#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord, Hash)]
struct DistributedReplayOriginKey {
    instance_id: u32,
    subsystem_code: u16,
    cl_id: u64,
}

#[derive(Debug, Clone, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "remote-debug", derive(serde::Serialize))]
pub struct DistributedReplayCursor {
    pub instance_id: u32,
    pub subsystem_id: String,
    pub cl_id: u64,
    subsystem_code: u16,
}

impl DistributedReplayCursor {
    #[inline]
    fn new(instance_id: u32, subsystem_id: String, subsystem_code: u16, cl_id: u64) -> Self {
        Self {
            instance_id,
            subsystem_id,
            cl_id,
            subsystem_code,
        }
    }

    #[inline]
    pub fn subsystem_code(&self) -> u16 {
        self.subsystem_code
    }
}

#[derive(Debug, Clone)]
struct DistributedReplayNodeDescriptor {
    cursor: DistributedReplayCursor,
    origin_key: DistributedReplayOriginKey,
    incoming_origins: BTreeSet<DistributedReplayOriginKey>,
}

#[derive(Debug, Clone)]
struct DistributedReplayGraphNode {
    cursor: DistributedReplayCursor,
    session_index: usize,
    outgoing: Vec<usize>,
    initial_dependencies: usize,
    remaining_dependencies: usize,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
struct DistributedReplayReadyNode {
    instance_id: u32,
    subsystem_code: u16,
    cl_id: u64,
    node_index: usize,
}

struct DistributedReplaySessionBuild {
    session: Box<dyn DistributedReplaySession>,
    nodes: Vec<DistributedReplayNodeDescriptor>,
    output_log_path: Option<PathBuf>,
}

trait DistributedReplaySession {
    fn goto_cl(&mut self, cl_id: u64) -> CuResult<()>;
    fn shutdown(&mut self) -> CuResult<()>;
}

#[derive(Debug, Clone)]
struct RecordedReplayCachedSection<P: CopperListTuple> {
    entries: Vec<Arc<CopperList<P>>>,
}

struct RecordedReplaySession<App, P, S, L>
where
    App: CuDistributedReplayApplication<S, L>,
    P: CopperListTuple,
    S: SectionStorage,
    L: UnifiedLogWrite<S> + 'static,
{
    assignment: DistributedReplayAssignment,
    app: App,
    clock_mock: RobotClockMock,
    log_reader: UnifiedLoggerRead,
    sections: Arc<[SectionIndexEntry]>,
    recovery: Arc<ReplayRecovery>,
    #[cfg(feature = "clock-sync")]
    clock_records: Vec<crate::clock_sync::ClockSyncRecord>,
    started: bool,
    current_idx: Option<usize>,
    cache: HashMap<usize, RecordedReplayCachedSection<P>>,
    cache_order: VecDeque<usize>,
    cache_cap: usize,
    phantom: std::marker::PhantomData<(S, L)>,
}

impl<App, P, S, L> RecordedReplaySession<App, P, S, L>
where
    App: CuDistributedReplayApplication<S, L>
        + CuRecordedReplayApplication<S, L, RecordedDataSet = P>,
    P: CopperListTuple + 'static,
    S: SectionStorage,
    L: UnifiedLogWrite<S> + 'static,
{
    fn from_log(
        assignment: DistributedReplayAssignment,
        app: App,
        clock_mock: RobotClockMock,
        log_base: &Path,
    ) -> CuResult<Self> {
        if !assignment.log.effective_config_ron.is_empty() {
            crate::logcodec::set_effective_config_ron::<P>(&assignment.log.effective_config_ron);
        }
        let (sections, recovery) =
            index_log::<P, _>(log_base, &recorded_copperlist_timestamp::<P>)?;
        Self::from_index(
            assignment,
            app,
            clock_mock,
            sections.into(),
            Arc::new(recovery),
        )
    }

    fn from_index(
        assignment: DistributedReplayAssignment,
        app: App,
        clock_mock: RobotClockMock,
        sections: Arc<[SectionIndexEntry]>,
        recovery: Arc<ReplayRecovery>,
    ) -> CuResult<Self> {
        let log_base = &assignment.log.base_path;
        let log_reader = build_read_logger(log_base)?;
        #[cfg(feature = "clock-sync")]
        let clock_records = crate::clock_sync::load_clock_sync_records(log_base)?;
        Ok(Self {
            assignment,
            app,
            clock_mock,
            log_reader,
            sections,
            recovery,
            #[cfg(feature = "clock-sync")]
            clock_records,
            started: false,
            current_idx: None,
            cache: HashMap::new(),
            cache_order: VecDeque::new(),
            cache_cap: DEFAULT_SECTION_CACHE_CAP,
            phantom: std::marker::PhantomData,
        })
    }

    fn describe_nodes(&mut self) -> CuResult<Vec<DistributedReplayNodeDescriptor>> {
        let mut nodes = Vec::with_capacity(self.recovery.len);
        for idx in 0..self.recovery.len {
            let copperlist = self.copperlist_at(idx)?;
            let cursor = DistributedReplayCursor::new(
                self.assignment.instance_id,
                self.assignment.subsystem_id.clone(),
                self.assignment.log.subsystem_code(),
                copperlist.id,
            );
            nodes.push(DistributedReplayNodeDescriptor {
                origin_key: DistributedReplayOriginKey {
                    instance_id: cursor.instance_id,
                    subsystem_code: cursor.subsystem_code(),
                    cl_id: cursor.cl_id,
                },
                incoming_origins: copperlist_origins(copperlist.as_ref()),
                cursor,
            });
        }
        Ok(nodes)
    }

    // Framework replay engine: drives the raw (app-deprecated) lifecycle on purpose.
    #[allow(deprecated)]
    fn ensure_started(&mut self) -> CuResult<()> {
        if self.started {
            return Ok(());
        }
        #[cfg(feature = "clock-sync")]
        if self.recovery.len > 0 {
            let first = self.copperlist_at(0)?;
            self.restore_clock_at(
                first.id,
                recorded_copperlist_timestamp(first.as_ref())
                    .ok_or(CuError::from("Recorded CopperList has no clock time"))?,
            )?;
        }
        let mut noop = |_step: App::Step<'_>| crate::simulation::SimOverride::ExecuteByRuntime;
        <App as CuSimApplication<S, L>>::start_all_tasks(&mut self.app, &mut noop)?;
        self.started = true;
        Ok(())
    }

    #[cfg(feature = "clock-sync")]
    fn restore_clock_at(&mut self, id: u64, time: cu29_clock::CuTime) -> CuResult<()> {
        if let Some(record) = self
            .clock_records
            .iter()
            .rev()
            .find(|record| record.culistid <= id)
            .copied()
        {
            <App as CuRecordedReplayApplication<S, L>>::restore_clock_sync(&mut self.app, record)?;
        }
        <App as CuRecordedReplayApplication<S, L>>::set_recorded_clock_time(
            &mut self.app,
            &self.clock_mock,
            time,
        )
    }

    fn restore_keyframe(&mut self, keyframe: &KeyFrame) -> CuResult<()> {
        <App as CuSimApplication<S, L>>::restore_keyframe(&mut self.app, keyframe)?;
        #[cfg(feature = "clock-sync")]
        self.restore_clock_at(keyframe.culistid, keyframe.timestamp)?;
        #[cfg(not(feature = "clock-sync"))]
        self.clock_mock.set_value(keyframe.timestamp.as_nanos());
        Ok(())
    }

    fn find_section_for_index(&self, idx: usize) -> Option<usize> {
        self.sections
            .binary_search_by(|section| {
                if idx < section.start_idx {
                    std::cmp::Ordering::Greater
                } else if idx >= section.start_idx + section.len {
                    std::cmp::Ordering::Less
                } else {
                    std::cmp::Ordering::Equal
                }
            })
            .ok()
    }

    fn find_section_for_cl_id(&self, cl_id: u64) -> Option<usize> {
        self.sections
            .binary_search_by(|section| {
                if cl_id < section.first_id {
                    std::cmp::Ordering::Greater
                } else if cl_id > section.last_id {
                    std::cmp::Ordering::Less
                } else {
                    std::cmp::Ordering::Equal
                }
            })
            .ok()
    }

    fn touch_cache(&mut self, key: usize) {
        if let Some(position) = self.cache_order.iter().position(|entry| *entry == key) {
            self.cache_order.remove(position);
        }
        self.cache_order.push_back(key);
        while self.cache_order.len() > self.cache_cap {
            if let Some(oldest) = self.cache_order.pop_front() {
                self.cache.remove(&oldest);
            }
        }
    }

    fn load_section(&mut self, section_idx: usize) -> CuResult<&RecordedReplayCachedSection<P>> {
        if self.cache.contains_key(&section_idx) {
            self.touch_cache(section_idx);
            return Ok(self.cache.get(&section_idx).expect("cache entry exists"));
        }

        let entry = &self.sections[section_idx];
        let (header, data) = read_section_at(&mut self.log_reader, entry.pos)?;
        if header.entry_type != UnifiedLogType::CopperList {
            return Err(CuError::from(
                "Section type mismatch while loading distributed replay copperlists",
            ));
        }
        if !self.assignment.log.effective_config_ron.is_empty() {
            crate::logcodec::set_effective_config_ron::<P>(
                &self.assignment.log.effective_config_ron,
            );
        }
        let (entries, _) = decode_copperlists::<P, _>(&data, &recorded_copperlist_timestamp::<P>)?;
        self.cache
            .insert(section_idx, RecordedReplayCachedSection { entries });
        self.touch_cache(section_idx);
        Ok(self.cache.get(&section_idx).expect("cache entry exists"))
    }

    fn copperlist_at(&mut self, idx: usize) -> CuResult<Arc<CopperList<P>>> {
        let section_idx = self
            .find_section_for_index(idx)
            .ok_or_else(|| CuError::from("Distributed replay index is outside the log"))?;
        let start_idx = self.sections[section_idx].start_idx;
        let section = self.load_section(section_idx)?;
        let local_idx = idx - start_idx;
        let copperlist = section
            .entries
            .get(local_idx)
            .ok_or_else(|| CuError::from("Corrupt distributed replay section index"))?
            .clone();
        Ok(copperlist)
    }

    fn index_for_cl_id(&mut self, cl_id: u64) -> CuResult<usize> {
        let section_idx = self
            .find_section_for_cl_id(cl_id)
            .ok_or_else(|| CuError::from("Requested CopperList id is not present in the log"))?;
        let start_idx = self.sections[section_idx].start_idx;
        let section = self.load_section(section_idx)?;
        for (offset, copperlist) in section.entries.iter().enumerate() {
            if copperlist.id == cl_id {
                return Ok(start_idx + offset);
            }
        }
        Err(CuError::from(
            "Requested CopperList id is missing from its indexed log section",
        ))
    }

    fn replay_range(&mut self, plan: &ReplayPlan) -> CuResult<()> {
        for idx in plan.start..=plan.end {
            let copperlist = self.copperlist_at(idx)?;
            let keyframe = plan.validate(idx, copperlist.id)?;
            #[cfg(feature = "clock-sync")]
            self.restore_clock_at(
                copperlist.id,
                recorded_copperlist_timestamp(copperlist.as_ref())
                    .ok_or(CuError::from("Recorded CopperList has no clock time"))?,
            )?;
            self.current_idx = None;
            <App as CuRecordedReplayApplication<S, L>>::replay_recorded_copperlist(
                &mut self.app,
                &self.clock_mock,
                copperlist.as_ref(),
                keyframe,
            )?;
            self.current_idx = Some(idx);
        }
        Ok(())
    }

    fn goto_index(&mut self, target_idx: usize) -> CuResult<()> {
        let plan = self
            .recovery
            .plan(target_idx, self.current_idx, self.started)?;
        self.ensure_started()?;
        if let Some(frame) = &plan.keyframe {
            self.current_idx = None;
            self.restore_keyframe(frame)?;
        }
        self.replay_range(&plan)
    }
}

impl<App, P, S, L> DistributedReplaySession for RecordedReplaySession<App, P, S, L>
where
    App: CuDistributedReplayApplication<S, L>
        + CuRecordedReplayApplication<S, L, RecordedDataSet = P>,
    P: CopperListTuple + 'static,
    S: SectionStorage,
    L: UnifiedLogWrite<S> + 'static,
{
    fn goto_cl(&mut self, cl_id: u64) -> CuResult<()> {
        let target_idx = self.index_for_cl_id(cl_id)?;
        self.goto_index(target_idx)
    }

    // Framework replay engine: drives the raw (app-deprecated) lifecycle on purpose.
    #[allow(deprecated)]
    fn shutdown(&mut self) -> CuResult<()> {
        if !self.started {
            return Ok(());
        }

        let mut noop = |_step: App::Step<'_>| crate::simulation::SimOverride::ExecuteByRuntime;
        <App as CuSimApplication<S, L>>::stop_all_tasks(&mut self.app, &mut noop)?;
        self.started = false;
        Ok(())
    }
}

/// One typed subsystem registration provided to the distributed replay builder.
#[derive(Clone)]
pub struct DistributedReplayAppRegistration {
    pub subsystem: Subsystem,
    pub app_type_name: &'static str,
    session_factory: DistributedReplaySessionFactory,
    debug_factory: navigation::DebugFactory,
    parallel_index: bool,
    projection: Option<navigation::Projection>,
    #[cfg(feature = "remote-debug")]
    inspect_tasks: Option<crate::remote_debug::TaskInspector>,
}

impl Debug for DistributedReplayAppRegistration {
    fn fmt(&self, f: &mut Formatter<'_>) -> FmtResult {
        f.debug_struct("DistributedReplayAppRegistration")
            .field("subsystem", &self.subsystem)
            .field("app_type_name", &self.app_type_name)
            .finish()
    }
}

impl PartialEq for DistributedReplayAppRegistration {
    fn eq(&self, other: &Self) -> bool {
        self.subsystem == other.subsystem && self.app_type_name == other.app_type_name
    }
}

impl Eq for DistributedReplayAppRegistration {}

/// One validated log assignment for a subsystem instance.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DistributedReplayAssignment {
    pub instance_id: u32,
    pub subsystem_id: String,
    pub log: DistributedReplayLog,
    pub registration: DistributedReplayAppRegistration,
}

/// Validated replay plan produced by [`DistributedReplayBuilder`].
#[derive(Debug, Clone)]
pub struct DistributedReplayPlan {
    pub multi_config_path: PathBuf,
    pub multi_config: MultiCopperConfig,
    pub catalog: DistributedReplayCatalog,
    pub selected_instances: Vec<u32>,
    pub mission: Option<String>,
    pub registrations: Vec<DistributedReplayAppRegistration>,
    pub assignments: Vec<DistributedReplayAssignment>,
}

impl DistributedReplayPlan {
    #[inline]
    pub fn builder(multi_config_path: impl AsRef<Path>) -> CuResult<DistributedReplayBuilder> {
        DistributedReplayBuilder::new(multi_config_path)
    }

    #[inline]
    pub fn assignment(
        &self,
        instance_id: u32,
        subsystem_id: &str,
    ) -> Option<&DistributedReplayAssignment> {
        self.assignments.iter().find(|assignment| {
            assignment.instance_id == instance_id && assignment.subsystem_id == subsystem_id
        })
    }

    /// Build a causal distributed replay engine from this validated plan.
    pub fn start(self) -> CuResult<DistributedReplayEngine> {
        DistributedReplayEngine::new(self, DistributedReplaySessionConfig::default())
    }

    /// Build a causal distributed replay engine and persist replayed logs under `output_root`.
    pub fn start_recording_logs_under(
        self,
        output_root: impl AsRef<Path>,
    ) -> CuResult<DistributedReplayEngine> {
        DistributedReplayEngine::new(
            self,
            DistributedReplaySessionConfig {
                output_root: Some(output_root.as_ref().to_path_buf()),
            },
        )
    }
}

/// Aggregated validation diagnostics emitted while constructing a distributed replay plan.
#[derive(Debug, Clone, Default)]
pub struct DistributedReplayValidationError {
    pub issues: Vec<String>,
}

impl DistributedReplayValidationError {
    fn push(&mut self, issue: impl Into<String>) {
        self.issues.push(issue.into());
    }

    fn is_empty(&self) -> bool {
        self.issues.is_empty()
    }
}

impl Display for DistributedReplayValidationError {
    fn fmt(&self, f: &mut Formatter<'_>) -> FmtResult {
        writeln!(f, "Distributed replay validation failed:")?;
        for issue in &self.issues {
            writeln!(f, " - {issue}")?;
        }
        Ok(())
    }
}

/// A runtime instance within one subsystem.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
#[cfg_attr(feature = "remote-debug", derive(serde::Serialize, serde::Deserialize))]
pub struct Participant {
    /// External or zero-based instance identifier.
    pub instance_id: u32,
    /// Subsystem name from the Multi-Copper manifest.
    pub subsystem_id: String,
}

impl Participant {
    /// Identify a single participant in the recording.
    pub fn new(subsystem_id: impl Into<String>, instance_id: u32) -> Self {
        Self {
            subsystem_id: subsystem_id.into(),
            instance_id,
        }
    }
}

/// Which participants to expect in the recording.
#[derive(Debug, Clone, Default)]
pub enum Inventory {
    /// Expect every subsystem for each discovered or selected instance ID.
    #[default]
    Discovered,
    /// Enumerate each subsystem's own zero-based instance range.
    Declared,
    /// Expect only the listed participants, including externally assigned IDs.
    Explicit(Vec<Participant>),
}

/// How to handle absent participant logs during inventory resolution.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Coverage {
    /// Require all expected logs.
    Strict,
    /// Report absent participants alongside available assignments.
    AllowPartial,
}

/// Inventory results for inspection before causal execution.
#[derive(Debug, Clone)]
pub struct DistributedReplaySelection {
    create_index: bool,
    plan: DistributedReplayPlan,
    missing: Vec<Participant>,
}

impl DistributedReplaySelection {
    /// Registered participants with a unique matching log.
    pub fn assignments(&self) -> &[DistributedReplayAssignment] {
        &self.plan.assignments
    }

    /// Expected participants without a recording.
    pub fn missing(&self) -> &[Participant] {
        &self.missing
    }
}

/// Builder for a validated distributed replay plan.
#[derive(Debug, Clone)]
pub struct DistributedReplayBuilder {
    create_index: bool,
    multi_config_path: PathBuf,
    multi_config: MultiCopperConfig,
    discovery_inputs: Vec<PathBuf>,
    catalog: Option<DistributedReplayCatalog>,
    registrations: BTreeMap<String, DistributedReplayAppRegistration>,
    inventory: Inventory,
    selected_instances: Option<BTreeSet<u32>>,
}

impl DistributedReplayBuilder {
    /// Load a strict multi-Copper config and start building a distributed replay plan.
    pub fn new(multi_config_path: impl AsRef<Path>) -> CuResult<Self> {
        let multi_config_path = multi_config_path.as_ref().to_path_buf();
        let multi_config = read_multi_configuration(&multi_config_path.to_string_lossy())?;
        Ok(Self {
            create_index: false,
            multi_config_path,
            multi_config,
            discovery_inputs: Vec::new(),
            catalog: None,
            registrations: BTreeMap::new(),
            inventory: Inventory::default(),
            selected_instances: None,
        })
    }

    /// Replace the discovered catalog explicitly.
    pub fn with_catalog(mut self, catalog: DistributedReplayCatalog) -> Self {
        self.catalog = Some(catalog);
        self
    }

    /// Discover logs from files and/or directories.
    ///
    /// Directories are walked recursively by [`DistributedReplayCatalog`].
    pub fn discover_logs<I, P>(mut self, inputs: I) -> CuResult<Self>
    where
        I: IntoIterator<Item = P>,
        P: AsRef<Path>,
    {
        self.discovery_inputs
            .extend(inputs.into_iter().map(|path| path.as_ref().to_path_buf()));
        self.catalog = Some(DistributedReplayCatalog::discover(
            self.discovery_inputs.iter().collect::<Vec<_>>(),
        )?);
        Ok(self)
    }

    /// Convenience wrapper for recursive discovery under one root directory.
    pub fn discover_logs_under(self, root: impl AsRef<Path>) -> CuResult<Self> {
        self.discover_logs([root.as_ref().to_path_buf()])
    }

    /// Restrict plan construction to a subset of instance ids.
    pub fn instances<I>(mut self, instances: I) -> Self
    where
        I: IntoIterator<Item = u32>,
    {
        self.selected_instances = Some(instances.into_iter().collect());
        self
    }

    /// Choose the expected participants. Only the default inventory supports
    /// filtering with [`Self::instances`].
    pub fn inventory(mut self, inventory: Inventory) -> Self {
        self.inventory = inventory;
        self
    }

    fn expected_participants(
        &self,
        discovered: &BTreeSet<u32>,
        validation: &mut DistributedReplayValidationError,
    ) -> BTreeSet<Participant> {
        let mut expected = BTreeSet::new();
        if self.selected_instances.is_some() && !matches!(self.inventory, Inventory::Discovered) {
            validation.push("instances() requires the discovered inventory");
        }
        match &self.inventory {
            Inventory::Discovered => {
                for &id in self.selected_instances.as_ref().unwrap_or(discovered) {
                    for subsystem in &self.multi_config.subsystems {
                        expected.insert(Participant::new(&subsystem.id, id));
                    }
                }
            }
            Inventory::Declared => {
                for subsystem in &self.multi_config.subsystems {
                    for id in 0..subsystem.instances.get() {
                        expected.insert(Participant::new(&subsystem.id, id));
                    }
                }
            }
            Inventory::Explicit(participants) => {
                for participant in participants {
                    if self
                        .multi_config
                        .subsystem(&participant.subsystem_id)
                        .is_none()
                    {
                        validation
                            .push(format!("unknown subsystem '{}'", participant.subsystem_id));
                    } else if !expected.insert(participant.clone()) {
                        validation.push(format!(
                            "duplicate participant {}/{}",
                            participant.subsystem_id, participant.instance_id
                        ));
                    }
                }
            }
        }
        if expected.is_empty() {
            validation.push("no instances selected for distributed replay");
        }
        expected
    }

    /// Register the generated app type expected for one subsystem.
    pub fn register<App>(mut self, subsystem_id: &str) -> CuResult<Self>
    where
        App: CuDistributedReplayApplication<NoopSectionStorage, NoopLogger>
            + CuDistributedReplayApplication<MmapSectionStorage, UnifiedLoggerWrite>
            + 'static,
    {
        if self.registrations.contains_key(subsystem_id) {
            return Err(CuError::from(format!(
                "Subsystem '{}' is already registered for distributed replay",
                subsystem_id
            )));
        }

        let expected_subsystem = self.multi_config.subsystem(subsystem_id).ok_or_else(|| {
            CuError::from(format!(
                "Multi-Copper config '{}' does not define subsystem '{}'",
                self.multi_config_path.display(),
                subsystem_id
            ))
        })?;

        let registered_subsystem = App::subsystem();
        let Some(registered_subsystem_id) = registered_subsystem.id() else {
            return Err(CuError::from(format!(
                "App type '{}' was not generated for a multi-Copper subsystem and cannot be registered for distributed replay",
                type_name::<App>()
            )));
        };

        if registered_subsystem_id != subsystem_id {
            return Err(CuError::from(format!(
                "App type '{}' declares subsystem '{}' but was registered as '{}'",
                type_name::<App>(),
                registered_subsystem_id,
                subsystem_id
            )));
        }

        let registered_subsystem_code = registered_subsystem.code();
        if registered_subsystem_code != expected_subsystem.subsystem_code {
            return Err(CuError::from(format!(
                "App type '{}' declares subsystem code {} for '{}' but multi-Copper config '{}' expects {}",
                type_name::<App>(),
                registered_subsystem_code,
                subsystem_id,
                self.multi_config_path.display(),
                expected_subsystem.subsystem_code
            )));
        }

        self.registrations.insert(
            subsystem_id.to_string(),
            DistributedReplayAppRegistration {
                subsystem: registered_subsystem,
                app_type_name: type_name::<App>(),
                session_factory: build_distributed_replay_session::<App>,
                debug_factory: navigation::index_participant::<App>,
                parallel_index: <App as CuRecordedReplayApplication<
                    NoopSectionStorage,
                    NoopLogger,
                >>::RecordedDataSet::supports_parallel_index(),
                projection: None,
                #[cfg(feature = "remote-debug")]
                inspect_tasks: None,
            },
        );
        Ok(self)
    }

    /// Validate discovery + registrations and prepare a typed replay plan.
    pub fn build(self) -> CuResult<DistributedReplayPlan> {
        Ok(self.resolve(Coverage::Strict)?.plan)
    }

    /// Match logs without starting replay. Partial coverage tolerates only absent logs.
    ///
    /// Declared and explicit inventories validate the recorded mission's task and
    /// connection layout against the manifest. Instance parameters may differ.
    ///
    /// ```no_run
    /// # use cu29_runtime::distributed_replay::{Coverage, DistributedReplayBuilder, Inventory};
    /// # fn inspect(registered: DistributedReplayBuilder) -> cu29_traits::CuResult<()> {
    /// let selection = registered.discover_logs_under("logs/show")?
    ///     .inventory(Inventory::Declared)
    ///     .resolve(Coverage::AllowPartial)?;
    /// for participant in selection.missing() {
    ///     println!("Missing {}/{}", participant.subsystem_id, participant.instance_id);
    /// }
    /// # Ok(())
    /// # }
    /// ```
    pub fn resolve(mut self, coverage: Coverage) -> CuResult<DistributedReplaySelection> {
        let catalog = match self.catalog.take() {
            Some(catalog) => catalog,
            None if self.discovery_inputs.is_empty() => DistributedReplayCatalog::default(),
            None => DistributedReplayCatalog::discover(
                self.discovery_inputs.iter().collect::<Vec<_>>(),
            )?,
        };

        let mut validation = DistributedReplayValidationError::default();

        for failure in &catalog.failures {
            validation.push(format!(
                "discovery failure for '{}': {}",
                failure.candidate_path.display(),
                failure.error
            ));
        }

        let subsystem_map: BTreeMap<_, _> = self
            .multi_config
            .subsystems
            .iter()
            .map(|subsystem| (subsystem.id.clone(), subsystem))
            .collect();

        let mut discovered_instances = BTreeSet::new();
        let mut logs_by_target: BTreeMap<Participant, Vec<&DistributedReplayLog>> = BTreeMap::new();

        for log in &catalog.logs {
            let Some(subsystem_id) = log.subsystem_id() else {
                validation.push(format!(
                    "discovered log '{}' is missing subsystem_id runtime metadata",
                    log.base_path.display()
                ));
                continue;
            };

            let Some(expected_subsystem) = subsystem_map.get(subsystem_id) else {
                validation.push(format!(
                    "discovered log '{}' belongs to subsystem '{}' which is not present in multi-Copper config '{}'",
                    log.base_path.display(),
                    subsystem_id,
                    self.multi_config_path.display()
                ));
                continue;
            };

            if log.subsystem_code() != expected_subsystem.subsystem_code {
                validation.push(format!(
                    "discovered log '{}' reports subsystem code {} for '{}' but multi-Copper config '{}' expects {}",
                    log.base_path.display(),
                    log.subsystem_code(),
                    subsystem_id,
                    self.multi_config_path.display(),
                    expected_subsystem.subsystem_code
                ));
            }

            discovered_instances.insert(log.instance_id());
            logs_by_target
                .entry(Participant::new(subsystem_id, log.instance_id()))
                .or_default()
                .push(log);
        }

        for (participant, logs) in &logs_by_target {
            if logs.len() > 1 {
                validation.push(format!(
                    "found {} logs for instance {} subsystem '{}': {}",
                    logs.len(),
                    participant.instance_id,
                    participant.subsystem_id,
                    join_log_paths(logs)
                ));
            }
        }

        let expected = self.expected_participants(&discovered_instances, &mut validation);
        let mut selected_instances = BTreeSet::new();
        let mut known_missions = BTreeSet::new();
        let mut missing = Vec::new();
        let mut assignments = Vec::new();
        let mut unregistered = BTreeSet::new();
        for participant in expected {
            let Participant {
                instance_id,
                ref subsystem_id,
            } = participant;
            selected_instances.insert(instance_id);
            let registration = self.registrations.get(subsystem_id);
            if registration.is_none() && unregistered.insert(subsystem_id.clone()) {
                validation.push(format!(
                    "missing app registration for subsystem '{subsystem_id}'"
                ));
            }
            let Some(&log) = logs_by_target
                .get(&participant)
                .and_then(|logs| logs.first())
            else {
                if coverage == Coverage::Strict {
                    validation.push(format!(
                        "missing log for instance {instance_id} subsystem '{subsystem_id}'"
                    ));
                }
                missing.push(participant);
                continue;
            };
            if let Some(mission) = &log.mission {
                known_missions.insert(mission.clone());
            }
            if !matches!(self.inventory, Inventory::Discovered)
                && let Some(subsystem) = subsystem_map.get(subsystem_id)
                && let Err(err) = log.validate_graph(&subsystem.config)
            {
                validation.push(format!(
                    "incompatible config for '{subsystem_id}/{instance_id}' in '{}': {err}",
                    log.base_path.display()
                ));
            }
            if let Some(registration) = registration {
                assignments.push(DistributedReplayAssignment {
                    instance_id,
                    subsystem_id: participant.subsystem_id,
                    log: log.clone(),
                    registration: registration.clone(),
                });
            }
        }
        if known_missions.len() > 1 {
            validation.push(format!(
                "selected logs disagree on mission: {}",
                known_missions
                    .iter()
                    .cloned()
                    .collect::<Vec<_>>()
                    .join(", ")
            ));
        }
        if !validation.is_empty() {
            return Err(CuError::from(validation.to_string()));
        }

        assignments.sort_by(|left, right| {
            (
                left.instance_id,
                left.registration.subsystem.code(),
                left.subsystem_id.as_str(),
            )
                .cmp(&(
                    right.instance_id,
                    right.registration.subsystem.code(),
                    right.subsystem_id.as_str(),
                ))
        });

        let plan = DistributedReplayPlan {
            multi_config_path: self.multi_config_path,
            multi_config: self.multi_config,
            catalog,
            selected_instances: selected_instances.into_iter().collect(),
            mission: known_missions.pop_first(),
            registrations: self.registrations.into_values().collect(),
            assignments,
        };
        Ok(DistributedReplaySelection {
            plan,
            missing,
            create_index: self.create_index,
        })
    }
}

fn recorded_config(
    assignment: &DistributedReplayAssignment,
) -> CuResult<Option<crate::config::CuConfig>> {
    (!assignment.log.effective_config_ron.is_empty())
        .then(|| read_configuration_str(assignment.log.effective_config_ron.clone(), None))
        .transpose()
        .map_err(|err| {
            CuError::from(format!(
                "Failed to parse recorded effective config from '{}': {err}",
                assignment.log.base_path.display()
            ))
        })
}

fn build_distributed_replay_session<App>(
    assignment: &DistributedReplayAssignment,
    session_config: &DistributedReplaySessionConfig,
) -> CuResult<DistributedReplaySessionBuild>
where
    App: CuDistributedReplayApplication<NoopSectionStorage, NoopLogger>
        + CuDistributedReplayApplication<MmapSectionStorage, UnifiedLoggerWrite>
        + 'static,
{
    let config = recorded_config(assignment)?;
    let (clock, clock_mock) = RobotClock::mock();

    if let Some(output_root) = &session_config.output_root {
        let output_log_path = replay_output_log_path(output_root, assignment)?;
        let logger = build_replay_output_logger(
            &output_log_path,
            replay_output_log_size_bytes(assignment, config.as_ref()),
        )?;
        let app = <App as CuDistributedReplayApplication<
            MmapSectionStorage,
            UnifiedLoggerWrite,
        >>::build_distributed_replay(
            clock.clone(), logger, assignment.instance_id, config
        )?;
        let mut session = RecordedReplaySession::<
            App,
            <App as CuRecordedReplayApplication<
                MmapSectionStorage,
                UnifiedLoggerWrite,
            >>::RecordedDataSet,
            MmapSectionStorage,
            UnifiedLoggerWrite,
        >::from_log(assignment.clone(), app, clock_mock, &assignment.log.base_path)?;
        let nodes = session.describe_nodes()?;
        return Ok(DistributedReplaySessionBuild {
            session: Box::new(session),
            nodes,
            output_log_path: Some(output_log_path),
        });
    }

    let logger = Arc::new(Mutex::new(NoopLogger::new()));
    let app = <App as CuDistributedReplayApplication<NoopSectionStorage, NoopLogger>>::build_distributed_replay(
        clock,
        logger,
        assignment.instance_id,
        config,
    )?;
    let mut session = RecordedReplaySession::<
        App,
        <App as CuRecordedReplayApplication<NoopSectionStorage, NoopLogger>>::RecordedDataSet,
        NoopSectionStorage,
        NoopLogger,
    >::from_log(
        assignment.clone(),
        app,
        clock_mock,
        &assignment.log.base_path,
    )?;
    let nodes = session.describe_nodes()?;
    Ok(DistributedReplaySessionBuild {
        session: Box::new(session),
        nodes,
        output_log_path: None,
    })
}

fn replay_output_log_path(
    output_root: &Path,
    assignment: &DistributedReplayAssignment,
) -> CuResult<PathBuf> {
    let file_name = assignment
        .log
        .base_path
        .file_name()
        .ok_or_else(|| {
            CuError::from(format!(
                "Replay assignment log '{}' has no file name",
                assignment.log.base_path.display()
            ))
        })?
        .to_owned();
    Ok(output_root.join(file_name))
}

fn build_replay_output_logger(
    path: &Path,
    preallocated_size: usize,
) -> CuResult<Arc<Mutex<UnifiedLoggerWrite>>> {
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent).map_err(|err| {
            CuError::new_with_cause(
                &format!(
                    "Failed to create replay log directory '{}'",
                    parent.display()
                ),
                err,
            )
        })?;
    }
    let UnifiedLogger::Write(writer) = UnifiedLoggerBuilder::new()
        .write(true)
        .create(true)
        .file_base_name(path)
        .preallocated_size(preallocated_size)
        .build()
        .map_err(|err| {
            CuError::new_with_cause(
                &format!("Failed to create replay log '{}'", path.display()),
                err,
            )
        })?
    else {
        return Err(CuError::from(format!(
            "Expected writable replay logger for '{}'",
            path.display()
        )));
    };
    Ok(Arc::new(Mutex::new(writer)))
}

fn replay_output_log_size_bytes(
    assignment: &DistributedReplayAssignment,
    config: Option<&crate::config::CuConfig>,
) -> usize {
    if let Some(slab_zero) = slab_zero_path(&assignment.log.base_path)
        && let Ok(metadata) = fs::metadata(slab_zero)
        && let Ok(size) = usize::try_from(metadata.len())
    {
        return size.max(DEFAULT_REPLAY_LOG_SIZE_BYTES);
    }

    config
        .and_then(|config| config.logging.as_ref())
        .and_then(|logging| logging.slab_size_mib)
        .and_then(|size_mib| usize::try_from(size_mib).ok())
        .and_then(|size_mib| size_mib.checked_mul(1024 * 1024))
        .unwrap_or(DEFAULT_REPLAY_LOG_SIZE_BYTES)
}

fn copperlist_origins<P: CopperListTuple>(
    copperlist: &CopperList<P>,
) -> BTreeSet<DistributedReplayOriginKey> {
    let mut origins = BTreeSet::new();
    let mut record = |origin: &cu29_traits::CuMsgOrigin| {
        origins.insert(DistributedReplayOriginKey {
            instance_id: origin.instance_id,
            subsystem_code: origin.subsystem_code,
            cl_id: origin.cl_id,
        });
    };
    copperlist
        .cumsgs()
        .into_iter()
        .filter_map(|msg| msg.metadata().origin())
        .for_each(&mut record);
    copperlist.visit_batch_origins(&mut record);
    origins
}

#[derive(Default)]
struct DistributedReplayEngineState {
    sessions: Vec<Box<dyn DistributedReplaySession>>,
    nodes: Vec<DistributedReplayGraphNode>,
    node_lookup: BTreeMap<(u32, String, u64), usize>,
    output_log_paths: BTreeMap<(u32, String), PathBuf>,
    ready: BTreeSet<DistributedReplayReadyNode>,
    frontier: Vec<Option<DistributedReplayCursor>>,
}

/// One causal distributed replay engine built from a validated plan.
pub struct DistributedReplayEngine {
    plan: DistributedReplayPlan,
    session_config: DistributedReplaySessionConfig,
    sessions: Vec<Box<dyn DistributedReplaySession>>,
    nodes: Vec<DistributedReplayGraphNode>,
    node_lookup: BTreeMap<(u32, String, u64), usize>,
    output_log_paths: BTreeMap<(u32, String), PathBuf>,
    ready: BTreeSet<DistributedReplayReadyNode>,
    frontier: Vec<Option<DistributedReplayCursor>>,
    executed: Vec<bool>,
    executed_count: usize,
}

impl DistributedReplayEngine {
    fn new(
        plan: DistributedReplayPlan,
        session_config: DistributedReplaySessionConfig,
    ) -> CuResult<Self> {
        let state = Self::build_state(&plan, &session_config)?;
        let executed = vec![false; state.nodes.len()];
        Ok(Self {
            plan,
            session_config,
            sessions: state.sessions,
            nodes: state.nodes,
            node_lookup: state.node_lookup,
            output_log_paths: state.output_log_paths,
            ready: state.ready,
            frontier: state.frontier,
            executed,
            executed_count: 0,
        })
    }

    fn build_state(
        plan: &DistributedReplayPlan,
        session_config: &DistributedReplaySessionConfig,
    ) -> CuResult<DistributedReplayEngineState> {
        let mut sessions = Vec::with_capacity(plan.assignments.len());
        let mut pending_nodes = Vec::new();
        let mut session_nodes = Vec::with_capacity(plan.assignments.len());
        let mut output_log_paths = BTreeMap::new();

        for assignment in &plan.assignments {
            let build = (assignment.registration.session_factory)(assignment, session_config)?;
            let session_index = sessions.len();
            let mut node_indices = Vec::with_capacity(build.nodes.len());
            for node in build.nodes {
                let pending_index = pending_nodes.len();
                pending_nodes.push((session_index, node));
                node_indices.push(pending_index);
            }
            if let Some(output_log_path) = build.output_log_path {
                let replaced = output_log_paths.insert(
                    (assignment.instance_id, assignment.subsystem_id.clone()),
                    output_log_path,
                );
                if replaced.is_some() {
                    return Err(CuError::from(format!(
                        "Duplicate replay output log assignment for instance {} subsystem '{}'",
                        assignment.instance_id, assignment.subsystem_id
                    )));
                }
            }
            sessions.push(build.session);
            session_nodes.push(node_indices);
        }

        let mut nodes = Vec::with_capacity(pending_nodes.len());
        let mut origin_lookup = BTreeMap::new();
        let mut node_lookup = BTreeMap::new();

        for (node_index, (session_index, descriptor)) in pending_nodes.iter().enumerate() {
            if origin_lookup
                .insert(descriptor.origin_key.clone(), node_index)
                .is_some()
            {
                return Err(CuError::from(format!(
                    "Duplicate replay node detected for instance {} subsystem code {} CopperList {}",
                    descriptor.origin_key.instance_id,
                    descriptor.origin_key.subsystem_code,
                    descriptor.origin_key.cl_id
                )));
            }

            if node_lookup
                .insert(
                    (
                        descriptor.cursor.instance_id,
                        descriptor.cursor.subsystem_id.clone(),
                        descriptor.cursor.cl_id,
                    ),
                    node_index,
                )
                .is_some()
            {
                return Err(CuError::from(format!(
                    "Duplicate replay cursor detected for instance {} subsystem '{}' CopperList {}",
                    descriptor.cursor.instance_id,
                    descriptor.cursor.subsystem_id,
                    descriptor.cursor.cl_id
                )));
            }

            nodes.push(DistributedReplayGraphNode {
                cursor: descriptor.cursor.clone(),
                session_index: *session_index,
                outgoing: Vec::new(),
                initial_dependencies: 0,
                remaining_dependencies: 0,
            });
        }

        let mut edges = BTreeSet::new();

        for node_indices in &session_nodes {
            for pair in node_indices.windows(2) {
                let from = pair[0];
                let to = pair[1];
                if edges.insert((from, to)) {
                    nodes[from].outgoing.push(to);
                    nodes[to].initial_dependencies += 1;
                }
            }
        }

        for (target_index, (_, descriptor)) in pending_nodes.iter().enumerate() {
            for origin in &descriptor.incoming_origins {
                let source_index = origin_lookup.get(origin).copied().ok_or_else(|| {
                    CuError::from(format!(
                        "Unresolved recorded provenance edge into instance {} subsystem '{}' CopperList {} from instance {} subsystem code {} CopperList {}",
                        descriptor.cursor.instance_id,
                        descriptor.cursor.subsystem_id,
                        descriptor.cursor.cl_id,
                        origin.instance_id,
                        origin.subsystem_code,
                        origin.cl_id
                    ))
                })?;
                if source_index == target_index {
                    return Err(CuError::from(format!(
                        "Recorded provenance on instance {} subsystem '{}' CopperList {} points to itself",
                        descriptor.cursor.instance_id,
                        descriptor.cursor.subsystem_id,
                        descriptor.cursor.cl_id
                    )));
                }
                if edges.insert((source_index, target_index)) {
                    nodes[source_index].outgoing.push(target_index);
                    nodes[target_index].initial_dependencies += 1;
                }
            }
        }

        let mut ready = BTreeSet::new();
        for (node_index, node) in nodes.iter_mut().enumerate() {
            node.remaining_dependencies = node.initial_dependencies;
            if node.remaining_dependencies == 0 {
                ready.insert(DistributedReplayReadyNode {
                    instance_id: node.cursor.instance_id,
                    subsystem_code: node.cursor.subsystem_code(),
                    cl_id: node.cursor.cl_id,
                    node_index,
                });
            }
        }

        if !nodes.is_empty() && ready.is_empty() {
            return Err(CuError::from(
                "Distributed replay graph has no causally ready starting point",
            ));
        }

        Ok(DistributedReplayEngineState {
            frontier: vec![None; sessions.len()],
            sessions,
            nodes,
            node_lookup,
            output_log_paths,
            ready,
        })
    }

    fn shutdown_sessions(sessions: &mut Vec<Box<dyn DistributedReplaySession>>) -> CuResult<()> {
        for session in sessions.iter_mut() {
            session.shutdown()?;
        }
        Ok(())
    }

    fn ready_key(&self, node_index: usize) -> DistributedReplayReadyNode {
        let node = &self.nodes[node_index];
        DistributedReplayReadyNode {
            instance_id: node.cursor.instance_id,
            subsystem_code: node.cursor.subsystem_code(),
            cl_id: node.cursor.cl_id,
            node_index,
        }
    }

    /// Reset all replay sessions and graph execution state back to the beginning.
    pub fn reset(&mut self) -> CuResult<()> {
        Self::shutdown_sessions(&mut self.sessions)?;
        let state = Self::build_state(&self.plan, &self.session_config)?;
        self.sessions = state.sessions;
        self.nodes = state.nodes;
        self.node_lookup = state.node_lookup;
        self.output_log_paths = state.output_log_paths;
        self.ready = state.ready;
        self.frontier = state.frontier;
        self.executed = vec![false; self.nodes.len()];
        self.executed_count = 0;
        Ok(())
    }

    /// Replay the next causally ready CopperList, if any.
    pub fn step_causal(&mut self) -> CuResult<Option<DistributedReplayCursor>> {
        let Some(next_ready) = self.ready.iter().next().copied() else {
            if self.executed_count == self.nodes.len() {
                return Ok(None);
            }
            return Err(CuError::from(
                "Distributed replay is deadlocked: no causally ready CopperList remains",
            ));
        };
        self.ready.remove(&next_ready);

        let cursor = self.nodes[next_ready.node_index].cursor.clone();
        let session_index = self.nodes[next_ready.node_index].session_index;
        self.sessions[session_index].goto_cl(cursor.cl_id)?;
        self.executed[next_ready.node_index] = true;
        self.executed_count += 1;
        self.frontier[session_index] = Some(cursor.clone());

        let outgoing = self.nodes[next_ready.node_index].outgoing.clone();
        for dependent in outgoing {
            let node = &mut self.nodes[dependent];
            node.remaining_dependencies = node.remaining_dependencies.saturating_sub(1);
            if node.remaining_dependencies == 0 {
                self.ready.insert(self.ready_key(dependent));
            }
        }

        Ok(Some(cursor))
    }

    /// Replay the entire selected fleet to completion.
    pub fn run_all(&mut self) -> CuResult<()> {
        while self.step_causal()?.is_some() {}
        Ok(())
    }

    /// Rebuild the replay from scratch and advance until the target CopperList is reached.
    pub fn goto(&mut self, instance_id: u32, subsystem_id: &str, cl_id: u64) -> CuResult<()> {
        let target = self
            .node_lookup
            .get(&(instance_id, subsystem_id.to_string(), cl_id))
            .copied()
            .ok_or_else(|| {
                CuError::from(format!(
                    "Distributed replay target instance {} subsystem '{}' CopperList {} does not exist",
                    instance_id, subsystem_id, cl_id
                ))
            })?;
        self.reset()?;
        while !self.executed[target] {
            let Some(_) = self.step_causal()? else {
                return Err(CuError::from(format!(
                    "Distributed replay exhausted before reaching instance {} subsystem '{}' CopperList {}",
                    instance_id, subsystem_id, cl_id
                )));
            };
        }
        Ok(())
    }

    /// Return the latest executed CopperList cursor for each replay session.
    pub fn current_frontier(&self) -> Vec<DistributedReplayCursor> {
        self.frontier
            .iter()
            .filter_map(|cursor| cursor.clone())
            .collect()
    }

    pub fn output_log_path(&self, instance_id: u32, subsystem_id: &str) -> Option<&Path> {
        self.output_log_paths
            .get(&(instance_id, subsystem_id.to_string()))
            .map(PathBuf::as_path)
    }

    #[inline]
    pub fn total_nodes(&self) -> usize {
        self.nodes.len()
    }

    #[inline]
    pub fn executed_nodes(&self) -> usize {
        self.executed_count
    }
}

fn join_log_paths(logs: &[&DistributedReplayLog]) -> String {
    logs.iter()
        .map(|log| log.base_path.display().to_string())
        .collect::<Vec<_>>()
        .join(", ")
}

fn collect_candidate_base_paths(path: &Path, out: &mut BTreeSet<PathBuf>) -> CuResult<()> {
    if path.is_dir() {
        let mut entries = fs::read_dir(path)
            .map_err(|err| {
                CuError::new_with_cause(
                    &format!(
                        "Failed to read directory '{}' during distributed replay discovery",
                        path.display()
                    ),
                    err,
                )
            })?
            .collect::<Result<Vec<_>, _>>()
            .map_err(|err| {
                CuError::new_with_cause(
                    &format!(
                        "Failed to enumerate directory '{}' during distributed replay discovery",
                        path.display()
                    ),
                    err,
                )
            })?;
        entries.sort_by_key(|entry| entry.path());
        for entry in entries {
            collect_candidate_base_paths(&entry.path(), out)?;
        }
        return Ok(());
    }

    if path
        .extension()
        .and_then(|ext| ext.to_str())
        .is_some_and(|ext| ext == "copper")
    {
        out.insert(normalize_candidate_log_base(path));
    }

    Ok(())
}

fn normalize_candidate_log_base(path: &Path) -> PathBuf {
    let Some(extension) = path.extension().and_then(|ext| ext.to_str()) else {
        return path.to_path_buf();
    };
    let Some(stem) = path.file_stem().and_then(|stem| stem.to_str()) else {
        return path.to_path_buf();
    };
    let Some((base_stem, slab_suffix)) = stem.rsplit_once('_') else {
        return path.to_path_buf();
    };

    if slab_suffix.is_empty() || !slab_suffix.chars().all(|c| c.is_ascii_digit()) {
        return path.to_path_buf();
    }

    let mut normalized = path.to_path_buf();
    normalized.set_file_name(format!("{base_stem}.{extension}"));
    if slab_zero_path(&normalized).is_some_and(|slab_zero| slab_zero.exists()) {
        normalized
    } else {
        path.to_path_buf()
    }
}

fn slab_zero_path(base_path: &Path) -> Option<PathBuf> {
    let extension = base_path.extension()?.to_str()?;
    let stem = base_path.file_stem()?.to_str()?;
    let mut slab_zero = base_path.to_path_buf();
    slab_zero.set_file_name(format!("{stem}_0.{extension}"));
    Some(slab_zero)
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::app::{
        CuDistributedReplayApplication, CuRecordedReplayApplication, CuSimApplication,
        CuSubsystemMetadata,
    };
    use crate::config::CuConfig;
    use crate::copperlist::CopperList;
    use crate::curuntime::KeyFrame;
    use crate::simulation::SimOverride;
    use bincode::{Decode, Encode};
    use cu29_clock::CuTime;
    use cu29_traits::{ErasedCuStampedData, ErasedCuStampedDataSet, MatchingTasks, WriteStream};
    use cu29_unifiedlog::memmap::MmapSectionStorage;
    use serde::Serialize;
    use std::sync::{Arc, Mutex};
    use tempfile::TempDir;

    fn write_runtime_lifecycle_log(
        base_path: &Path,
        stack: RuntimeLifecycleStackInfo,
        mission: Option<&str>,
    ) -> CuResult<()> {
        write_runs(base_path, stack, mission, 1)
    }

    fn write_runs(
        base_path: &Path,
        stack: RuntimeLifecycleStackInfo,
        mission: Option<&str>,
        runs: usize,
    ) -> CuResult<()> {
        if let Some(parent) = base_path.parent() {
            fs::create_dir_all(parent).map_err(|err| {
                CuError::new_with_cause(
                    &format!("Failed to create test log directory '{}'", parent.display()),
                    err,
                )
            })?;
        }

        let UnifiedLogger::Write(writer) = UnifiedLoggerBuilder::new()
            .write(true)
            .create(true)
            .preallocated_size(256 * 1024)
            .file_base_name(base_path)
            .build()
            .map_err(|err| {
                CuError::new_with_cause(
                    &format!("Failed to create test log '{}'", base_path.display()),
                    err,
                )
            })?
        else {
            return Err(CuError::from("Expected writable unified logger in test"));
        };

        let logger = Arc::new(Mutex::new(writer));
        let metadata = cu29_unifiedlog::ApplicationMetadata {
            app_type: "Test".into(),
            app_name: stack.app_name.clone(),
            app_version: stack.app_version.clone(),
            git_commit: stack.git_commit.clone(),
            git_dirty: stack.git_dirty,
            subsystem_id: stack.subsystem_id.clone(),
            subsystem_code: stack.subsystem_code,
            effective_config_ron: "(runtime: ())".into(),
            missions: vec![mission.unwrap_or("default").into()],
        };
        logger
            .lock()
            .unwrap()
            .seal_metadata::<()>(&metadata, None)?;
        for _ in 0..runs {
            let context = logger
                .lock()
                .unwrap()
                .construction_context(stack.instance_id, 0)?;
            let mut stream = cu29_unifiedlog::stream_write_context::<
                RuntimeLifecycleRecord,
                MmapSectionStorage,
            >(
                logger.clone(),
                UnifiedLogType::RuntimeLifecycle,
                4096,
                context,
            )?;
            stream.log(&RuntimeLifecycleRecord {
                timestamp: CuTime::default(),
                event: RuntimeLifecycleEvent::Instantiated {
                    config_source: RuntimeLifecycleConfigSource::ExternalFile,
                },
            })?;
            if mission.is_some() {
                stream.log(&RuntimeLifecycleRecord {
                    timestamp: CuTime::from_nanos(1),
                    event: RuntimeLifecycleEvent::MissionStarted,
                })?;
            }
        }
        Ok(())
    }

    fn test_stack(
        subsystem_id: &str,
        subsystem_code: u16,
        instance_id: u32,
    ) -> RuntimeLifecycleStackInfo {
        RuntimeLifecycleStackInfo {
            app_name: "demo".to_string(),
            app_version: "0.1.0".to_string(),
            git_commit: Some("abc123".to_string()),
            git_dirty: Some(false),
            subsystem_id: Some(subsystem_id.to_string()),
            subsystem_code,
            instance_id,
        }
    }

    fn write_multi_config_fixture(temp_dir: &TempDir, subsystem_ids: &[&str]) -> CuResult<PathBuf> {
        let counts = subsystem_ids.iter().map(|&id| (id, 1)).collect::<Vec<_>>();
        write_inventory_fixture(temp_dir, &counts)
    }

    fn write_inventory_fixture(temp_dir: &TempDir, counts: &[(&str, u32)]) -> CuResult<PathBuf> {
        for (subsystem_id, _) in counts {
            let subsystem_config = temp_dir.path().join(format!("{subsystem_id}_config.ron"));
            fs::write(&subsystem_config, "(tasks: [], cnx: [])").map_err(|err| {
                CuError::new_with_cause(
                    &format!(
                        "Failed to write subsystem config '{}'",
                        subsystem_config.display()
                    ),
                    err,
                )
            })?;
        }

        let subsystem_entries = counts
            .iter()
            .map(|(subsystem_id, instances)| {
                format!(
                    r#"(
            id: "{subsystem_id}",
            config: "{subsystem_id}_config.ron",
            instances: {instances},
        )"#
                )
            })
            .collect::<Vec<_>>()
            .join(",\n");

        let multi_config = format!(
            "(\n    subsystems: [\n{entries}\n    ],\n    interconnects: [],\n)\n",
            entries = subsystem_entries
        );
        let multi_config_path = temp_dir.path().join("multi_copper.ron");
        fs::write(&multi_config_path, multi_config).map_err(|err| {
            CuError::new_with_cause(
                &format!(
                    "Failed to write multi-Copper config '{}'",
                    multi_config_path.display()
                ),
                err,
            )
        })?;
        Ok(multi_config_path)
    }

    #[derive(Debug, Default, Encode, Decode, Serialize)]
    struct DummyRecordedDataSet(
        crate::cutask::CuMsg<u64>,
        Vec<Option<cu29_traits::CuMsgOrigin>>,
    );

    impl ErasedCuStampedDataSet for DummyRecordedDataSet {
        fn visit_batch_samples(
            &self,
            visit: &mut dyn FnMut(usize, usize, Option<&cu29_traits::CuMsgOrigin>),
        ) {
            for (sample, origin) in self.1.iter().enumerate() {
                visit(1, sample, origin.as_ref());
            }
        }

        fn cumsgs(&self) -> Vec<&dyn ErasedCuStampedData> {
            vec![&self.0]
        }
    }

    impl MatchingTasks for DummyRecordedDataSet {
        fn get_all_task_ids() -> &'static [&'static str] {
            &["ping"]
        }
    }

    macro_rules! impl_registered_test_app {
        ($name:ident, $subsystem_id:expr, $subsystem_code:expr) => {
            #[derive(Default)]
            struct $name {
                next: u64,
                last_payload: u64,
                restored: Vec<u64>,
            }

            impl crate::app::CurrentRuntimeCopperList<DummyRecordedDataSet> for $name {
                fn current_runtime_copperlist_bytes(&self) -> Option<&[u8]> {
                    None
                }
            }

            impl CuSubsystemMetadata for $name {
                fn subsystem() -> Subsystem {
                    Subsystem::new(Some($subsystem_id), $subsystem_code)
                }
            }

            impl<S: SectionStorage + 'static, L: UnifiedLogWrite<S> + 'static>
                CuSimApplication<S, L> for $name
            {
                type Step<'z> = ();

                fn get_original_config() -> String {
                    "(tasks: [], cnx: [])".to_string()
                }

                fn start_all_tasks(
                    &mut self,
                    _sim_callback: &mut impl for<'z> FnMut(Self::Step<'z>) -> SimOverride,
                ) -> CuResult<()> {
                    Ok(())
                }

                fn run_one_iteration(
                    &mut self,
                    _sim_callback: &mut impl for<'z> FnMut(Self::Step<'z>) -> SimOverride,
                ) -> CuResult<()> {
                    self.next += 1;
                    Ok(())
                }

                fn run(
                    &mut self,
                    _sim_callback: &mut impl for<'z> FnMut(Self::Step<'z>) -> SimOverride,
                ) -> CuResult<()> {
                    Ok(())
                }

                fn stop_all_tasks(
                    &mut self,
                    _sim_callback: &mut impl for<'z> FnMut(Self::Step<'z>) -> SimOverride,
                ) -> CuResult<()> {
                    Ok(())
                }

                fn restore_keyframe(&mut self, frame: &KeyFrame) -> CuResult<()> {
                    self.next = frame.culistid;
                    self.restored.push(frame.culistid);
                    Ok(())
                }
            }

            impl<S: SectionStorage + 'static, L: UnifiedLogWrite<S> + 'static>
                CuRecordedReplayApplication<S, L> for $name
            {
                type RecordedDataSet = DummyRecordedDataSet;

                fn replay_recorded_copperlist(
                    &mut self,
                    _clock_mock: &RobotClockMock,
                    copperlist: &CopperList<Self::RecordedDataSet>,
                    keyframe: Option<&KeyFrame>,
                ) -> CuResult<()> {
                    assert_eq!(self.next, copperlist.id);
                    if let Some(frame) = keyframe {
                        assert_eq!(self.restored.last(), Some(&frame.culistid));
                    }
                    self.last_payload = copperlist.msgs.0.payload().copied().unwrap_or_default();
                    self.next += 1;
                    Ok(())
                }
            }

            impl<S: SectionStorage + 'static, L: UnifiedLogWrite<S> + 'static>
                CuDistributedReplayApplication<S, L> for $name
            {
                fn build_distributed_replay(
                    _clock: RobotClock,
                    _unified_logger: Arc<Mutex<L>>,
                    _instance_id: u32,
                    _config_override: Option<CuConfig>,
                ) -> CuResult<Self> {
                    Ok(Self::default())
                }
            }
        };
    }

    impl_registered_test_app!(PingRegisteredApp, "ping", 0);
    impl_registered_test_app!(PongRegisteredApp, "pong", 1);
    impl_registered_test_app!(PingWrongCodeApp, "ping", 99);

    fn recovery_log(base: &Path, ids: &[u64], frames: &[u64]) -> CuResult<()> {
        write_history(base, ids, frames, |_, _| {})
    }

    fn write_history(
        base: &Path,
        ids: &[u64],
        frames: &[u64],
        configure: impl Fn(u64, &mut DummyRecordedDataSet),
    ) -> CuResult<()> {
        write_history_with_clocks(base, ids, frames, &[], configure)
    }

    fn write_history_with_clocks(
        base: &Path,
        ids: &[u64],
        frames: &[u64],
        _records: &[crate::clock_sync::ClockSyncRecord],
        configure: impl Fn(u64, &mut DummyRecordedDataSet),
    ) -> CuResult<()> {
        let UnifiedLogger::Write(writer) = UnifiedLoggerBuilder::new()
            .file_base_name(base)
            .preallocated_size(256 * 1024)
            .write(true)
            .create(true)
            .build()
            .unwrap()
        else {
            unreachable!()
        };
        let logger = Arc::new(Mutex::new(writer));
        #[cfg(feature = "clock-sync")]
        if !_records.is_empty() {
            let mut stream = cu29_unifiedlog::stream_write::<
                RuntimeLifecycleRecord,
                MmapSectionStorage,
            >(logger.clone(), UnifiedLogType::RuntimeLifecycle, 4096)?;
            for &record in _records {
                stream.log(&RuntimeLifecycleRecord {
                    timestamp: CuTime::default(),
                    event: RuntimeLifecycleEvent::ClockSync(record),
                })?;
            }
        }
        let mut lists = cu29_unifiedlog::stream_write::<
            CopperList<DummyRecordedDataSet>,
            MmapSectionStorage,
        >(logger.clone(), UnifiedLogType::CopperList, 4096)?;
        for &id in ids {
            let mut data = DummyRecordedDataSet::default();
            data.0.metadata.process_time.start = CuTime::from_nanos(id).into();
            configure(id, &mut data);
            lists.log(&CopperList::new(id, data))?;
        }
        drop(lists);
        let mut frozen = cu29_unifiedlog::stream_write::<KeyFrame, MmapSectionStorage>(
            logger,
            UnifiedLogType::FrozenTasks,
            4096,
        )?;
        for &id in frames {
            frozen.log(&KeyFrame::from_serialized(
                id,
                CuTime::from_nanos(id),
                vec![],
            ))?;
        }
        Ok(())
    }

    type TestSession = RecordedReplaySession<
        PingRegisteredApp,
        DummyRecordedDataSet,
        NoopSectionStorage,
        NoopLogger,
    >;

    fn participant(
        dir: &Path,
        instance: u32,
        ids: &[u64],
        frames: &[u64],
    ) -> CuResult<TestSession> {
        let mut assignment = fake_assignment(instance, "ping", 0, fake_ping_session);
        let base = dir.join(&assignment.log.base_path);
        assignment.log.base_path = base.clone();
        recovery_log(&base, ids, frames)?;
        TestSession::from_log(
            assignment,
            PingRegisteredApp::default(),
            RobotClock::mock().1,
            &base,
        )
    }

    #[test]
    fn staggered_keyframes_recover_independently_after_a_gap() -> CuResult<()> {
        let dir = TempDir::new().unwrap();
        let ids = [0, 1, 4, 5, 6, 7];
        let mut a = participant(dir.path(), 1, &ids, &[0, 3, 5])?;
        let mut b = participant(dir.path(), 2, &ids, &[1, 6])?;
        a.goto_cl(1)?;
        b.goto_cl(1)?;
        assert!(a.goto_cl(4).is_err());
        assert_eq!(a.app.next, 2);
        a.goto_cl(5)?;
        assert!(b.goto_cl(5).is_err());
        assert_eq!(b.app.next, 2);
        a.goto_cl(7)?;
        b.goto_cl(7)?;
        assert_eq!(a.app.restored, [0, 5]);
        assert_eq!(b.app.restored, [1, 6]);
        assert_eq!((a.app.next, b.app.next), (8, 8));
        b.goto_cl(1)?;
        assert_eq!(b.app.next, 2);
        assert_eq!(a.app.next, 8);
        Ok(())
    }

    #[test]
    fn fresh_replay_requires_history_from_zero_or_a_retained_keyframe() -> CuResult<()> {
        let dir = TempDir::new().unwrap();
        let mut complete = participant(dir.path(), 1, &[0, 1, 2], &[])?;
        complete.goto_cl(1)?;
        complete.goto_cl(1)?;
        complete.goto_cl(2)?;
        assert_eq!(complete.app.next, 3);
        assert!(complete.app.restored.is_empty());
        assert!(complete.goto_cl(0).is_err());
        assert!(complete.goto_cl(3).is_err());
        let mut truncated = participant(dir.path(), 2, &[5, 6, 7], &[0, 6])?;
        assert!(truncated.goto_cl(5).is_err());
        assert!(!truncated.started);
        truncated.goto_cl(7)?;
        assert_eq!(truncated.app.restored, [6]);
        Ok(())
    }

    #[test]
    fn replay_index_writes_require_opt_in() -> CuResult<()> {
        let dir = TempDir::new().unwrap();
        let base = dir.path().join("ping_0.copper");
        let sidecar = dir.path().join("ping_0.copper.cuidx");
        recovery_log(&base, &[0, 1, 4, 5, 6], &[5])?;
        let mut builder = inventory_builder(&[("ping", 1)])?.inventory(Inventory::Declared);
        builder.catalog.as_mut().unwrap().logs[0].base_path = base.clone();
        builder.clone().open_debug(Coverage::Strict)?;
        assert!(!sidecar.exists());
        builder
            .clone()
            .create_index(true)
            .open_debug(Coverage::Strict)?;
        assert!(sidecar.is_file());

        let open = |create_index| {
            let (clock, mock) = RobotClock::mock();
            crate::debug::CuDebugSession::<
                _,
                DummyRecordedDataSet,
                _,
                _,
                NoopSectionStorage,
                NoopLogger,
            >::from_indexed_log(
                &base,
                None,
                PingRegisteredApp::default(),
                clock,
                mock,
                |_, _, _| Box::new(|_| SimOverride::ExecuteByRuntime),
                create_index,
            )
        };
        let mut reopened = open(false)?;
        assert_eq!(reopened.goto_cl(6)?.keyframe_culistid, Some(5));
        drop(reopened);

        // A corrupt index must also stay untouched with the default policy.
        std::fs::write(&sidecar, b"bad").unwrap();
        builder.open_debug(Coverage::Strict)?;
        assert_eq!(open(false)?.total_entries(), 5);
        assert_eq!(std::fs::read(&sidecar).unwrap(), b"bad");
        assert_eq!(open(true)?.total_entries(), 5);
        assert!(sidecar.metadata().unwrap().len() > 3);
        Ok(())
    }

    #[test]
    fn debug_keeps_recorded_messages_readable_across_gaps() -> CuResult<()> {
        let dir = TempDir::new().unwrap();
        let base = dir.path().join("debug.copper");
        recovery_log(&base, &[0, 1, 4, 5, 6], &[5])?;
        let (clock, mock) = RobotClock::mock();
        let mut debug =
            crate::debug::CuDebugSession::<_, _, _, _, NoopSectionStorage, NoopLogger>::from_log(
                &base,
                PingRegisteredApp::default(),
                clock,
                mock,
                |_, _, _| Box::new(|_| SimOverride::ExecuteByRuntime),
                recorded_copperlist_timestamp,
            )?;
        assert!(debug.goto_cl(4).is_err());
        assert_eq!(debug.cl_at(2)?.unwrap().id, 4);
        assert_eq!(debug.goto_cl(1)?.replayed, 2);
        assert!(debug.goto_cl(4).is_err());
        assert_eq!(debug.current_cl()?.unwrap().id, 1);
        let jump = debug.goto_cl(6)?;
        assert_eq!(jump.keyframe_culistid, Some(5));
        assert_eq!(jump.replayed, 2);
        assert_eq!(debug.app().next, 7);
        assert_eq!(debug.goto_cl(6)?.replayed, 0);
        Ok(())
    }

    struct FakeReplaySession;

    impl DistributedReplaySession for FakeReplaySession {
        fn goto_cl(&mut self, _cl_id: u64) -> CuResult<()> {
            Ok(())
        }

        fn shutdown(&mut self) -> CuResult<()> {
            Ok(())
        }
    }

    fn fake_registration(
        subsystem_id: &'static str,
        subsystem_code: u16,
        session_factory: DistributedReplaySessionFactory,
    ) -> DistributedReplayAppRegistration {
        DistributedReplayAppRegistration {
            subsystem: Subsystem::new(Some(subsystem_id), subsystem_code),
            app_type_name: "fake",
            session_factory,
            debug_factory: navigation::index_participant::<PingRegisteredApp>,
            parallel_index: false,
            projection: None,
            #[cfg(feature = "remote-debug")]
            inspect_tasks: None,
        }
    }

    fn fake_assignment(
        instance_id: u32,
        subsystem_id: &'static str,
        subsystem_code: u16,
        session_factory: DistributedReplaySessionFactory,
    ) -> DistributedReplayAssignment {
        DistributedReplayAssignment {
            instance_id,
            subsystem_id: subsystem_id.to_string(),
            log: DistributedReplayLog {
                base_path: PathBuf::from(format!("{subsystem_id}_{instance_id}.copper")),
                stack: test_stack(subsystem_id, subsystem_code, instance_id),
                config_source: RuntimeLifecycleConfigSource::ExternalFile,
                effective_config_ron: "(tasks: [], cnx: [])".to_string(),
                mission: Some("default".to_string()),
            },
            registration: fake_registration(subsystem_id, subsystem_code, session_factory),
        }
    }

    fn fake_plan(assignments: Vec<DistributedReplayAssignment>) -> DistributedReplayPlan {
        let mut registrations: Vec<_> = assignments
            .iter()
            .map(|assignment| assignment.registration.clone())
            .collect();
        registrations.sort_by(|left, right| left.subsystem.id().cmp(&right.subsystem.id()));
        let mut selected_instances: Vec<_> = assignments
            .iter()
            .map(|assignment| assignment.instance_id)
            .collect::<BTreeSet<_>>()
            .into_iter()
            .collect();
        selected_instances.sort_unstable();
        DistributedReplayPlan {
            multi_config_path: PathBuf::from("fake_multi.ron"),
            multi_config: MultiCopperConfig {
                buses: Vec::new(),
                subsystems: Vec::new(),
                interconnects: Vec::new(),
                instance_overrides_root: None,
            },
            catalog: DistributedReplayCatalog::default(),
            selected_instances,
            mission: Some("default".to_string()),
            registrations,
            assignments,
        }
    }

    fn fake_ping_session(
        assignment: &DistributedReplayAssignment,
        _session_config: &DistributedReplaySessionConfig,
    ) -> CuResult<DistributedReplaySessionBuild> {
        Ok(DistributedReplaySessionBuild {
            session: Box::new(FakeReplaySession),
            nodes: vec![
                DistributedReplayNodeDescriptor {
                    cursor: DistributedReplayCursor::new(
                        assignment.instance_id,
                        assignment.subsystem_id.clone(),
                        assignment.log.subsystem_code(),
                        0,
                    ),
                    origin_key: DistributedReplayOriginKey {
                        instance_id: assignment.instance_id,
                        subsystem_code: assignment.log.subsystem_code(),
                        cl_id: 0,
                    },
                    incoming_origins: BTreeSet::new(),
                },
                DistributedReplayNodeDescriptor {
                    cursor: DistributedReplayCursor::new(
                        assignment.instance_id,
                        assignment.subsystem_id.clone(),
                        assignment.log.subsystem_code(),
                        1,
                    ),
                    origin_key: DistributedReplayOriginKey {
                        instance_id: assignment.instance_id,
                        subsystem_code: assignment.log.subsystem_code(),
                        cl_id: 1,
                    },
                    incoming_origins: BTreeSet::new(),
                },
            ],
            output_log_path: None,
        })
    }

    fn fake_pong_session(
        assignment: &DistributedReplayAssignment,
        _session_config: &DistributedReplaySessionConfig,
    ) -> CuResult<DistributedReplaySessionBuild> {
        Ok(DistributedReplaySessionBuild {
            session: Box::new(FakeReplaySession),
            nodes: vec![
                DistributedReplayNodeDescriptor {
                    cursor: DistributedReplayCursor::new(
                        assignment.instance_id,
                        assignment.subsystem_id.clone(),
                        assignment.log.subsystem_code(),
                        0,
                    ),
                    origin_key: DistributedReplayOriginKey {
                        instance_id: assignment.instance_id,
                        subsystem_code: assignment.log.subsystem_code(),
                        cl_id: 0,
                    },
                    incoming_origins: BTreeSet::from([DistributedReplayOriginKey {
                        instance_id: assignment.instance_id,
                        subsystem_code: 0,
                        cl_id: 0,
                    }]),
                },
                DistributedReplayNodeDescriptor {
                    cursor: DistributedReplayCursor::new(
                        assignment.instance_id,
                        assignment.subsystem_id.clone(),
                        assignment.log.subsystem_code(),
                        1,
                    ),
                    origin_key: DistributedReplayOriginKey {
                        instance_id: assignment.instance_id,
                        subsystem_code: assignment.log.subsystem_code(),
                        cl_id: 1,
                    },
                    incoming_origins: BTreeSet::from([DistributedReplayOriginKey {
                        instance_id: assignment.instance_id,
                        subsystem_code: 0,
                        cl_id: 1,
                    }]),
                },
            ],
            output_log_path: None,
        })
    }

    fn fake_bad_pong_session(
        assignment: &DistributedReplayAssignment,
        _session_config: &DistributedReplaySessionConfig,
    ) -> CuResult<DistributedReplaySessionBuild> {
        Ok(DistributedReplaySessionBuild {
            session: Box::new(FakeReplaySession),
            nodes: vec![DistributedReplayNodeDescriptor {
                cursor: DistributedReplayCursor::new(
                    assignment.instance_id,
                    assignment.subsystem_id.clone(),
                    assignment.log.subsystem_code(),
                    0,
                ),
                origin_key: DistributedReplayOriginKey {
                    instance_id: assignment.instance_id,
                    subsystem_code: assignment.log.subsystem_code(),
                    cl_id: 0,
                },
                incoming_origins: BTreeSet::from([DistributedReplayOriginKey {
                    instance_id: assignment.instance_id,
                    subsystem_code: 0,
                    cl_id: 99,
                }]),
            }],
            output_log_path: None,
        })
    }

    /// Which producer CopperList each consumer CopperList actually drained, as a
    /// `queue_mode: "ring"` Rx records it once the producer outruns the consumer.
    ///
    /// A leaking ring overwrites the samples that arrive between two drains, so they reach
    /// no task and leave NO provenance edge — never a dangling one. `None` is the other
    /// half of the same story: the ring was empty on that tick. The shape is therefore a
    /// strict SUBGRAPH of the fifo recording, and a subgraph of a DAG is still a DAG.
    const RING_DRAINS: [Option<u64>; 6] = [Some(0), None, Some(3), None, None, Some(5)];

    fn fake_ring_producer_session(
        assignment: &DistributedReplayAssignment,
        _session_config: &DistributedReplaySessionConfig,
    ) -> CuResult<DistributedReplaySessionBuild> {
        Ok(DistributedReplaySessionBuild {
            session: Box::new(FakeReplaySession),
            nodes: (0..RING_DRAINS.len() as u64)
                .map(|cl_id| DistributedReplayNodeDescriptor {
                    cursor: DistributedReplayCursor::new(
                        assignment.instance_id,
                        assignment.subsystem_id.clone(),
                        assignment.log.subsystem_code(),
                        cl_id,
                    ),
                    origin_key: DistributedReplayOriginKey {
                        instance_id: assignment.instance_id,
                        subsystem_code: assignment.log.subsystem_code(),
                        cl_id,
                    },
                    incoming_origins: BTreeSet::new(),
                })
                .collect(),
            output_log_path: None,
        })
    }

    fn fake_ring_consumer_session(
        assignment: &DistributedReplayAssignment,
        _session_config: &DistributedReplaySessionConfig,
    ) -> CuResult<DistributedReplaySessionBuild> {
        Ok(DistributedReplaySessionBuild {
            session: Box::new(FakeReplaySession),
            nodes: RING_DRAINS
                .iter()
                .enumerate()
                .map(|(cl_id, drained)| DistributedReplayNodeDescriptor {
                    cursor: DistributedReplayCursor::new(
                        assignment.instance_id,
                        assignment.subsystem_id.clone(),
                        assignment.log.subsystem_code(),
                        cl_id as u64,
                    ),
                    origin_key: DistributedReplayOriginKey {
                        instance_id: assignment.instance_id,
                        subsystem_code: assignment.log.subsystem_code(),
                        cl_id: cl_id as u64,
                    },
                    incoming_origins: drained
                        .map(|producer_cl_id| DistributedReplayOriginKey {
                            instance_id: assignment.instance_id,
                            subsystem_code: 0,
                            cl_id: producer_cl_id,
                        })
                        .into_iter()
                        .collect(),
                })
                .collect(),
            output_log_path: None,
        })
    }

    const STRESS_SUBSYSTEMS: [(&str, u16); 4] =
        [("sense", 0), ("plan", 1), ("control", 2), ("telemetry", 3)];

    fn stress_origins_for(
        subsystem_id: &str,
        instance_id: u32,
        cl_id: u64,
    ) -> BTreeSet<DistributedReplayOriginKey> {
        match subsystem_id {
            "sense" => BTreeSet::new(),
            "plan" => BTreeSet::from([DistributedReplayOriginKey {
                instance_id,
                subsystem_code: 0,
                cl_id,
            }]),
            "control" => BTreeSet::from([DistributedReplayOriginKey {
                instance_id,
                subsystem_code: 1,
                cl_id,
            }]),
            "telemetry" => BTreeSet::from([
                DistributedReplayOriginKey {
                    instance_id,
                    subsystem_code: 0,
                    cl_id,
                },
                DistributedReplayOriginKey {
                    instance_id,
                    subsystem_code: 2,
                    cl_id,
                },
            ]),
            _ => panic!("unexpected synthetic stress subsystem '{subsystem_id}'"),
        }
    }

    fn build_stress_session(
        assignment: &DistributedReplayAssignment,
        _session_config: &DistributedReplaySessionConfig,
        cl_count: u64,
    ) -> CuResult<DistributedReplaySessionBuild> {
        let subsystem_code = assignment.log.subsystem_code();
        let nodes = (0..cl_count)
            .map(|cl_id| DistributedReplayNodeDescriptor {
                cursor: DistributedReplayCursor::new(
                    assignment.instance_id,
                    assignment.subsystem_id.clone(),
                    subsystem_code,
                    cl_id,
                ),
                origin_key: DistributedReplayOriginKey {
                    instance_id: assignment.instance_id,
                    subsystem_code,
                    cl_id,
                },
                incoming_origins: stress_origins_for(
                    &assignment.subsystem_id,
                    assignment.instance_id,
                    cl_id,
                ),
            })
            .collect();
        Ok(DistributedReplaySessionBuild {
            session: Box::new(FakeReplaySession),
            nodes,
            output_log_path: None,
        })
    }

    fn stress_session_ci(
        assignment: &DistributedReplayAssignment,
        session_config: &DistributedReplaySessionConfig,
    ) -> CuResult<DistributedReplaySessionBuild> {
        build_stress_session(assignment, session_config, 24)
    }

    fn stress_session_goto(
        assignment: &DistributedReplayAssignment,
        session_config: &DistributedReplaySessionConfig,
    ) -> CuResult<DistributedReplaySessionBuild> {
        build_stress_session(assignment, session_config, 32)
    }

    fn stress_session_heavy(
        assignment: &DistributedReplayAssignment,
        session_config: &DistributedReplaySessionConfig,
    ) -> CuResult<DistributedReplaySessionBuild> {
        build_stress_session(assignment, session_config, 96)
    }

    fn stress_plan(
        instance_count: u32,
        session_factory: DistributedReplaySessionFactory,
    ) -> DistributedReplayPlan {
        let assignments = (1..=instance_count)
            .flat_map(|instance_id| {
                STRESS_SUBSYSTEMS
                    .into_iter()
                    .map(move |(subsystem_id, subsystem_code)| {
                        fake_assignment(instance_id, subsystem_id, subsystem_code, session_factory)
                    })
            })
            .collect();
        fake_plan(assignments)
    }

    fn collect_engine_order(
        engine: &mut DistributedReplayEngine,
    ) -> CuResult<Vec<DistributedReplayCursor>> {
        let mut order = Vec::new();
        while let Some(cursor) = engine.step_causal()? {
            order.push(cursor);
        }
        Ok(order)
    }

    fn assert_stress_order_is_topological(
        order: &[DistributedReplayCursor],
        instance_count: u32,
        cl_count: u64,
    ) {
        let expected_len = instance_count as usize * STRESS_SUBSYSTEMS.len() * cl_count as usize;
        assert_eq!(order.len(), expected_len);

        let positions: BTreeMap<_, _> = order
            .iter()
            .enumerate()
            .map(|(idx, cursor)| {
                (
                    (
                        cursor.instance_id,
                        cursor.subsystem_id.clone(),
                        cursor.cl_id,
                    ),
                    idx,
                )
            })
            .collect();
        assert_eq!(positions.len(), expected_len);

        for instance_id in 1..=instance_count {
            for (subsystem_id, _) in STRESS_SUBSYSTEMS {
                for cl_id in 1..cl_count {
                    let previous = positions
                        .get(&(instance_id, subsystem_id.to_string(), cl_id - 1))
                        .expect("previous local node missing");
                    let current = positions
                        .get(&(instance_id, subsystem_id.to_string(), cl_id))
                        .expect("current local node missing");
                    assert!(
                        previous < current,
                        "local order violated for instance {instance_id} subsystem '{subsystem_id}' cl {cl_id}"
                    );
                }
            }

            for cl_id in 0..cl_count {
                let sense = positions
                    .get(&(instance_id, "sense".to_string(), cl_id))
                    .expect("sense node missing");
                let plan = positions
                    .get(&(instance_id, "plan".to_string(), cl_id))
                    .expect("plan node missing");
                let control = positions
                    .get(&(instance_id, "control".to_string(), cl_id))
                    .expect("control node missing");
                let telemetry = positions
                    .get(&(instance_id, "telemetry".to_string(), cl_id))
                    .expect("telemetry node missing");
                assert!(sense < plan);
                assert!(plan < control);
                assert!(sense < telemetry);
                assert!(control < telemetry);
            }
        }
    }

    #[test]
    fn discovery_rejects_multiple_runs_for_one_participant() -> CuResult<()> {
        let dir = TempDir::new().unwrap();
        let path = dir.path().join("ping.copper");
        write_runs(&path, test_stack("ping", 0, 1), Some("default"), 2)?;
        let error = DistributedReplayLog::discover(path).unwrap_err();
        assert!(
            error.to_string().contains("Ambiguous run identity"),
            "{error}"
        );
        Ok(())
    }

    #[test]
    fn discovers_single_log_identity_from_runtime_lifecycle() -> CuResult<()> {
        let temp_dir = TempDir::new()
            .map_err(|err| CuError::new_with_cause("Failed to create temp dir", err))?;
        let base_path = temp_dir.path().join("logs/ping.copper");
        write_runtime_lifecycle_log(&base_path, test_stack("ping", 7, 42), Some("default"))?;

        let discovered = DistributedReplayLog::discover(&base_path)?;
        assert_eq!(discovered.base_path, base_path);
        assert_eq!(discovered.subsystem_id(), Some("ping"));
        assert_eq!(discovered.subsystem_code(), 7);
        assert_eq!(discovered.instance_id(), 42);
        assert_eq!(discovered.mission.as_deref(), Some("default"));
        Ok(())
    }

    #[test]
    fn catalog_discovery_normalizes_slab_paths_and_deduplicates_candidates() -> CuResult<()> {
        let temp_dir = TempDir::new()
            .map_err(|err| CuError::new_with_cause("Failed to create temp dir", err))?;
        let base_path = temp_dir.path().join("logs/pong.copper");
        let slab_zero_path = temp_dir.path().join("logs/pong_0.copper");
        write_runtime_lifecycle_log(&base_path, test_stack("pong", 3, 9), Some("default"))?;

        let catalog = DistributedReplayCatalog::discover([base_path.clone(), slab_zero_path])?;
        assert!(
            catalog.failures.is_empty(),
            "unexpected failures: {:?}",
            catalog.failures
        );
        assert_eq!(catalog.logs.len(), 1);
        assert_eq!(catalog.logs[0].base_path, base_path);
        assert_eq!(catalog.logs[0].subsystem_id(), Some("pong"));
        Ok(())
    }

    #[test]
    fn catalog_discovery_walks_directories_using_physical_slab_files() -> CuResult<()> {
        let temp_dir = TempDir::new()
            .map_err(|err| CuError::new_with_cause("Failed to create temp dir", err))?;
        let ping_base = temp_dir.path().join("logs/ping.copper");
        let pong_base = temp_dir.path().join("logs/pong.copper");
        write_runtime_lifecycle_log(&ping_base, test_stack("ping", 0, 1), Some("alpha"))?;
        write_runtime_lifecycle_log(&pong_base, test_stack("pong", 1, 1), Some("alpha"))?;

        let catalog = DistributedReplayCatalog::discover_under(temp_dir.path())?;
        assert!(
            catalog.failures.is_empty(),
            "unexpected failures: {:?}",
            catalog.failures
        );
        assert_eq!(catalog.logs.len(), 2);
        assert_eq!(catalog.logs[0].subsystem_id(), Some("ping"));
        assert_eq!(catalog.logs[1].subsystem_id(), Some("pong"));
        assert_eq!(catalog.logs[0].base_path, ping_base);
        assert_eq!(catalog.logs[1].base_path, pong_base);
        Ok(())
    }

    #[test]
    fn catalog_reports_invalid_logs_without_aborting_scan() -> CuResult<()> {
        let temp_dir = TempDir::new()
            .map_err(|err| CuError::new_with_cause("Failed to create temp dir", err))?;
        let good_base = temp_dir.path().join("logs/good.copper");
        write_runtime_lifecycle_log(&good_base, test_stack("good", 2, 5), Some("beta"))?;

        let bad_slab = temp_dir.path().join("logs/bad_0.copper");
        if let Some(parent) = bad_slab.parent() {
            fs::create_dir_all(parent).map_err(|err| {
                CuError::new_with_cause(
                    &format!("Failed to create bad log dir '{}'", parent.display()),
                    err,
                )
            })?;
        }
        fs::write(&bad_slab, b"not a copper log").map_err(|err| {
            CuError::new_with_cause(
                &format!("Failed to create bad log '{}'", bad_slab.display()),
                err,
            )
        })?;

        let catalog = DistributedReplayCatalog::discover_under(temp_dir.path())?;
        assert_eq!(catalog.logs.len(), 1);
        assert_eq!(catalog.failures.len(), 1);
        assert_eq!(catalog.logs[0].subsystem_id(), Some("good"));
        assert_eq!(
            catalog.failures[0].candidate_path,
            temp_dir.path().join("logs/bad.copper")
        );
        Ok(())
    }

    #[test]
    fn builder_builds_validated_plan_for_selected_instances() -> CuResult<()> {
        let temp_dir = TempDir::new()
            .map_err(|err| CuError::new_with_cause("Failed to create temp dir", err))?;
        let multi_config_path = write_multi_config_fixture(&temp_dir, &["ping", "pong"])?;
        let logs_root = temp_dir.path().join("logs");

        write_runtime_lifecycle_log(
            &logs_root.join("instance1_ping.copper"),
            test_stack("ping", 0, 1),
            Some("default"),
        )?;
        write_runtime_lifecycle_log(
            &logs_root.join("instance1_pong.copper"),
            test_stack("pong", 1, 1),
            Some("default"),
        )?;
        write_runtime_lifecycle_log(
            &logs_root.join("instance2_ping.copper"),
            test_stack("ping", 0, 2),
            Some("default"),
        )?;
        write_runtime_lifecycle_log(
            &logs_root.join("instance2_pong.copper"),
            test_stack("pong", 1, 2),
            Some("default"),
        )?;

        let plan = DistributedReplayPlan::builder(&multi_config_path)?
            .discover_logs_under(&logs_root)?
            .register::<PingRegisteredApp>("ping")?
            .register::<PongRegisteredApp>("pong")?
            .instances([2])
            .build()?;

        assert_eq!(plan.selected_instances, vec![2]);
        assert_eq!(plan.mission.as_deref(), Some("default"));
        assert_eq!(plan.assignments.len(), 2);
        assert_eq!(
            plan.assignment(2, "ping").unwrap().log.base_path,
            logs_root.join("instance2_ping.copper")
        );
        assert_eq!(
            plan.assignment(2, "pong").unwrap().log.base_path,
            logs_root.join("instance2_pong.copper")
        );
        Ok(())
    }

    fn inventory_builder(counts: &[(&'static str, u32)]) -> CuResult<DistributedReplayBuilder> {
        let dir = TempDir::new().unwrap();
        let mut builder = DistributedReplayPlan::builder(write_inventory_fixture(&dir, counts)?)?;
        let mut catalog = DistributedReplayCatalog::default();
        for &(id, count) in counts {
            let code = builder.multi_config.subsystem(id).unwrap().subsystem_code;
            builder
                .registrations
                .insert(id.into(), fake_registration(id, code, fake_ping_session));
            for instance in 0..count {
                catalog
                    .logs
                    .push(fake_assignment(instance, id, code, fake_ping_session).log);
            }
        }
        Ok(builder.with_catalog(catalog))
    }

    #[cfg(feature = "remote-debug")]
    impl crate::reflect::ReflectTaskIntrospection for PingRegisteredApp {
        fn reflect_task(&self, _: &str) -> Option<&dyn crate::reflect::Reflect> {
            None
        }
        fn reflect_task_mut(&mut self, _: &str) -> Option<&mut dyn crate::reflect::Reflect> {
            None
        }
        fn with_debug_state<R>(
            &self,
            _: &str,
            f: impl FnOnce(&dyn crate::reflect::Reflect) -> R,
        ) -> Option<R> {
            Some(f(&self.last_payload))
        }
    }

    #[cfg(feature = "remote-debug")]
    pub(crate) fn debug_pair(root: &Path) -> CuResult<DistributedReplayBuilder> {
        let mut builder = inventory_builder(&[("ping", 2)])?;
        builder.registrations.clear();
        for log in &mut builder.catalog.as_mut().unwrap().logs {
            log.base_path = root.join(&log.base_path);
            write_history(&log.base_path, &[0, 1], &[], |id, data| {
                data.0.set_payload(10 + u64::from(log.instance_id()));
                if log.instance_id() == 1 && id == 1 {
                    data.1 = vec![Some(cu29_traits::CuMsgOrigin {
                        subsystem_code: log.subsystem_code(),
                        instance_id: 0,
                        cl_id: 1,
                    })];
                }
            })?;
        }
        builder
            .inventory(Inventory::Declared)
            .register_debug::<PingRegisteredApp>("ping")
    }

    #[cfg(feature = "clock-sync")]
    #[test]
    fn navigation_samples_shared_time_without_extending_the_slice() -> CuResult<()> {
        use crate::clock_sync::ClockSyncRecord;
        use cu29_clock::{
            ClockEpoch, ClockOrigin, CuDuration, CuInstant,
            sync::{ClockDomain, ClockObservation, ClockSync, SyncConfig},
        };

        let dir = TempDir::new().unwrap();
        let a = Participant::new("ping", 0);
        let b = Participant::new("ping", 1);
        let domain = ClockDomain {
            id: 7,
            identity: *b"testroot",
            session: 1,
        };
        let time = |delta| CuTime::from_nanos(2_000_000_000u64 + delta);
        let open =
            |coverage, second_domain, second_epoch, budget| -> CuResult<DistributedDebugSession> {
                let mut builder = inventory_builder(&[("ping", 2)])?;
                for log in &mut builder.catalog.as_mut().unwrap().logs {
                    let first = log.instance_id() == 0;
                    let (clock, mock) = RobotClock::mock();
                    let domain = if first { domain } else { second_domain };
                    let epoch = if first { ClockEpoch::Gps } else { second_epoch };
                    let config = SyncConfig::new(CuDuration::from_nanos(if first {
                        1_000_000
                    } else {
                        budget
                    }));
                    let mut sync = ClockSync::new(&clock, domain, config).unwrap();
                    for raw in [0, 1_000_000_000] {
                        mock.set_value(raw);
                        sync.observe(ClockObservation {
                            raw_local: CuInstant::from_nanos(raw),
                            parent_ns: raw + 1_000_000_000,
                            origin: ClockOrigin {
                                epoch,
                                ..Default::default()
                            },
                            uncertainty: CuDuration::from_nanos(100),
                            domain,
                        })
                        .unwrap();
                        sync.update().unwrap();
                    }
                    let record = ClockSyncRecord {
                        culistid: 1,
                        snapshot: sync.snapshot(),
                    };
                    log.base_path = dir.path().join(&log.base_path);
                    write_history_with_clocks(
                        &log.base_path,
                        &[0, 1, 2],
                        &[],
                        &[record],
                        |id, data| {
                            data.0.metadata.process_time.start =
                                time(if first && id == 2 { 3 } else { id }).into();
                            if !first && id == 2 {
                                data.1 = vec![Some(cu29_traits::CuMsgOrigin {
                                    subsystem_code: log.subsystem_code(),
                                    instance_id: 0,
                                    cl_id: 2,
                                })];
                            }
                        },
                    )?;
                }
                builder.inventory(Inventory::Declared).open_debug(coverage)
            };
        {
            let mut session = open(Coverage::Strict, domain, ClockEpoch::Gps, 1_000_000)?;
            assert!(session.seek_time(time(0)).is_err()); // before publication
            session.seek_time(time(2))?;
            let frame = session.frontier().unwrap();
            assert_eq!(frame.participants[&a].local_time, Some(time(1)));
            assert_eq!(frame.participants[&b].local_time, Some(time(2)));
            assert!(!frame.complete);
            let DistributedAnchor::Synchronized { outside, .. } = &frame.anchor else {
                panic!()
            };
            assert_eq!(outside.len(), 1);
            assert_eq!(outside[0].origin.as_ref().unwrap().cl_id, 2);
            session.seek_time(time(3))?;
            let frame = session.frontier().unwrap().clone();
            assert!(frame.complete);
            assert!(session.seek_time(time(5_000_000_001)).is_err());
            assert_eq!(session.frontier(), Some(&frame));
            session.goto_cl(&b, 2)?;
            assert!(session.frontier().unwrap().anchor.local().is_some());
        }
        for (other, epoch, budget) in [
            (
                ClockDomain {
                    session: 2,
                    ..domain
                },
                ClockEpoch::Gps,
                1000,
            ),
            (ClockDomain { id: 8, ..domain }, ClockEpoch::Gps, 1000),
            (domain, ClockEpoch::Utc, 1000),
            (domain, ClockEpoch::Gps, 100), // drift exceeds the error budget
        ] {
            assert!(
                open(Coverage::Strict, other, epoch, budget)?
                    .seek_time(time(3))
                    .is_err()
            );
            let mut partial = open(Coverage::AllowPartial, other, epoch, budget)?;
            partial.seek_time(time(3))?;
            let frame = partial.frontier().unwrap();
            assert!(!frame.complete);
            assert_eq!(frame.participants[&b].recovery, Recovery::Unavailable);
            assert_eq!(frame.participants[&a].local_time, Some(time(3)));
            assert!(partial.seek_time(time(5_000_000_001)).is_err());
            partial.seek_local_time(&b, time(3))?;
        }
        Ok(())
    }

    #[test]
    fn navigation_uses_three_local_clocks_and_only_required_history() -> CuResult<()> {
        let dir = TempDir::new().unwrap();
        let a = Participant::new("drone", 42);
        let b = Participant::new("drone", 127);
        let ground = Participant::new("ground", 0);
        let other = Participant::new("drone", 9);
        let mut builder = inventory_builder(&[("drone", 128), ("ground", 1)])?;
        let drone_code = builder
            .multi_config
            .subsystem("drone")
            .unwrap()
            .subsystem_code;
        let ground_code = builder
            .multi_config
            .subsystem("ground")
            .unwrap()
            .subsystem_code;
        let origin = |subsystem_code, instance_id, cl_id| cu29_traits::CuMsgOrigin {
            subsystem_code,
            instance_id,
            cl_id,
        };
        let seconds = |s| CuTime::from_nanos(s * 1_000_000_000u64);
        let logs = &mut builder.catalog.as_mut().unwrap().logs;
        logs.retain(|log| {
            matches!(log.instance_id(), 0 | 9 | 42 | 127)
                && !(log.instance_id() == 0 && log.subsystem_code() == drone_code)
        });
        for log in logs {
            log.base_path = dir.path().join(&log.base_path);
            let (last, time) = match log.instance_id() {
                42 => (1543, 12),
                127 => (881, 37),
                0 => (52, 5),
                _ => (1, 1),
            };
            write_history(
                &log.base_path,
                &(0..=last).collect::<Vec<_>>(),
                &[],
                |id, data| {
                    data.0.metadata.process_time.start =
                        seconds(if id == last { time + 1 } else { time }).into();
                    match (log.instance_id(), id) {
                        (42, 1530) => {
                            data.1 = vec![
                                Some(origin(drone_code, 127, 880)),
                                Some(origin(drone_code, 127, 872)),
                            ]
                        }
                        // A delayed delivery must not shrink the required sender prefix.
                        (42, 1531) => data.0.metadata.set_origin(origin(drone_code, 127, 820)),
                        // Cross a four-participant checkpoint inside this batch.
                        (42, 1543) => {
                            data.1 = vec![
                                Some(origin(drone_code, 127, 881)),
                                Some(origin(drone_code, 127, 860)),
                            ]
                        }
                        (127, 870) => data.0.metadata.set_origin(origin(ground_code, 0, 51)),
                        _ => {}
                    }
                },
            )?;
        }
        let mut session = builder
            .inventory(Inventory::Explicit(vec![
                a.clone(),
                b.clone(),
                ground.clone(),
                other.clone(),
            ]))
            .open_debug(Coverage::Strict)?;
        assert!(session.frontier().is_none());
        for initial in [&other, &b, &ground] {
            session.goto_cl(initial, 0)?;
            session.seek_local_time(&a, seconds(12))?;
            let frame = session.frontier().unwrap().clone();
            assert!(frame.complete);
            for (peer, cl, time) in [(&a, 1542, 12), (&b, 880, 37), (&ground, 51, 5)] {
                let entry = &frame.participants[peer];
                assert_eq!(entry.cursor.as_ref().unwrap().cl_id, cl);
                assert_eq!(entry.local_time, Some(seconds(time)));
            }
            assert!(frame.participants[&other].cursor.is_none());
            assert!(session.seek_local_time(&a, seconds(11)).is_err());
            assert!(session.step(2).is_err());
            assert_eq!(session.frontier(), Some(&frame));
            session.focus(&b)?;
            let focused = session.frontier().unwrap();
            assert_eq!(focused.anchor, frame.anchor);
            assert_eq!(focused.participants, frame.participants);
            assert_eq!(focused.revision, frame.revision + 1);
            session.step(-11)?;
            let rewound = session.frontier().unwrap();
            assert_eq!(rewound.anchor.local().unwrap().cl_id, 869);
            assert!(rewound.participants[&a].cursor.is_none());
            assert!(rewound.participants[&ground].cursor.is_none());
        }
        session.goto_cl(&a, 1530)?;
        // Extending the same anchor must match a fresh seek, even if focus
        // changed. A rewind before the delivery must discard both dependencies.
        let direct = session.frontier().unwrap().clone();
        session.goto_cl(&a, 1529)?;
        let before = session.frontier().unwrap();
        assert!(before.participants[&b].cursor.is_none());
        assert!(before.participants[&ground].cursor.is_none());
        session.step(1)?;
        assert_eq!(
            session.frontier().unwrap().participants,
            direct.participants
        );
        session.focus(&b)?;
        session.goto_cl(&a, 1531)?;
        let advanced = session.frontier().unwrap();
        assert_eq!(advanced.participants[&b], direct.participants[&b]);
        assert_eq!(advanced.participants[&ground], direct.participants[&ground]);
        session.goto_cl(&a, 1543)?;
        assert_eq!(
            session.frontier().unwrap().participants[&b]
                .cursor
                .as_ref()
                .unwrap()
                .cl_id,
            881
        );
        session.step(-13)?;
        assert_eq!(
            session.frontier().unwrap().participants,
            direct.participants
        );
        session.goto_cl(&b, 881)?;
        assert!(
            session.frontier().unwrap().participants[&a]
                .cursor
                .is_none()
        );
        session.goto_cl(&a, 1530)?;
        let delayed = session.origin(&a, 1, 1)?;
        assert_eq!(delayed.cl_id, 872);
        session.goto_origin(delayed)?;
        assert_eq!(session.frontier().unwrap().focus, b);
        assert_eq!(
            session.frontier().unwrap().anchor.local().unwrap().cl_id,
            872
        );
        Ok(())
    }

    #[test]
    fn navigation_preserves_unavailable_origins_and_recovers_after_gaps() -> CuResult<()> {
        let dir = TempDir::new().unwrap();
        let mut builder = inventory_builder(&[("ping", 2)])?;
        let logs = &mut builder.catalog.as_mut().unwrap().logs;
        logs.truncate(1);
        let log = &mut logs[0];
        log.base_path = dir.path().join(&log.base_path);
        let sender = cu29_traits::CuMsgOrigin {
            subsystem_code: log.subsystem_code(),
            instance_id: 1,
            cl_id: 18,
        };
        write_history(&log.base_path, &[0, 1, 2, 5, 6, 7], &[6], |id, data| {
            if id == 1 {
                data.1 = vec![None, Some(sender.clone())];
            }
        })?;
        let a = Participant::new("ping", 0);
        let err = builder
            .clone()
            .inventory(Inventory::Explicit(vec![a.clone()]))
            .open_debug(Coverage::Strict)
            .err()
            .unwrap();
        assert!(err.to_string().contains("Unresolved recorded delivery"));
        let mut session = builder
            .inventory(Inventory::Declared)
            .open_debug(Coverage::AllowPartial)?;
        let unresolved = session.unresolved().collect::<Vec<_>>();
        assert_eq!(unresolved.len(), 2);
        assert_eq!(unresolved[1].origin.as_ref(), Some(&sender));
        assert_eq!(unresolved[1].receiver.cl_id, 1);
        let missing = Participant::new("ping", 1);
        let state = |session: &mut DistributedDebugSession| -> CuResult<u64> {
            Ok(session
                .materialize(&a)?
                .downcast_ref::<PingRegisteredApp>()
                .unwrap()
                .next)
        };
        session.goto_cl(&a, 0)?;
        assert!(session.frontier().unwrap().complete);
        assert_eq!(state(&mut session)?, 1);
        session.step(1)?;
        let frame = session.frontier().unwrap().clone();
        assert!(!frame.complete);
        assert!(frame.participants[&missing].missing_log);
        assert_eq!(frame.participants[&a].recovery, Recovery::Continue);
        assert!(session.origin(&a, 1, 0).is_err());
        assert_eq!(session.origin(&a, 1, 1)?, sender);
        assert!(session.goto_origin(sender).is_err());
        assert!(session.goto_cl(&a, 3).is_err());
        assert_eq!(session.frontier(), Some(&frame));
        assert_eq!(state(&mut session)?, 2);
        session.step(1)?;
        assert!(!session.frontier().unwrap().complete);
        session.goto_cl(&a, 5)?;
        assert_eq!(
            session.frontier().unwrap().participants[&a].recovery,
            Recovery::RecordedOnly
        );
        assert!(session.materialize(&a).is_err());
        assert_eq!(session.recorded::<DummyRecordedDataSet>(&a)?.id, 5);
        session.goto_cl(&a, 7)?;
        assert_eq!(
            session.frontier().unwrap().participants[&a].recovery,
            Recovery::RestoreKeyframe(6)
        );
        assert_eq!(state(&mut session)?, 8);
        session.goto_cl(&a, 0)?;
        assert!(session.frontier().unwrap().complete);
        assert_eq!(
            session.frontier().unwrap().participants[&a].recovery,
            Recovery::ReplayFromStart
        );
        assert_eq!(state(&mut session)?, 1);
        Ok(())
    }

    #[test]
    fn cached_projection_reuses_only_matching_versions() -> CuResult<()> {
        use std::sync::atomic::{AtomicUsize, Ordering};
        static EXTRACTED: AtomicUsize = AtomicUsize::new(0);
        fn extract(cl: &CopperList<DummyRecordedDataSet>) -> Option<u64> {
            EXTRACTED.fetch_add(1, Ordering::Relaxed);
            (cl.id == 1).then_some(41)
        }

        let dir = TempDir::new().unwrap();
        let mut builder = inventory_builder(&[("ping", 1)])?.inventory(Inventory::Declared);
        let log = &mut builder.catalog.as_mut().unwrap().logs[0];
        log.base_path = dir.path().join("ping.copper");
        write_history(&log.base_path, &[0, 1, 2], &[], |_, _| {})?;
        let open = |version: Option<&'static str>, create: bool| -> CuResult<usize> {
            let plan = match version {
                Some(v) => builder.clone().project_cached("ping", v, extract)?,
                None => builder.clone().project("ping", extract)?,
            };
            let mut session = plan.create_index(create).open_debug(Coverage::Strict)?;
            let participant = Participant::new("ping", 0);
            session.goto_cl(&participant, 2)?;
            assert_eq!(session.latest_projected::<u64>(&participant, 1), Some(&41));
            assert_eq!(session.latest_projected::<u64>(&participant, 0), None);
            Ok(EXTRACTED.swap(0, Ordering::Relaxed))
        };
        assert_eq!(open(Some("ping/v1"), true)?, 3);
        assert_eq!(open(Some("ping/v1"), false)?, 0);
        assert_eq!(open(Some("ping/v2"), false)?, 3);
        assert_eq!(open(None, true)?, 3);
        assert_eq!(open(Some("ping/v1"), false)?, 0);
        assert_eq!(open(Some("ping/v2"), true)?, 3);
        assert_eq!(open(Some("ping/v2"), false)?, 0);
        Ok(())
    }

    #[test]
    fn parallel_index_preserves_navigation_progress_and_serial_fallback() -> CuResult<()> {
        use std::thread::{self, ThreadId};

        let dir = TempDir::new().unwrap();
        let mut builder = inventory_builder(&[("ping", 6)])?
            .project::<DummyRecordedDataSet, _>("ping", |_| Some(thread::current().id()))?;
        builder
            .registrations
            .get_mut("ping")
            .unwrap()
            .parallel_index = true;
        for log in &mut builder.catalog.as_mut().unwrap().logs {
            log.base_path = dir.path().join(&log.base_path);
            write_history(&log.base_path, &[0, 1, 2], &[0], |_, data| {
                data.0.set_payload(u64::from(log.instance_id()));
            })?;
        }
        let mut selection = builder
            .inventory(Inventory::Declared)
            .resolve(Coverage::Strict)?;
        let caller = thread::current().id();
        let run = |selection, available| -> CuResult<_> {
            let mut updates = Vec::new();
            let mut session =
                DistributedDebugSession::open(selection, Coverage::Strict, available, |update| {
                    assert_eq!(thread::current().id(), caller);
                    updates.push(update);
                })?;
            let mut workers = std::collections::HashSet::new();
            let mut frames = Vec::new();
            for instance in 0..6 {
                let peer = Participant::new("ping", instance);
                session.goto_cl(&peer, 2)?;
                frames.push(session.frontier().unwrap().clone());
                workers.insert(*session.latest_projected::<ThreadId>(&peer, 0).unwrap());
                let recorded = session.recorded::<DummyRecordedDataSet>(&peer)?;
                assert_eq!(
                    recorded.msgs.0.payload().copied(),
                    Some(u64::from(instance))
                );
            }
            Ok((updates, frames, workers))
        };
        let serial = run(selection.clone(), 1)?;
        assert_eq!(serial.2.len(), 1);
        assert!(serial.2.contains(&caller));
        let (updates, frames, workers) = run(selection.clone(), 16)?;
        assert_eq!(workers.len(), 4);
        assert!(!workers.contains(&caller));
        assert_eq!(updates, serial.0);
        assert_eq!(frames, serial.1);
        selection.plan.assignments[1].registration.parallel_index = false;
        assert_eq!(run(selection, 4)?, serial);
        Ok(())
    }

    #[test]
    fn parallel_index_keeps_final_progress_for_many_sections() -> CuResult<()> {
        let dir = TempDir::new().unwrap();
        let mut builder = inventory_builder(&[("ping", 2)])?;
        builder
            .registrations
            .get_mut("ping")
            .unwrap()
            .parallel_index = true;
        // More than one channel of section updates per log.
        let ids: Vec<_> = (0..256).collect();
        for log in &mut builder.catalog.as_mut().unwrap().logs {
            log.base_path = dir.path().join(&log.base_path);
            write_history(&log.base_path, &ids, &[], |_, data| {
                data.1.resize(1024, None);
            })?;
        }
        let selection = builder
            .inventory(Inventory::Declared)
            .resolve(Coverage::AllowPartial)?;
        let mut updates = Vec::new();
        DistributedDebugSession::open(selection, Coverage::AllowPartial, 2, |u| updates.push(u))?;
        let last = updates.last().unwrap();
        assert_eq!(updates[0].scanned_bytes, 0);
        assert_eq!(last.scanned_bytes, last.total_bytes);
        assert_eq!(last.indexed_entries, 2 * ids.len());
        assert!(updates.windows(2).all(|pair| {
            pair[0].scanned_bytes <= pair[1].scanned_bytes
                && pair[0].indexed_entries <= pair[1].indexed_entries
                && pair[0].total_bytes == pair[1].total_bytes
        }));
        Ok(())
    }

    #[test]
    fn parallel_index_returns_the_first_failure_in_log_order() -> CuResult<()> {
        let dir = TempDir::new().unwrap();
        let mut builder = inventory_builder(&[("ping", 3)])?;
        builder
            .registrations
            .get_mut("ping")
            .unwrap()
            .parallel_index = true;
        for log in &mut builder.catalog.as_mut().unwrap().logs {
            log.base_path = dir.path().join(&log.base_path);
            // The first log takes longer than its peers, and all three have
            // duplicate IDs. The first assignment still determines the error.
            let len = if log.instance_id() == 0 { 1024 } else { 2 };
            write_history(&log.base_path, &vec![0; len], &[], |_, _| {})?;
        }
        let selection = builder
            .inventory(Inventory::Declared)
            .resolve(Coverage::Strict)?;
        let error = |available| {
            DistributedDebugSession::open(selection.clone(), Coverage::Strict, available, |_| {})
                .err()
                .expect("duplicate IDs")
                .to_string()
        };
        let serial = error(1);
        assert!(serial.contains("ping_0.copper"), "{serial}");
        assert_eq!(error(3), serial);
        Ok(())
    }

    #[test]
    fn navigation_evicts_only_the_least_recently_inspected_app() -> CuResult<()> {
        let dir = TempDir::new().unwrap();
        let mut builder = inventory_builder(&[("ping", 9)])?;
        for log in &mut builder.catalog.as_mut().unwrap().logs {
            log.base_path = dir.path().join(&log.base_path);
            write_history(&log.base_path, &[0, 1, 2], &[], |id, data| {
                // Clock correction between the final two entries.
                data.0.metadata.process_time.start =
                    CuTime::from_nanos([1, 5, 3][id as usize]).into();
            })?;
        }
        let mut session = builder
            .inventory(Inventory::Declared)
            .open_debug(Coverage::Strict)?;
        for instance in 0..9 {
            let peer = Participant::new("ping", instance);
            session.seek_local_time(&peer, CuTime::from_nanos(3))?;
            assert_eq!(session.frontier().unwrap().anchor.local().unwrap().cl_id, 2);
            assert_eq!(
                session
                    .materialize(&peer)?
                    .downcast_ref::<PingRegisteredApp>()
                    .unwrap()
                    .next,
                3
            );
        }
        for (instance, expected) in [(0, Recovery::ReplayFromStart), (1, Recovery::Continue)] {
            let peer = Participant::new("ping", instance);
            session.goto_cl(&peer, 2)?;
            assert_eq!(
                session.frontier().unwrap().participants[&peer].recovery,
                expected
            );
        }
        Ok(())
    }

    #[test]
    fn declared_inventory_uses_independent_subsystem_ranges() -> CuResult<()> {
        for counts in [
            &[("drone", 200), ("ground", 1)][..],
            &[("joint", 80), ("zone", 4), ("ai", 1)],
        ] {
            let plan = inventory_builder(counts)?
                .inventory(Inventory::Declared)
                .build()?;
            assert_eq!(
                plan.assignments.len(),
                counts.iter().map(|(_, n)| *n as usize).sum::<usize>()
            );
            for &(id, count) in counts {
                for instance in 0..count {
                    assert!(plan.assignment(instance, id).is_some());
                }
                assert!(plan.assignment(count, id).is_none());
            }
        }
        Ok(())
    }

    #[test]
    fn partial_inventory_reports_only_the_missing_ground_station() -> CuResult<()> {
        let mut builder =
            inventory_builder(&[("drone", 200), ("ground", 1)])?.inventory(Inventory::Declared);
        builder.catalog.as_mut().unwrap().logs.pop();
        let err = builder.clone().build().unwrap_err().to_string();
        assert!(err.contains("missing log for instance 0 subsystem 'ground'"));
        assert_eq!(err.matches("missing log").count(), 1);
        let selection = builder.resolve(Coverage::AllowPartial)?;
        assert_eq!(selection.missing(), &[Participant::new("ground", 0)]);
        assert_eq!(selection.assignments().len(), 200);
        Ok(())
    }

    #[test]
    fn explicit_inventory_selects_sparse_pairs() -> CuResult<()> {
        let mut builder = inventory_builder(&[("drone", 1), ("ground", 1)])?;
        builder.catalog.as_mut().unwrap().logs[0].stack.instance_id = 42;
        let drone = Participant::new("drone", 42);
        let ground = Participant::new("ground", 0);
        let explicit = builder
            .clone()
            .inventory(Inventory::Explicit(vec![drone.clone(), ground]));
        let plan = explicit.clone().build()?;
        assert_eq!(plan.selected_instances, [0, 42]);
        assert_eq!(plan.assignments.len(), 2);
        assert!(plan.assignment(42, "drone").is_some());
        assert!(plan.assignment(0, "ground").is_some());
        assert!(explicit.instances([42]).build().is_err());
        for pairs in [
            vec![drone.clone(), drone],
            vec![Participant::new("unknown", 0)],
            vec![],
        ] {
            assert!(
                builder
                    .clone()
                    .inventory(Inventory::Explicit(pairs))
                    .resolve(Coverage::AllowPartial)
                    .is_err()
            );
        }
        Ok(())
    }

    #[test]
    fn partial_inventory_rejects_ambiguous_or_incompatible_logs() -> CuResult<()> {
        let builder = inventory_builder(&[("ground", 1)])?.inventory(Inventory::Declared);
        let mut catalog = builder.catalog.clone().unwrap();
        catalog.logs.push(catalog.logs[0].clone());
        assert!(
            builder
                .clone()
                .with_catalog(catalog.clone())
                .resolve(Coverage::AllowPartial)
                .is_err()
        );
        catalog.logs.pop();
        catalog.logs[0].stack.subsystem_code += 1;
        assert!(
            builder
                .clone()
                .with_catalog(catalog.clone())
                .resolve(Coverage::AllowPartial)
                .is_err()
        );
        catalog.logs[0].stack.subsystem_code -= 1;
        catalog.logs[0].effective_config_ron =
            r#"(tasks: [(id: "other", type: "Other")], cnx: [])"#.into();
        let err = builder
            .with_catalog(catalog)
            .resolve(Coverage::AllowPartial)
            .unwrap_err();
        assert!(
            err.to_string().contains("recorded tasks or connections"),
            "{err}"
        );
        Ok(())
    }

    #[test]
    fn register_rejects_subsystem_code_mismatch() -> CuResult<()> {
        let temp_dir = TempDir::new()
            .map_err(|err| CuError::new_with_cause("Failed to create temp dir", err))?;
        let multi_config_path = write_multi_config_fixture(&temp_dir, &["ping", "pong"])?;

        let err = DistributedReplayPlan::builder(&multi_config_path)?
            .register::<PingWrongCodeApp>("ping")
            .unwrap_err();
        assert!(err.to_string().contains("declares subsystem code 99"));
        Ok(())
    }

    #[test]
    fn build_reports_missing_logs_and_missing_registrations() -> CuResult<()> {
        let temp_dir = TempDir::new()
            .map_err(|err| CuError::new_with_cause("Failed to create temp dir", err))?;
        let multi_config_path = write_multi_config_fixture(&temp_dir, &["ping", "pong"])?;
        let logs_root = temp_dir.path().join("logs");

        write_runtime_lifecycle_log(
            &logs_root.join("instance1_ping.copper"),
            test_stack("ping", 0, 1),
            Some("default"),
        )?;

        let err = DistributedReplayPlan::builder(&multi_config_path)?
            .discover_logs_under(&logs_root)?
            .register::<PingRegisteredApp>("ping")?
            .build()
            .unwrap_err();
        let err_text = err.to_string();
        assert!(err_text.contains("missing app registration for subsystem 'pong'"));
        assert!(err_text.contains("missing log for instance 1 subsystem 'pong'"));
        Ok(())
    }

    #[test]
    fn build_reports_duplicate_logs_for_one_target() -> CuResult<()> {
        let temp_dir = TempDir::new()
            .map_err(|err| CuError::new_with_cause("Failed to create temp dir", err))?;
        let multi_config_path = write_multi_config_fixture(&temp_dir, &["ping", "pong"])?;
        let logs_root = temp_dir.path().join("logs");

        write_runtime_lifecycle_log(
            &logs_root.join("instance1_ping_a.copper"),
            test_stack("ping", 0, 1),
            Some("default"),
        )?;
        write_runtime_lifecycle_log(
            &logs_root.join("instance1_ping_b.copper"),
            test_stack("ping", 0, 1),
            Some("default"),
        )?;
        write_runtime_lifecycle_log(
            &logs_root.join("instance1_pong.copper"),
            test_stack("pong", 1, 1),
            Some("default"),
        )?;

        let err = DistributedReplayPlan::builder(&multi_config_path)?
            .discover_logs_under(&logs_root)?
            .register::<PingRegisteredApp>("ping")?
            .register::<PongRegisteredApp>("pong")?
            .build()
            .unwrap_err();
        assert!(
            err.to_string()
                .contains("found 2 logs for instance 1 subsystem 'ping'")
        );
        Ok(())
    }

    #[test]
    fn build_reports_mission_mismatch_across_selected_logs() -> CuResult<()> {
        let temp_dir = TempDir::new()
            .map_err(|err| CuError::new_with_cause("Failed to create temp dir", err))?;
        let multi_config_path = write_multi_config_fixture(&temp_dir, &["ping", "pong"])?;
        let logs_root = temp_dir.path().join("logs");

        write_runtime_lifecycle_log(
            &logs_root.join("instance1_ping.copper"),
            test_stack("ping", 0, 1),
            Some("default"),
        )?;
        write_runtime_lifecycle_log(
            &logs_root.join("instance1_pong.copper"),
            test_stack("pong", 1, 1),
            Some("recovery"),
        )?;

        let err = DistributedReplayPlan::builder(&multi_config_path)?
            .discover_logs_under(&logs_root)?
            .register::<PingRegisteredApp>("ping")?
            .register::<PongRegisteredApp>("pong")?
            .build()
            .unwrap_err();
        assert!(
            err.to_string()
                .contains("selected logs disagree on mission: default, recovery")
        );
        Ok(())
    }

    #[test]
    fn engine_steps_in_stable_causal_order() -> CuResult<()> {
        let plan = fake_plan(vec![
            fake_assignment(1, "ping", 0, fake_ping_session),
            fake_assignment(1, "pong", 1, fake_pong_session),
        ]);

        let mut engine = plan.start()?;
        let mut order = Vec::new();
        while let Some(cursor) = engine.step_causal()? {
            order.push((cursor.subsystem_id, cursor.cl_id));
        }

        assert_eq!(
            order,
            vec![
                ("ping".to_string(), 0),
                ("ping".to_string(), 1),
                ("pong".to_string(), 0),
                ("pong".to_string(), 1),
            ]
        );
        assert_eq!(engine.executed_nodes(), 4);
        Ok(())
    }

    #[test]
    fn engine_goto_rebuilds_and_replays_to_target() -> CuResult<()> {
        let plan = fake_plan(vec![
            fake_assignment(1, "ping", 0, fake_ping_session),
            fake_assignment(1, "pong", 1, fake_pong_session),
        ]);

        let mut engine = plan.start()?;
        engine.run_all()?;
        engine.goto(1, "pong", 0)?;

        assert_eq!(engine.executed_nodes(), 3);
        let frontier = engine.current_frontier();
        assert_eq!(frontier.len(), 2);
        assert!(frontier.iter().any(|cursor| {
            cursor.instance_id == 1 && cursor.subsystem_id == "ping" && cursor.cl_id == 1
        }));
        assert!(frontier.iter().any(|cursor| {
            cursor.instance_id == 1 && cursor.subsystem_id == "pong" && cursor.cl_id == 0
        }));
        Ok(())
    }

    #[test]
    fn engine_reports_unresolved_recorded_provenance() -> CuResult<()> {
        let plan = fake_plan(vec![
            fake_assignment(1, "ping", 0, fake_ping_session),
            fake_assignment(1, "pong", 1, fake_bad_pong_session),
        ]);

        let err = match plan.start() {
            Ok(_) => return Err(CuError::from("expected distributed replay startup failure")),
            Err(err) => err,
        };
        assert!(
            err.to_string()
                .contains("Unresolved recorded provenance edge")
        );
        Ok(())
    }

    #[test]
    fn engine_replays_deterministically_when_a_ring_rx_leaks() -> CuResult<()> {
        let build = || {
            fake_plan(vec![
                fake_assignment(1, "ping", 0, fake_ring_producer_session),
                fake_assignment(1, "pong", 1, fake_ring_consumer_session),
            ])
            .start()
        };
        let position = |order: &[DistributedReplayCursor], subsystem: &str, cl_id: u64| {
            order
                .iter()
                .position(|cursor| cursor.subsystem_id == subsystem && cursor.cl_id == cl_id)
                .unwrap_or_else(|| panic!("{subsystem} CopperList {cl_id} never replayed"))
        };

        let mut engine = build()?;
        let order = collect_engine_order(&mut engine)?;

        // Every recorded CopperList replays, the producer ones the ring dropped included: a
        // node nothing consumed is a leaf, not an orphan, so it never stalls the frontier.
        assert_eq!(engine.executed_nodes(), engine.total_nodes());
        assert_eq!(order.len(), 2 * RING_DRAINS.len());

        // Causality survives the holes: every SURVIVING edge still replays producer first.
        for (consumer_cl, drained) in RING_DRAINS.iter().enumerate() {
            let Some(producer_cl) = *drained else {
                continue;
            };
            assert!(
                position(&order, "ping", producer_cl)
                    < position(&order, "pong", consumer_cl as u64)
            );
        }

        // The point of the test: a second plan built from the same leaky recording replays in
        // the identical order. Drops are recorded history, so resim reproduces them exactly
        // rather than re-deciding them.
        let mut again = build()?;
        assert_eq!(collect_engine_order(&mut again)?, order);
        Ok(())
    }

    #[test]
    fn engine_run_all_scales_across_many_identical_instances() -> CuResult<()> {
        let mut engine = stress_plan(6, stress_session_ci).start()?;
        let order = collect_engine_order(&mut engine)?;

        assert_stress_order_is_topological(&order, 6, 24);
        assert_eq!(engine.executed_nodes(), 6 * STRESS_SUBSYSTEMS.len() * 24);

        let frontier = engine.current_frontier();
        assert_eq!(frontier.len(), 6 * STRESS_SUBSYSTEMS.len());
        for instance_id in 1..=6 {
            for (subsystem_id, _) in STRESS_SUBSYSTEMS {
                assert!(frontier.iter().any(|cursor| {
                    cursor.instance_id == instance_id
                        && cursor.subsystem_id == subsystem_id
                        && cursor.cl_id == 23
                }));
            }
        }
        Ok(())
    }

    #[test]
    fn engine_goto_matches_manual_replay_on_large_graph() -> CuResult<()> {
        let plan = stress_plan(5, stress_session_goto);
        let mut manual = plan.clone().start()?;

        let (expected_steps, expected_frontier) = {
            let mut expected_steps = 0usize;
            loop {
                let Some(cursor) = manual.step_causal()? else {
                    return Err(CuError::from(
                        "manual distributed replay exhausted before reaching stress target",
                    ));
                };
                expected_steps += 1;
                if cursor.instance_id == 4 && cursor.subsystem_id == "control" && cursor.cl_id == 17
                {
                    break (expected_steps, manual.current_frontier());
                }
            }
        };

        let mut via_goto = plan.start()?;
        via_goto.goto(4, "control", 17)?;

        assert_eq!(via_goto.executed_nodes(), expected_steps);
        assert_eq!(via_goto.current_frontier(), expected_frontier);
        Ok(())
    }

    #[test]
    #[ignore = "stress"]
    fn engine_heavy_stress_run_all_completes() -> CuResult<()> {
        let mut engine = stress_plan(12, stress_session_heavy).start()?;
        engine.run_all()?;

        let expected = 12 * STRESS_SUBSYSTEMS.len() * 96;
        assert_eq!(engine.executed_nodes(), expected);
        assert_eq!(
            engine.current_frontier().len(),
            12 * STRESS_SUBSYSTEMS.len()
        );
        Ok(())
    }
}
