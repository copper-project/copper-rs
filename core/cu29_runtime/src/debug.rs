//! CuDebug: lightweight time-travel debugger helpers on top of Copper logs.
//!
//! Design goals:
//! - Do **not** load entire copperlists into memory (logs can be huge).
//! - Build a compact section index in one streaming pass (copperlists + keyframes).
//! - Keep keyframes in memory (much smaller) and lazily page copperlist sections
//!   with a tiny LRU cache for snappy stepping.
//! - Reuse the public `CuSimApplication` API and user-provided sim callbacks.

pub(crate) mod sidecar;
pub use sidecar::build_replay_index;

use crate::app::{CuSimApplication, CurrentRuntimeCopperList};
use crate::curuntime::KeyFrame;
use crate::reflect::{ReflectTaskIntrospection, TypeRegistry, dump_type_registry_schema};
use crate::simulation::SimOverride;
use bincode::config::standard;
use bincode::decode_from_std_read;
use bincode::error::DecodeError;
use cu29_clock::{CuTime, RobotClock, RobotClockMock};
use cu29_traits::{CopperListTuple, CuError, CuResult, UnifiedLogType};
use cu29_unifiedlog::{
    LogPosition, SectionHeader, SectionStorage, UnifiedLogRead, UnifiedLogWrite, UnifiedLogger,
    UnifiedLoggerBuilder, UnifiedLoggerRead,
};
use std::borrow::Cow;
use std::collections::{HashMap, VecDeque};
use std::io;
use std::marker::PhantomData;
use std::path::Path;
use std::sync::Arc;

/// Result of a jump/step, useful for benchmarking cache effectiveness.
#[derive(Debug, Clone)]
pub struct JumpOutcome {
    /// Copperlist id we landed on
    pub culistid: u64,
    /// Keyframe used to rewind (if any)
    pub keyframe_culistid: Option<u64>,
    /// Number of CopperLists replayed, including the restored boundary
    pub replayed: usize,
}

/// Section-cache statistics for a debug session.
#[derive(Debug, Clone, Copy)]
pub struct SectionCacheStats {
    pub cap: usize,
    pub entries: usize,
    pub hits: u64,
    pub misses: u64,
    pub evictions: u64,
}

#[allow(dead_code)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum IndexedResolveMode {
    Exact,
    AtOrAfter,
    AtOrBefore,
}

/// Metadata for one copperlist section (no payload kept).
#[derive(Debug, Clone)]
pub(crate) struct SectionIndexEntry {
    pub(crate) pos: LogPosition,
    pub(crate) start_idx: usize,
    pub(crate) len: usize,
    pub(crate) first_id: u64,
    pub(crate) last_id: u64,
    pub(crate) first_ts: Option<CuTime>,
    pub(crate) last_ts: Option<CuTime>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct LogIndexProgress {
    pub(crate) scanned_bytes: u64,
    pub(crate) total_bytes: u64,
    pub(crate) indexed_entries: usize,
}

/// Cached copperlists for one section.
#[derive(Debug, Clone)]
struct CachedSection<P: CopperListTuple> {
    entries: Vec<Arc<crate::copperlist::CopperList<P>>>,
    timestamps: Vec<Option<CuTime>>,
}

/// A reusable debugging session that can time-travel within a recorded log.
///
/// `CB` builds a simulation callback for a specific copperlist entry. This keeps the
/// API generic: the caller can replay recorded outputs, drive the mock clock inside a
/// CopperList, or inject extra assertions inside the callback. `TF` extracts a
/// timestamp from a copperlist to support time-based seeking.
const DEFAULT_SECTION_CACHE_CAP: usize = 8;
pub struct CuDebugSession<App, P, CB, TF, S, L>
where
    P: CopperListTuple,
    S: SectionStorage,
    L: UnifiedLogWrite<S> + 'static,
{
    app: App,
    robot_clock: RobotClock,
    clock_mock: RobotClockMock,
    log_reader: UnifiedLoggerRead,
    sections: Vec<SectionIndexEntry>,
    recovery: ReplayRecovery,
    #[cfg(feature = "clock-sync")]
    clock_replay: crate::clock_sync::ClockReplay,
    started: bool,
    current_idx: Option<usize>,
    last_keyframe: Option<u64>,
    build_callback: CB,
    time_of: TF,
    // Tiny LRU cache of decoded sections
    cache: HashMap<usize, CachedSection<P>>,
    cache_order: VecDeque<usize>,
    cache_cap: usize,
    cache_hits: u64,
    cache_misses: u64,
    cache_evictions: u64,
    phantom: PhantomData<(S, L)>,
}

/// Settings shared by direct and remote debug sessions.
#[derive(Default)]
pub(crate) struct DebugLogOptions {
    pub(crate) cache_cap: Option<usize>,
    // Only recorded timestamps can share the log reader's index. A custom
    // timestamp extractor must run even if a replay index already exists.
    pub(crate) recorded_index: Option<bool>,
}

impl<App, P, CB, S, L>
    CuDebugSession<App, P, CB, fn(&crate::copperlist::CopperList<P>) -> Option<CuTime>, S, L>
where
    App: CuSimApplication<S, L>,
    L: UnifiedLogWrite<S> + 'static,
    S: SectionStorage,
    P: CopperListTuple + 'static,
    CB: for<'a> Fn(
        &'a crate::copperlist::CopperList<P>,
        RobotClock,
        RobotClockMock,
    ) -> Box<dyn for<'z> FnMut(App::Step<'z>) -> SimOverride + 'a>,
{
    /// Open a recorded run with the same timestamps and index as the log reader.
    ///
    /// A valid index is reused. Set `create_index` to save missing or stale indexes
    /// beside the log. A failed write leaves the in-memory index available.
    /// See [`Self::from_log_run`] for run selection.
    pub fn from_indexed_log(
        log_base: &Path,
        run: Option<usize>,
        app: App,
        robot_clock: RobotClock,
        clock_mock: RobotClockMock,
        build_callback: CB,
        create_index: bool,
    ) -> CuResult<Self> {
        Self::from_plan(
            log_base,
            plan_log_index(log_base, RunSelection::Index(run))?,
            app,
            robot_clock,
            clock_mock,
            build_callback,
            crate::simulation::recorded_copperlist_timestamp::<P>,
            DebugLogOptions {
                recorded_index: Some(create_index),
                ..Default::default()
            },
            |_| {},
        )
    }
}

impl<App, P, CB, TF, S, L> CuDebugSession<App, P, CB, TF, S, L>
where
    App: CuSimApplication<S, L>,
    L: UnifiedLogWrite<S> + 'static,
    S: SectionStorage,
    P: CopperListTuple + 'static,
    CB: for<'a> Fn(
        &'a crate::copperlist::CopperList<P>,
        RobotClock,
        RobotClockMock,
    ) -> Box<dyn for<'z> FnMut(App::Step<'z>) -> SimOverride + 'a>,
    TF: Fn(&crate::copperlist::CopperList<P>) -> Option<CuTime> + Clone,
{
    /// Build a session directly from a unified log on disk (streaming index, no bulk load).
    pub fn from_log(
        log_base: &Path,
        app: App,
        robot_clock: RobotClock,
        clock_mock: RobotClockMock,
        build_callback: CB,
        time_of: TF,
    ) -> CuResult<Self> {
        Self::from_log_run(
            log_base,
            None,
            app,
            robot_clock,
            clock_mock,
            build_callback,
            time_of,
        )
    }

    /// Build a session from one recorded run of a unified log.
    ///
    /// `run` is the zero-based index shown by `cu29-logreader list-runs`. `None` is only
    /// accepted when the log holds a single run; a log with several runs (after a mission
    /// change or a restart that appended to the same log) needs an explicit selection.
    /// Only the selected run's CopperLists and keyframes are indexed.
    #[allow(clippy::too_many_arguments)]
    pub fn from_log_run(
        log_base: &Path,
        run: Option<usize>,
        app: App,
        robot_clock: RobotClock,
        clock_mock: RobotClockMock,
        build_callback: CB,
        time_of: TF,
    ) -> CuResult<Self> {
        Self::from_plan(
            log_base,
            plan_log_index(log_base, RunSelection::Index(run))?,
            app,
            robot_clock,
            clock_mock,
            build_callback,
            time_of,
            DebugLogOptions::default(),
            |_| {},
        )
    }

    /// Build a session directly from a log, with an explicit cache size.
    pub fn from_log_with_cache_cap(
        log_base: &Path,
        app: App,
        robot_clock: RobotClock,
        clock_mock: RobotClockMock,
        build_callback: CB,
        time_of: TF,
        cache_cap: usize,
    ) -> CuResult<Self> {
        Self::from_plan(
            log_base,
            plan_log_index(log_base, RunSelection::Index(None))?,
            app,
            robot_clock,
            clock_mock,
            build_callback,
            time_of,
            DebugLogOptions {
                cache_cap: Some(cache_cap),
                ..Default::default()
            },
            |_| {},
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn from_plan(
        log_base: &Path,
        plan: LogIndexPlan,
        app: App,
        robot_clock: RobotClock,
        clock_mock: RobotClockMock,
        build_callback: CB,
        time_of: TF,
        options: DebugLogOptions,
        progress: impl FnMut(LogIndexProgress),
    ) -> CuResult<Self> {
        #[cfg(feature = "clock-sync")]
        let run_id = plan.run_id;
        let _ = crate::logcodec::seed_effective_config_from_log::<P>(log_base)?;
        let (sections, recovery) = match options.recorded_index {
            Some(create_index) => {
                index_with_cache::<P, _, _>(log_base, &time_of, plan, progress, create_index)?
            }
            None => index_planned_log::<P, _, _>(log_base, &time_of, plan, progress)?,
        };
        let log_reader = build_read_logger(log_base)?;
        #[allow(unused_mut)]
        let mut session = Self::new_with_cache_cap(
            log_reader,
            app,
            robot_clock,
            clock_mock,
            sections,
            recovery,
            build_callback,
            time_of,
            options.cache_cap.unwrap_or(DEFAULT_SECTION_CACHE_CAP),
        );
        #[cfg(feature = "clock-sync")]
        {
            session.clock_replay = crate::clock_sync::ClockReplay::new(match run_id {
                Some(id) => crate::clock_sync::read_clock_sync_records(
                    cu29_unifiedlog::UnifiedLoggerIOReader::for_run(
                        build_read_logger(log_base)?,
                        UnifiedLogType::RuntimeLifecycle,
                        id,
                    ),
                )?,
                None => Vec::new(),
            });
        }
        Ok(session)
    }

    #[allow(clippy::too_many_arguments)]
    fn new_with_cache_cap(
        log_reader: UnifiedLoggerRead,
        app: App,
        robot_clock: RobotClock,
        clock_mock: RobotClockMock,
        sections: Vec<SectionIndexEntry>,
        recovery: ReplayRecovery,
        build_callback: CB,
        time_of: TF,
        cache_cap: usize,
    ) -> Self {
        Self {
            app,
            robot_clock,
            clock_mock,
            log_reader,
            sections,
            recovery,
            #[cfg(feature = "clock-sync")]
            clock_replay: crate::clock_sync::ClockReplay::new(Vec::new()),
            started: false,
            current_idx: None,
            last_keyframe: None,
            build_callback,
            time_of,
            cache: HashMap::new(),
            cache_order: VecDeque::new(),
            cache_cap: cache_cap.max(1),
            cache_hits: 0,
            cache_misses: 0,
            cache_evictions: 0,
            phantom: PhantomData,
        }
    }

    #[inline]
    pub fn app(&self) -> &App {
        &self.app
    }

    #[inline]
    pub fn app_mut(&mut self) -> &mut App {
        &mut self.app
    }

    // Framework replay engine: drives the raw (app-deprecated) lifecycle on purpose.
    #[allow(deprecated)]
    fn ensure_started(&mut self) -> CuResult<()> {
        if self.started {
            return Ok(());
        }
        #[cfg(feature = "clock-sync")]
        if self.recovery.len > 0 {
            let (entry, time) = self.copperlist_at(0)?;
            if let Some(time) = time {
                self.clock_replay
                    .apply(&self.robot_clock, &self.clock_mock, entry.id, time)?;
            }
        }
        let mut noop = |_step: App::Step<'_>| SimOverride::ExecuteByRuntime;
        self.app.start_all_tasks(&mut noop)?;
        self.started = true;
        Ok(())
    }

    fn restore_keyframe(&mut self, kf: &KeyFrame) -> CuResult<()> {
        self.app.restore_keyframe(kf)?;
        #[cfg(feature = "clock-sync")]
        self.clock_replay.apply(
            &self.robot_clock,
            &self.clock_mock,
            kf.culistid,
            kf.timestamp,
        )?;
        #[cfg(not(feature = "clock-sync"))]
        self.clock_mock.set_value(kf.timestamp.as_nanos());
        self.last_keyframe = Some(kf.culistid);
        Ok(())
    }

    fn clear_runtime_copperlist_snapshot(&mut self)
    where
        App: CurrentRuntimeCopperList<P>,
    {
        self.app.set_current_runtime_copperlist_bytes(None);
    }

    fn normalize_runtime_copperlist_snapshot(
        &mut self,
        recorded: &crate::copperlist::CopperList<P>,
    ) -> CuResult<()>
    where
        App: CurrentRuntimeCopperList<P>,
    {
        let normalized = self
            .app
            .current_runtime_copperlist_bytes()
            .map(|bytes| {
                let (mut runtime_cl, _) = bincode::decode_from_slice::<
                    crate::copperlist::CopperList<P>,
                    _,
                >(bytes, standard())
                .map_err(|e| {
                    CuError::new_with_cause("Failed to decode runtime CopperList snapshot", e)
                })?;
                runtime_cl.id = recorded.id;
                bincode::encode_to_vec(&runtime_cl, standard()).map_err(|e| {
                    CuError::new_with_cause("Failed to encode normalized CopperList snapshot", e)
                })
            })
            .transpose()?;
        self.app.set_current_runtime_copperlist_bytes(normalized);
        Ok(())
    }

    fn find_section_for_index(&self, idx: usize) -> Option<usize> {
        self.sections
            .binary_search_by(|s| {
                if idx < s.start_idx {
                    std::cmp::Ordering::Greater
                } else if idx >= s.start_idx + s.len {
                    std::cmp::Ordering::Less
                } else {
                    std::cmp::Ordering::Equal
                }
            })
            .ok()
    }

    fn find_section_for_culistid(&self, culistid: u64) -> Option<usize> {
        self.sections
            .binary_search_by(|s| {
                if culistid < s.first_id {
                    std::cmp::Ordering::Greater
                } else if culistid > s.last_id {
                    std::cmp::Ordering::Less
                } else {
                    std::cmp::Ordering::Equal
                }
            })
            .ok()
    }

    fn touch_cache(&mut self, key: usize) {
        if let Some(pos) = self.cache_order.iter().position(|k| *k == key) {
            self.cache_order.remove(pos);
        }
        self.cache_order.push_back(key);
        while self.cache_order.len() > self.cache_cap {
            if let Some(old) = self.cache_order.pop_front()
                && self.cache.remove(&old).is_some()
            {
                self.cache_evictions = self.cache_evictions.saturating_add(1);
            }
        }
    }

    fn load_section(&mut self, section_idx: usize) -> CuResult<&CachedSection<P>> {
        if self.cache.contains_key(&section_idx) {
            self.cache_hits = self.cache_hits.saturating_add(1);
            self.touch_cache(section_idx);
            // SAFETY: key exists, unwrap ok.
            return Ok(self.cache.get(&section_idx).unwrap());
        }
        self.cache_misses = self.cache_misses.saturating_add(1);

        let entry = &self.sections[section_idx];
        let (header, data) = read_section_at(&mut self.log_reader, entry.pos)?;
        if header.entry_type != UnifiedLogType::CopperList {
            return Err(CuError::from(
                "Section type mismatch while loading copperlists",
            ));
        }

        let (entries, timestamps) = decode_copperlists::<P, _>(&data, &self.time_of)?;
        let cached = CachedSection {
            entries,
            timestamps,
        };
        self.cache.insert(section_idx, cached);
        self.touch_cache(section_idx);
        Ok(self.cache.get(&section_idx).unwrap())
    }

    fn copperlist_at(
        &mut self,
        idx: usize,
    ) -> CuResult<(Arc<crate::copperlist::CopperList<P>>, Option<CuTime>)> {
        let section_idx = self
            .find_section_for_index(idx)
            .ok_or_else(|| CuError::from("Index outside copperlist log"))?;
        let start_idx = self.sections[section_idx].start_idx;
        let section = self.load_section(section_idx)?;
        let local = idx - start_idx;
        let cl = section
            .entries
            .get(local)
            .ok_or_else(|| CuError::from("Corrupt section index vs cache"))?
            .clone();
        let ts = section.timestamps.get(local).copied().unwrap_or(None);
        Ok((cl, ts))
    }

    fn first_section_with_last_id_at_least(&self, culistid: u64) -> usize {
        let mut left = 0usize;
        let mut right = self.sections.len();
        while left < right {
            let mid = left + (right - left) / 2;
            if self.sections[mid].last_id < culistid {
                left = mid + 1;
            } else {
                right = mid;
            }
        }
        left
    }

    fn first_section_with_first_id_greater_than(&self, culistid: u64) -> usize {
        let mut left = 0usize;
        let mut right = self.sections.len();
        while left < right {
            let mid = left + (right - left) / 2;
            if self.sections[mid].first_id <= culistid {
                left = mid + 1;
            } else {
                right = mid;
            }
        }
        left
    }

    fn index_for_culistid_at_or_after(&mut self, culistid: u64) -> CuResult<usize> {
        let mut section_idx = self.first_section_with_last_id_at_least(culistid);
        while section_idx < self.sections.len() {
            let start_idx = self.sections[section_idx].start_idx;
            let section = self.load_section(section_idx)?;
            for (offset, cl) in section.entries.iter().enumerate() {
                if cl.id >= culistid {
                    return Ok(start_idx + offset);
                }
            }
            section_idx += 1;
        }
        Err(CuError::from(format!("No CL at/after target {culistid}")))
    }

    fn index_for_culistid_at_or_before(&mut self, culistid: u64) -> CuResult<usize> {
        let mut section_idx = self.first_section_with_first_id_greater_than(culistid);
        while section_idx > 0 {
            section_idx -= 1;
            let start_idx = self.sections[section_idx].start_idx;
            let section = self.load_section(section_idx)?;
            for (offset, cl) in section.entries.iter().enumerate().rev() {
                if cl.id <= culistid {
                    return Ok(start_idx + offset);
                }
            }
        }
        Err(CuError::from(format!("No CL at/before target {culistid}")))
    }

    fn index_for_culistid(&mut self, culistid: u64) -> CuResult<usize> {
        let section_idx = self
            .find_section_for_culistid(culistid)
            .ok_or_else(|| CuError::from("Requested culistid not present in log"))?;
        let start_idx = self.sections[section_idx].start_idx;
        let section = self.load_section(section_idx)?;
        for (offset, cl) in section.entries.iter().enumerate() {
            if cl.id == culistid {
                return Ok(start_idx + offset);
            }
        }
        Err(CuError::from("culistid not found inside indexed section"))
    }

    pub(crate) fn resolve_index_for_culistid(
        &mut self,
        culistid: u64,
        mode: IndexedResolveMode,
    ) -> CuResult<usize> {
        match mode {
            IndexedResolveMode::Exact => self
                .index_for_culistid(culistid)
                .map_err(|_| CuError::from(format!("No exact CL target for {culistid}"))),
            IndexedResolveMode::AtOrAfter => self.index_for_culistid_at_or_after(culistid),
            IndexedResolveMode::AtOrBefore => self.index_for_culistid_at_or_before(culistid),
        }
    }

    fn index_for_time_at_or_after(&mut self, ts: CuTime) -> CuResult<usize> {
        for section_idx in 0..self.sections.len() {
            let section_entry = &self.sections[section_idx];
            if matches!(section_entry.last_ts, Some(last) if last < ts) {
                continue;
            }

            let start_idx = section_entry.start_idx;
            let section_first_ts = section_entry.first_ts;
            let section = self.load_section(section_idx)?;
            for (offset, maybe_ts) in section.timestamps.iter().enumerate() {
                if matches!(maybe_ts, Some(entry_ts) if *entry_ts >= ts) {
                    return Ok(start_idx + offset);
                }
            }

            if matches!(section_first_ts, Some(first) if first > ts) {
                break;
            }
        }

        Err(CuError::from(format!(
            "No timestamp at/after {}",
            ts.as_nanos()
        )))
    }

    fn index_for_time_at_or_before(&mut self, ts: CuTime) -> CuResult<usize> {
        for section_idx in (0..self.sections.len()).rev() {
            let section_entry = &self.sections[section_idx];
            if matches!(section_entry.first_ts, Some(first) if first > ts) {
                continue;
            }

            let start_idx = section_entry.start_idx;
            let section = self.load_section(section_idx)?;
            for (offset, maybe_ts) in section.timestamps.iter().enumerate().rev() {
                if matches!(maybe_ts, Some(entry_ts) if *entry_ts <= ts) {
                    return Ok(start_idx + offset);
                }
            }
        }

        Err(CuError::from(format!(
            "No timestamp at/before {}",
            ts.as_nanos()
        )))
    }

    fn index_for_exact_time(&mut self, ts: CuTime) -> CuResult<usize> {
        for section_idx in 0..self.sections.len() {
            let section_entry = &self.sections[section_idx];
            if matches!(section_entry.last_ts, Some(last) if last < ts) {
                continue;
            }
            if matches!(section_entry.first_ts, Some(first) if first > ts) {
                break;
            }

            let start_idx = section_entry.start_idx;
            let section = self.load_section(section_idx)?;
            for (offset, maybe_ts) in section.timestamps.iter().enumerate() {
                if matches!(maybe_ts, Some(entry_ts) if *entry_ts == ts) {
                    return Ok(start_idx + offset);
                }
            }
        }

        Err(CuError::from(format!(
            "No exact timestamp target for {}",
            ts.as_nanos()
        )))
    }

    fn index_for_time(&mut self, ts: CuTime) -> CuResult<usize> {
        self.resolve_index_for_time(ts, IndexedResolveMode::AtOrAfter)
    }

    pub(crate) fn resolve_index_for_time(
        &mut self,
        ts: CuTime,
        mode: IndexedResolveMode,
    ) -> CuResult<usize> {
        match mode {
            IndexedResolveMode::Exact => self.index_for_exact_time(ts),
            IndexedResolveMode::AtOrAfter => self.index_for_time_at_or_after(ts),
            IndexedResolveMode::AtOrBefore => self.index_for_time_at_or_before(ts),
        }
    }

    // Framework replay engine: drives the raw (app-deprecated) lifecycle on purpose.
    #[allow(deprecated)]
    fn replay_range(&mut self, plan: &ReplayPlan) -> CuResult<usize>
    where
        App: CurrentRuntimeCopperList<P>,
    {
        let mut replayed = 0usize;
        for idx in plan.start..=plan.end {
            let (entry, ts) = self.copperlist_at(idx)?;
            plan.validate(idx, entry.id)?;
            if let Some(ts) = ts {
                #[cfg(feature = "clock-sync")]
                self.clock_replay
                    .apply(&self.robot_clock, &self.clock_mock, entry.id, ts)?;
                #[cfg(not(feature = "clock-sync"))]
                self.clock_mock.set_value(ts.as_nanos());
            }
            let mut cb = build_replay_callback(
                &self.build_callback,
                entry.as_ref(),
                self.robot_clock.clone(),
                self.clock_mock.clone(),
            );
            // A failed iteration may already have modified task state.
            self.current_idx = None;
            self.app.run_one_iteration(&mut cb)?;
            self.normalize_runtime_copperlist_snapshot(entry.as_ref())?;
            replayed += 1;
            self.current_idx = Some(idx);
        }
        Ok(replayed)
    }

    pub(crate) fn goto_index(&mut self, target_idx: usize) -> CuResult<JumpOutcome>
    where
        App: CurrentRuntimeCopperList<P>,
    {
        let plan = self
            .recovery
            .plan(target_idx, self.current_idx, self.started)?;
        self.ensure_started()?;
        if let Some(frame) = &plan.keyframe {
            self.current_idx = None;
            self.clear_runtime_copperlist_snapshot();
            self.restore_keyframe(frame)?;
        }
        let replayed = self.replay_range(&plan)?;
        Ok(JumpOutcome {
            culistid: plan.target_id,
            keyframe_culistid: self.last_keyframe,
            replayed,
        })
    }

    /// Jump to a copperlist by id.
    ///
    /// For logs without an initial keyframe, supply a fresh, deterministically
    /// initialized app and a callback that reproduces all recorded inputs.
    /// Rewinding before the first keyframe requires a new session.
    pub fn goto_cl(&mut self, culistid: u64) -> CuResult<JumpOutcome>
    where
        App: CurrentRuntimeCopperList<P>,
    {
        let idx = self.resolve_index_for_culistid(culistid, IndexedResolveMode::Exact)?;
        self.goto_index(idx)
    }

    /// Jump to the first copperlist at or after a timestamp.
    pub fn goto_time(&mut self, ts: CuTime) -> CuResult<JumpOutcome>
    where
        App: CurrentRuntimeCopperList<P>,
    {
        let idx = self.index_for_time(ts)?;
        self.goto_index(idx)
    }

    /// Step relative to the current cursor. Negative values rewind via keyframe.
    pub fn step(&mut self, delta: i32) -> CuResult<JumpOutcome>
    where
        App: CurrentRuntimeCopperList<P>,
    {
        let current =
            self.current_idx
                .ok_or_else(|| CuError::from("Cannot step before any jump"))? as i32;
        let target = current + delta;
        if target < 0 || target as usize >= self.recovery.len {
            return Err(CuError::from("Step would move outside log bounds"));
        }
        self.goto_index(target as usize)
    }

    /// Access the copperlist at the current cursor, if any (cloned).
    pub fn current_cl(&mut self) -> CuResult<Option<Arc<crate::copperlist::CopperList<P>>>> {
        match self.current_idx {
            Some(idx) => Ok(Some(self.copperlist_at(idx)?.0)),
            None => Ok(None),
        }
    }

    /// Access a copperlist by absolute index in the log (cloned).
    pub fn cl_at(&mut self, idx: usize) -> CuResult<Option<Arc<crate::copperlist::CopperList<P>>>> {
        if idx >= self.recovery.len {
            return Ok(None);
        }
        Ok(Some(self.copperlist_at(idx)?.0))
    }

    /// Total number of copperlists indexed in this session.
    pub fn total_entries(&self) -> usize {
        self.recovery.len
    }

    /// The nearest keyframe (<= target CL), if any.
    pub fn nearest_keyframe_culistid(&self, target_culistid: u64) -> Option<u64> {
        nearest_replay_keyframe(&self.recovery.keyframes, target_culistid).map(|kf| kf.culistid)
    }

    /// Whether the log contains an exact keyframe for this copperlist id.
    pub fn is_keyframe_culistid(&self, target_culistid: u64) -> bool {
        self.recovery
            .keyframes
            .iter()
            .any(|kf| kf.culistid == target_culistid)
    }

    /// Returns section-cache statistics for this session.
    pub fn section_cache_stats(&self) -> SectionCacheStats {
        SectionCacheStats {
            cap: self.cache_cap,
            entries: self.cache.len(),
            hits: self.cache_hits,
            misses: self.cache_misses,
            evictions: self.cache_evictions,
        }
    }

    /// Current absolute cursor index, if initialized.
    pub fn current_index(&self) -> Option<usize> {
        self.current_idx
    }

    /// Borrow the underlying application for inspection (e.g., task state asserts).
    pub fn with_app<R>(&mut self, f: impl FnOnce(&mut App) -> R) -> R {
        f(&mut self.app)
    }
}

impl<App, P, CB, TF, S, L> CuDebugSession<App, P, CB, TF, S, L>
where
    App: CuSimApplication<S, L> + ReflectTaskIntrospection,
    L: UnifiedLogWrite<S> + 'static,
    S: SectionStorage,
    P: CopperListTuple,
    CB: for<'a> Fn(
        &'a crate::copperlist::CopperList<P>,
        RobotClock,
        RobotClockMock,
    ) -> Box<dyn for<'z> FnMut(App::Step<'z>) -> SimOverride + 'a>,
    TF: Fn(&crate::copperlist::CopperList<P>) -> Option<CuTime> + Clone,
{
    /// Returns a reflected view of the current task instance by task id.
    pub fn reflected_task(&self, task_id: &str) -> CuResult<&dyn crate::reflect::Reflect> {
        self.app
            .reflect_task(task_id)
            .ok_or_else(|| CuError::from(format!("Task '{task_id}' was not found.")))
    }

    /// Mutable reflected task view by task id.
    pub fn reflected_task_mut(
        &mut self,
        task_id: &str,
    ) -> CuResult<&mut dyn crate::reflect::Reflect> {
        self.app
            .reflect_task_mut(task_id)
            .ok_or_else(|| CuError::from(format!("Task '{task_id}' was not found.")))
    }

    /// Borrows the current typed debug-state view for one task.
    pub fn with_debug_state<R>(
        &self,
        task_id: &str,
        f: impl FnOnce(&dyn crate::reflect::Reflect) -> R,
    ) -> CuResult<R> {
        self.app
            .with_debug_state(task_id, f)
            .ok_or_else(|| CuError::from(format!("Task '{task_id}' was not found.")))
    }

    /// Dumps the reflected runtime state of one task.
    pub fn dump_reflected_task(&self, task_id: &str) -> CuResult<String> {
        let task = self.reflected_task(task_id)?;
        #[cfg(not(feature = "reflect"))]
        {
            let _ = task;
            Err(CuError::from(
                "Task introspection is disabled. Rebuild with the `reflect` feature.",
            ))
        }

        #[cfg(feature = "reflect")]
        {
            Ok(format!("{task:#?}"))
        }
    }

    /// Dumps reflected schemas registered by this application.
    pub fn dump_reflected_task_schemas(&self) -> String {
        #[cfg(feature = "reflect")]
        let mut registry = TypeRegistry::default();
        #[cfg(not(feature = "reflect"))]
        let mut registry = TypeRegistry;
        <App as ReflectTaskIntrospection>::register_reflect_types(&mut registry);
        dump_type_registry_schema(&registry)
    }
}
/// Decode all copperlists contained in a single unified-log section.
#[allow(clippy::type_complexity)]
pub(crate) fn decode_copperlists<
    P: CopperListTuple,
    TF: Fn(&crate::copperlist::CopperList<P>) -> Option<CuTime>,
>(
    section: &[u8],
    time_of: &TF,
) -> CuResult<(
    Vec<Arc<crate::copperlist::CopperList<P>>>,
    Vec<Option<CuTime>>,
)> {
    let mut cursor = std::io::Cursor::new(section);
    let mut entries = Vec::new();
    let mut timestamps = Vec::new();
    loop {
        match decode_from_std_read::<crate::copperlist::CopperList<P>, _, _>(
            &mut cursor,
            standard(),
        ) {
            Ok(cl) => {
                timestamps.push(time_of(&cl));
                entries.push(Arc::new(cl));
            }
            Err(DecodeError::UnexpectedEnd { .. }) => break,
            Err(DecodeError::Io { inner, .. }) if inner.kind() == io::ErrorKind::UnexpectedEof => {
                break;
            }
            Err(e) => {
                return Err(CuError::new_with_cause(
                    "Failed to decode CopperList section",
                    e,
                ));
            }
        }
    }
    Ok((entries, timestamps))
}

// The serialized list is its ID followed by the dataset. Generated batch
// decoders refill one scratch list without copying its unused capacity.
fn visit_index_entries<P: CopperListTuple>(
    section: &[u8],
    mut visit: impl FnMut(&crate::copperlist::CopperList<P>),
) -> Result<(), DecodeError> {
    use crate::copperlist::{CopperList, CopperListState};
    use bincode::Decode;
    use bincode::de::{DecoderImpl, read::SliceReader};

    if let Some(refill) = P::index_decoder() {
        let mut decoder = DecoderImpl::new(SliceReader::new(section), standard(), ());
        let mut cl = CopperList::<P>::default();
        cl.change_state(CopperListState::BeingSerialized);
        loop {
            cl.id = u64::decode(&mut decoder)?;
            refill(&mut cl.msgs, &mut decoder)?;
            visit(&cl);
        }
    }
    let mut cursor = std::io::Cursor::new(section);
    loop {
        visit(&decode_from_std_read(&mut cursor, standard())?);
    }
}

/// Scan a copperlist section for metadata only.
#[allow(clippy::type_complexity)]
fn scan_copperlist_section<
    P: CopperListTuple,
    TF: FnMut(&crate::copperlist::CopperList<P>) -> Option<CuTime>,
>(
    section: &[u8],
    time_of: &mut TF,
    recovery: &mut ReplayRecovery,
) -> CuResult<(usize, u64, u64, Option<CuTime>, Option<CuTime>)> {
    let mut count = 0usize;
    let mut first_id = None;
    let mut last_id = None;
    let mut first_ts = None;
    let mut last_ts = None;
    let mut missing_time = false;
    let result = visit_index_entries::<P>(section, |cl| {
        recovery.record(cl.id);
        let ts = time_of(cl);
        if ts.is_none() && !missing_time {
            missing_time = true;
            eprintln!(
                "CuDebug index warning: missing timestamp on culistid {}; time-based seek may be less accurate",
                cl.id
            );
        }
        if first_id.is_none() {
            first_id = Some(cl.id);
            first_ts = ts;
        }
        // Recover first_ts if the first entry lacked a timestamp but a later one has it.
        if first_ts.is_none() {
            first_ts = ts;
        }
        last_id = Some(cl.id);
        last_ts = ts.or(last_ts);
        count += 1;
    });
    match result {
        Ok(()) | Err(DecodeError::UnexpectedEnd { .. }) => {}
        Err(DecodeError::Io { inner, .. }) if inner.kind() == io::ErrorKind::UnexpectedEof => {}
        Err(e) => {
            return Err(CuError::new_with_cause(
                "Failed to scan copperlist section",
                e,
            ));
        }
    }
    let first_id = first_id.ok_or_else(|| CuError::from("Empty copperlist section"))?;
    let last_id = last_id.unwrap_or(first_id);
    Ok((count, first_id, last_id, first_ts, last_ts))
}

/// Build a reusable read-only unified logger for this session.
pub(crate) fn build_read_logger(log_base: &Path) -> CuResult<UnifiedLoggerRead> {
    let logger = UnifiedLoggerBuilder::new()
        .file_base_name(log_base)
        .build()
        .map_err(|e| CuError::new_with_cause("Failed to open unified log", e))?;
    let UnifiedLogger::Read(dl) = logger else {
        return Err(CuError::from("Expected read-only unified logger"));
    };
    Ok(dl)
}

/// Read a specific section at a given position from disk using an existing handle.
pub(crate) fn read_section_at(
    log_reader: &mut UnifiedLoggerRead,
    pos: LogPosition,
) -> CuResult<(SectionHeader, Cow<'_, [u8]>)> {
    log_reader.seek(pos)?;
    log_reader.read_section_view()
}

/// Build a section-level index in one pass (copperlists + keyframes).
pub(crate) fn index_log<P, TF>(
    log_base: &Path,
    time_of: TF,
) -> CuResult<(Vec<SectionIndexEntry>, ReplayRecovery)>
where
    P: CopperListTuple,
    TF: FnMut(&crate::copperlist::CopperList<P>) -> Option<CuTime>,
{
    index_log_with_progress(log_base, time_of, RunSelection::All, |_| {})
}

/// Which recorded run of a unified log to index.
#[derive(Debug, Clone, Copy)]
pub(crate) enum RunSelection {
    /// Index every section regardless of run (no run scoping).
    All,
    /// Zero-based index of a recorded run. `None` is only valid for single-run logs.
    Index(Option<usize>),
}

/// Run indices follow first section appearance, as in cu29-logreader list-runs.
#[derive(Debug, Default, serde::Serialize)]
pub(crate) struct RecordedRun {
    pub index: usize,
    pub run_id: u64,
    pub mission_index: u32,
    pub mission: Option<String>,
    pub copperlist_bytes: u64,
    pub keyframe_bytes: u64,
    pub started_at_ns: Option<u64>,
    pub stopped_at_ns: Option<u64>,
    pub duration_ns: Option<u64>,
}

pub(crate) struct LogInventory {
    closed: bool,
    layout: Vec<(LogPosition, UnifiedLogType, u64)>,
    total_bytes: u64,
    pub runs: Vec<RecordedRun>,
}

impl LogInventory {
    pub fn read(path: &Path, include_times: bool) -> CuResult<Self> {
        let mut reader = build_read_logger(path)?;
        let mut metadata = reader.application_metadata()?;
        let mut total_bytes = 0u64;
        let mut runs = Vec::<RecordedRun>::new();
        let mut closed = true;
        let mut layout = Vec::new();
        let mut remaining = reader.raw_main_header().sections_end / 512 + 1;
        loop {
            remaining = remaining
                .checked_sub(1)
                .ok_or_else(|| CuError::from("Cyclic section links"))?;
            let position = reader.position();
            let header = reader.raw_skip_section()?;
            closed &= !header.is_open;
            if matches!(
                header.entry_type,
                UnifiedLogType::CopperList | UnifiedLogType::FrozenTasks
            ) {
                layout.push((position, header.entry_type, header.context.run_id));
            }
            total_bytes = total_bytes.saturating_add(header.used as u64);
            match header.entry_type {
                UnifiedLogType::LastEntry => break,
                UnifiedLogType::ApplicationMetadata => {
                    if !header.is_open {
                        metadata = Some(reader.application_metadata_at(position.0)?);
                    }
                    continue;
                }
                UnifiedLogType::ValueDecodeCatalog => continue,
                _ => {}
            }
            let context = header.context;
            let index = runs
                .iter()
                .position(|r| r.run_id == context.run_id)
                .unwrap_or(runs.len());
            if index == runs.len() {
                runs.push(RecordedRun {
                    index,
                    run_id: context.run_id,
                    mission_index: context.mission_index,
                    mission: metadata
                        .as_ref()
                        .and_then(|m| m.missions.get(context.mission_index as usize))
                        .cloned(),
                    copperlist_bytes: 0,
                    keyframe_bytes: 0,
                    started_at_ns: None,
                    stopped_at_ns: None,
                    duration_ns: None,
                });
            }
            let run = &mut runs[index];
            if context.run_id != 0 && run.mission_index != context.mission_index {
                return Err("Run contains inconsistent mission identities".into());
            }
            match header.entry_type {
                UnifiedLogType::RuntimeLifecycle if include_times => {
                    use crate::curuntime::{RuntimeLifecycleEvent, RuntimeLifecycleRecord};
                    reader.seek(position)?;
                    let (_, data) = reader.raw_read_section()?;
                    let mut bytes = data.as_slice();
                    while !bytes.is_empty() {
                        let (record, used) =
                            bincode::decode_from_slice::<RuntimeLifecycleRecord, _>(
                                bytes,
                                standard(),
                            )
                            .map_err(|e| {
                                CuError::new_with_cause("Invalid runtime lifecycle record", e)
                            })?;
                        match record.event {
                            RuntimeLifecycleEvent::MissionStarted => {
                                run.started_at_ns.get_or_insert(record.timestamp.as_nanos());
                            }
                            RuntimeLifecycleEvent::MissionStopped { .. } => {
                                run.stopped_at_ns = Some(record.timestamp.as_nanos());
                            }
                            _ => {}
                        }
                        bytes = &bytes[used..];
                    }
                    run.duration_ns = run
                        .started_at_ns
                        .zip(run.stopped_at_ns)
                        .and_then(|(start, end)| end.checked_sub(start));
                }
                UnifiedLogType::CopperList => run.copperlist_bytes += u64::from(header.used),
                UnifiedLogType::FrozenTasks => run.keyframe_bytes += u64::from(header.used),
                _ => {}
            }
        }
        Ok(Self {
            total_bytes,
            runs,
            closed,
            layout,
        })
    }

    pub fn plan(mut self, selection: RunSelection) -> CuResult<LogIndexPlan> {
        let run_id = match selection {
            RunSelection::All => None,
            RunSelection::Index(None) if self.runs.is_empty() => None,
            RunSelection::Index(None) if self.runs.len() > 1 => {
                return Err(CuError::from(format!(
                    "Log contains {} recorded runs; select one with a run index",
                    self.runs.len()
                )));
            }
            RunSelection::Index(requested) => {
                let index = requested.unwrap_or(0);
                Some(
                    self.runs
                        .get(index)
                        .ok_or_else(|| {
                            CuError::from(format!(
                                "Recorded run {index} does not exist; the log has {} run(s)",
                                self.runs.len()
                            ))
                        })?
                        .run_id,
                )
            }
        };
        self.layout
            .retain(|(_, _, id)| run_id.is_none_or(|run| *id == run));
        Ok(LogIndexPlan {
            create_index: false,
            multiple_runs: self.runs.len() > 1,
            closed: self.closed,
            layout: self.layout,
            total_bytes: self.total_bytes,
            run_id,
        })
    }
}

/// Index a log, optionally scoped to one recorded run.
fn index_log_with_progress<P, TF, PF>(
    log_base: &Path,
    time_of: TF,
    selection: RunSelection,
    progress: PF,
) -> CuResult<(Vec<SectionIndexEntry>, ReplayRecovery)>
where
    P: CopperListTuple,
    TF: FnMut(&crate::copperlist::CopperList<P>) -> Option<CuTime>,
    PF: FnMut(LogIndexProgress),
{
    let plan = plan_log_index(log_base, selection)?;
    index_planned_log(log_base, time_of, plan, progress)
}

fn index_with_cache<P, TF, PF>(
    log_base: &Path,
    time_of: TF,
    plan: LogIndexPlan,
    mut progress: PF,
    create: bool,
) -> CuResult<(Vec<SectionIndexEntry>, ReplayRecovery)>
where
    P: CopperListTuple,
    TF: FnMut(&crate::copperlist::CopperList<P>) -> Option<CuTime>,
    PF: FnMut(LogIndexProgress),
{
    if let Some(cache) = sidecar::Sidecar::new::<P>(log_base, &plan) {
        if let Some((index, _)) = cache.load(log_base, &plan) {
            plan.report_cached(index.ids.len(), &mut progress);
            return Ok((index.sections, index.recovery));
        }
        if create {
            let index = sidecar::scan::<P>(log_base, plan, |_, _| {}, &mut progress)?;
            let _ = cache.save(log_base, &index, &[]);
            return Ok((index.sections, index.recovery));
        }
    }
    index_planned_log(log_base, time_of, plan, progress)
}

impl LogIndexPlan {
    pub(crate) fn report_cached(
        &self,
        indexed_entries: usize,
        progress: &mut dyn FnMut(LogIndexProgress),
    ) {
        progress(LogIndexProgress {
            scanned_bytes: self.total_bytes,
            total_bytes: self.total_bytes,
            indexed_entries,
        });
    }
}

pub(crate) struct LogIndexPlan {
    pub(crate) create_index: bool,
    pub(crate) total_bytes: u64,
    pub(crate) run_id: Option<u64>,
    multiple_runs: bool,
    closed: bool,
    // Positions are always taken from the log, even on a cache hit.
    layout: Vec<(LogPosition, UnifiedLogType, u64)>,
}

/// Read section headers once so a group can report a single byte total before decoding.
pub(crate) fn plan_log_index(log_base: &Path, selection: RunSelection) -> CuResult<LogIndexPlan> {
    LogInventory::read(log_base, false)?.plan(selection)
}

pub(crate) fn index_planned_log<P, TF, PF>(
    log_base: &Path,
    mut time_of: TF,
    plan: LogIndexPlan,
    mut progress: PF,
) -> CuResult<(Vec<SectionIndexEntry>, ReplayRecovery)>
where
    P: CopperListTuple,
    TF: FnMut(&crate::copperlist::CopperList<P>) -> Option<CuTime>,
    PF: FnMut(LogIndexProgress),
{
    let LogIndexPlan {
        total_bytes,
        run_id,
        ..
    } = plan;
    let logger = UnifiedLoggerBuilder::new()
        .file_base_name(log_base)
        .build()
        .map_err(|e| CuError::new_with_cause("Failed to open unified log", e))?;
    let UnifiedLogger::Read(mut dl) = logger else {
        return Err(CuError::from("Expected read-only unified logger"));
    };

    let mut sections = Vec::new();
    let mut recovery = ReplayRecovery::default();
    let mut scanned_bytes = 0u64;
    progress(LogIndexProgress {
        scanned_bytes,
        total_bytes,
        indexed_entries: recovery.len,
    });

    loop {
        let pos = dl.position();
        let (header, data) = dl.read_section_view()?;
        if header.entry_type == UnifiedLogType::LastEntry {
            break;
        }

        let in_selected_run = run_id.is_none_or(|id| header.context.run_id == id);
        match header.entry_type {
            UnifiedLogType::CopperList if in_selected_run => {
                let (len, first_id, last_id, first_ts, last_ts) =
                    scan_copperlist_section::<P, _>(&data, &mut time_of, &mut recovery)?;
                if len > 0 {
                    sections.push(SectionIndexEntry {
                        pos,
                        start_idx: recovery.len - len,
                        len,
                        first_id,
                        last_id,
                        first_ts,
                        last_ts,
                    });
                }
            }
            UnifiedLogType::FrozenTasks if in_selected_run => {
                read_keyframes(&data, &mut recovery)?;
            }
            _ => {
                // ignore other sections
            }
        }
        scanned_bytes = scanned_bytes.saturating_add(header.used as u64);
        progress(LogIndexProgress {
            scanned_bytes,
            total_bytes,
            indexed_entries: recovery.len,
        });
    }

    recovery.keyframes.sort_by_key(|frame| frame.culistid);
    Ok((sections, recovery))
}

fn read_keyframes(data: &[u8], recovery: &mut ReplayRecovery) -> CuResult<()> {
    // Read all keyframes in this section
    let mut cursor = std::io::Cursor::new(data);
    loop {
        match decode_from_std_read::<KeyFrame, _, _>(&mut cursor, standard()) {
            Ok(kf) => recovery.keyframes.push(Arc::new(kf)),
            Err(DecodeError::UnexpectedEnd { .. }) => break,
            Err(DecodeError::Io { inner, .. }) if inner.kind() == io::ErrorKind::UnexpectedEof => {
                break;
            }
            Err(e) => {
                return Err(CuError::new_with_cause(
                    "Failed to decode keyframe section",
                    e,
                ));
            }
        }
    }
    Ok(())
}

/// One entry per continuous stretch of recorded history, including a retained
/// suffix whose first CopperList may be well past zero.
#[derive(Default)]
pub(crate) struct ReplayRecovery {
    spans: Vec<(usize, u64)>,
    pub(crate) len: usize,
    keyframes: Vec<Arc<KeyFrame>>,
}

pub(crate) struct ReplayPlan {
    pub(crate) start: usize,
    pub(crate) end: usize,
    target_id: u64,
    pub(crate) keyframe: Option<Arc<KeyFrame>>,
}

impl ReplayPlan {
    pub(crate) fn validate(&self, index: usize, actual: u64) -> CuResult<Option<&KeyFrame>> {
        let restored = self.keyframe.as_deref().filter(|_| index == self.start);
        crate::continuity::validate_replay_continuity(
            self.target_id - (self.end - index) as u64,
            actual,
            restored.map(|frame| frame.culistid),
        )?;
        Ok(restored)
    }
}

impl ReplayRecovery {
    fn record(&mut self, id: u64) {
        if !self
            .spans
            .last()
            .is_some_and(|&(index, first)| first.checked_add((self.len - index) as u64) == Some(id))
        {
            self.spans.push((self.len, id));
        }
        self.len += 1;
    }

    /// Select a boundary in the target's own continuous history before touching
    /// task state or clocks. A started app without a cursor cannot start fresh.
    pub(crate) fn plan(
        &self,
        target: usize,
        current: Option<usize>,
        started: bool,
    ) -> CuResult<ReplayPlan> {
        if target >= self.len {
            return Err("Replay target is outside the log".into());
        }
        let end = self.spans.partition_point(|&(index, _)| index <= target);
        let (begin, first) = self.spans[end - 1];
        let id = first + (target - begin) as u64;
        let cached = current.filter(|index| (begin..=target).contains(index));
        if let Some(frame) = nearest_replay_keyframe(&self.keyframes, id)
            && frame.culistid >= first
        {
            let start = begin + (frame.culistid - first) as usize;
            if cached.is_none_or(|index| index < start) {
                return Ok(ReplayPlan {
                    end: target,
                    target_id: id,
                    start,
                    keyframe: Some(frame.clone()),
                });
            }
        }
        if let Some(index) = cached {
            return Ok(ReplayPlan {
                end: target,
                target_id: id,
                start: index + 1,
                keyframe: None,
            });
        }
        if begin != 0 || first != 0 {
            return Err("Replay cannot cross an unhealed CopperList gap without a keyframe".into());
        }
        if started {
            return Err("Replay from CL 0 requires a fresh application or a keyframe".into());
        }
        Ok(ReplayPlan {
            end: target,
            target_id: id,
            start: 0,
            keyframe: None,
        })
    }
}

fn nearest_replay_keyframe(
    keyframes: &[Arc<KeyFrame>],
    target_culistid: u64,
) -> Option<&Arc<KeyFrame>> {
    let end = keyframes.partition_point(|frame| frame.culistid <= target_culistid);
    keyframes[..end].last()
}

// Keep the callback factory output generic to avoid a nightly borrow-checker ICE
// when normalizing the higher-ranked Step projection inside a boxed callback.
fn build_replay_callback<'a, P, CB, Callback>(
    build_callback: &CB,
    entry: &'a crate::copperlist::CopperList<P>,
    clock: RobotClock,
    clock_mock: RobotClockMock,
) -> Callback
where
    P: CopperListTuple,
    CB: Fn(&'a crate::copperlist::CopperList<P>, RobotClock, RobotClockMock) -> Callback,
{
    build_callback(entry, clock, clock_mock)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn keyframe(culistid: u64) -> Arc<KeyFrame> {
        Arc::new(KeyFrame::from_serialized(
            culistid,
            CuTime::from_nanos(culistid),
            Vec::new(),
        ))
    }

    #[derive(
        bincode::Encode, bincode::Decode, serde::Serialize, Default, Debug, Clone, PartialEq,
    )]
    struct RunTestList(u32);

    impl cu29_traits::ErasedCuStampedDataSet for RunTestList {
        fn cumsgs(&self) -> Vec<&dyn cu29_traits::ErasedCuStampedData> {
            Vec::new()
        }
    }

    impl cu29_traits::MatchingTasks for RunTestList {
        fn get_all_task_ids() -> &'static [&'static str] {
            &[]
        }

        fn get_output_specs() -> &'static [cu29_traits::TaskOutputSpec] {
            &[]
        }
    }

    /// Write two runs into one log. Each run restarts CopperList ids at 0 and has its own
    /// keyframe, and run `n` carries payloads `100 * (n + 1) + id`.
    fn two_run_log(dir: &Path) -> std::path::PathBuf {
        use crate::curuntime::{RuntimeLifecycleEvent, RuntimeLifecycleRecord, RuntimeStopReason};
        use cu29_traits::WriteStream;
        use cu29_unifiedlog::{ApplicationMetadata, stream_write_context};
        use std::sync::Mutex;

        let base = dir.join("two_runs.copper");
        let UnifiedLogger::Write(mut logger) = UnifiedLoggerBuilder::new()
            .file_base_name(&base)
            .preallocated_size(64 * 1024)
            .write(true)
            .create(true)
            .build()
            .unwrap()
        else {
            unreachable!()
        };
        logger
            .seal_metadata(
                &ApplicationMetadata {
                    app_type: "App".into(),
                    app_name: "test".into(),
                    app_version: "1".into(),
                    git_commit: None,
                    git_dirty: None,
                    subsystem_id: None,
                    subsystem_code: 0,
                    effective_config_ron: "(tasks:[])".into(),
                    missions: vec!["alpha".into(), "beta".into()],
                },
                None::<&u8>,
            )
            .unwrap();
        let contexts = [
            logger.construction_context(1, 0).unwrap(),
            logger.construction_context(2, 1).unwrap(),
        ];
        let logger = Arc::new(Mutex::new(logger));
        for (run, context) in contexts.into_iter().enumerate() {
            let mut lifecycle = stream_write_context::<
                RuntimeLifecycleRecord,
                cu29_unifiedlog::memmap::MmapSectionStorage,
            >(
                logger.clone(),
                UnifiedLogType::RuntimeLifecycle,
                4096,
                context,
            )
            .unwrap();
            lifecycle
                .log(&RuntimeLifecycleRecord {
                    timestamp: CuTime::from_nanos(10 + run as u64),
                    event: RuntimeLifecycleEvent::MissionStarted,
                })
                .unwrap();
            if run == 0 {
                lifecycle
                    .log(&RuntimeLifecycleRecord {
                        timestamp: CuTime::from_nanos(35),
                        event: RuntimeLifecycleEvent::MissionStopped {
                            reason: RuntimeStopReason::Completed,
                        },
                    })
                    .unwrap();
            }
            let mut copperlists =
                stream_write_context::<
                    crate::copperlist::CopperList<RunTestList>,
                    cu29_unifiedlog::memmap::MmapSectionStorage,
                >(logger.clone(), UnifiedLogType::CopperList, 4096, context)
                .unwrap();
            for id in 0..3u64 {
                let payload = RunTestList(100 * (run as u32 + 1) + id as u32);
                copperlists
                    .log(&crate::copperlist::CopperList::new(id, payload))
                    .unwrap();
            }
            let mut keyframes = stream_write_context::<
                KeyFrame,
                cu29_unifiedlog::memmap::MmapSectionStorage,
            >(
                logger.clone(), UnifiedLogType::FrozenTasks, 4096, context
            )
            .unwrap();
            keyframes
                .log(&KeyFrame::from_serialized(
                    0,
                    CuTime::from_nanos(run as u64),
                    vec![run as u8],
                ))
                .unwrap();
        }
        drop(logger);
        base
    }

    #[test]
    fn run_inventory_preserves_order_and_missing_lifecycle_boundaries() {
        let dir = tempfile::tempdir().unwrap();
        let path = two_run_log(dir.path());
        let inventory = LogInventory::read(&path, true).unwrap();
        let runs = &inventory.runs;
        assert_eq!(runs.len(), 2);
        assert_eq!(runs[0].mission.as_deref(), Some("alpha"));
        assert_eq!(runs[0].started_at_ns, Some(10));
        assert_eq!(runs[0].stopped_at_ns, Some(35));
        assert_eq!(runs[0].duration_ns, Some(25));
        assert_eq!(runs[1].mission.as_deref(), Some("beta"));
        assert_eq!(runs[1].started_at_ns, Some(11));
        assert_eq!(runs[1].duration_ns, None);
        let mut source = cu29_unifiedlog::UnifiedLoggerIOReader::for_run(
            build_read_logger(&path).unwrap(),
            UnifiedLogType::FrozenTasks,
            runs[1].run_id,
        );
        let frame: KeyFrame = decode_from_std_read(&mut source, standard()).unwrap();
        assert_eq!(frame.timestamp, CuTime::from_nanos(1));
        assert_eq!(std::io::Read::read(&mut source, &mut [0]).unwrap(), 0);
        assert!(
            runs.iter()
                .all(|run| run.copperlist_bytes > 0 && run.keyframe_bytes > 0)
        );
    }

    #[test]
    fn sidecars_are_scoped_to_a_run_and_recover_keyframes() {
        use std::fs;
        let dir = tempfile::tempdir().unwrap();
        let base = two_run_log(dir.path());
        assert!(build_replay_index::<RunTestList>(&base, None).is_err());
        let first = build_replay_index::<RunTestList>(&base, Some(0)).unwrap();
        let second = build_replay_index::<RunTestList>(&base, Some(1)).unwrap();
        assert_ne!(first, second);
        let plan = plan_log_index(&base, RunSelection::Index(Some(1))).unwrap();
        let cache = sidecar::Sidecar::new::<RunTestList>(&base, &plan).unwrap();
        let load = || cache.load(&base, &plan);
        let (index, _) = load().unwrap();
        assert_eq!(index.ids, [0, 1, 2]);
        assert_eq!(index.times, [None; 3]);
        assert_eq!(index.recovery.keyframes[0].serialized_tasks, [1]);
        assert_eq!(index.recovery.spans, [(0, 0)]);
        assert_eq!(index.sections[0].len, 3);
        fs::copy(&first, &second).unwrap();
        assert!(load().is_none());
        build_replay_index::<RunTestList>(&base, Some(1)).unwrap();
        let mut bytes = fs::read(&second).unwrap();
        *bytes.last_mut().unwrap() ^= 1;
        fs::write(&second, &bytes).unwrap();
        assert!(load().is_none());
        fs::write(&second, &bytes[..24]).unwrap();
        assert!(load().is_none());
        build_replay_index::<RunTestList>(&base, Some(1)).unwrap();
        assert!(load().is_some());
        let slab = cu29_unifiedlog::memmap::slab_path(&base, 0).unwrap();
        let file = fs::OpenOptions::new().write(true).open(slab).unwrap();
        file.set_modified(std::time::UNIX_EPOCH).unwrap();
        let stale = sidecar::Sidecar::new::<RunTestList>(&base, &plan).unwrap();
        assert!(stale.load(&base, &plan).is_none());
    }

    #[test]
    fn index_scopes_copperlists_and_keyframes_to_the_selected_run() {
        let dir = tempfile::tempdir().unwrap();
        let base = two_run_log(dir.path());
        let time_of = |_: &crate::copperlist::CopperList<RunTestList>| None;

        for run in 0..2usize {
            let (sections, recovery) = index_log_with_progress::<RunTestList, _, _>(
                &base,
                &time_of,
                RunSelection::Index(Some(run)),
                |_| {},
            )
            .unwrap();
            assert_eq!(recovery.len, 3, "run {run} CopperList count");
            assert_eq!(sections.iter().map(|s| s.len).sum::<usize>(), 3);
            assert!(sections.iter().all(|s| s.first_id == 0 && s.last_id == 2));
            assert_eq!(recovery.keyframes.len(), 1, "run {run} keyframes");
            assert_eq!(recovery.keyframes[0].culistid, 0);
            assert_eq!(
                recovery.keyframes[0].timestamp,
                CuTime::from_nanos(run as u64)
            );
        }

        // Without scoping, both runs are merged into one index (the old behavior).
        let (_, recovery) = index_log_with_progress::<RunTestList, _, _>(
            &base,
            &time_of,
            RunSelection::All,
            |_| {},
        )
        .unwrap();
        assert_eq!(recovery.len, 6);
        assert_eq!(recovery.keyframes.len(), 2);
    }

    #[test]
    fn index_requires_a_run_selection_when_the_log_has_several_runs() {
        let dir = tempfile::tempdir().unwrap();
        let base = two_run_log(dir.path());
        let time_of = |_: &crate::copperlist::CopperList<RunTestList>| None;

        let error = index_log_with_progress::<RunTestList, _, _>(
            &base,
            &time_of,
            RunSelection::Index(None),
            |_| {},
        )
        .err()
        .expect("selection error")
        .to_string();
        assert!(error.contains("2 recorded runs"), "{error}");

        let error = index_log_with_progress::<RunTestList, _, _>(
            &base,
            &time_of,
            RunSelection::Index(Some(2)),
            |_| {},
        )
        .err()
        .expect("selection error")
        .to_string();
        assert!(error.contains("Recorded run 2 does not exist"), "{error}");
    }

    #[test]
    fn truncated_tail_only_indexes_complete_copperlists() {
        let mut recovery = ReplayRecovery::default();
        let mut bytes = Vec::new();
        for id in 0..3 {
            let cl = crate::copperlist::CopperList::new(id, RunTestList(42));
            bytes.extend(bincode::encode_to_vec(cl, standard()).unwrap());
        }
        bytes.pop();
        scan_copperlist_section::<RunTestList, _>(
            &bytes,
            &mut |cl| Some(CuTime::from_nanos(cl.id)),
            &mut recovery,
        )
        .unwrap();
        assert_eq!(recovery.len, 2);
        assert_eq!(recovery.plan(1, None, false).unwrap().start, 0);
        assert!(recovery.plan(2, None, false).is_err());
    }

    #[test]
    fn replay_keyframe_selects_nearest_keyframe_at_or_before_target() {
        let keyframes = [keyframe(0), keyframe(100), keyframe(500)];

        let keyframe = nearest_replay_keyframe(&keyframes, 533).expect("replay keyframe");

        assert_eq!(keyframe.culistid, 500);
    }

    #[test]
    fn replay_keyframe_uses_nearest_available_nonzero_keyframe() {
        let keyframes = [keyframe(100), keyframe(500), keyframe(900)];

        let keyframe = nearest_replay_keyframe(&keyframes, 533).expect("replay keyframe");

        assert_eq!(keyframe.culistid, 500);
        assert!(nearest_replay_keyframe(&keyframes, 99).is_none());
    }
}
