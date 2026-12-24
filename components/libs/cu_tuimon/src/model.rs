use compact_str::{CompactString, ToCompactString};
use cu29::clock::CuDuration;
use cu29::cutask::CuMsgMetadata;
use cu29::monitoring::{
    ComponentId, CopperListInfo, CopperListIoStats, CopperListView, CuDurationStatistics,
    CuLoopTick, CuMonitoringMetadata, MonitorComponentMetadata, MonitorTopology,
};
use cu29::prelude::{CuCompactString, CuTime, pools_statistics};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, OnceLock};

#[cfg(feature = "log_pane")]
use crate::log_pane::StyledLine;
#[cfg(feature = "log_pane")]
use std::collections::VecDeque;

#[cfg(native)]
use std::time::{Duration, Instant};
#[cfg(browser)]
use web_time::{Duration, Instant};

const COPPERLIST_RATE_WINDOW: Duration = Duration::from_secs(1);
/// How long the overrun badge keeps flashing after the last overrun.
const OVERRUN_FLASH_HOLD: Duration = Duration::from_secs(2);
const OVERRUN_FLASH_HALF_PERIOD: Duration = Duration::from_millis(250);

#[cfg(feature = "log_pane")]
const DEFAULT_LOG_CAPACITY: usize = 1_024;

#[derive(Clone)]
pub struct MonitorModel {
    pub(crate) inner: Arc<MonitorModelInner>,
    pub(crate) log_io: Option<cu29::prelude::io_stats::LogIoMonitor>,
    pub(crate) streams: Option<Arc<[cu29::monitoring::LogStreamMonitor]>>,
}

pub(crate) struct MonitorModelInner {
    clock: OnceLock<cu29::clock::RobotClock>,
    pub(crate) components: &'static [MonitorComponentMetadata],
    pub(crate) topology: MonitorTopology,
    pub(crate) system_name: CompactString,
    pub(crate) subsystem_name: Option<CompactString>,
    pub(crate) mission_name: CompactString,
    pub(crate) instance_id: u32,
    pub(crate) component_stats: Mutex<ComponentStats>,
    pub(crate) component_statuses: Mutex<Vec<ComponentStatus>>,
    pub(crate) pool_stats: Mutex<Vec<PoolStats>>,
    pub(crate) copperlist_stats: Mutex<CopperListStats>,
    has_loop_ticks: AtomicBool,

    #[cfg(feature = "log_pane")]
    pub(crate) log_lines: Mutex<VecDeque<StyledLine>>,
}

impl MonitorModel {
    /// Attach the clock once for UI sampling; existing model clones see it too.
    /// Subsequent calls retain the first attached clock.
    pub fn with_clock(self, clock: cu29::clock::RobotClock) -> Self {
        self.inner.clock.get_or_init(|| clock);
        self
    }

    pub(crate) fn clock(&self) -> Option<&cu29::clock::RobotClock> {
        self.inner.clock.get()
    }

    /// Attach immutable stream handles once, before cloning the model into a UI thread.
    pub fn with_runtime(mut self, runtime: &cu29::monitoring::CuMonitoringRuntime) -> Self {
        self.log_io = runtime.log_io.clone();
        self.streams = runtime.log_streams();
        self
    }

    pub fn from_metadata(metadata: &CuMonitoringMetadata) -> Self {
        Self::from_parts_with_identity(
            metadata.components(),
            metadata.copperlist_info(),
            metadata.topology().clone(),
            metadata.mission_id(),
            metadata.subsystem_id(),
            metadata.instance_id(),
        )
    }

    pub fn from_parts(
        components: &'static [MonitorComponentMetadata],
        copperlist_info: CopperListInfo,
        topology: MonitorTopology,
    ) -> Self {
        Self::from_parts_with_identity(components, copperlist_info, topology, "default", None, 0)
    }

    fn from_parts_with_identity(
        components: &'static [MonitorComponentMetadata],
        copperlist_info: CopperListInfo,
        topology: MonitorTopology,
        mission_name: &str,
        subsystem_name: Option<&str>,
        instance_id: u32,
    ) -> Self {
        let component_count = components.len();
        let mut copperlist_stats = CopperListStats::new();
        copperlist_stats.set_info(copperlist_info);

        Self {
            log_io: None,
            streams: None,
            inner: Arc::new(MonitorModelInner {
                clock: OnceLock::new(),
                components,
                topology,
                system_name: cached_system_name(),
                subsystem_name: subsystem_name
                    .filter(|name| !name.trim().is_empty())
                    .map(CompactString::from),
                mission_name: CompactString::from(mission_name),
                instance_id,
                component_stats: Mutex::new(ComponentStats::new(
                    component_count,
                    CuDuration::from(Duration::from_secs(5)),
                )),
                component_statuses: Mutex::new(vec![ComponentStatus::default(); component_count]),
                pool_stats: Mutex::new(Vec::new()),
                copperlist_stats: Mutex::new(copperlist_stats),
                has_loop_ticks: AtomicBool::new(false),

                #[cfg(feature = "log_pane")]
                log_lines: Mutex::new(VecDeque::with_capacity(DEFAULT_LOG_CAPACITY)),
            }),
        }
    }

    pub fn components(&self) -> &'static [MonitorComponentMetadata] {
        self.inner.components
    }

    pub fn topology(&self) -> &MonitorTopology {
        &self.inner.topology
    }

    pub fn component_count(&self) -> usize {
        self.inner.components.len()
    }

    pub(crate) fn footer_identity(&self) -> MonitorFooterIdentity {
        MonitorFooterIdentity {
            system_name: self.inner.system_name.clone(),
            subsystem_name: self.inner.subsystem_name.clone(),
            mission_name: self.inner.mission_name.clone(),
            instance_id: self.inner.instance_id,
        }
    }

    pub fn set_copperlist_info(&self, info: CopperListInfo) {
        self.inner.copperlist_stats.lock().unwrap().set_info(info);
    }

    pub fn last_seen_copperlist_id(&self) -> Option<u64> {
        self.inner.copperlist_stats.lock().unwrap().last_seen_clid
    }

    pub fn record_component_latency(&self, component_id: ComponentId, duration: CuDuration) {
        let mut component_stats = self.inner.component_stats.lock().unwrap();
        if let Some(stat) = component_stats.stats.get_mut(component_id.index()) {
            stat.record(duration);
        }
    }

    pub fn record_end_to_end_latency(&self, duration: CuDuration) {
        self.inner
            .component_stats
            .lock()
            .unwrap()
            .end2end
            .record(duration);
    }

    pub fn reset_latency(&self) {
        self.inner.component_stats.lock().unwrap().reset();
    }

    pub fn set_component_status(
        &self,
        component_id: ComponentId,
        status_txt: impl ToCompactString,
    ) {
        if let Some(status) = self
            .inner
            .component_statuses
            .lock()
            .unwrap()
            .get_mut(component_id.index())
        {
            status.status_txt = status_txt.to_compact_string();
        }
    }

    pub fn set_component_error(&self, component_id: ComponentId, error_txt: impl ToCompactString) {
        if let Some(status) = self
            .inner
            .component_statuses
            .lock()
            .unwrap()
            .get_mut(component_id.index())
        {
            status.is_error = true;
            status.error = error_txt.to_compact_string();
        }
    }

    pub fn clear_component_error(&self, component_id: ComponentId) {
        if let Some(status) = self
            .inner
            .component_statuses
            .lock()
            .unwrap()
            .get_mut(component_id.index())
        {
            status.is_error = false;
            status.error.clear();
        }
    }

    pub fn observe_copperlist_io(&self, stats: CopperListIoStats) {
        self.inner.copperlist_stats.lock().unwrap().update_io(stats);
    }

    /// Record a rate limiter tick. Only an overrun takes the lock.
    pub fn observe_loop_tick(&self, tick: CuLoopTick) {
        self.inner.has_loop_ticks.store(true, Ordering::Relaxed);
        if tick.is_overrun() {
            self.inner
                .copperlist_stats
                .lock()
                .unwrap()
                .record_overrun(tick, Instant::now());
        }
    }

    /// Clear the overrun counters, and with them the badge.
    pub fn reset_overruns(&self) {
        self.inner.copperlist_stats.lock().unwrap().reset_overruns();
    }

    /// False if the loop never reported a tick, so that a missing report does
    /// not look like a loop on time.
    pub(crate) fn has_loop_ticks(&self) -> bool {
        self.inner.has_loop_ticks.load(Ordering::Relaxed)
    }

    pub fn update_copperlist_rate(&self, clid: u64) {
        self.inner
            .copperlist_stats
            .lock()
            .unwrap()
            .update_rate(clid);
    }

    pub fn upsert_pool_stat(
        &self,
        id: impl ToCompactString,
        space_left: usize,
        total_size: usize,
        buffer_size: usize,
    ) {
        let id = id.to_compact_string();
        let mut pool_stats = self.inner.pool_stats.lock().unwrap();
        if let Some(existing) = pool_stats.iter_mut().find(|pool| pool.id == id) {
            existing.buffer_size = buffer_size;
            existing.update(space_left, total_size);
        } else {
            pool_stats.push(PoolStats::new(id, space_left, total_size, buffer_size));
        }
    }

    pub fn refresh_pool_stats_from_runtime(&self) {
        let pool_stats_data = pools_statistics();
        for (id, space_left, total_size, buffer_size) in pool_stats_data {
            self.upsert_pool_stat(id.to_string(), space_left, total_size, buffer_size);
        }
    }

    pub fn process_copperlist(&self, copperlist_id: u64, view: CopperListView<'_>) {
        self.inner.component_stats.lock().unwrap().update(view);
        self.update_copperlist_rate(copperlist_id);

        let mut component_statuses = self.inner.component_statuses.lock().unwrap();
        for entry in view.entries() {
            let component_index = entry.component_id.index();
            assert!(
                component_index < component_statuses.len(),
                "cu_tuimon: mapped component index {} out of component_statuses bounds {}",
                component_index,
                component_statuses.len()
            );
            let CuCompactString(status_txt) = &entry.msg.status_txt;
            component_statuses[component_index].status_txt = status_txt.clone();
        }
        drop(component_statuses);

        self.refresh_pool_stats_from_runtime();
    }
}

#[cfg(feature = "log_pane")]
impl MonitorModel {
    pub fn push_log_line(&self, line: StyledLine) {
        if line.text.is_empty() {
            return;
        }

        let mut log_lines = self.inner.log_lines.lock().unwrap();
        log_lines.push_back(line);
        while log_lines.len() > DEFAULT_LOG_CAPACITY {
            log_lines.pop_front();
        }
    }

    pub fn log_lines(&self) -> Vec<StyledLine> {
        self.inner
            .log_lines
            .lock()
            .unwrap()
            .iter()
            .cloned()
            .collect()
    }

    pub fn log_line_count(&self) -> usize {
        self.inner.log_lines.lock().unwrap().len()
    }
}

pub(crate) struct ComponentStats {
    pub(crate) stats: Vec<CuDurationStatistics>,
    pub(crate) end2end: CuDurationStatistics,
}

impl ComponentStats {
    fn new(component_count: usize, max_duration: CuDuration) -> Self {
        let stats = vec![CuDurationStatistics::new(max_duration); component_count];
        Self {
            stats,
            end2end: CuDurationStatistics::new(max_duration),
        }
    }

    fn update(&mut self, view: CopperListView<'_>) {
        for entry in view.entries() {
            let component_index = entry.component_id.index();
            assert!(
                component_index < self.stats.len(),
                "cu_tuimon: mapped component index {} out of stats bounds {}",
                component_index,
                self.stats.len()
            );
            let msg = entry.msg;
            let before = Option::<CuTime>::from(msg.process_time.start);
            let after = Option::<CuTime>::from(msg.process_time.end);
            if let (Some(before), Some(after)) = (before, after)
                && after >= before
            {
                self.stats[component_index].record(after - before);
            }
        }
        self.end2end.record(compute_end_to_end_latency(view.msgs()));
    }

    fn reset(&mut self) {
        for stat in &mut self.stats {
            stat.reset();
        }
        self.end2end.reset();
    }
}

#[derive(Default, Clone)]
pub(crate) struct ComponentStatus {
    pub(crate) is_error: bool,
    pub(crate) status_txt: CompactString,
    pub(crate) error: CompactString,
}

pub(crate) struct PoolStats {
    pub(crate) id: CompactString,
    pub(crate) space_left: usize,
    pub(crate) total_size: usize,
    pub(crate) buffer_size: usize,
    pub(crate) handles_in_use: usize,
    pub(crate) handles_per_second: usize,
    last_update: Instant,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub(crate) struct MonitorFooterIdentity {
    pub(crate) system_name: CompactString,
    pub(crate) subsystem_name: Option<CompactString>,
    pub(crate) mission_name: CompactString,
    pub(crate) instance_id: u32,
}

#[cfg(native)]
fn cached_system_name() -> CompactString {
    hostname::get()
        .ok()
        .and_then(|hostname| hostname.into_string().ok())
        .map(|hostname| hostname.trim().to_string())
        .filter(|hostname| !hostname.is_empty())
        .map(CompactString::from)
        .unwrap_or_else(|| CompactString::from("unknown-host"))
}

#[cfg(browser)]
fn cached_system_name() -> CompactString {
    web_sys::window()
        .and_then(|window| window.location().hostname().ok())
        .map(|hostname| hostname.trim().to_string())
        .filter(|hostname| !hostname.is_empty())
        .map(CompactString::from)
        .unwrap_or_else(|| CompactString::from("browser"))
}

impl PoolStats {
    fn new(
        id: impl ToCompactString,
        space_left: usize,
        total_size: usize,
        buffer_size: usize,
    ) -> Self {
        Self {
            id: id.to_compact_string(),
            space_left,
            total_size,
            buffer_size,
            handles_in_use: total_size.saturating_sub(space_left),
            handles_per_second: 0,
            last_update: Instant::now(),
        }
    }

    fn update(&mut self, space_left: usize, total_size: usize) {
        let now = Instant::now();
        let handles_in_use = total_size.saturating_sub(space_left);
        let elapsed = now.duration_since(self.last_update).as_secs_f32();

        if elapsed >= 1.0 {
            self.handles_per_second =
                ((handles_in_use.abs_diff(self.handles_in_use)) as f32 / elapsed) as usize;
            self.last_update = now;
        }

        self.handles_in_use = handles_in_use;
        self.space_left = space_left;
        self.total_size = total_size;
    }
}

/// Loop overruns to show in the top bar.
pub(crate) struct OverrunAlert {
    pub(crate) total: u64,
    /// Time since the last overrun.
    pub(crate) age: Duration,
    /// Set while the badge flashes: true during the bright half.
    pub(crate) flash: Option<bool>,
}

#[derive(Clone)]
pub(crate) struct CopperListStats {
    pub(crate) size_bytes: usize,
    pub(crate) raw_culist_bytes: u64,
    pub(crate) handle_bytes: u64,
    pub(crate) encoded_bytes: u64,
    pub(crate) keyframe_bytes: u64,
    pub(crate) structured_total_bytes: u64,
    pub(crate) structured_bytes_per_cl: u64,
    pub(crate) dropped_copperlists_total: u64,
    pub(crate) dropped_keyframes_total: u64,
    pub(crate) output_stalls_total: u64,
    pub(crate) worst_output_slot_wait: CuDuration,
    pub(crate) overruns_total: u64,
    pub(crate) skipped_periods_total: u64,
    pub(crate) worst_overrun_lateness: CuDuration,
    /// First and last overrun of the current flash.
    overrun_flash: Option<(Instant, Instant)>,
    pub(crate) total_copperlists: u64,
    pub(crate) window_copperlists: u64,
    pub(crate) last_seen_clid: Option<u64>,
    last_rate_at: Instant,
    pub(crate) rate_hz: f64,
}

impl CopperListStats {
    fn new() -> Self {
        Self {
            size_bytes: 0,
            raw_culist_bytes: 0,
            handle_bytes: 0,
            encoded_bytes: 0,
            keyframe_bytes: 0,
            structured_total_bytes: 0,
            structured_bytes_per_cl: 0,
            dropped_copperlists_total: 0,
            dropped_keyframes_total: 0,
            output_stalls_total: 0,
            worst_output_slot_wait: CuDuration::MIN,
            overruns_total: 0,
            skipped_periods_total: 0,
            worst_overrun_lateness: CuDuration::MIN,
            overrun_flash: None,
            total_copperlists: 0,
            window_copperlists: 0,
            last_seen_clid: None,
            last_rate_at: Instant::now(),
            rate_hz: 0.0,
        }
    }

    fn set_info(&mut self, info: CopperListInfo) {
        self.size_bytes = info.size_bytes;
    }

    fn update_io(&mut self, stats: CopperListIoStats) {
        self.raw_culist_bytes = stats.raw_culist_bytes;
        self.handle_bytes = stats.handle_bytes;
        self.encoded_bytes = stats.encoded_culist_bytes;
        self.keyframe_bytes = stats.keyframe_bytes;
        let total = stats.structured_log_bytes_total;
        self.structured_bytes_per_cl = total.saturating_sub(self.structured_total_bytes);
        self.structured_total_bytes = total;
        self.dropped_copperlists_total = stats.dropped_copperlists_total;
        self.dropped_keyframes_total = stats.dropped_keyframes_total;
        if stats.output_slot_wait > CuDuration::MIN {
            self.output_stalls_total = self.output_stalls_total.saturating_add(1);
            self.worst_output_slot_wait = self.worst_output_slot_wait.max(stats.output_slot_wait);
        }
    }

    fn record_overrun(&mut self, tick: CuLoopTick, now: Instant) {
        self.overruns_total = self.overruns_total.saturating_add(1);
        self.skipped_periods_total = self
            .skipped_periods_total
            .saturating_add(tick.skipped_periods);
        self.worst_overrun_lateness = self.worst_overrun_lateness.max(tick.lateness);
        let start = match self.overrun_flash {
            Some((start, last)) if now.duration_since(last) < OVERRUN_FLASH_HOLD => start,
            _ => now,
        };
        self.overrun_flash = Some((start, now));
    }

    fn reset_overruns(&mut self) {
        self.overruns_total = 0;
        self.skipped_periods_total = 0;
        self.worst_overrun_lateness = CuDuration::MIN;
        self.overrun_flash = None;
    }

    pub(crate) fn overrun_alert(&self, now: Instant) -> Option<OverrunAlert> {
        let (start, last) = self.overrun_flash?;
        let age = now.saturating_duration_since(last);
        let half_periods = now.saturating_duration_since(start).as_millis()
            / OVERRUN_FLASH_HALF_PERIOD.as_millis();
        Some(OverrunAlert {
            total: self.overruns_total,
            age,
            flash: (age < OVERRUN_FLASH_HOLD).then_some(half_periods.is_multiple_of(2)),
        })
    }

    fn update_rate(&mut self, clid: u64) {
        let newly_seen = self
            .last_seen_clid
            .map_or(1, |prev| clid.wrapping_sub(prev));
        self.last_seen_clid = Some(clid);
        self.total_copperlists = self.total_copperlists.saturating_add(newly_seen);
        self.window_copperlists = self.window_copperlists.saturating_add(newly_seen);

        let now = Instant::now();
        let elapsed = now.duration_since(self.last_rate_at);
        if elapsed >= COPPERLIST_RATE_WINDOW {
            let elapsed_secs = elapsed.as_secs_f64();
            self.rate_hz = if elapsed_secs > 0.0 {
                self.window_copperlists as f64 / elapsed_secs
            } else {
                0.0
            };
            self.window_copperlists = 0;
            self.last_rate_at = now;
        }
    }
}

fn compute_end_to_end_latency(msgs: &[&CuMsgMetadata]) -> CuDuration {
    let start = msgs.first().map(|msg| msg.process_time.start);
    let end = msgs.last().map(|msg| msg.process_time.end);

    if let (Some(start), Some(end)) = (start, end)
        && let (Some(start), Some(end)) =
            (Option::<CuTime>::from(start), Option::<CuTime>::from(end))
        && end >= start
    {
        end - start
    } else {
        CuDuration::MIN
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cu29::monitoring::{ComponentType, MonitorTopology};

    #[test]
    fn monitor_model_footer_identity_uses_metadata_and_runtime_instance() {
        static COMPONENTS: &[MonitorComponentMetadata] = &[MonitorComponentMetadata::new(
            "task",
            ComponentType::Task,
            None,
        )];
        static CULIST_COMPONENT_MAPPING: &[ComponentId] = &[ComponentId::new(0)];
        let metadata = CuMonitoringMetadata::new(
            CompactString::from("autonomous"),
            COMPONENTS,
            CULIST_COMPONENT_MAPPING,
            CopperListInfo::new(0, 0),
            MonitorTopology::default(),
            None,
        )
        .expect("valid monitoring metadata")
        .with_subsystem_id(Some("balancebot"))
        .with_instance_id(7);

        let model = MonitorModel::from_metadata(&metadata);

        let identity = model.footer_identity();
        assert_eq!(identity.subsystem_name.as_deref(), Some("balancebot"));
        assert_eq!(identity.mission_name.as_str(), "autonomous");
        assert_eq!(identity.instance_id, 7);
        assert!(!identity.system_name.is_empty());
    }

    #[test]
    fn monitor_model_footer_identity_omits_missing_subsystem() {
        static COMPONENTS: &[MonitorComponentMetadata] = &[MonitorComponentMetadata::new(
            "task",
            ComponentType::Task,
            None,
        )];
        let model = MonitorModel::from_parts(
            COMPONENTS,
            CopperListInfo::new(0, 0),
            MonitorTopology::default(),
        );

        let identity = model.footer_identity();
        assert!(identity.subsystem_name.is_none());
        assert_eq!(identity.mission_name.as_str(), "default");
        assert_eq!(identity.instance_id, 0);
    }

    #[test]
    fn copperlist_io_tracks_cumulative_handoff_drops() {
        static COMPONENTS: &[MonitorComponentMetadata] = &[];
        let model = MonitorModel::from_parts(
            COMPONENTS,
            CopperListInfo::new(0, 0),
            MonitorTopology::default(),
        );

        model.observe_copperlist_io(CopperListIoStats {
            dropped_copperlists_total: 7,
            dropped_keyframes_total: 3,
            ..CopperListIoStats::default()
        });

        assert_eq!(
            model
                .inner
                .copperlist_stats
                .lock()
                .unwrap()
                .dropped_copperlists_total,
            7
        );
        assert_eq!(
            model
                .inner
                .copperlist_stats
                .lock()
                .unwrap()
                .dropped_keyframes_total,
            3
        );
    }

    #[test]
    fn copperlist_io_counts_output_stalls_and_keeps_the_worst_wait() {
        static COMPONENTS: &[MonitorComponentMetadata] = &[];
        let model = MonitorModel::from_parts(
            COMPONENTS,
            CopperListInfo::new(0, 0),
            MonitorTopology::default(),
        );

        for wait_ms in [0, 12, 0, 47, 5] {
            model.observe_copperlist_io(CopperListIoStats {
                output_slot_wait: CuDuration::from_millis(wait_ms),
                ..CopperListIoStats::default()
            });
        }

        let stats = model.inner.copperlist_stats.lock().unwrap();
        assert_eq!(stats.output_stalls_total, 3);
        assert_eq!(stats.worst_output_slot_wait, CuDuration::from_millis(47));
    }

    #[test]
    fn overruns_are_counted_and_flash_until_the_hold_ends() {
        let tick = |lateness_ms, skipped_periods, overran| {
            let mut tick = CuLoopTick::default();
            tick.lateness = CuDuration::from_millis(lateness_ms);
            tick.skipped_periods = skipped_periods;
            tick.overran = overran;
            tick
        };
        let model =
            MonitorModel::from_parts(&[], CopperListInfo::new(0, 0), MonitorTopology::default());
        assert!(!model.has_loop_ticks());

        model.observe_loop_tick(tick(3, 0, false));
        assert!(model.has_loop_ticks());
        let stats = || model.inner.copperlist_stats.lock().unwrap();
        assert!(stats().overrun_alert(Instant::now()).is_none());

        model.observe_loop_tick(tick(25, 2, true));
        model.observe_loop_tick(tick(4, 0, true));
        model.observe_loop_tick(tick(12, 1, false));
        let stats = stats();
        assert_eq!(stats.overruns_total, 3);
        assert_eq!(stats.skipped_periods_total, 3);
        assert_eq!(stats.worst_overrun_lateness, CuDuration::from_millis(25));

        let (start, last) = stats.overrun_flash.unwrap();
        let flash = |at| stats.overrun_alert(at).unwrap().flash;
        assert_eq!(flash(start), Some(true));
        assert_eq!(flash(start + OVERRUN_FLASH_HALF_PERIOD), Some(false));
        assert_eq!(flash(start + 2 * OVERRUN_FLASH_HALF_PERIOD), Some(true));
        assert_eq!(flash(last + OVERRUN_FLASH_HOLD), None);
    }
}
