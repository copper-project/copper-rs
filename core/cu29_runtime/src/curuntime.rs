//! CuRuntime is the heart of what copper is running on the robot.
//! It is exposed to the user via the `copper_runtime` macro injecting it as a field in their application struct.
//!

#[cfg(feature = "async-cl-io")]
mod structured_log;
#[cfg(all(
    feature = "mmap-writeback-stats",
    feature = "async-cl-io",
    target_os = "linux"
))]
mod writeback;
#[cfg(feature = "async-cl-io")]
#[doc(hidden)]
pub use structured_log::BufferedStructuredLog;

use crate::app::Subsystem;
#[cfg(all(test, feature = "std"))]
use crate::arena::allocate_slots;
#[cfg(feature = "std")]
use crate::arena::{ArenaPool, CuSlotLease, DispatchSlots};
use crate::config::{ComponentConfig, DEFAULT_KEYFRAME_INTERVAL, Node, TaskKind};
use crate::config::{
    CuConfig, CuGraph, MAX_RATE_TARGET_HZ, NodeId, RuntimeConfig, resolve_task_kind_for_id,
};
use crate::copperlist::{
    CopperList, CopperListState, CuListZeroedInit, CuListsManager, FutureLists,
};
use crate::cutask::{BincodeAdapter, Freezable};
#[cfg(feature = "std")]
use crate::monitoring::ExecutionProbeHandle;
#[cfg(feature = "std")]
use crate::monitoring::MonitorExecutionProbe;
use crate::monitoring::{
    ComponentId, CopperListInfo, CuLoopTick, CuMonitor, CuMonitoringMetadata, CuMonitoringRuntime,
    ExecutionMarker, MonitorComponentMetadata, RuntimeExecutionProbe, build_monitor_topology,
    take_last_completed_handle_bytes,
};
#[cfg(all(feature = "std", feature = "parallel-rt"))]
use crate::parallel_rt::ParallelRt;
#[cfg(feature = "std")]
use crate::parallel_rt::ParallelRtMetadata;
use crate::planner::{plan_from_order, topo_bfs_order};
use crate::resource::ResourceManager;
#[cfg(feature = "std")]
use alloc::sync::Arc;
use compact_str::CompactString;
use cu29_clock::{ClockProvider, CuDuration, CuTime, RobotClock};
use cu29_traits::CuResult;
use cu29_traits::WriteStream;
use cu29_traits::{CopperListTuple, CuError};
#[cfg(feature = "std")]
use rayon::ThreadPool;

#[cfg(target_os = "none")]
#[allow(unused_imports)]
use cu29_log::{ANONYMOUS, CuLogEntry, CuLogLevel};
#[cfg(target_os = "none")]
#[allow(unused_imports)]
use cu29_log_derive::info;
#[cfg(target_os = "none")]
#[allow(unused_imports)]
use cu29_log_runtime::log;
#[cfg(all(target_os = "none", debug_assertions))]
#[allow(unused_imports)]
use cu29_log_runtime::log_debug_mode;
#[cfg(target_os = "none")]
#[allow(unused_imports)]
use cu29_value::to_value;

use alloc::boxed::Box;
use alloc::format;
use alloc::string::{String, ToString};
use alloc::vec::Vec;
use bincode::de::read::Reader;
use bincode::de::{Decoder, DecoderImpl};
use bincode::enc::EncoderImpl;
use bincode::enc::write::{SizeWriter, Writer};
use bincode::error::{DecodeError, EncodeError};
use bincode::{Decode, Encode};
use core::fmt::Result as FmtResult;
use core::fmt::{Debug, Formatter};
use core::marker::PhantomData;

#[cfg(all(feature = "std", feature = "async-cl-io"))]
use rtrb::{Consumer, PopError, Producer, PushError, RingBuffer};
#[cfg(all(feature = "std", feature = "async-cl-io"))]
use std::sync::atomic::{AtomicBool, Ordering};
#[cfg(all(feature = "std", feature = "async-cl-io"))]
use std::thread::{JoinHandle, Thread};

#[cfg(feature = "std")]
#[doc(hidden)]
pub type TasksInstantiator<CT> = for<'c> fn(
    &[Option<&'c ComponentConfig>],
    &mut ResourceManager,
    &[Option<Arc<ThreadPool>>],
) -> CuResult<CT>;
#[cfg(not(feature = "std"))]
#[doc(hidden)]
pub type TasksInstantiator<CT> =
    for<'c> fn(&[Option<&'c ComponentConfig>], &mut ResourceManager) -> CuResult<CT>;
#[doc(hidden)]
pub type BridgesInstantiator<CB> = fn(&CuConfig, &mut ResourceManager) -> CuResult<CB>;
/// Instantiates the rayon thread pools described by `runtime.thread_pools`.
///
/// Returned vector is indexed positionally to `runtime.thread_pools`; reserved
/// pool ids (such as [`crate::config::RT_POOL`]) leave a `None` slot since they
/// are applied directly to runtime-owned worker threads rather than borrowed as
/// a rayon pool.
#[cfg(feature = "std")]
#[doc(hidden)]
pub type ThreadPoolsInstantiator = fn(&CuConfig) -> CuResult<Vec<Option<Arc<ThreadPool>>>>;
#[doc(hidden)]
pub type MonitorInstantiator<M> = fn(&CuConfig, CuMonitoringMetadata, CuMonitoringRuntime) -> M;

#[doc(hidden)]
pub struct CuRuntimeParts<CT, CB, P: CopperListTuple, M: CuMonitor, const NBCL: usize, TI, BI, MI> {
    topology: fn(&CuConfig, &str) -> CuResult<crate::monitoring::MonitorTopology>,
    #[cfg(feature = "static-config")]
    task_configs: &'static [Option<&'static ComponentConfig>],
    pub tasks_instanciator: TI,
    pub monitored_components: &'static [MonitorComponentMetadata],
    pub culist_component_mapping: &'static [ComponentId],
    #[cfg(feature = "std")]
    pub parallel_rt_metadata: &'static ParallelRtMetadata,
    pub monitor_instanciator: MI,
    pub bridges_instanciator: BI,
    _payload: PhantomData<(CT, CB, P, M, [(); NBCL])>,
}

impl<CT, CB, P: CopperListTuple, M: CuMonitor, const NBCL: usize, TI, BI, MI>
    CuRuntimeParts<CT, CB, P, M, NBCL, TI, BI, MI>
{
    pub const fn with_topology(
        mut self,
        topology: fn(&CuConfig, &str) -> CuResult<crate::monitoring::MonitorTopology>,
    ) -> Self {
        self.topology = topology;
        self
    }
    pub const fn new(
        #[cfg(feature = "static-config")] task_configs: &'static [Option<
            &'static ComponentConfig,
        >],
        tasks_instanciator: TI,
        monitored_components: &'static [MonitorComponentMetadata],
        culist_component_mapping: &'static [ComponentId],
        #[cfg(feature = "std")] parallel_rt_metadata: &'static ParallelRtMetadata,
        monitor_instanciator: MI,
        bridges_instanciator: BI,
    ) -> Self {
        Self {
            topology: build_monitor_topology,
            #[cfg(feature = "static-config")]
            task_configs,
            tasks_instanciator,
            monitored_components,
            culist_component_mapping,
            #[cfg(feature = "std")]
            parallel_rt_metadata,
            monitor_instanciator,
            bridges_instanciator,
            _payload: PhantomData,
        }
    }
}

#[doc(hidden)]
pub struct CuRuntimeBuilder<
    'cfg,
    CT,
    CB,
    P: CopperListTuple,
    M: CuMonitor,
    const NBCL: usize,
    TI,
    BI,
    MI,
    CLS,
    KFS,
> {
    clock: RobotClock,
    config: &'cfg CuConfig,
    mission: &'cfg str,
    subsystem: Subsystem,
    instance_id: u32,
    resources: Option<ResourceManager>,
    #[cfg(feature = "std")]
    thread_pools: Option<Vec<Option<Arc<ThreadPool>>>>,
    parts: CuRuntimeParts<CT, CB, P, M, NBCL, TI, BI, MI>,
    #[cfg(feature = "std")]
    log_io: Option<cu29_unifiedlog::io_stats::LogIoMonitor>,
    #[cfg(all(
        feature = "mmap-writeback-stats",
        feature = "async-cl-io",
        target_os = "linux"
    ))]
    local_output_only: bool,
    copperlist_sink: CLS,
    keyframe_sink: KFS,
    output_requirements: OutputRequirements,
    #[cfg(feature = "async-cl-io")]
    structured_log: Option<BufferedStructuredLog>,
}

impl<'cfg, CT, CB, P: CopperListTuple, M: CuMonitor, const NBCL: usize, TI, BI, MI, CLS, KFS>
    CuRuntimeBuilder<'cfg, CT, CB, P, M, NBCL, TI, BI, MI, CLS, KFS>
{
    pub fn new(
        clock: RobotClock,
        config: &'cfg CuConfig,
        mission: &'cfg str,
        parts: CuRuntimeParts<CT, CB, P, M, NBCL, TI, BI, MI>,
        copperlist_sink: CLS,
        keyframe_sink: KFS,
        output_requirements: OutputRequirements,
    ) -> Self {
        Self {
            clock,
            config,
            mission,
            subsystem: Subsystem::new(None, 0),
            instance_id: 0,
            resources: None,
            #[cfg(feature = "std")]
            log_io: None,
            #[cfg(all(
                feature = "mmap-writeback-stats",
                feature = "async-cl-io",
                target_os = "linux"
            ))]
            local_output_only: false,
            #[cfg(feature = "std")]
            thread_pools: None,
            parts,
            copperlist_sink,
            keyframe_sink,
            output_requirements,
            #[cfg(feature = "async-cl-io")]
            structured_log: None,
        }
    }

    #[cfg(feature = "async-cl-io")]
    pub fn with_structured_log(mut self, log: BufferedStructuredLog) -> Self {
        self.structured_log = Some(log);
        self
    }

    #[cfg(feature = "std")]
    pub fn with_local_log_io(
        mut self,
        handle: Option<cu29_unifiedlog::io_stats::LogIoMonitor>,
        _local_output_only: bool,
    ) -> Self {
        #[cfg(all(
            feature = "mmap-writeback-stats",
            feature = "async-cl-io",
            target_os = "linux"
        ))]
        {
            self.local_output_only = _local_output_only;
        }
        self.log_io = handle;
        self
    }

    pub fn with_subsystem(mut self, subsystem: Subsystem) -> Self {
        self.subsystem = subsystem;
        self
    }

    pub fn with_instance_id(mut self, instance_id: u32) -> Self {
        self.instance_id = instance_id;
        self
    }

    pub fn with_resources(mut self, resources: ResourceManager) -> Self {
        self.resources = Some(resources);
        self
    }

    pub fn try_with_resources_instantiator(
        mut self,
        resources_instantiator: impl FnOnce(&CuConfig) -> CuResult<ResourceManager>,
    ) -> CuResult<Self> {
        self.resources = Some(resources_instantiator(self.config)?);
        Ok(self)
    }

    /// Provides pre-built thread pools; positions in the slice must match
    /// `runtime.thread_pools` indices. Reserved pool ids (e.g. `"rt"`) belong
    /// to runtime-owned worker threads and stay as `None` slots.
    #[cfg(feature = "std")]
    pub fn with_thread_pools(mut self, pools: Vec<Option<Arc<ThreadPool>>>) -> Self {
        self.thread_pools = Some(pools);
        self
    }

    #[cfg(feature = "std")]
    pub fn try_with_thread_pools_instantiator(
        mut self,
        thread_pools_instantiator: impl FnOnce(&CuConfig) -> CuResult<Vec<Option<Arc<ThreadPool>>>>,
    ) -> CuResult<Self> {
        self.thread_pools = Some(thread_pools_instantiator(self.config)?);
        Ok(self)
    }
}

/// Returns a monotonic instant used for local runtime performance timing.
///
/// When `sysclock-perf` (and `std`) are enabled this uses a process-local
/// `RobotClock::new()` instance for timing. The returned value is a
/// monotonically increasing duration since an unspecified origin (typically
/// process or runtime initialization), not a wall-clock time-of-day. When
/// `sysclock-perf` is disabled it delegates to the provided `RobotClock`.
///
/// This is intentionally separate from `LoopRateLimiter`, which always uses the
/// provided `RobotClock` so `runtime.rate_target_hz` stays tied to robot time.
#[inline]
pub fn perf_now(_clock: &RobotClock) -> CuTime {
    #[cfg(all(feature = "std", feature = "sysclock-perf"))]
    {
        static PERF_CLOCK: std::sync::OnceLock<RobotClock> = std::sync::OnceLock::new();
        return PERF_CLOCK.get_or_init(RobotClock::new).now();
    }

    #[allow(unreachable_code)]
    _clock.now()
}

#[cfg(all(feature = "std", feature = "high-precision-limiter"))]
const HIGH_PRECISION_LIMITER_SPIN_WINDOW_NS: u64 = 200_000;

/// Convert a configured runtime rate target to an integer-nanosecond period.
#[inline]
pub fn rate_target_period(rate_target_hz: u64) -> CuResult<CuDuration> {
    if rate_target_hz == 0 {
        return Err(CuError::from(
            "Runtime rate target cannot be zero. Set runtime.rate_target_hz to at least 1.",
        ));
    }

    if rate_target_hz > MAX_RATE_TARGET_HZ {
        return Err(CuError::from(format!(
            "Runtime rate target ({rate_target_hz} Hz) exceeds the supported maximum of {MAX_RATE_TARGET_HZ} Hz."
        )));
    }

    Ok(CuDuration::from(MAX_RATE_TARGET_HZ / rate_target_hz))
}

/// Runtime loop limiter that preserves phase with absolute deadlines.
///
/// This is intentionally a small runtime helper so generated applications do
/// not have to open-code loop scheduling policy. Deadlines are tracked against
/// the provided `RobotClock`, even when `sysclock-perf` is enabled for
/// process-time measurements.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LoopRateLimiter {
    period: CuDuration,
    next_deadline: CuTime,
}

impl LoopRateLimiter {
    #[inline]
    pub fn from_rate_target_hz(rate_target_hz: u64, clock: &RobotClock) -> CuResult<Self> {
        let period = rate_target_period(rate_target_hz)?;
        Ok(Self {
            period,
            next_deadline: clock.now() + period,
        })
    }

    #[inline]
    pub fn is_ready(&self, clock: &RobotClock) -> bool {
        self.remaining(clock).is_none()
    }

    #[inline]
    pub fn remaining(&self, clock: &RobotClock) -> Option<CuDuration> {
        let now = clock.now();
        if now < self.next_deadline {
            Some(self.next_deadline - now)
        } else {
            None
        }
    }

    #[inline]
    pub fn wait_until_ready(&self, clock: &RobotClock) {
        let deadline = self.next_deadline;
        let Some(remaining) = self.remaining(clock) else {
            return;
        };

        #[cfg(all(feature = "std", feature = "high-precision-limiter"))]
        {
            let spin_window = self.spin_window();
            if remaining > spin_window {
                std::thread::sleep(std::time::Duration::from(remaining - spin_window));
            }
            while clock.now() < deadline {
                core::hint::spin_loop();
            }
        }

        #[cfg(all(feature = "std", not(feature = "high-precision-limiter")))]
        {
            let _ = deadline;
            std::thread::sleep(std::time::Duration::from(remaining));
        }

        #[cfg(not(feature = "std"))]
        {
            let _ = remaining;
            while clock.now() < deadline {
                core::hint::spin_loop();
            }
        }
    }

    #[inline]
    pub fn mark_tick(&mut self, clock: &RobotClock) {
        self.record_tick(clock, false);
    }

    #[inline]
    pub fn limit(&mut self, clock: &RobotClock) {
        self.wait_for_tick(clock);
    }

    /// Waits for the next deadline, moves it past the current time and reports
    /// how late the release was.
    #[inline]
    pub fn wait_for_tick(&mut self, clock: &RobotClock) -> CuLoopTick {
        let overran = self.is_ready(clock);
        self.wait_until_ready(clock);
        self.record_tick(clock, overran)
    }

    /// Moves the deadline past the current time for a caller that did its own
    /// waiting and knows whether the loop `overran` the deadline.
    #[doc(hidden)]
    #[inline]
    pub fn record_tick(&mut self, clock: &RobotClock, overran: bool) -> CuLoopTick {
        let now = clock.now();
        let lateness = if now < self.next_deadline {
            CuDuration::MIN
        } else {
            now - self.next_deadline
        };
        let skipped_periods = lateness.as_nanos() / self.period.as_nanos();
        self.next_deadline += (skipped_periods + 1) * self.period;
        CuLoopTick {
            lateness,
            skipped_periods,
            overran,
        }
    }

    #[cfg(all(feature = "std", feature = "high-precision-limiter"))]
    #[inline]
    fn spin_window(&self) -> CuDuration {
        let _ = self.period;
        CuDuration::from(HIGH_PRECISION_LIMITER_SPIN_WINDOW_NS)
    }

    #[cfg(test)]
    #[inline]
    fn next_deadline(&self) -> CuTime {
        self.next_deadline
    }
}

/// Measures how long the parallel dispatcher waits for the asynchronous output
/// worker to return the arena slot required by the next CopperList.
///
/// The wait runs from the moment dispatch blocks on the output worker until
/// the slot is back. Time before the rate limiter deadline is not counted, and
/// a wait after which the launch still has to wait on CopperLists in flight
/// (for execution capacity, or for slots only they hold) is discarded, since
/// output was not what held the launch back. The result is reported per
/// CopperList as
/// [`CopperListIoStats::output_slot_wait`](crate::monitoring::CopperListIoStats::output_slot_wait).
#[cfg(feature = "std")]
#[doc(hidden)]
#[derive(Clone, Copy, Debug, Default)]
pub struct OutputSlotWait {
    blocked_since: Option<CuTime>,
    slot_returned_at: Option<CuTime>,
}

#[cfg(feature = "std")]
impl OutputSlotWait {
    /// Dispatch is about to block until the output worker returns a slot.
    #[inline]
    pub fn slot_wait_started(&mut self, clock: &RobotClock) {
        if self.blocked_since.is_none() {
            self.blocked_since = Some(clock.now());
        }
    }

    /// The output worker returned a slot while dispatch was blocked on it. The
    /// last return before the launch is the one that let it through.
    #[inline]
    pub fn slot_returned(&mut self, clock: &RobotClock) {
        if self.blocked_since.is_some() {
            self.slot_returned_at = Some(clock.now());
        }
    }

    /// The next launch still waits on CopperLists in flight, for execution
    /// capacity or for slots only they hold, so output was not what held it
    /// back.
    #[inline]
    pub fn discard(&mut self) {
        self.blocked_since = None;
        self.slot_returned_at = None;
    }

    /// Close the measurement for the CopperList being launched and return how
    /// long output delayed it, or zero.
    ///
    /// Call before the rate limiter is advanced for this launch.
    #[inline]
    pub fn take_for_launch(&mut self, limiter: Option<&LoopRateLimiter>) -> CuDuration {
        let (Some(blocked_since), Some(slot_returned_at)) =
            (self.blocked_since.take(), self.slot_returned_at.take())
        else {
            return CuDuration::MIN;
        };
        let eligible_at = limiter.map_or(blocked_since, |limiter| {
            blocked_since.max(limiter.next_deadline)
        });
        if slot_returned_at <= eligible_at {
            CuDuration::MIN
        } else {
            slot_returned_at - eligible_at
        }
    }
}

#[cfg(all(feature = "std", feature = "async-cl-io"))]
#[doc(hidden)]
pub trait AsyncCopperListPayload: Send {}

#[cfg(all(feature = "std", feature = "async-cl-io"))]
impl<T: Send> AsyncCopperListPayload for T {}

#[cfg(not(all(feature = "std", feature = "async-cl-io")))]
#[doc(hidden)]
pub trait AsyncCopperListPayload {}

#[cfg(not(all(feature = "std", feature = "async-cl-io")))]
impl<T> AsyncCopperListPayload for T {}

/// Control-flow result returned by one generated process stage.
///
/// `AbortCopperList` preserves the current runtime semantics for monitor
/// decisions that abort the current CopperList without shutting the runtime
/// down. The outer driver remains responsible for ordered cleanup and log
/// handoff.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[doc(hidden)]
pub enum ProcessStepOutcome {
    Continue,
    AbortCopperList,
}

/// Result type used by generated process-step functions.
#[doc(hidden)]
pub type ProcessStepResult = CuResult<ProcessStepOutcome>;

#[cfg(feature = "remote-debug")]
fn encode_completed_copperlist_snapshot<P: CopperListTuple>(
    cl: &CopperList<P>,
) -> CuResult<Vec<u8>> {
    bincode::encode_to_vec(cl, bincode::config::standard())
        .map_err(|e| CuError::new_with_cause("Failed to encode completed CopperList snapshot", e))
}

/// Existing type-erased leaf boundary for a semantic record consumer.
///
/// This deliberately aliases [`WriteStream`] rather than wrapping it. Generated
/// code can statically compose concrete consumers behind this existing boundary
/// without changing its object size or adding another virtual call.
#[doc(hidden)]
pub type SemanticRecordSink<T> = dyn WriteStream<T>;

/// Semantic output boundary for a completed CopperList.
#[doc(hidden)]
pub type CompletedCopperListSink<P> = SemanticRecordSink<CopperList<P>>;

/// Semantic output boundary for a completed keyframe.
#[doc(hidden)]
pub type CompletedKeyFrameSink = SemanticRecordSink<KeyFrame>;

/// Zero-cost placeholder emitted when a semantic record family has no consumer.
#[derive(Clone, Copy, Debug, Default)]
#[doc(hidden)]
pub struct NullWriteStream;

impl<E: Encode> WriteStream<E> for NullWriteStream {
    #[inline]
    fn log(&mut self, _record: &E) -> CuResult<()> {
        Ok(())
    }
}

/// Semantic record families requested by the statically generated downstream graph.
///
/// This is deliberately independent from [`crate::config::LoggingConfig`]. Local
/// unified logging is one possible downstream consumer; generated streaming sinks
/// may request the same records even when local CopperList logging is disabled.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[doc(hidden)]
pub struct OutputRequirements {
    completed_copperlists: bool,
    keyframes: bool,
}

impl OutputRequirements {
    #[inline]
    pub const fn new(completed_copperlists: bool, keyframes: bool) -> Self {
        Self {
            completed_copperlists,
            keyframes,
        }
    }

    #[inline]
    pub const fn completed_copperlists(self) -> bool {
        self.completed_copperlists
    }

    #[inline]
    pub const fn keyframes(self) -> bool {
        self.keyframes
    }

    /// Combines the record needs of independently generated downstream consumers.
    #[inline]
    pub const fn union(self, other: Self) -> Self {
        Self::new(
            self.completed_copperlists || other.completed_copperlists,
            self.keyframes || other.keyframes,
        )
    }
}

// Both placements execute the same native output pass, with keyframes preceding
// their CopperList. The caller owns all buffers for the duration of this call.
fn write_completed_output<P: CopperListTuple>(
    sink: &mut Option<Box<CompletedCopperListSink<P>>>,
    keyframe_sink: &mut Option<Box<CompletedKeyFrameSink>>,
    culist: &CopperList<P>,
    keyframe: Option<&KeyFrame>,
) -> CuResult<(u64, u64, u64)> {
    let mut keyframe_bytes = 0;
    if let Some(sink) = keyframe_sink
        && let Some(keyframe) = keyframe
    {
        sink.log(keyframe)?;
        keyframe_bytes = sink.last_log_bytes().unwrap_or(0) as u64;
    }
    if let Some(sink) = sink {
        sink.log(culist)?;
        Ok((
            sink.last_log_bytes().unwrap_or(0) as u64,
            take_last_completed_handle_bytes(),
            keyframe_bytes,
        ))
    } else {
        Ok((0, 0, keyframe_bytes))
    }
}

#[doc(hidden)]
pub fn combine_output_results(first: CuResult<()>, next: CuResult<()>) -> CuResult<()> {
    match (first, next) {
        (Err(first), Err(next)) => {
            let context = format!("{first}; output cleanup also failed: {next}");
            Err(first.add_cause(&context))
        }
        (Err(error), _) | (_, Err(error)) => Err(error),
        _ => Ok(()),
    }
}

fn flush_output_sink<E: Encode>(sink: &mut Option<Box<SemanticRecordSink<E>>>) -> CuResult<()> {
    #[cfg(feature = "std")]
    {
        std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            sink.as_mut().map_or(Ok(()), |sink| sink.flush())
        }))
        .unwrap_or_else(|_| Err(CuError::from("Runtime output flush panicked")))
    }
    #[cfg(not(feature = "std"))]
    {
        sink.as_mut().map_or(Ok(()), |sink| sink.flush())
    }
}

fn flush_completed_output<P: CopperListTuple>(
    sink: &mut Option<Box<CompletedCopperListSink<P>>>,
    keyframe_sink: &mut Option<Box<CompletedKeyFrameSink>>,
) -> CuResult<()> {
    let result = flush_output_sink(sink);
    let keyframe_result = flush_output_sink(keyframe_sink);
    // Drop both sinks after attempting both flushes, including when one fails.
    sink.take();
    keyframe_sink.take();
    combine_output_results(result, keyframe_result)
}

/// Manages the lifecycle and completed-list sink on the synchronous path.
#[doc(hidden)]
pub struct SyncCopperListsManager<P: CopperListTuple + Default, const NBCL: usize> {
    #[cfg(feature = "telemetry")]
    manual: Option<crate::manual_output::ManualOutput<P>>,
    inner: Option<CuListsManager<P, NBCL>>,
    #[cfg(feature = "std")]
    arena: ArenaPool<P>,
    keyframe_sink: Option<Box<CompletedKeyFrameSink>>,
    #[cfg(feature = "std")]
    next_distributed_id: u64,
    pub last_keyframe_bytes: u64,
    sink: Option<Box<CompletedCopperListSink<P>>>,
    /// Remote-debug snapshot of the most recently completed CopperList.
    #[cfg(feature = "remote-debug")]
    last_completed_encoded: Option<Vec<u8>>,
    /// Last local-log encoded size reported by the sink.
    pub last_encoded_bytes: u64,
    /// Last handle-backed payload bytes observed while the sink ran.
    pub last_handle_bytes: u64,
}

impl<P: CopperListTuple + Default, const NBCL: usize> SyncCopperListsManager<P, NBCL> {
    pub fn reservation(&self, id: u64) -> Option<crate::copperlist::Reservation> {
        #[cfg(feature = "telemetry")]
        if let Some(manual) = &self.manual {
            return manual.reservation(id);
        }
        #[cfg(feature = "std")]
        if let Some(slots) = &self.arena.dispatch {
            return slots.reservation(id);
        }
        self.inner.as_ref()?.reservation(id)
    }

    pub fn with_reserved_field<F, R>(
        &mut self,
        token: crate::copperlist::Reservation,
        field: fn(&mut P) -> &mut F,
        use_field: impl FnOnce(&mut F) -> R,
    ) -> Option<R> {
        #[cfg(feature = "telemetry")]
        if let Some(manual) = &mut self.manual {
            return manual.with_reserved_field(token, field, use_field);
        }
        #[cfg(feature = "std")]
        if let Some(slots) = &mut self.arena.dispatch {
            return slots.with_reserved_field(token, field, use_field);
        }
        self.inner
            .as_mut()?
            .with_reserved_field(token, field, use_field)
    }

    #[doc(hidden)]
    pub fn close_output(&mut self) -> CuResult<()> {
        self.discard_reservations();
        let result = self.finish_pending();
        while let Some(culist) = self.inner.as_mut().and_then(CuListsManager::pop) {
            culist.change_state(CopperListState::Free);
        }
        combine_output_results(
            result,
            flush_completed_output(&mut self.sink, &mut self.keyframe_sink),
        )
    }

    pub fn new(sink: Option<Box<CompletedCopperListSink<P>>>) -> CuResult<Self>
    where
        P: CuListZeroedInit,
    {
        Self::new_with_keyframes(sink, None)
    }

    pub fn new_with_keyframes(
        sink: Option<Box<CompletedCopperListSink<P>>>,
        keyframe_sink: Option<Box<CompletedKeyFrameSink>>,
    ) -> CuResult<Self>
    where
        P: CuListZeroedInit,
    {
        crate::planner::validate_copperlist_capacity(1, P::LOOKAHEAD, 0, NBCL)?;
        Ok(Self {
            #[cfg(feature = "telemetry")]
            manual: None,
            inner: (!P::DISTRIBUTED).then(CuListsManager::new),
            #[cfg(feature = "std")]
            arena: ArenaPool::new(if P::DISTRIBUTED { NBCL } else { 0 }),
            keyframe_sink,
            #[cfg(feature = "std")]
            next_distributed_id: 0,
            last_keyframe_bytes: 0,
            sink,
            #[cfg(feature = "remote-debug")]
            last_completed_encoded: None,
            last_encoded_bytes: 0,
            last_handle_bytes: 0,
        })
    }

    #[cfg(feature = "telemetry")]
    #[doc(hidden)]
    pub fn enable_manual_output(&mut self, captures: u16, frames: u16) -> CuResult<()>
    where
        P: CuListZeroedInit,
    {
        if P::DISTRIBUTED || self.next_cl_id() != 0 {
            return Err("manual telemetry requires an idle serial runtime".into());
        }
        self.manual = Some(crate::manual_output::ManualOutput::new(captures, frames)?);
        self.inner = None;
        Ok(())
    }
    #[cfg(feature = "telemetry")]
    #[doc(hidden)]
    pub fn prepare_manual_keyframes(&mut self, keyframes: &KeyFramesManager) -> CuResult<()> {
        if let (Some(manual), Some(frame)) = (&mut self.manual, &keyframes.inner) {
            manual.prepare_frames(frame.serialized_tasks.capacity())?;
        }
        Ok(())
    }
    #[cfg(feature = "telemetry")]
    #[doc(hidden)]
    pub fn service_manual_output(
        &mut self,
        send: impl FnOnce(crate::manual_output::ManualRecord<'_, P>) -> CuResult<()>,
    ) -> CuResult<()> {
        if let Some(manual) = &mut self.manual {
            manual.service(send)?;
        }
        Ok(())
    }
    pub fn next_cl_id(&self) -> u64 {
        #[cfg(feature = "telemetry")]
        if let Some(manual) = &self.manual {
            return manual.next_cl_id();
        }
        #[cfg(feature = "std")]
        {
            self.inner
                .as_ref()
                .map_or(self.next_distributed_id, CuListsManager::next_cl_id)
        }
        #[cfg(not(feature = "std"))]
        {
            self.inner.as_ref().expect("serial storage").next_cl_id()
        }
    }

    #[cfg(feature = "std")]
    pub fn note_admission(&mut self, next_id: u64) {
        self.next_distributed_id = self.next_distributed_id.max(next_id);
    }

    /// Aligns an idle allocator to a continuity-validated recorded boundary.
    /// Generated replay calls this off the real-time path.
    pub fn prepare_recorded_replay(&mut self, next_id: u64) -> CuResult<()> {
        if !self.inner.as_ref().is_none_or(CuListsManager::is_empty) {
            return Err(CuError::from(
                "Cannot reposition replay with active CopperLists",
            ));
        }
        #[cfg(feature = "telemetry")]
        if let Some(manual) = &mut self.manual {
            if manual.current().is_some() {
                return Err("Cannot reposition replay with active CopperLists".into());
            }
            if manual.next_cl_id() != next_id {
                manual.restart(next_id);
            }
        }
        if let Some(inner) = &mut self.inner
            && inner.next_cl_id() != next_id
        {
            inner.set_next_replay_id(next_id);
        }
        #[cfg(feature = "std")]
        if self.next_distributed_id != next_id {
            self.next_distributed_id = next_id;
            if let Some(slots) = &mut self.arena.dispatch {
                slots.restart(next_id);
            }
        }
        Ok(())
    }

    pub fn last_cl_id(&self) -> u64 {
        self.next_cl_id().saturating_sub(1)
    }

    pub fn peek(&self) -> Option<&CopperList<P>> {
        #[cfg(feature = "telemetry")]
        if let Some(manual) = &self.manual {
            return manual.current();
        }
        self.inner.as_ref().and_then(CuListsManager::peek)
    }

    #[cfg(feature = "remote-debug")]
    pub fn last_completed_encoded(&self) -> Option<&[u8]> {
        self.last_completed_encoded.as_deref()
    }

    #[cfg(not(feature = "remote-debug"))]
    pub fn last_completed_encoded(&self) -> Option<&[u8]> {
        None
    }

    #[cfg(feature = "remote-debug")]
    pub fn set_last_completed_encoded(&mut self, snapshot: Option<Vec<u8>>) {
        self.last_completed_encoded = snapshot;
    }

    #[cfg(not(feature = "remote-debug"))]
    pub fn set_last_completed_encoded(&mut self, _snapshot: Option<Vec<u8>>) {}

    pub fn create_with_window(&mut self) -> CuResult<(&mut CopperList<P>, FutureLists<'_, P>)>
    where
        P: CuListZeroedInit,
    {
        #[cfg(feature = "telemetry")]
        if let Some(manual) = &mut self.manual {
            return manual.create_with_window();
        }
        self.inner
            .as_mut()
            .expect("serial storage")
            .create_with_window()
            .ok_or_else(|| CuError::from("Ran out of space for copper lists"))
    }

    pub fn create(&mut self) -> CuResult<&mut CopperList<P>>
    where
        P: CuListZeroedInit,
    {
        #[cfg(feature = "telemetry")]
        if let Some(manual) = &mut self.manual {
            return manual.create();
        }
        self.inner
            .as_mut()
            .expect("serial storage")
            .create()
            .ok_or_else(|| CuError::from("Ran out of space for copper lists"))
    }

    pub fn end_of_processing(&mut self, culistid: u64) -> CuResult<()> {
        self.finish_serial_output(culistid, None)
    }

    #[doc(hidden)]
    pub fn end_of_processing_with_keyframes(
        &mut self,
        culistid: u64,
        keyframes: &mut KeyFramesManager,
    ) -> CuResult<()> {
        let capture = keyframes.is_capturing(culistid);
        let frame = keyframes
            .inner
            .as_mut()
            .filter(|frame| capture && frame.culistid == culistid);
        let result = self.finish_serial_output(culistid, frame);
        keyframes.locked = false;
        result
    }

    #[doc(hidden)]
    pub fn poll_keyframes(&mut self, _: &mut KeyFramesManager) -> CuResult<()> {
        Ok(())
    }

    #[doc(hidden)]
    pub fn reclaim_keyframes(&mut self, _: &mut KeyFramesManager) -> CuResult<()> {
        Ok(())
    }

    pub const fn dropped_keyframes_total(&self) -> u64 {
        #[cfg(feature = "telemetry")]
        if let Some(manual) = &self.manual {
            return manual.frame_drops;
        }
        0
    }

    fn finish_serial_output(
        &mut self,
        culistid: u64,
        keyframe: Option<&mut KeyFrame>,
    ) -> CuResult<()> {
        #[cfg(feature = "telemetry")]
        if let Some(manual) = &mut self.manual {
            let list = manual
                .current_mut()
                .filter(|list| list.id == culistid)
                .ok_or_else(|| CuError::from("missing completed capture"))?;
            list.change_state(CopperListState::BeingSerialized);
            #[cfg(feature = "remote-debug")]
            {
                self.last_completed_encoded = Some(encode_completed_copperlist_snapshot(list)?);
            }
            let output = write_completed_output(
                &mut self.sink,
                &mut self.keyframe_sink,
                list,
                keyframe.as_deref(),
            );
            match output {
                Ok((encoded, handles, frames)) => {
                    self.last_encoded_bytes = encoded;
                    self.last_handle_bytes = handles;
                    self.last_keyframe_bytes = frames;
                    manual.complete(keyframe);
                    return Ok(());
                }
                Err(error) => {
                    manual.discard();
                    return Err(error);
                }
            }
        }
        let keyframe = keyframe.as_deref();

        #[cfg(debug_assertions)]
        self.debug_assert_end_of_processing_target(culistid);

        let mut is_top = true;
        let mut nb_done = 0;
        self.last_encoded_bytes = 0;
        self.last_handle_bytes = 0;
        #[cfg(feature = "remote-debug")]
        let last_completed_encoded = &mut self.last_completed_encoded;
        for cl in self.inner.as_mut().expect("serial storage").iter_mut() {
            if cl.id == culistid && cl.get_state() == CopperListState::Processing {
                cl.change_state(CopperListState::DoneProcessing);
                #[cfg(feature = "remote-debug")]
                {
                    *last_completed_encoded = Some(encode_completed_copperlist_snapshot(cl)?);
                }
            }
            if is_top && cl.get_state() == CopperListState::DoneProcessing {
                cl.change_state(CopperListState::BeingSerialized);
                let (encoded, handles, keyframe_bytes) = write_completed_output(
                    &mut self.sink,
                    &mut self.keyframe_sink,
                    cl,
                    keyframe.filter(|keyframe| keyframe.culistid == cl.id),
                )?;
                self.last_encoded_bytes = encoded;
                self.last_handle_bytes = handles;
                self.last_keyframe_bytes = keyframe_bytes;
                cl.change_state(CopperListState::Free);
                nb_done += 1;
            } else {
                is_top = false;
            }
        }
        for _ in 0..nb_done {
            let _ = self.inner.as_mut().expect("serial storage").pop();
        }
        Ok(())
    }

    #[doc(hidden)]
    pub fn discard_reservations(&mut self) {
        #[cfg(feature = "telemetry")]
        if let Some(manual) = &mut self.manual {
            manual.restart(manual.next_cl_id());
        }
        if let Some(inner) = &mut self.inner {
            inner.discard_reservations();
        }
        #[cfg(feature = "std")]
        if let Some(slots) = &mut self.arena.dispatch {
            slots.restart(self.next_distributed_id);
        }
    }

    /// Recycles the current serial iteration without publishing its partial output.
    #[doc(hidden)]
    pub fn discard_current(&mut self) {
        #[cfg(feature = "telemetry")]
        if let Some(manual) = &mut self.manual {
            manual.discard();
            return;
        }
        if let Some(inner) = &mut self.inner
            && inner.peek().is_some_and(|culist| {
                matches!(
                    culist.get_state(),
                    CopperListState::Initialized | CopperListState::Processing
                )
            })
            && let Some(culist) = inner.pop()
        {
            culist.change_state(CopperListState::Free);
        }
    }

    pub fn finish_pending(&mut self) -> CuResult<()> {
        Ok(())
    }

    pub fn available_copper_lists(&mut self) -> CuResult<usize> {
        #[cfg(feature = "telemetry")]
        if let Some(manual) = &self.manual {
            return Ok(manual.available());
        }
        if let Some(inner) = &self.inner {
            return Ok(inner.available());
        }
        #[cfg(feature = "std")]
        {
            Ok(self.arena.available())
        }
        #[cfg(not(feature = "std"))]
        {
            Ok(0)
        }
    }

    #[inline]
    pub const fn dropped_copperlists_total(&self) -> u64 {
        #[cfg(feature = "telemetry")]
        if let Some(manual) = &self.manual {
            return manual.drops;
        }
        0
    }

    #[cfg(feature = "std")]
    pub fn submit_slot(
        &mut self,
        mut culist: CuSlotLease<P>,
    ) -> CuResult<OwnedCopperListSubmission<P>> {
        #[cfg(debug_assertions)]
        debug_assert_processing_completion_state(culist.as_ref(), "sync slot completion");

        culist.change_state(CopperListState::DoneProcessing);
        culist.change_state(CopperListState::BeingSerialized);
        let output = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            write_completed_output(
                &mut self.sink,
                &mut self.keyframe_sink,
                &culist,
                culist.keyframe().filter(|keyframe| keyframe.is_active()),
            )
        }))
        .unwrap_or_else(|panic| {
            Err(CuError::from(crate::monitoring::panic_payload_to_string(
                panic.as_ref(),
            )))
        });
        let (encoded, handles, keyframes) = match output {
            Ok(stats) => stats,
            Err(error) => {
                culist.change_state(CopperListState::Free);
                self.arena.free.push(culist);
                return Err(error);
            }
        };
        self.last_encoded_bytes = encoded;
        self.last_handle_bytes = handles;
        self.last_keyframe_bytes = keyframes;
        culist.change_state(CopperListState::Free);
        Ok(OwnedCopperListSubmission::Recycled(culist))
    }

    #[cfg(feature = "std")]
    pub fn try_reclaim_slot(&mut self) -> CuResult<Option<CuSlotLease<P>>> {
        Ok(None)
    }

    #[cfg(feature = "std")]
    pub const fn has_pending_slots(&self) -> bool {
        false
    }

    #[cfg(feature = "std")]
    pub fn wait_reclaim_slot(&mut self) -> CuResult<CuSlotLease<P>> {
        Err(CuError::from(
            "Synchronous CopperList I/O cannot block waiting for slot completions",
        ))
    }

    #[cfg(feature = "std")]
    pub fn finish_pending_slots(&mut self) -> CuResult<Vec<CuSlotLease<P>>> {
        Ok(Vec::new())
    }

    #[cfg(feature = "std")]
    pub fn finish_pending_with(&mut self, _reclaim: impl FnMut(CuSlotLease<P>)) -> CuResult<()> {
        Ok(())
    }

    #[cfg(debug_assertions)]
    fn debug_assert_end_of_processing_target(&self, culistid: u64) {
        let mut matches = 0usize;
        let mut state = None;
        for cl in self.inner.as_ref().expect("serial storage").iter() {
            if cl.id == culistid {
                matches += 1;
                state = Some(cl.get_state());
            }
        }

        assert_eq!(
            matches, 1,
            "sync end_of_processing expected exactly one active CopperList #{culistid}, found {matches}"
        );
        assert_eq!(
            state,
            Some(CopperListState::Processing),
            "sync end_of_processing expected CopperList #{culistid} to be Processing, found {:?}",
            state
        );
    }
}

#[cfg(feature = "std")]
impl<P: CopperListTuple + Default, const NBCL: usize> SyncCopperListsManager<P, NBCL> {
    pub fn take_dispatch_slots(&mut self) -> DispatchSlots<P>
    where
        P: CuListZeroedInit,
    {
        self.arena.take_dispatch(NBCL, self.next_cl_id())
    }

    pub fn finish_dispatch(&mut self, mut slots: DispatchSlots<P>) -> CuResult<()>
    where
        P: CuListZeroedInit,
    {
        let result = self.finish_pending_with(|lease| slots.recycle(lease));
        self.arena.finish_dispatch(slots);
        result
    }

    pub fn admit_iteration_slot(&mut self) -> CuResult<CuSlotLease<P>>
    where
        P: CuListZeroedInit,
    {
        let id = self.next_cl_id();
        let slot = self
            .arena
            .try_admit(id)?
            .ok_or_else(|| CuError::from("No free CopperList for admission"))?;
        self.note_admission(id + 1);
        Ok(slot)
    }

    pub fn acquire_iteration_slot(&mut self) -> CuResult<CuSlotLease<P>> {
        self.arena
            .free
            .pop()
            .ok_or_else(|| CuError::from("CopperList arena has no free slot"))
    }

    pub fn prepare_keyframes(&mut self, capacities: &[usize]) {
        self.arena.prepare_keyframes(capacities);
    }

    pub fn recycle_slot(&mut self, slot: CuSlotLease<P>) {
        self.arena.free.push(slot);
    }

    pub fn take_execution_slots(&mut self) -> Vec<CuSlotLease<P>> {
        core::mem::take(&mut self.arena.free)
    }

    pub fn return_execution_slots(&mut self, mut slots: Vec<CuSlotLease<P>>) {
        slots.append(&mut self.arena.free);
        self.arena.free = slots;
    }
}

/// Result of handing an owned boxed CopperList to the runtime-side CL I/O path.
#[cfg(feature = "std")]
#[doc(hidden)]
pub enum OwnedCopperListSubmission<P: CopperListTuple> {
    /// The CL has been fully handled and can be recycled immediately by the caller.
    Recycled(CuSlotLease<P>),
    /// The CL was queued asynchronously and will be returned by a later reclaim call.
    Pending,
}

#[cfg(all(feature = "std", feature = "async-cl-io"))]
struct RuntimeOutputItem<P: CopperListTuple> {
    culist: CuSlotLease<P>,
    keyframe: Option<Box<KeyFrame>>,
}

#[cfg(all(feature = "std", feature = "async-cl-io"))]
struct AsyncCopperListCompletion<P: CopperListTuple> {
    item: RuntimeOutputItem<P>,
    sink_result: CuResult<(u64, u64, u64)>,
    #[cfg(feature = "remote-debug")]
    completed_snapshot: CuResult<Vec<u8>>,
}

#[cfg(all(feature = "std", feature = "async-cl-io"))]
struct AsyncOutputWorkerRunningGuard(Arc<AtomicBool>);

#[cfg(all(feature = "std", feature = "async-cl-io"))]
impl Drop for AsyncOutputWorkerRunningGuard {
    fn drop(&mut self) {
        self.0.store(false, Ordering::Release);
    }
}

/// Manages the lifecycle and completed-list sink on the asynchronous path.
#[cfg(all(feature = "std", feature = "async-cl-io"))]
#[doc(hidden)]
pub struct AsyncCopperListsManager<P: CopperListTuple + Default, const NBCL: usize> {
    arena: ArenaPool<P>,
    current: Option<CuSlotLease<P>>,
    #[cfg(feature = "remote-debug")]
    last_completed_encoded: Option<Vec<u8>>,
    #[cfg(all(
        feature = "mmap-writeback-stats",
        feature = "async-cl-io",
        target_os = "linux"
    ))]
    admission: Option<writeback::Admission>,
    serial_output_limit: usize,
    policy_drops: u64,
    keyframe_reserve_drops: u64,
    pending_count: usize,
    next_cl_id: u64,
    pending_producer: Option<Producer<RuntimeOutputItem<P>>>,
    completion_consumer: Option<Consumer<AsyncCopperListCompletion<P>>>,
    worker_handle: Option<JoinHandle<CuResult<()>>>,
    worker_thread: Option<Thread>,
    worker_shutdown: Option<Arc<AtomicBool>>,
    worker_running: Option<Arc<AtomicBool>>,
    dropped_copperlists_total: u64,
    /// Last local-log encoded size reported by the sink.
    pub last_encoded_bytes: u64,
    /// Last handle-backed payload bytes observed while the sink ran.
    pub last_handle_bytes: u64,
    pub last_keyframe_bytes: u64,
    distributed: bool,
    output_error: Option<CuError>,
    #[allow(clippy::vec_box)]
    returned_keyframes: Vec<Box<KeyFrame>>,
    dropped_keyframes_total: u64,
}

#[cfg(all(feature = "std", feature = "async-cl-io"))]
impl<P: CopperListTuple + Default, const NBCL: usize> AsyncCopperListsManager<P, NBCL> {
    pub fn reservation(&self, id: u64) -> Option<crate::copperlist::Reservation> {
        self.arena.dispatch.as_ref()?.reservation(id)
    }

    pub fn with_reserved_field<F, R>(
        &mut self,
        token: crate::copperlist::Reservation,
        field: fn(&mut P) -> &mut F,
        use_field: impl FnOnce(&mut F) -> R,
    ) -> Option<R> {
        self.arena
            .dispatch
            .as_mut()?
            .with_reserved_field(token, field, use_field)
    }

    #[doc(hidden)]
    pub fn close_output(&mut self) -> CuResult<()> {
        self.discard_reservations();
        self.shutdown_worker()
    }

    pub fn new(sink: Option<Box<CompletedCopperListSink<P>>>) -> CuResult<Self>
    where
        P: CuListZeroedInit + AsyncCopperListPayload + 'static,
    {
        Self::new_with_keyframes(sink, None)
    }

    pub fn new_with_keyframes(
        sink: Option<Box<CompletedCopperListSink<P>>>,
        keyframe_sink: Option<Box<CompletedKeyFrameSink>>,
    ) -> CuResult<Self>
    where
        P: CuListZeroedInit + AsyncCopperListPayload + 'static,
    {
        Self::with_outputs(
            sink,
            keyframe_sink,
            None,
            #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
            None,
        )
    }

    fn with_outputs(
        sink: Option<Box<CompletedCopperListSink<P>>>,
        keyframe_sink: Option<Box<CompletedKeyFrameSink>>,
        structured_log: Option<BufferedStructuredLog>,
        #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))] io: Option<
            cu29_unifiedlog::io_stats::LogIoMonitor,
        >,
    ) -> CuResult<Self>
    where
        P: CuListZeroedInit + AsyncCopperListPayload + 'static,
    {
        // Serial async output keeps one completed record and guarantees room for
        // the next complete window. The distributed dispatcher can wait for reclaim.
        let retained = usize::from(!P::DISTRIBUTED && (sink.is_some() || keyframe_sink.is_some()));
        crate::planner::validate_copperlist_capacity(1, P::LOOKAHEAD, retained, NBCL)?;

        let (
            pending_producer,
            completion_consumer,
            worker_handle,
            worker_thread,
            worker_shutdown,
            worker_running,
        ) = if sink.is_some() || keyframe_sink.is_some() {
            let mut sink = sink;
            let mut keyframe_sink = keyframe_sink;
            let handoff_capacity = NBCL.max(1);
            let (pending_producer, mut pending_consumer) =
                RingBuffer::<RuntimeOutputItem<P>>::new(handoff_capacity);
            let (mut completion_producer, completion_consumer) =
                RingBuffer::<AsyncCopperListCompletion<P>>::new(handoff_capacity);
            let worker_shutdown = Arc::new(AtomicBool::new(false));
            let worker_running = Arc::new(AtomicBool::new(true));
            let shutdown = worker_shutdown.clone();
            let running = worker_running.clone();
            let worker_log = structured_log.clone();
            let worker_handle = std::thread::Builder::new()
                .name("cu-output".to_string())
                .spawn(move || {
                    let _running_guard = AsyncOutputWorkerRunningGuard(running);
                    let mut output_error: Option<CuError> = None;
                    loop {
                        let drained_text = worker_log
                            .as_ref()
                            .is_some_and(BufferedStructuredLog::drain_pending);
                        let mut item = match pending_consumer.pop() {
                            Ok(culist) => culist,
                            Err(PopError::Empty) => {
                                if shutdown.load(Ordering::Acquire) {
                                    break;
                                }
                                // Destination I/O may have consumed an unpark token.
                                // Check for a second text batch before sleeping.
                                if !drained_text {
                                    std::thread::park();
                                }
                                continue;
                            }
                        };
                        #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
                        let service = io.as_ref().map(|_| std::time::Instant::now());
                        let culist = &mut item.culist;
                        #[cfg(feature = "remote-debug")]
                        let completed_snapshot =
                            std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                                culist.change_state(CopperListState::DoneProcessing);
                                encode_completed_copperlist_snapshot(culist)
                            }))
                            .unwrap_or_else(|_| {
                                Err(CuError::from("Runtime output snapshot panicked"))
                            });
                        culist.change_state(CopperListState::BeingSerialized);
                        let sink_result = if let Some(error) = &output_error {
                            Err(error.clone())
                        } else {
                            std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                                write_completed_output(
                                    &mut sink,
                                    &mut keyframe_sink,
                                    culist,
                                    item.keyframe.as_deref().or_else(|| {
                                        culist.keyframe().filter(|keyframe| keyframe.is_active())
                                    }),
                                )
                            }))
                            .unwrap_or_else(|_| Err(CuError::from("Runtime output sink panicked")))
                        };
                        #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
                        if let (Some(start), Some(io), Ok((encoded, _, _))) =
                            (service, &io, &sink_result)
                        {
                            io.record_output_service(start.elapsed(), *encoded);
                        }
                        if let Err(error) = &sink_result {
                            output_error.get_or_insert_with(|| error.clone());
                        }
                        #[cfg(feature = "remote-debug")]
                        if let Err(error) = &completed_snapshot {
                            output_error.get_or_insert_with(|| error.clone());
                        }
                        let mut completion = AsyncCopperListCompletion {
                            item,
                            sink_result,
                            #[cfg(feature = "remote-debug")]
                            completed_snapshot,
                        };
                        loop {
                            match completion_producer.push(completion) {
                                Ok(()) => break,
                                Err(PushError::Full(returned)) => {
                                    completion = returned;
                                    std::thread::yield_now();
                                }
                            }
                        }
                    }
                    let structured = if let Some(mut log) = worker_log {
                        log.set_worker(None);
                        log.flush()
                    } else {
                        Ok(())
                    };
                    let flushed = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                        flush_completed_output(&mut sink, &mut keyframe_sink)
                    }))
                    .unwrap_or_else(|_| Err(CuError::from("Runtime output flush panicked")));
                    combine_output_results(
                        output_error.map_or(Ok(()), Err),
                        combine_output_results(flushed, structured),
                    )
                })
                .map_err(|e| {
                    CuError::from("Failed to spawn async CopperList serializer thread")
                        .add_cause(e.to_string().as_str())
                })?;
            let worker_thread = worker_handle.thread().clone();
            if let Some(log) = structured_log {
                log.set_worker(Some(worker_thread.clone()));
            }
            (
                Some(pending_producer),
                Some(completion_consumer),
                Some(worker_handle),
                Some(worker_thread),
                Some(worker_shutdown),
                Some(worker_running),
            )
        } else {
            (None, None, None, None, None, None)
        };

        Ok(Self {
            arena: ArenaPool::new(NBCL),
            current: None,
            #[cfg(feature = "remote-debug")]
            last_completed_encoded: None,
            #[cfg(all(
                feature = "mmap-writeback-stats",
                feature = "async-cl-io",
                target_os = "linux"
            ))]
            admission: None,
            policy_drops: 0,
            keyframe_reserve_drops: 0,
            pending_count: 0,
            next_cl_id: 0,
            pending_producer,
            completion_consumer,
            worker_handle,
            worker_thread,
            worker_shutdown,
            worker_running,
            dropped_copperlists_total: 0,
            last_encoded_bytes: 0,
            last_handle_bytes: 0,
            last_keyframe_bytes: 0,
            distributed: P::DISTRIBUTED,
            serial_output_limit: NBCL.saturating_sub(P::LOOKAHEAD).saturating_sub(1),
            output_error: None,
            returned_keyframes: Vec::with_capacity(ASYNC_KEYFRAME_HANDOFF_CAPACITY),
            dropped_keyframes_total: 0,
        })
    }

    pub fn take_dispatch_slots(&mut self) -> DispatchSlots<P>
    where
        P: CuListZeroedInit,
    {
        self.arena.take_dispatch(NBCL, self.next_cl_id())
    }

    pub fn finish_dispatch(&mut self, mut slots: DispatchSlots<P>) -> CuResult<()>
    where
        P: CuListZeroedInit,
    {
        let result = self.finish_pending_with(|lease| slots.recycle(lease));
        self.arena.finish_dispatch(slots);
        result
    }

    pub fn admit_iteration_slot(&mut self) -> CuResult<CuSlotLease<P>>
    where
        P: CuListZeroedInit,
    {
        self.reclaim_completed()?;
        let id = self.next_cl_id();
        loop {
            if let Some(slot) = self.arena.try_admit(id)? {
                self.note_admission(id + 1);
                return Ok(slot);
            }
            if !self.has_pending_slots() {
                return Err("No free CopperList for admission".into());
            }
            self.wait_for_completion()?;
        }
    }

    pub fn acquire_iteration_slot(&mut self) -> CuResult<CuSlotLease<P>> {
        self.reclaim_completed()?;
        match self.arena.free.pop() {
            Some(slot) => Ok(slot),
            None => self.wait_reclaim_slot(),
        }
    }

    pub fn prepare_keyframes(&mut self, capacities: &[usize]) {
        self.arena.prepare_keyframes(capacities);
    }

    pub fn recycle_slot(&mut self, slot: CuSlotLease<P>) {
        self.arena.free.push(slot);
    }

    pub fn take_execution_slots(&mut self) -> Vec<CuSlotLease<P>> {
        core::mem::take(&mut self.arena.free)
    }

    pub fn return_execution_slots(&mut self, mut slots: Vec<CuSlotLease<P>>) {
        slots.append(&mut self.arena.free);
        self.arena.free = slots;
    }

    pub fn note_admission(&mut self, next_id: u64) {
        self.next_cl_id = self.next_cl_id.max(next_id);
    }

    pub fn next_cl_id(&self) -> u64 {
        self.next_cl_id
    }

    /// Drains offline replay output before moving to a validated recorded boundary.
    /// This may wait for the worker; generated production task steps never call it.
    pub fn prepare_recorded_replay(&mut self, next_id: u64) -> CuResult<()> {
        self.finish_pending()?;
        if self.next_cl_id == next_id {
            return Ok(());
        }
        self.next_cl_id = next_id;
        if let Some(slots) = &mut self.arena.dispatch {
            slots.restart(next_id);
        }
        Ok(())
    }

    pub fn last_cl_id(&self) -> u64 {
        self.next_cl_id.saturating_sub(1)
    }

    pub fn peek(&self) -> Option<&CopperList<P>> {
        self.current.as_deref()
    }

    #[cfg(feature = "remote-debug")]
    pub fn last_completed_encoded(&self) -> Option<&[u8]> {
        self.last_completed_encoded.as_deref()
    }

    #[cfg(not(feature = "remote-debug"))]
    pub fn last_completed_encoded(&self) -> Option<&[u8]> {
        None
    }

    #[cfg(feature = "remote-debug")]
    pub fn set_last_completed_encoded(&mut self, snapshot: Option<Vec<u8>>) {
        self.last_completed_encoded = snapshot;
    }

    #[cfg(not(feature = "remote-debug"))]
    pub fn set_last_completed_encoded(&mut self, _snapshot: Option<Vec<u8>>) {}

    pub fn create_with_window(&mut self) -> CuResult<(&mut CopperList<P>, FutureLists<'_, P>)>
    where
        P: CuListZeroedInit,
    {
        if P::LOOKAHEAD == 0 {
            return Err("This mission has no future CopperLists".into());
        }
        let source = self.create()?.id;
        let current = self.current.as_deref_mut().expect("admitted serial list");
        let slots = self
            .arena
            .dispatch
            .as_mut()
            .expect("prepared serial window");
        Ok((
            current,
            FutureLists(crate::copperlist::FutureStorage::Arena { source, slots }),
        ))
    }

    pub fn create(&mut self) -> CuResult<&mut CopperList<P>>
    where
        P: CuListZeroedInit,
    {
        if self.current.is_some() {
            return Err(CuError::from(
                "Attempted to create a CopperList while another one is still active",
            ));
        }

        if P::LOOKAHEAD > 0 {
            self.current = Some(self.admit_iteration_slot()?);
            return Ok(self.current.as_deref_mut().expect("admitted serial slot"));
        }
        self.reclaim_completed()?;

        let culist = self.arena.free.pop().ok_or_else(|| {
            CuError::from("CopperList output handoff exhausted the slot reserved for execution")
        })?;
        self.current = Some(culist);

        let current = self
            .current
            .as_mut()
            .expect("current CopperList is missing");
        current.reset(self.next_cl_id);
        self.next_cl_id += 1;
        Ok(current.as_mut())
    }

    pub fn end_of_processing(&mut self, culistid: u64) -> CuResult<()> {
        self.reclaim_completed()?;
        self.finish_serial_output(culistid, None)
    }

    fn return_keyframes(&mut self, keyframes: &mut KeyFramesManager) {
        keyframes.spares.append(&mut self.returned_keyframes);
    }

    #[doc(hidden)]
    pub fn poll_keyframes(&mut self, keyframes: &mut KeyFramesManager) -> CuResult<()> {
        let result = self.reclaim_completed();
        self.return_keyframes(keyframes);
        result
    }

    #[doc(hidden)]
    pub fn reclaim_keyframes(&mut self, keyframes: &mut KeyFramesManager) -> CuResult<()> {
        let result = self.finish_pending();
        self.return_keyframes(keyframes);
        result
    }

    pub const fn dropped_keyframes_total(&self) -> u64 {
        self.dropped_keyframes_total
    }

    #[doc(hidden)]
    pub fn end_of_processing_with_keyframes(
        &mut self,
        culistid: u64,
        keyframes: &mut KeyFramesManager,
    ) -> CuResult<()> {
        self.reclaim_completed()?;
        self.return_keyframes(keyframes);
        if keyframes.capture_rejected == Some(culistid) {
            let culist = self
                .current
                .take()
                .ok_or_else(|| CuError::from("Missing rejected CopperList"))?;
            let recycled = self.drop_copperlist(RuntimeOutputItem {
                culist,
                keyframe: None,
            });
            self.dropped_keyframes_total = self.dropped_keyframes_total.saturating_add(1);
            if let OwnedCopperListSubmission::Recycled(culist) = recycled {
                self.arena.free.push(culist);
            }
            return Ok(());
        }
        let keyframe = if keyframes.completed_keyframe(culistid).is_some() {
            let Some(mut spare) = keyframes.spares.pop() else {
                let culist = self
                    .current
                    .take()
                    .ok_or_else(|| CuError::from("Missing completed CopperList"))?;
                let recycled = self.drop_copperlist(RuntimeOutputItem {
                    culist,
                    keyframe: None,
                });
                self.dropped_keyframes_total = self.dropped_keyframes_total.saturating_add(1);
                if let OwnedCopperListSubmission::Recycled(culist) = recycled {
                    self.arena.free.push(culist);
                }
                keyframes.locked = false;
                return Ok(());
            };
            core::mem::swap(keyframes.inner.as_mut().unwrap(), spare.as_mut());
            Some(spare)
        } else {
            None
        };
        keyframes.locked = false;
        self.finish_serial_output(culistid, keyframe)
    }

    fn finish_serial_output(
        &mut self,
        culistid: u64,
        keyframe: Option<Box<KeyFrame>>,
    ) -> CuResult<()> {
        let mut culist = self.current.take().ok_or_else(|| {
            CuError::from("Attempted to finish processing without an active CopperList")
        })?;

        if culist.id != culistid {
            let actual_id = culist.id;
            self.current = Some(culist);
            if let Some(keyframe) = keyframe {
                self.returned_keyframes.push(keyframe);
            }
            return Err(CuError::from(format!(
                "Attempted to finish CopperList #{culistid} while CopperList #{actual_id} is active",
            )));
        }
        #[cfg(debug_assertions)]
        debug_assert_processing_completion_state(culist.as_ref(), "async end_of_processing");

        culist.change_state(CopperListState::DoneProcessing);
        self.last_encoded_bytes = 0;
        self.last_handle_bytes = 0;

        match self.try_submit(RuntimeOutputItem { culist, keyframe })? {
            OwnedCopperListSubmission::Recycled(culist) => self.arena.free.push(culist),
            OwnedCopperListSubmission::Pending => {}
        }

        Ok(())
    }

    pub fn discard_reservations(&mut self) {
        if let Some(slots) = &mut self.arena.dispatch {
            slots.restart(self.next_cl_id);
        }
    }

    /// Recycles the current serial iteration without publishing its partial output.
    #[doc(hidden)]
    pub fn discard_current(&mut self) {
        if let Some(mut culist) = self.current.take() {
            culist.change_state(CopperListState::Free);
            self.arena.free.push(culist);
        }
    }

    pub fn finish_pending(&mut self) -> CuResult<()> {
        if self.current.is_some() {
            return Err(CuError::from(
                "Cannot flush CopperList I/O while a CopperList is still active",
            ));
        }

        while self.pending_count > 0 {
            self.wait_for_completion()?;
        }
        self.output_error.clone().map_or(Ok(()), Err)
    }

    pub fn available_copper_lists(&mut self) -> CuResult<usize> {
        self.reclaim_completed()?;
        Ok(self.arena.available())
    }

    #[inline]
    pub const fn dropped_copperlists_total(&self) -> u64 {
        self.dropped_copperlists_total
    }

    pub fn submit_slot(
        &mut self,
        mut culist: CuSlotLease<P>,
    ) -> CuResult<OwnedCopperListSubmission<P>> {
        #[cfg(debug_assertions)]
        debug_assert_processing_completion_state(culist.as_ref(), "async slot completion");
        culist.change_state(CopperListState::DoneProcessing);
        self.last_encoded_bytes = 0;
        self.last_handle_bytes = 0;

        self.try_submit(RuntimeOutputItem {
            culist,
            keyframe: None,
        })
    }

    fn try_submit(
        &mut self,
        mut item: RuntimeOutputItem<P>,
    ) -> CuResult<OwnedCopperListSubmission<P>> {
        let Some(pending_producer) = self.pending_producer.as_mut() else {
            item.culist.change_state(CopperListState::Free);
            if let Some(keyframe) = item.keyframe {
                self.returned_keyframes.push(keyframe);
            }
            return Ok(OwnedCopperListSubmission::Recycled(item.culist));
        };

        // Keep the next serial execution and reservation window available. Queue capacity alone cannot enforce this because a
        // record may be in the worker or waiting on the completion channel.
        if !self.distributed && self.pending_count >= self.serial_output_limit {
            return Ok(self.drop_copperlist(item));
        }

        #[cfg(all(
            feature = "mmap-writeback-stats",
            feature = "async-cl-io",
            target_os = "linux"
        ))]
        if let Some(policy) = self.admission.as_mut()
            && item.keyframe.is_none()
            && !item.culist.keyframe().is_some_and(|k| k.is_active())
        {
            if self.serial_output_limit > 1
                && self.pending_count >= self.serial_output_limit - 1
                && policy.reserves_keyframe_slot()
            {
                self.keyframe_reserve_drops += 1;
                return Ok(self.drop_copperlist(item));
            }
            if policy.shed(item.culist.id) {
                self.policy_drops += 1;
                return Ok(self.drop_copperlist(item));
            }
        }
        item.culist
            .change_state(CopperListState::QueuedForSerialization);
        match pending_producer.push(item) {
            Ok(()) => {
                self.pending_count += 1;
                #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
                if let Some(policy) = &self.admission {
                    policy.submitted();
                }
                if let Some(worker_thread) = self.worker_thread.as_ref() {
                    worker_thread.unpark();
                }
                Ok(OwnedCopperListSubmission::Pending)
            }
            Err(PushError::Full(item)) => Ok(self.drop_copperlist(item)),
        }
    }

    /// Subset of total drops deliberately shed before queue exhaustion.
    pub fn writeback_policy_drops(&self) -> u64 {
        self.policy_drops
    }

    /// Ordinary records recycled to keep a preallocated handoff slot for a keyframe.
    pub fn keyframe_reserve_drops(&self) -> u64 {
        self.keyframe_reserve_drops
    }

    fn drop_copperlist(&mut self, mut item: RuntimeOutputItem<P>) -> OwnedCopperListSubmission<P> {
        self.dropped_copperlists_total = self.dropped_copperlists_total.saturating_add(1);
        if let Some(keyframe) = item.keyframe {
            self.dropped_keyframes_total = self.dropped_keyframes_total.saturating_add(1);
            self.returned_keyframes.push(keyframe);
        } else if item
            .culist
            .keyframe()
            .is_some_and(|keyframe| keyframe.is_active())
        {
            self.dropped_keyframes_total = self.dropped_keyframes_total.saturating_add(1);
        }
        item.culist.change_state(CopperListState::Free);
        OwnedCopperListSubmission::Recycled(item.culist)
    }

    pub fn try_reclaim_slot(&mut self) -> CuResult<Option<CuSlotLease<P>>> {
        let pop_result = {
            let Some(completion_consumer) = self.completion_consumer.as_mut() else {
                return Ok(None);
            };
            completion_consumer.pop()
        };
        match pop_result {
            Ok(completion) => self.handle_completion(completion).map(Some),
            Err(PopError::Empty) => {
                if self.pending_count > 0
                    && self
                        .worker_running
                        .as_ref()
                        .is_some_and(|running| !running.load(Ordering::Acquire))
                {
                    Err(CuError::from(
                        "Async CopperList output worker stopped unexpectedly",
                    ))
                } else if self.pending_count == 0
                    && let Some(error) = &self.output_error
                {
                    Err(error.clone())
                } else {
                    Ok(None)
                }
            }
        }
    }

    pub fn has_pending_slots(&self) -> bool {
        self.pending_count > 0
    }

    pub fn wait_reclaim_slot(&mut self) -> CuResult<CuSlotLease<P>> {
        if self.completion_consumer.is_none() {
            return Err(CuError::from(
                "No async CopperList output worker is active to return a free slot",
            ));
        }
        loop {
            if let Some(culist) = self.try_reclaim_slot()? {
                return Ok(culist);
            }
            std::thread::yield_now();
        }
    }

    pub fn finish_pending_slots(&mut self) -> CuResult<Vec<CuSlotLease<P>>> {
        let mut reclaimed = Vec::with_capacity(self.pending_count);
        if self.current.is_some() {
            return Err(CuError::from(
                "Cannot flush CopperList I/O while a CopperList is still active",
            ));
        }
        while self.pending_count > 0 {
            reclaimed.push(self.wait_reclaim_slot()?);
        }
        if let Some(error) = &self.output_error {
            self.arena.free.extend(reclaimed);
            return Err(error.clone());
        }
        Ok(reclaimed)
    }

    pub fn finish_pending_with(&mut self, mut reclaim: impl FnMut(CuSlotLease<P>)) -> CuResult<()> {
        if self.current.is_some() {
            return Err(CuError::from(
                "Cannot flush CopperList I/O while a CopperList is still active",
            ));
        }
        while self.pending_count > 0 {
            reclaim(self.wait_reclaim_slot()?);
        }
        self.output_error.clone().map_or(Ok(()), Err)
    }

    fn reclaim_completed(&mut self) -> CuResult<()> {
        loop {
            let Some(culist) = self.try_reclaim_slot()? else {
                break;
            };
            self.arena.free.push(culist);
        }
        Ok(())
    }

    fn wait_for_completion(&mut self) -> CuResult<()> {
        let culist = self.wait_reclaim_slot()?;
        self.arena.free.push(culist);
        Ok(())
    }

    fn handle_completion(
        &mut self,
        mut completion: AsyncCopperListCompletion<P>,
    ) -> CuResult<CuSlotLease<P>> {
        self.pending_count = self.pending_count.saturating_sub(1);
        match completion.sink_result {
            Ok((encoded, handles, keyframes)) => {
                self.last_encoded_bytes = encoded;
                self.last_handle_bytes = handles;
                self.last_keyframe_bytes = keyframes;
            }
            Err(error) => {
                self.output_error.get_or_insert(error);
            }
        }
        #[cfg(feature = "remote-debug")]
        match completion.completed_snapshot {
            Ok(snapshot) => self.last_completed_encoded = Some(snapshot),
            Err(error) => {
                self.output_error.get_or_insert(error);
            }
        }
        if let Some(keyframe) = completion.item.keyframe {
            self.returned_keyframes.push(keyframe);
        }
        completion.item.culist.change_state(CopperListState::Free);
        Ok(completion.item.culist)
    }

    fn shutdown_worker(&mut self) -> CuResult<()> {
        // An earlier sink failure must never bypass shutdown, wakeup, join, or flush.
        self.discard_current();
        let mut result = self.finish_pending();
        if let Some(shutdown) = self.worker_shutdown.as_ref() {
            shutdown.store(true, Ordering::Release);
        }
        if let Some(worker_thread) = self.worker_thread.as_ref() {
            worker_thread.unpark();
        }
        if let Some(worker_handle) = self.worker_handle.take() {
            let joined = worker_handle.join().unwrap_or_else(|_| {
                Err(CuError::from(
                    "Runtime output worker panicked while joining",
                ))
            });
            result = combine_output_results(result, joined);
        }
        self.pending_producer.take();
        self.worker_thread.take();
        self.worker_shutdown.take();
        self.worker_running.take();
        result
    }
}

#[cfg(all(feature = "std", feature = "async-cl-io"))]
impl<P: CopperListTuple + Default, const NBCL: usize> Drop for AsyncCopperListsManager<P, NBCL> {
    fn drop(&mut self) {
        let _ = self.shutdown_worker();
    }
}

#[cfg(all(feature = "std", debug_assertions))]
fn debug_assert_processing_completion_state<P: CopperListTuple>(
    culist: &CopperList<P>,
    context: &str,
) {
    assert_eq!(
        culist.get_state(),
        CopperListState::Processing,
        "{context} expected CopperList #{} to be Processing, found {}",
        culist.id,
        culist.get_state()
    );
}

#[cfg(all(feature = "std", feature = "async-cl-io"))]
#[doc(hidden)]
pub type CopperListsManager<P, const NBCL: usize> = AsyncCopperListsManager<P, NBCL>;

#[cfg(not(all(feature = "std", feature = "async-cl-io")))]
#[doc(hidden)]
pub type CopperListsManager<P, const NBCL: usize> = SyncCopperListsManager<P, NBCL>;

#[doc(hidden)]
#[cfg(any(feature = "static-config", test))]
pub mod fixed_keyframe;

/// Manages bounded task-state keyframe capture and output.
pub struct KeyFramesManager {
    distributed: bool,
    /// Per-component region capacities in generated restore order.
    #[doc(hidden)]
    pub capture_capacities: Vec<usize>,
    /// Active capture buffer. It is absent when no downstream consumer needs keyframes.
    inner: Option<KeyFrame>,

    /// Optional override for the timestamp to stamp the next keyframe (used by deterministic replay).
    forced_timestamp: Option<CuTime>,

    /// If set, reuse this keyframe verbatim (e.g., during replay) instead of re-freezing state.
    locked: bool,

    /// Standalone semantic sink. Runtime construction instead pairs output with its CL.
    sink: Option<Box<CompletedKeyFrameSink>>,
    #[cfg(all(feature = "std", feature = "async-cl-io"))]
    #[allow(clippy::vec_box)]
    spares: Vec<Box<KeyFrame>>,
    #[cfg(all(feature = "std", feature = "async-cl-io"))]
    capture_rejected: Option<u64>,

    /// Capture a keyframe at this CopperList interval.
    keyframe_interval: u32,

    /// Bytes written by the last completed keyframe output.
    pub last_encoded_bytes: u64,

    /// Cold-path sizing accumulator used to reserve the capture buffers before execution.
    capture_size_hint: usize,
    minimum_capture_capacity: usize,
}

const MIN_KEYFRAME_CAPTURE_CAPACITY: usize = 4 * 1024;
#[cfg(all(feature = "std", feature = "async-cl-io"))]
const ASYNC_KEYFRAME_HANDOFF_CAPACITY: usize = 2;

trait CapturePayload: core::ops::DerefMut<Target = [u8]> {
    fn append_bytes(&mut self, bytes: &[u8]) -> Result<(), EncodeError>;
    fn truncate_to(&mut self, len: usize);
}

impl CapturePayload for Vec<u8> {
    fn append_bytes(&mut self, bytes: &[u8]) -> Result<(), EncodeError> {
        if bytes.len() > self.capacity() - self.len() {
            return Err(EncodeError::UnexpectedEnd);
        }
        self.extend_from_slice(bytes);
        Ok(())
    }

    fn truncate_to(&mut self, len: usize) {
        self.truncate(len);
    }
}

struct PayloadWriter<'a, P>(&'a mut P);

impl<P: CapturePayload> Writer for PayloadWriter<'_, P> {
    fn write(&mut self, bytes: &[u8]) -> Result<(), EncodeError> {
        self.0.append_bytes(bytes)
    }
}

fn frozen_payload_size(item: &impl Freezable) -> Result<usize, EncodeError> {
    let mut encoder = EncoderImpl::new(SizeWriter::default(), bincode::config::standard());
    BincodeAdapter(item).encode(&mut encoder)?;
    Ok(encoder.into_writer().bytes_written)
}

impl KeyFramesManager {
    fn distributed(enabled: bool, keyframe_interval: u32) -> CuResult<Self> {
        if enabled && keyframe_interval == 0 {
            return Err(CuError::from("Keyframe interval cannot be zero"));
        }
        let mut manager = Self::new(None, keyframe_interval)?;
        manager.distributed = enabled;
        Ok(manager)
    }

    #[doc(hidden)]
    pub fn capture_interval(&self) -> u32 {
        self.keyframe_interval
    }

    #[doc(hidden)]
    pub fn new(sink: Option<Box<CompletedKeyFrameSink>>, keyframe_interval: u32) -> CuResult<Self> {
        if sink.is_some() && keyframe_interval == 0 {
            return Err(CuError::from(
                "Keyframe interval cannot be zero when a downstream consumer requires keyframes",
            ));
        }

        let enabled = sink.is_some();
        let mut manager = Self::capture_only(enabled, keyframe_interval)?;
        manager.sink = sink;
        Ok(manager)
    }

    fn capture_only(enabled: bool, keyframe_interval: u32) -> CuResult<Self> {
        if enabled && keyframe_interval == 0 {
            return Err(CuError::from("Keyframe interval cannot be zero"));
        }
        Ok(Self {
            distributed: false,
            capture_capacities: Vec::new(),
            inner: enabled.then(KeyFrame::new),
            forced_timestamp: None,
            locked: false,
            sink: None,
            #[cfg(all(feature = "std", feature = "async-cl-io"))]
            capture_rejected: None,
            #[cfg(all(feature = "std", feature = "async-cl-io"))]
            spares: if enabled {
                (0..ASYNC_KEYFRAME_HANDOFF_CAPACITY)
                    .map(|_| Box::new(KeyFrame::new()))
                    .collect()
            } else {
                Vec::new()
            },
            keyframe_interval,
            last_encoded_bytes: 0,
            capture_size_hint: KEYFRAME_PAYLOAD_HEADER.len(),
            minimum_capture_capacity: MIN_KEYFRAME_CAPTURE_CAPACITY,
        })
    }

    fn completed_keyframe(&self, culistid: u64) -> Option<&KeyFrame> {
        self.inner
            .as_ref()
            .filter(|keyframe| self.is_capturing(culistid) && keyframe.culistid == culistid)
    }

    fn is_keyframe_due(&self, culistid: u64) -> bool {
        (self.inner.is_some() || self.distributed)
            && culistid.is_multiple_of(self.keyframe_interval as u64)
    }

    fn is_capturing(&self, culistid: u64) -> bool {
        #[cfg(all(feature = "std", feature = "async-cl-io"))]
        if self.capture_rejected == Some(culistid) {
            return false;
        }
        self.is_keyframe_due(culistid)
    }

    #[inline]
    pub fn captures_keyframe(&self, culistid: u64) -> bool {
        self.is_keyframe_due(culistid)
    }

    /// Start a cold-path sizing pass for the next mission's keyframe buffer.
    #[doc(hidden)]
    pub fn begin_capture_preallocation(&mut self) {
        self.capture_size_hint = KEYFRAME_PAYLOAD_HEADER.len();
        self.capture_capacities.clear();
    }

    /// Include one component's current frozen size in the cold-path capacity estimate.
    #[doc(hidden)]
    pub fn include_capture_capacity(&mut self, item: &impl Freezable) -> CuResult<()> {
        if self.inner.is_none() && !self.distributed {
            return Ok(());
        }
        let payload_bytes = frozen_payload_size(item)
            .map_err(|_| CuError::from("Failed to size component keyframe state"))?;
        if self.distributed {
            self.capture_capacities.push(
                (KEYFRAME_FRAME_HEADER_LEN + payload_bytes)
                    .max(DISTRIBUTED_REGION_ALIGN)
                    .checked_next_power_of_two()
                    .ok_or_else(|| CuError::from("Keyframe region size overflow"))?,
            );
        }
        self.capture_size_hint = self
            .capture_size_hint
            .checked_add(KEYFRAME_FRAME_HEADER_LEN)
            .and_then(|size| size.checked_add(payload_bytes))
            .ok_or_else(|| CuError::from("Keyframe capture capacity overflow"))?;
        Ok(())
    }

    /// Reserve the capture buffer before entering the execution loop.
    #[doc(hidden)]
    pub fn finish_capture_preallocation(&mut self) -> CuResult<()> {
        if self.distributed {
            return Ok(());
        }
        if self.inner.is_none() {
            return Ok(());
        }
        let requested = self
            .capture_size_hint
            .max(self.minimum_capture_capacity)
            .checked_next_power_of_two()
            .ok_or_else(|| CuError::from("Keyframe capture capacity overflow"))?;
        reserve_keyframe_capacity(self.inner.as_mut().unwrap(), requested)?;
        #[cfg(all(feature = "std", feature = "async-cl-io"))]
        for spare in &mut self.spares {
            reserve_keyframe_capacity(spare, requested)?;
        }
        #[cfg(all(feature = "std", feature = "async-cl-io"))]
        if self.spares.len() != ASYNC_KEYFRAME_HANDOFF_CAPACITY {
            return Err(CuError::from(
                "Keyframe output worker did not return every capture buffer before preallocation",
            ));
        }
        Ok(())
    }

    /// Fallible reset used by generated runtimes so asynchronous worker failures
    /// are returned before a new keyframe capture starts.
    #[doc(hidden)]
    pub fn try_reset(&mut self, culistid: u64, clock: &RobotClock) -> CuResult<()> {
        if self.is_keyframe_due(culistid) {
            #[cfg(all(feature = "std", feature = "async-cl-io"))]
            {
                self.capture_rejected = None;
                if self.sink.is_none() && self.spares.is_empty() {
                    // Reject the paired CL at submission too. Avoid freezing a
                    // keyframe that cannot be handed off without waiting.
                    self.capture_rejected = Some(culistid);
                    self.forced_timestamp = None;
                    self.locked = false;
                    return Ok(());
                }
            }
            // If a recorded keyframe was preloaded for this CL, keep it as-is.
            let inner = self.inner.as_mut().unwrap();
            if self.locked && inner.culistid == culistid {
                return Ok(());
            }
            let ts = self.forced_timestamp.take().unwrap_or_else(|| clock.now());
            inner.reset(culistid, ts);
            self.locked = false;
        }
        Ok(())
    }

    /// Reset the capture buffer at a configured keyframe boundary.
    ///
    /// Generated runtimes use the fallible internal variant to surface output
    /// worker failures. This method preserves the existing direct-call API.
    pub fn reset(&mut self, culistid: u64, clock: &RobotClock) {
        let _ = self.try_reset(culistid, clock);
    }

    /// Force the timestamp of the next keyframe to a given value.
    #[cfg(feature = "std")]
    pub fn set_forced_timestamp(&mut self, ts: CuTime) {
        self.forced_timestamp = Some(ts);
    }

    pub fn freeze_task(&mut self, culistid: u64, task: &impl Freezable) -> CuResult<usize> {
        if self.is_capturing(culistid) {
            if self.locked {
                // We are replaying a recorded keyframe verbatim; don't mutate it.
                return Ok(0);
            }
            let inner = self.inner.as_mut().unwrap();
            if inner.culistid != culistid {
                return Err(CuError::from(format!(
                    "Freezing task for culistid {} but current keyframe is {}",
                    culistid, inner.culistid
                )));
            }
            let encoded = inner
                .add_frozen_task(task)
                .map_err(|e| CuError::from(format!("Failed to serialize task: {e}")))?;
            Ok(encoded)
        } else {
            Ok(0)
        }
    }

    /// Generic helper to freeze any `Freezable` state (task or bridge) into the current keyframe.
    pub fn freeze_any(&mut self, culistid: u64, item: &impl Freezable) -> CuResult<usize> {
        self.freeze_task(culistid, item)
    }

    /// Emit standalone output inline. Generated runtimes hand capture ownership to
    /// the CopperList output manager instead, in both placements.
    pub fn end_of_processing(&mut self, culistid: u64) -> CuResult<()> {
        self.last_encoded_bytes = 0;
        if self.completed_keyframe(culistid).is_some()
            && let Some(sink) = &mut self.sink
        {
            // Split borrows keep capture storage immutable while the semantic sink runs.
            sink.log(self.inner.as_ref().unwrap())?;
            self.last_encoded_bytes = sink.last_log_bytes().unwrap_or(0) as u64;
        }
        self.locked = false;
        Ok(())
    }

    /// Preload a recorded keyframe so it is logged verbatim on the matching CL.
    #[cfg(feature = "std")]
    pub fn lock_keyframe(&mut self, keyframe: &KeyFrame) {
        if let Some(inner) = self.inner.as_mut() {
            *inner = keyframe.clone();
            self.forced_timestamp = Some(keyframe.timestamp);
            self.locked = true;
        }
    }

    #[doc(hidden)]
    pub fn close_output(&mut self) -> CuResult<()> {
        let result = self.sink.as_mut().map_or(Ok(()), |sink| sink.flush());
        self.sink.take();
        result
    }
}

pub(crate) fn reserve_keyframe_capacity(keyframe: &mut KeyFrame, requested: usize) -> CuResult<()> {
    if keyframe.serialized_tasks.capacity() < requested {
        let additional = requested.saturating_sub(keyframe.serialized_tasks.len());
        keyframe
            .serialized_tasks
            .try_reserve_exact(additional)
            .map_err(|error| {
                CuError::from("Failed to preallocate keyframe capture buffer")
                    .add_cause(&error.to_string())
            })?;
    }
    Ok(())
}

/// This is the main structure that will be injected as a member of the Application struct.
/// CT is the tuple of all the tasks in order of execution.
/// CL is the type of the copper list, representing the input/output messages for all the tasks.
pub struct CuRuntime<CT, CB, P: CopperListTuple, M: CuMonitor, const NBCL: usize> {
    /// The base clock the runtime will be using to record time.
    clock: RobotClock,

    /// Compile-time subsystem identity for this Copper process.
    subsystem_code: u16,

    /// Deployment/runtime instance identity for this Copper process.
    #[doc(hidden)]
    pub instance_id: u32,

    /// The tuple of all the tasks in order of execution.
    #[doc(hidden)]
    pub tasks: CT,

    /// Tuple of all instantiated bridges.
    #[doc(hidden)]
    pub bridges: CB,

    /// Resource registry kept alive for tasks borrowing shared handles.
    #[doc(hidden)]
    pub resources: ResourceManager,

    /// Rayon thread pools owned by the runtime, indexed positionally to
    /// `runtime.thread_pools`. Reserved pools (e.g. `"rt"`) leave `None` slots.
    #[cfg(feature = "std")]
    #[doc(hidden)]
    pub thread_pools: Vec<Option<Arc<ThreadPool>>>,

    /// The runtime monitoring.
    #[doc(hidden)]
    pub monitor: M,

    /// Runtime-side execution progress probe for watchdog/diagnostic monitors.
    ///
    /// This probe is written from the generated execution plan before each component
    /// step. Monitors consume it asynchronously (typically from watchdog threads) to
    /// report the last known component/step/culist when the runtime appears stalled.
    #[cfg(feature = "std")]
    #[doc(hidden)]
    pub execution_probe: ExecutionProbeHandle,
    #[cfg(not(feature = "std"))]
    #[doc(hidden)]
    pub execution_probe: RuntimeExecutionProbe,

    /// Lifecycle manager and completed CopperList output boundary.
    #[doc(hidden)]
    pub copperlists_manager: CopperListsManager<P, NBCL>,

    /// Manager for capturing and consuming task-state keyframes.
    #[doc(hidden)]
    pub keyframes_manager: KeyFramesManager,

    /// Feature-gated container for deterministic multi-CopperList execution.
    #[cfg(all(feature = "std", feature = "parallel-rt"))]
    #[doc(hidden)]
    pub parallel_rt: ParallelRt<NBCL>,

    /// The runtime configuration controlling the behavior of the run loop
    #[doc(hidden)]
    pub runtime_config: RuntimeConfig,
}

/// To be able to share the clock we make the runtime a clock provider.
impl<
    CT,
    CB,
    P: CopperListTuple + CuListZeroedInit + Default + AsyncCopperListPayload,
    M: CuMonitor,
    const NBCL: usize,
> ClockProvider for CuRuntime<CT, CB, P, M, NBCL>
{
    fn get_clock(&self) -> RobotClock {
        self.clock.clone()
    }
}

impl<CT, CB, P: CopperListTuple, M: CuMonitor, const NBCL: usize> CuRuntime<CT, CB, P, M, NBCL> {
    /// Returns a clone of the runtime clock handle.
    #[inline]
    pub fn clock(&self) -> RobotClock {
        self.clock.clone()
    }

    /// Returns the runtime clock by reference for generated runtime code.
    #[doc(hidden)]
    #[inline]
    pub fn clock_ref(&self) -> &RobotClock {
        &self.clock
    }

    /// Returns the compile-time subsystem code for this process.
    #[inline]
    pub fn subsystem_code(&self) -> u16 {
        self.subsystem_code
    }

    /// Returns the configured runtime instance id for this process.
    #[inline]
    pub fn instance_id(&self) -> u32 {
        self.instance_id
    }
}

#[cfg(feature = "std")]
impl<
    'cfg,
    CT,
    CB,
    P: CopperListTuple + CuListZeroedInit + Default + AsyncCopperListPayload + 'static,
    M: CuMonitor,
    const NBCL: usize,
    TI,
    BI,
    MI,
    CLS,
    KFS,
> CuRuntimeBuilder<'cfg, CT, CB, P, M, NBCL, TI, BI, MI, CLS, KFS>
where
    TI: for<'c> Fn(
        &[Option<&'c ComponentConfig>],
        &mut ResourceManager,
        &[Option<Arc<ThreadPool>>],
    ) -> CuResult<CT>,
    BI: Fn(&CuConfig, &mut ResourceManager) -> CuResult<CB>,
    MI: Fn(&CuConfig, CuMonitoringMetadata, CuMonitoringRuntime) -> M,
    CLS: WriteStream<CopperList<P>> + 'static,
    KFS: WriteStream<KeyFrame> + 'static,
{
    #[cfg_attr(cu_optimize_setup, optimize(size))]
    pub fn build(self) -> CuResult<CuRuntime<CT, CB, P, M, NBCL>> {
        let Self {
            clock,
            config,
            mission,
            subsystem,
            instance_id,
            resources,
            thread_pools,
            log_io,
            #[cfg(all(
                feature = "mmap-writeback-stats",
                feature = "async-cl-io",
                target_os = "linux"
            ))]
            local_output_only,
            parts,
            copperlist_sink,
            keyframe_sink,
            output_requirements,
            #[cfg(feature = "async-cl-io")]
            structured_log,
        } = self;
        let mut resources =
            resources.ok_or_else(|| CuError::from("Resources missing from CuRuntimeBuilder"))?;
        let thread_pools = thread_pools.unwrap_or_default();

        #[cfg(feature = "static-config")]
        let all_instances_configs = parts.task_configs;
        #[cfg(not(feature = "static-config"))]
        let graph = config.get_graph(Some(mission))?;
        #[cfg(not(feature = "static-config"))]
        let all_instances_configs: Vec<Option<&ComponentConfig>> = graph
            .get_all_nodes()
            .iter()
            .map(|(_, node)| node.get_instance_config())
            .collect();

        let tasks = (parts.tasks_instanciator)(
            all_instances_configs.as_ref(),
            &mut resources,
            &thread_pools,
        )?;

        #[cfg(feature = "std")]
        let execution_probe = std::sync::Arc::new(RuntimeExecutionProbe::default());
        #[cfg(not(feature = "std"))]
        let execution_probe = RuntimeExecutionProbe::default();
        let monitor_metadata = CuMonitoringMetadata::new(
            CompactString::from(mission),
            parts.monitored_components,
            parts.culist_component_mapping,
            CopperListInfo::new(core::mem::size_of::<CopperList<P>>(), NBCL),
            (parts.topology)(config, mission)?,
            None,
        )?
        .with_subsystem_id(subsystem.id())
        .with_instance_id(instance_id);
        #[cfg(feature = "std")]
        let mut monitor_runtime =
            CuMonitoringRuntime::new(MonitorExecutionProbe::from_shared(execution_probe.clone()));
        #[cfg(not(feature = "std"))]
        let monitor_runtime = CuMonitoringRuntime::unavailable();
        #[cfg(all(
            feature = "mmap-writeback-stats",
            feature = "async-cl-io",
            target_os = "linux"
        ))]
        let admission = if local_output_only
            && !P::DISTRIBUTED
            && output_requirements.completed_copperlists()
        {
            config
                .logging
                .as_ref()
                .and_then(|l| l.shedding_lag_target_ms)
                .filter(|m| *m > 0)
                .zip(log_io.clone())
        } else {
            None
        };
        monitor_runtime.log_io = log_io;
        let monitor = (parts.monitor_instanciator)(config, monitor_metadata, monitor_runtime);
        let bridges = (parts.bridges_instanciator)(config, &mut resources)?;

        let copperlist_sink = output_requirements
            .completed_copperlists()
            .then(|| Box::new(copperlist_sink) as Box<CompletedCopperListSink<P>>);
        let keyframe_sink = output_requirements
            .keyframes()
            .then(|| Box::new(keyframe_sink) as Box<CompletedKeyFrameSink>);
        let keyframe_interval = config
            .logging
            .as_ref()
            .and_then(|logging| logging.keyframe_interval)
            .unwrap_or(DEFAULT_KEYFRAME_INTERVAL);

        let keyframes_manager = if P::DISTRIBUTED {
            KeyFramesManager::distributed(keyframe_sink.is_some(), keyframe_interval)?
        } else {
            let mut manager =
                KeyFramesManager::capture_only(keyframe_sink.is_some(), keyframe_interval)?;
            // Initial snapshots can be sparse until the first sensor or peer updates.
            if let Some(bytes) = config
                .logging
                .as_ref()
                .and_then(|logging| logging.keyframe_capacity)
            {
                manager.minimum_capture_capacity = bytes.max(MIN_KEYFRAME_CAPTURE_CAPACITY);
            }
            manager
        };
        #[cfg(feature = "async-cl-io")]
        let copperlists_manager = CopperListsManager::with_outputs(
            copperlist_sink,
            keyframe_sink,
            structured_log,
            #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
            admission.as_ref().map(|(_, io)| io.clone()),
        )?;
        #[cfg(all(
            feature = "mmap-writeback-stats",
            feature = "async-cl-io",
            target_os = "linux"
        ))]
        let copperlists_manager = {
            let mut manager = copperlists_manager;
            if let Some((lag_ms, io)) = admission {
                let interval = if output_requirements.keyframes() {
                    keyframe_interval
                } else {
                    0
                };
                manager.admission = Some(writeback::Admission::new(io, lag_ms, interval));
            }
            manager
        };
        #[cfg(not(feature = "async-cl-io"))]
        let copperlists_manager =
            CopperListsManager::new_with_keyframes(copperlist_sink, keyframe_sink)?;
        #[cfg(target_os = "none")]
        {
            let cl_size = core::mem::size_of::<CopperList<P>>();
            let total_bytes = cl_size.saturating_mul(NBCL);
            info!(
                "CuRuntimeBuilder: copperlists count={} cl_size={} total_bytes={}",
                NBCL, cl_size, total_bytes
            );
        }

        #[cfg(all(feature = "std", feature = "parallel-rt"))]
        let parallel_rt = ParallelRt::new(parts.parallel_rt_metadata)?;

        let runtime_config = config.runtime.clone().unwrap_or_default();
        runtime_config.validate()?;

        Ok(CuRuntime {
            subsystem_code: subsystem.code(),
            instance_id,
            tasks,
            bridges,
            resources,
            thread_pools,
            monitor,
            execution_probe,
            clock,
            copperlists_manager,
            keyframes_manager,
            #[cfg(all(feature = "std", feature = "parallel-rt"))]
            parallel_rt,
            runtime_config,
        })
    }
}

#[cfg(not(feature = "std"))]
impl<
    'cfg,
    CT,
    CB,
    P: CopperListTuple + CuListZeroedInit + Default + AsyncCopperListPayload + 'static,
    M: CuMonitor,
    const NBCL: usize,
    TI,
    BI,
    MI,
    CLS,
    KFS,
> CuRuntimeBuilder<'cfg, CT, CB, P, M, NBCL, TI, BI, MI, CLS, KFS>
where
    TI: for<'c> Fn(&[Option<&'c ComponentConfig>], &mut ResourceManager) -> CuResult<CT>,
    BI: Fn(&CuConfig, &mut ResourceManager) -> CuResult<CB>,
    MI: Fn(&CuConfig, CuMonitoringMetadata, CuMonitoringRuntime) -> M,
    CLS: WriteStream<CopperList<P>> + 'static,
    KFS: WriteStream<KeyFrame> + 'static,
{
    #[cfg_attr(cu_optimize_setup, optimize(size))]
    pub fn build(self) -> CuResult<CuRuntime<CT, CB, P, M, NBCL>> {
        let Self {
            clock,
            config,
            mission,
            subsystem,
            instance_id,
            resources,
            parts,
            copperlist_sink,
            keyframe_sink,
            output_requirements,
        } = self;
        let mut resources =
            resources.ok_or_else(|| CuError::from("Resources missing from CuRuntimeBuilder"))?;

        #[cfg(feature = "static-config")]
        let all_instances_configs = parts.task_configs;
        #[cfg(not(feature = "static-config"))]
        let graph = config.get_graph(Some(mission))?;
        #[cfg(not(feature = "static-config"))]
        let all_instances_configs: Vec<Option<&ComponentConfig>> = graph
            .get_all_nodes()
            .iter()
            .map(|(_, node)| node.get_instance_config())
            .collect();

        let tasks = (parts.tasks_instanciator)(all_instances_configs.as_ref(), &mut resources)?;

        let execution_probe = RuntimeExecutionProbe::default();
        let monitor_metadata = CuMonitoringMetadata::new(
            CompactString::from(mission),
            parts.monitored_components,
            parts.culist_component_mapping,
            CopperListInfo::new(core::mem::size_of::<CopperList<P>>(), NBCL),
            (parts.topology)(config, mission)?,
            None,
        )?
        .with_subsystem_id(subsystem.id())
        .with_instance_id(instance_id);
        let monitor_runtime = CuMonitoringRuntime::unavailable();
        let monitor = (parts.monitor_instanciator)(config, monitor_metadata, monitor_runtime);
        let bridges = (parts.bridges_instanciator)(config, &mut resources)?;

        let copperlist_sink = output_requirements
            .completed_copperlists()
            .then(|| Box::new(copperlist_sink) as Box<CompletedCopperListSink<P>>);
        let keyframe_sink = output_requirements
            .keyframes()
            .then(|| Box::new(keyframe_sink) as Box<CompletedKeyFrameSink>);
        let keyframe_interval = config
            .logging
            .as_ref()
            .and_then(|logging| logging.keyframe_interval)
            .unwrap_or(DEFAULT_KEYFRAME_INTERVAL);

        let (copperlists_manager, keyframes_manager) = if P::DISTRIBUTED {
            let keyframes_manager =
                KeyFramesManager::distributed(keyframe_sink.is_some(), keyframe_interval)?;
            (
                CopperListsManager::new_with_keyframes(copperlist_sink, keyframe_sink)?,
                keyframes_manager,
            )
        } else {
            let keyframes_manager =
                KeyFramesManager::capture_only(keyframe_sink.is_some(), keyframe_interval)?;
            (
                CopperListsManager::new_with_keyframes(copperlist_sink, keyframe_sink)?,
                keyframes_manager,
            )
        };
        #[cfg(target_os = "none")]
        {
            let cl_size = core::mem::size_of::<CopperList<P>>();
            let total_bytes = cl_size.saturating_mul(NBCL);
            info!(
                "CuRuntimeBuilder: copperlists count={} cl_size={} total_bytes={}",
                NBCL, cl_size, total_bytes
            );
        }

        let runtime_config = config.runtime.clone().unwrap_or_default();
        runtime_config.validate()?;

        Ok(CuRuntime {
            subsystem_code: subsystem.code(),
            instance_id,
            tasks,
            bridges,
            resources,
            monitor,
            execution_probe,
            clock,
            copperlists_manager,
            keyframes_manager,
            runtime_config,
        })
    }
}

/// A keyframe records a distributed snapshot of component state around a copperlist.
///
/// `serialized_tasks` contains a versioned sequence of length-framed component
/// snapshots in their generated execution-wave freeze order.
#[derive(Clone, Decode)]
pub struct KeyFrame<P = Vec<u8>> {
    // This is the id of the copper list that this keyframe is associated with (recorded before the copperlist).
    pub culistid: u64,
    // This is the timestamp when the keyframe was created, using the robot clock.
    pub timestamp: CuTime,
    // Versioned, length-framed bincode snapshots of all generated components.
    pub serialized_tasks: P,
}

const DISTRIBUTED_KEYFRAME_HEADER: &[u8; 5] = b"CUKD\x01";
const DISTRIBUTED_ACTIVE_OFFSET: usize = DISTRIBUTED_KEYFRAME_HEADER.len();
const DISTRIBUTED_COUNT_OFFSET: usize = DISTRIBUTED_ACTIVE_OFFSET + 1;
const DISTRIBUTED_TABLE_OFFSET: usize = DISTRIBUTED_COUNT_OFFSET + 4;
const DISTRIBUTED_ENTRY_LEN: usize = 16;
const DISTRIBUTED_REGION_LEN: usize = 8;
const DISTRIBUTED_REGION_ALIGN: usize = 128;

struct RegionWriter<'a> {
    bytes: &'a mut [u8],
    written: usize,
}

impl Writer for RegionWriter<'_> {
    fn write(&mut self, bytes: &[u8]) -> Result<(), EncodeError> {
        let end = self
            .written
            .checked_add(bytes.len())
            .ok_or(EncodeError::UnexpectedEnd)?;
        self.bytes
            .get_mut(self.written..end)
            .ok_or(EncodeError::UnexpectedEnd)?
            .copy_from_slice(bytes);
        self.written = end;
        Ok(())
    }
}

fn distributed_count(bytes: &[u8]) -> Result<Option<usize>, &'static str> {
    if !bytes.starts_with(DISTRIBUTED_KEYFRAME_HEADER) {
        return Ok(None);
    }
    let count_end = DISTRIBUTED_COUNT_OFFSET + 4;
    let count = u32::from_le_bytes(
        bytes
            .get(DISTRIBUTED_COUNT_OFFSET..count_end)
            .ok_or("distributed keyframe header is truncated")?
            .try_into()
            .map_err(|_| "distributed keyframe count is invalid")?,
    ) as usize;
    let table_end = DISTRIBUTED_TABLE_OFFSET
        .checked_add(
            count
                .checked_mul(DISTRIBUTED_ENTRY_LEN)
                .ok_or("distributed keyframe table overflows")?,
        )
        .ok_or("distributed keyframe table overflows")?;
    if table_end > bytes.len() {
        return Err("distributed keyframe table is truncated");
    }
    Ok(Some(count))
}

fn distributed_region(bytes: &[u8], component: usize) -> Result<(usize, usize), &'static str> {
    let count = distributed_count(bytes)?.ok_or("distributed keyframe storage is unavailable")?;
    if component >= count {
        return Err("keyframe component is out of bounds");
    }
    let entry = DISTRIBUTED_TABLE_OFFSET + component * DISTRIBUTED_ENTRY_LEN;
    let offset = u64::from_le_bytes(
        bytes[entry..entry + 8]
            .try_into()
            .map_err(|_| "distributed keyframe offset is invalid")?,
    );
    let capacity = u64::from_le_bytes(
        bytes[entry + 8..entry + DISTRIBUTED_ENTRY_LEN]
            .try_into()
            .map_err(|_| "distributed keyframe capacity is invalid")?,
    );
    let offset = usize::try_from(offset).map_err(|_| "distributed keyframe offset is too large")?;
    let capacity =
        usize::try_from(capacity).map_err(|_| "distributed keyframe capacity is too large")?;
    let end = offset
        .checked_add(DISTRIBUTED_REGION_LEN)
        .and_then(|value| value.checked_add(capacity))
        .ok_or("distributed keyframe region overflows")?;
    if end > bytes.len() {
        return Err("distributed keyframe region is truncated");
    }
    Ok((offset, capacity))
}

unsafe fn distributed_region_raw(
    ptr: *const u8,
    allocation_len: usize,
    component: usize,
) -> Result<(usize, usize), &'static str> {
    if allocation_len < DISTRIBUTED_COUNT_OFFSET + 4 {
        return Err("distributed keyframe header is truncated");
    }
    for (index, expected) in DISTRIBUTED_KEYFRAME_HEADER.iter().copied().enumerate() {
        // SAFETY: the caller provides an allocation of `allocation_len` bytes,
        // and the header bound was checked above.
        if unsafe { ptr.add(index).read() } != expected {
            return Err("distributed keyframe storage is unavailable");
        }
    }
    // SAFETY: the count field is inside the checked header. It is immutable
    // while execution lanes write their disjoint component regions.
    let count = u32::from_le(unsafe {
        ptr.add(DISTRIBUTED_COUNT_OFFSET)
            .cast::<u32>()
            .read_unaligned()
    }) as usize;
    let table_end = DISTRIBUTED_TABLE_OFFSET
        .checked_add(
            count
                .checked_mul(DISTRIBUTED_ENTRY_LEN)
                .ok_or("distributed keyframe table overflows")?,
        )
        .ok_or("distributed keyframe table overflows")?;
    if table_end > allocation_len {
        return Err("distributed keyframe table is truncated");
    }
    if component >= count {
        return Err("keyframe component is out of bounds");
    }
    let entry = DISTRIBUTED_TABLE_OFFSET + component * DISTRIBUTED_ENTRY_LEN;
    // SAFETY: the entry lies inside the checked immutable descriptor table.
    let offset = u64::from_le(unsafe { ptr.add(entry).cast::<u64>().read_unaligned() });
    // SAFETY: the capacity immediately follows the checked offset field.
    let capacity = u64::from_le(unsafe { ptr.add(entry + 8).cast::<u64>().read_unaligned() });
    let offset = usize::try_from(offset).map_err(|_| "distributed keyframe offset is too large")?;
    let capacity =
        usize::try_from(capacity).map_err(|_| "distributed keyframe capacity is too large")?;
    let end = offset
        .checked_add(DISTRIBUTED_REGION_LEN)
        .and_then(|value| value.checked_add(capacity))
        .ok_or("distributed keyframe region overflows")?;
    if end > allocation_len {
        return Err("distributed keyframe region is truncated");
    }
    Ok((offset, capacity))
}

fn distributed_frame(bytes: &[u8], component: usize) -> Result<&[u8], &'static str> {
    let (offset, capacity) = distributed_region(bytes, component)?;
    let frame_len = u64::from_le_bytes(
        bytes[offset..offset + DISTRIBUTED_REGION_LEN]
            .try_into()
            .map_err(|_| "distributed keyframe length is invalid")?,
    );
    let frame_len =
        usize::try_from(frame_len).map_err(|_| "distributed keyframe length is too large")?;
    if !(KEYFRAME_FRAME_HEADER_LEN..=capacity).contains(&frame_len) {
        return Err("distributed keyframe component is incomplete");
    }
    let frame_start = offset + DISTRIBUTED_REGION_LEN;
    Ok(&bytes[frame_start..frame_start + frame_len])
}

fn align_up(value: usize, alignment: usize) -> Option<usize> {
    value
        .checked_add(alignment - 1)
        .map(|value| value & !(alignment - 1))
}

impl<P: AsRef<[u8]>> Encode for KeyFrame<P> {
    fn encode<__E: bincode::enc::Encoder>(&self, encoder: &mut __E) -> Result<(), EncodeError> {
        self.culistid.encode(encoder)?;
        self.timestamp.encode(encoder)?;
        let bytes = self.serialized_tasks.as_ref();
        let Some(count) = distributed_count(bytes).map_err(EncodeError::Other)? else {
            return bytes.encode(encoder);
        };
        let mut length = KEYFRAME_PAYLOAD_HEADER.len();
        for component in 0..count {
            length = length
                .checked_add(
                    distributed_frame(bytes, component)
                        .map_err(EncodeError::Other)?
                        .len(),
                )
                .ok_or(EncodeError::Other("distributed keyframe length overflows"))?;
        }
        length.encode(encoder)?;
        encoder.writer().write(KEYFRAME_PAYLOAD_HEADER)?;
        for component in 0..count {
            encoder
                .writer()
                .write(distributed_frame(bytes, component).map_err(EncodeError::Other)?)?;
        }
        Ok(())
    }
}

impl KeyFrame {
    pub(crate) fn from_serialized(
        culistid: u64,
        timestamp: CuTime,
        serialized_tasks: Vec<u8>,
    ) -> Self {
        Self {
            culistid,
            timestamp,
            serialized_tasks,
        }
    }

    #[inline]
    #[cfg(feature = "std")]
    pub(crate) fn is_active(&self) -> bool {
        self.serialized_tasks
            .starts_with(DISTRIBUTED_KEYFRAME_HEADER)
            && self.serialized_tasks[DISTRIBUTED_ACTIVE_OFFSET] != 0
    }

    /// Build one keyframe with a single cache-aligned backing slab.
    #[doc(hidden)]
    pub fn distributed(capacities: &[usize]) -> Self {
        let table_end = DISTRIBUTED_TABLE_OFFSET
            .checked_add(
                capacities
                    .len()
                    .checked_mul(DISTRIBUTED_ENTRY_LEN)
                    .expect("distributed keyframe region table overflow"),
            )
            .expect("distributed keyframe region table overflow");
        let slab_bytes = capacities.iter().fold(0usize, |total, &capacity| {
            let capacity = capacity.max(KEYFRAME_FRAME_HEADER_LEN);
            let region_bytes =
                align_up(DISTRIBUTED_REGION_LEN + capacity, DISTRIBUTED_REGION_ALIGN)
                    .expect("distributed keyframe region size overflow");
            total
                .checked_add(region_bytes)
                .expect("distributed keyframe slab size overflow")
        });
        let maximum = table_end
            .checked_add(DISTRIBUTED_REGION_ALIGN - 1)
            .and_then(|value| value.checked_add(slab_bytes))
            .expect("distributed keyframe allocation size overflow");
        let mut serialized_tasks = alloc::vec![0; maximum];
        serialized_tasks[..DISTRIBUTED_KEYFRAME_HEADER.len()]
            .copy_from_slice(DISTRIBUTED_KEYFRAME_HEADER);
        let count = u32::try_from(capacities.len()).expect("too many keyframe components");
        serialized_tasks[DISTRIBUTED_COUNT_OFFSET..DISTRIBUTED_COUNT_OFFSET + 4]
            .copy_from_slice(&count.to_le_bytes());

        let allocation = serialized_tasks.as_ptr() as usize;
        let mut region_offset = align_up(
            allocation
                .checked_add(table_end)
                .expect("distributed keyframe address overflow"),
            DISTRIBUTED_REGION_ALIGN,
        )
        .expect("distributed keyframe alignment overflow")
            - allocation;
        for (component, &capacity) in capacities.iter().enumerate() {
            let capacity = capacity.max(KEYFRAME_FRAME_HEADER_LEN);
            let entry = DISTRIBUTED_TABLE_OFFSET + component * DISTRIBUTED_ENTRY_LEN;
            serialized_tasks[entry..entry + 8]
                .copy_from_slice(&(region_offset as u64).to_le_bytes());
            serialized_tasks[entry + 8..entry + DISTRIBUTED_ENTRY_LEN]
                .copy_from_slice(&(capacity as u64).to_le_bytes());
            region_offset += align_up(DISTRIBUTED_REGION_LEN + capacity, DISTRIBUTED_REGION_ALIGN)
                .expect("distributed keyframe region size overflow");
        }
        serialized_tasks.truncate(region_offset);
        Self {
            culistid: 0,
            timestamp: CuTime::default(),
            serialized_tasks,
        }
    }

    #[doc(hidden)]
    pub fn reset_distributed(&mut self, culistid: u64, timestamp: CuTime, interval: u32) {
        self.culistid = culistid;
        self.timestamp = timestamp;
        let active = interval != 0 && culistid.is_multiple_of(u64::from(interval));
        if distributed_count(&self.serialized_tasks)
            .ok()
            .flatten()
            .is_some()
        {
            self.serialized_tasks[DISTRIBUTED_ACTIVE_OFFSET] = u8::from(active);
        }
        if active {
            let count = distributed_count(&self.serialized_tasks)
                .expect("distributed keyframe descriptor")
                .expect("distributed keyframe storage");
            for component in 0..count {
                let (offset, _) = distributed_region(&self.serialized_tasks, component)
                    .expect("distributed keyframe region");
                self.serialized_tasks[offset..offset + DISTRIBUTED_REGION_LEN].fill(0);
            }
        }
    }

    #[doc(hidden)]
    #[inline]
    pub fn discard_distributed(&mut self) {
        if distributed_count(&self.serialized_tasks)
            .ok()
            .flatten()
            .is_some()
        {
            self.serialized_tasks[DISTRIBUTED_ACTIVE_OFFSET] = 0;
        }
    }

    /// Capture one scheduled component into its exclusive region.
    ///
    /// # Safety
    /// `ptr` is null or points to the admitted slot's distributed keyframe
    /// allocation of `allocation_len` bytes. Generated execution exclusively
    /// owns `component` until the call returns and joins all component writers
    /// before output reads the keyframe.
    #[doc(hidden)]
    pub unsafe fn freeze_region(
        ptr: *mut u8,
        allocation_len: usize,
        component: usize,
        task: &impl Freezable,
    ) -> CuResult<usize> {
        if ptr.is_null() || allocation_len <= DISTRIBUTED_ACTIVE_OFFSET {
            return Ok(0);
        }
        if unsafe { ptr.add(DISTRIBUTED_ACTIVE_OFFSET).read() } == 0 {
            return Ok(0);
        }
        // SAFETY: only the immutable descriptor table is read here. No shared
        // reference spanning regions being written by other lanes is formed.
        let (offset, capacity) =
            unsafe { distributed_region_raw(ptr.cast_const(), allocation_len, component) }
                .map_err(CuError::from)?;
        // SAFETY: the region bounds were checked above, and this component has
        // exclusive access to its length word for the duration of the call.
        let length = u64::from_le(unsafe { ptr.add(offset).cast::<u64>().read_unaligned() });
        if length != 0 {
            return Err(CuError::from(
                "Component captured twice in one distributed keyframe",
            ));
        }
        // SAFETY: generated scheduling assigns this disjoint region to exactly
        // one component writer until the execution wave joins.
        let frame = unsafe {
            core::slice::from_raw_parts_mut(ptr.add(offset + DISTRIBUTED_REGION_LEN), capacity)
        };
        let mut writer = RegionWriter {
            bytes: &mut frame[KEYFRAME_FRAME_HEADER_LEN..],
            written: 0,
        };
        let mut encoder = EncoderImpl::new(&mut writer, bincode::config::standard());
        BincodeAdapter(task).encode(&mut encoder).map_err(|error| {
            CuError::from(format!("Failed to capture keyframe component: {error}"))
        })?;
        let payload_len = writer.written;
        let payload_len = u32::try_from(payload_len)
            .map_err(|_| CuError::from("Keyframe component exceeds u32 size"))?;
        frame[..KEYFRAME_FRAME_HEADER_LEN].copy_from_slice(&payload_len.to_le_bytes());
        let frame_len = KEYFRAME_FRAME_HEADER_LEN + payload_len as usize;
        unsafe {
            ptr.add(offset)
                .cast::<u64>()
                .write_unaligned(frame_len as u64);
        }
        Ok(frame_len)
    }

    fn new() -> Self {
        Self::from_serialized(0, CuTime::default(), KEYFRAME_PAYLOAD_HEADER.to_vec())
    }

    /// This is to be able to avoid reallocations
    fn reset(&mut self, culistid: u64, timestamp: CuTime) {
        self.culistid = culistid;
        self.timestamp = timestamp;
        self.serialized_tasks.clear();
        self.serialized_tasks
            .extend_from_slice(KEYFRAME_PAYLOAD_HEADER);
    }
}

impl<P> KeyFrame<P> {
    /// Append one length-framed component snapshot in a single freeze pass.
    fn add_frozen_task(&mut self, task: &impl Freezable) -> Result<usize, EncodeError>
    where
        P: CapturePayload,
    {
        let bytes = &mut self.serialized_tasks;
        let start = bytes.len();
        bytes.append_bytes(&[0; KEYFRAME_FRAME_HEADER_LEN])?;
        let payload_offset = bytes.len();
        let mut encoder = EncoderImpl::new(PayloadWriter(bytes), bincode::config::standard());
        if let Err(error) = BincodeAdapter(task).encode(&mut encoder) {
            bytes.truncate_to(start);
            return Err(error);
        }
        let payload_len = u32::try_from(bytes.len() - payload_offset).map_err(|_| {
            bytes.truncate_to(start);
            EncodeError::Other("keyframe component snapshot exceeds the u32 frame limit")
        })?;
        bytes[start..payload_offset].copy_from_slice(&payload_len.to_le_bytes());
        Ok(bytes.len() - start)
    }
}

const KEYFRAME_PAYLOAD_MAGIC: &[u8; 4] = b"CUKF";
const KEYFRAME_PAYLOAD_VERSION: u8 = 1;
const KEYFRAME_PAYLOAD_HEADER: &[u8; 5] = b"CUKF\x01";
const KEYFRAME_FRAME_HEADER_LEN: usize = 4;

/// Reader for the versioned component frames inside a [`KeyFrame`].
#[doc(hidden)]
pub struct KeyFramePayloadReader<'a> {
    remaining: &'a [u8],
    distributed: Option<(&'a [u8], usize, usize)>,
}

impl<'a> KeyFramePayloadReader<'a> {
    /// Validate a keyframe payload and prepare to consume its component frames.
    pub fn new(keyframe: &'a KeyFrame) -> CuResult<Self> {
        let payload = keyframe.serialized_tasks.as_slice();
        if let Some(count) = distributed_count(payload).map_err(CuError::from)? {
            return Ok(Self {
                remaining: &[],
                distributed: Some((payload, 0, count)),
            });
        }
        if payload.len() < KEYFRAME_PAYLOAD_HEADER.len()
            || payload[..KEYFRAME_PAYLOAD_MAGIC.len()] != *KEYFRAME_PAYLOAD_MAGIC
        {
            return Err(CuError::from(
                "Unsupported legacy keyframe payload: expected framed format version 1",
            ));
        }
        let version = payload[KEYFRAME_PAYLOAD_MAGIC.len()];
        if version != KEYFRAME_PAYLOAD_VERSION {
            return Err(CuError::from(format!(
                "Unsupported keyframe payload version {version}; expected {KEYFRAME_PAYLOAD_VERSION}"
            )));
        }
        Ok(Self {
            remaining: &payload[KEYFRAME_PAYLOAD_HEADER.len()..],
            distributed: None,
        })
    }

    /// Consume the next component frame in generated execution order.
    pub fn next_frame(&mut self) -> CuResult<&'a [u8]> {
        if let Some((bytes, index, count)) = &mut self.distributed {
            if *index >= *count {
                return Err(CuError::from("Keyframe ended before next component frame"));
            }
            let frame = distributed_frame(bytes, *index).map_err(CuError::from)?;
            *index += 1;
            return Ok(&frame[KEYFRAME_FRAME_HEADER_LEN..]);
        }
        if self.remaining.len() < KEYFRAME_FRAME_HEADER_LEN {
            return Err(CuError::from("Keyframe ended before next component frame"));
        }
        let payload_len = u32::from_le_bytes(
            self.remaining[..KEYFRAME_FRAME_HEADER_LEN]
                .try_into()
                .map_err(|_| CuError::from("Invalid keyframe component frame length"))?,
        ) as usize;
        let frame_end = KEYFRAME_FRAME_HEADER_LEN
            .checked_add(payload_len)
            .ok_or_else(|| CuError::from("Keyframe component frame length overflow"))?;
        if frame_end > self.remaining.len() {
            return Err(CuError::from("Keyframe component frame is truncated"));
        }
        let payload = &self.remaining[KEYFRAME_FRAME_HEADER_LEN..frame_end];
        self.remaining = &self.remaining[frame_end..];
        Ok(payload)
    }

    /// Reject trailing component frames that the generated restore did not consume.
    pub fn finish(self) -> CuResult<()> {
        if let Some((_, index, count)) = self.distributed {
            return if index == count {
                Ok(())
            } else {
                Err(CuError::from("Keyframe contains trailing component data"))
            };
        }
        if self.remaining.is_empty() {
            Ok(())
        } else {
            Err(CuError::from("Keyframe contains trailing component data"))
        }
    }
}

struct FrameSliceReader<'a> {
    remaining: &'a [u8],
}

impl Reader for FrameSliceReader<'_> {
    fn read(&mut self, bytes: &mut [u8]) -> Result<(), DecodeError> {
        if bytes.len() > self.remaining.len() {
            return Err(DecodeError::UnexpectedEnd {
                additional: bytes.len() - self.remaining.len(),
            });
        }
        let (read, remaining) = self.remaining.split_at(bytes.len());
        bytes.copy_from_slice(read);
        self.remaining = remaining;
        Ok(())
    }

    fn peek_read(&mut self, length: usize) -> Option<&[u8]> {
        self.remaining.get(..length)
    }

    fn consume(&mut self, length: usize) {
        self.remaining = self.remaining.get(length..).unwrap_or_default();
    }
}

/// Thaw one component from an isolated keyframe frame and require full consumption.
#[doc(hidden)]
pub fn thaw_keyframe_component(item: &mut impl Freezable, frame: &[u8]) -> CuResult<()> {
    let reader = FrameSliceReader { remaining: frame };
    let mut decoder = DecoderImpl::new(reader, bincode::config::standard(), ());
    item.thaw(&mut decoder)
        .map_err(|error| CuError::from(format!("Failed to thaw keyframe component: {error}")))?;
    let trailing = decoder.reader().remaining.len();
    if trailing != 0 {
        return Err(CuError::from(format!(
            "Keyframe component snapshot has {} trailing bytes",
            trailing
        )));
    }
    Ok(())
}

/// Identifies where the effective runtime configuration came from.
#[derive(Clone, Encode, Decode, Debug, PartialEq, Eq)]
pub enum RuntimeLifecycleConfigSource {
    ProgrammaticOverride,
    ExternalFile,
    BundledDefault,
}

/// Stack and process identification metadata persisted in the runtime lifecycle log.
#[derive(Clone, Encode, Decode, Debug, PartialEq, Eq)]
pub struct RuntimeLifecycleStackInfo {
    pub app_name: String,
    pub app_version: String,
    pub git_commit: Option<String>,
    pub git_dirty: Option<bool>,
    pub subsystem_id: Option<String>,
    pub subsystem_code: u16,
    pub instance_id: u32,
}

/// Why a successful stop was requested.
#[derive(Clone, Copy, Encode, Decode, Debug, PartialEq, Eq)]
pub enum RuntimeStopReason {
    Requested,
    Completed,
    Error,
    Panic,
}

/// The lifecycle operation that failed.
#[derive(Clone, Copy, Encode, Decode, Debug, PartialEq, Eq)]
pub enum RuntimeLifecycleOperation {
    Start,
    Stop,
    Iteration,
    Shutdown,
}

/// Runtime lifecycle events. Identity and configuration live in static metadata and section headers.
#[derive(Clone, Encode, Decode, Debug, PartialEq, Eq)]
pub enum RuntimeLifecycleEvent {
    Instantiated {
        config_source: RuntimeLifecycleConfigSource,
    },
    MissionStarted,
    MissionStopped {
        reason: RuntimeStopReason,
    },
    LifecycleFailed {
        operation: RuntimeLifecycleOperation,
        error: String,
    },
    Panic {
        message: String,
        file: Option<String>,
        line: Option<u32>,
        column: Option<u32>,
    },
    ShutdownCompleted,
    /// Clock-curve correction, recorded outside task processing.
    #[cfg(feature = "clock-sync")]
    ClockSync(crate::clock_sync::ClockSyncRecord),
}

impl RuntimeLifecycleEvent {
    /// Reads an extended clock record, including in offline tooling.
    pub fn clock_sync_record(&self) -> Option<&crate::clock_sync::ClockSyncRecord> {
        #[cfg(feature = "clock-sync")]
        if let Self::ClockSync(record) = self {
            return Some(record);
        }
        None
    }
}

/// One event record persisted in the `UnifiedLogType::RuntimeLifecycle` section.
#[derive(Clone, Encode, Decode, Debug, PartialEq, Eq)]
pub struct RuntimeLifecycleRecord {
    pub timestamp: CuTime,
    pub event: RuntimeLifecycleEvent,
}

/// Semantic output boundary for runtime lifecycle and manifest records.
#[doc(hidden)]
pub type RuntimeLifecycleSink = SemanticRecordSink<RuntimeLifecycleRecord>;

impl<
    CT,
    CB,
    P: CopperListTuple + CuListZeroedInit + Default + AsyncCopperListPayload + 'static,
    M: CuMonitor,
    const NBCL: usize,
> CuRuntime<CT, CB, P, M, NBCL>
{
    /// Records runtime execution progress in the shared probe.
    ///
    /// This is intentionally lightweight and does not call monitor callbacks.
    #[inline]
    pub fn record_execution_marker(&self, marker: ExecutionMarker) {
        self.execution_probe.record(marker);
    }

    /// Returns a shared reference to the concrete runtime execution probe.
    ///
    /// The generated runtime uses this when it needs a uniform
    /// `&RuntimeExecutionProbe` view across `std` and `no_std` builds.
    #[inline]
    pub fn execution_probe_ref(&self) -> &RuntimeExecutionProbe {
        #[cfg(feature = "std")]
        {
            self.execution_probe.as_ref()
        }

        #[cfg(not(feature = "std"))]
        {
            &self.execution_probe
        }
    }
}

/// Copper tasks can be of 3 types:
/// - Source: only producing output messages (usually used for drivers)
/// - Regular: processing input messages and producing output messages, more like compute nodes.
/// - Sink: only consuming input messages (usually used for actuators)
#[derive(Debug, PartialEq, Eq, Clone, Copy)]
pub enum CuTaskType {
    Source,
    Regular,
    Sink,
}

impl From<TaskKind> for CuTaskType {
    fn from(value: TaskKind) -> Self {
        match value {
            TaskKind::Source => CuTaskType::Source,
            TaskKind::Regular | TaskKind::Stateless => CuTaskType::Regular,
            TaskKind::Sink => CuTaskType::Sink,
        }
    }
}

#[derive(Debug, Clone)]
pub struct CuOutputPack {
    pub culist_index: u32,
    pub msg_types: Vec<String>,
    /// Per-port source channel, parallel to `msg_types`.
    ///
    /// `None` for ports that are not a bridge channel. A node may expose
    /// several ports sharing the same `msg_type` distinguished only by their
    /// bridge channel (e.g. a stereo driver publishing `Image` on `left` and
    /// `right`); keying routing on `msg_type` alone would collapse those ports
    /// (see #791).
    pub src_channels: Vec<Option<String>>,
}

#[derive(Debug, Clone)]
pub struct CuInputMsg {
    pub culist_index: u32,
    pub msg_type: String,
    pub src_port: usize,
    pub edge_id: usize,
    pub connection_order: usize,
    pub delivery: crate::config::ConnectionDelivery,
}

/// Which part of its node's job one plan step runs.
///
/// This is deliberately not folded into [`CuTaskType`]: that enum encodes the
/// graph role (Source/Regular/Sink) and drives call-shape decisions everywhere,
/// while the phase is orthogonal — an anytime node stays `Regular` and appears
/// as one base step plus `max_refines` refine steps (see
/// [`expand_anytime_steps`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CuStepPhase {
    /// The whole `process()` of a non-anytime task.
    #[default]
    Whole,
    /// The dead-on-arrival age check plus `base()`, at the node's topological
    /// position.
    AnytimeBase,
    /// Exactly one `refine()` quantum.
    AnytimeRefine,
}

/// This structure represents a step in the execution plan.
pub struct CuExecutionStep {
    /// NodeId: node id of the task to execute
    pub node_id: NodeId,
    /// Node: node instance
    pub node: Node,
    /// CuTaskType: type of the task
    pub task_type: CuTaskType,
    /// Which part of the node's job this step runs (anytime nodes span several
    /// steps; everything else is a single `Whole` step).
    pub phase: CuStepPhase,

    /// the indices in the copper list of the input messages and their types
    /// (empty for anytime refine steps: refinement reads no input)
    pub input_msg_indices_types: Vec<CuInputMsg>,

    /// the index in the copper list of the output message and its type
    /// (an anytime node's refine steps carry the same pack as its base step)
    pub output_msg_pack: Option<CuOutputPack>,
}

impl Debug for CuExecutionStep {
    fn fmt(&self, f: &mut Formatter<'_>) -> FmtResult {
        f.write_str(format!("   CuExecutionStep: Node Id: {}\n", self.node_id).as_str())?;
        f.write_str(format!("                  task_type: {:?}\n", self.node.get_type()).as_str())?;
        f.write_str(format!("                       task: {:?}\n", self.task_type).as_str())?;
        f.write_str(format!("                      phase: {:?}\n", self.phase).as_str())?;
        f.write_str(
            format!(
                "              input_msg_types: {:?}\n",
                self.input_msg_indices_types
            )
            .as_str(),
        )?;
        f.write_str(format!("       output_msg_pack: {:?}\n", self.output_msg_pack).as_str())?;
        Ok(())
    }
}

/// This structure represents a loop in the execution plan.
/// It is used to represent a sequence of Execution units (loop or steps) that are executed
/// multiple times.
/// if loop_count is None, the loop is infinite.
pub struct CuExecutionLoop {
    pub steps: Vec<CuExecutionUnit>,
    pub loop_count: Option<u32>,
}

impl Debug for CuExecutionLoop {
    fn fmt(&self, f: &mut Formatter<'_>) -> FmtResult {
        f.write_str("CuExecutionLoop:\n")?;
        for step in &self.steps {
            match step {
                CuExecutionUnit::Step(step) => {
                    step.fmt(f)?;
                }
                CuExecutionUnit::Loop(l) => {
                    l.fmt(f)?;
                }
            }
        }

        f.write_str(format!("   count: {:?}", self.loop_count).as_str())?;
        Ok(())
    }
}

/// This structure represents a step in the execution plan.
#[derive(Debug)]
pub enum CuExecutionUnit {
    Step(Box<CuExecutionStep>),
    Loop(CuExecutionLoop),
}

pub fn find_task_type_for_id(graph: &CuGraph, node_id: NodeId) -> CuResult<CuTaskType> {
    let node = graph
        .get_node(node_id)
        .ok_or_else(|| CuError::from(format!("Node id {node_id} not found")))?;

    if node.get_flavor() == crate::config::Flavor::Task {
        return resolve_task_kind_for_id(graph, node_id).map(Into::into);
    }

    let has_inputs = !graph.get_dst_edges(node_id)?.is_empty();
    let has_outputs = !graph.get_src_edges(node_id)?.is_empty();
    Ok(match (has_inputs, has_outputs) {
        (false, true) => CuTaskType::Source,
        (true, false) => CuTaskType::Sink,
        _ => CuTaskType::Regular,
    })
}

/// Compute the default serial execution plan for `graph`.
pub fn compute_runtime_plan(graph: &CuGraph) -> CuResult<CuExecutionLoop> {
    let order = topo_bfs_order(graph)?;
    plan_from_order(graph, &order)
}

/// Expands every foreground anytime node of an already-computed plan into its
/// chunked steps.
///
/// The node's single `Whole` step becomes an [`CuStepPhase::AnytimeBase`] step
/// at its topological position, and `max_refines` [`CuStepPhase::AnytimeRefine`]
/// steps (one `refine()` quantum each) are woven between it and the earliest
/// step consuming the node's output: one immediately after the base step, one
/// after each subsequent independent step, and the remainder contiguously
/// before the consumer. If `max_refines` is smaller than the gap, later gap
/// steps get no quantum between them; if the node has no consumer in this
/// plan, every refine step sits right after the base step.
///
/// The refine count must be known here — the emission count *is* the iteration
/// bound — which is why `max_refines` is mandatory for foreground anytime
/// nodes. How many quanta run and where they sit between other steps is
/// entirely this compile-time scheduling decision; the generated code carries
/// no counter.
pub fn expand_anytime_steps(plan: &mut CuExecutionLoop) -> CuResult<()> {
    loop {
        // One node at a time: expanded steps get a non-`Whole` phase, so the
        // scan converges even though insertions shift positions.
        let Some(base_pos) = plan.steps.iter().position(|unit| {
            matches!(
                unit,
                CuExecutionUnit::Step(step) if step.phase == CuStepPhase::Whole
                    && step.node.anytime().is_some()
                    && !step.node.is_background()
            )
        }) else {
            return Ok(());
        };

        let CuExecutionUnit::Step(base_step) = &mut plan.steps[base_pos] else {
            unreachable!("position() only matches steps");
        };
        let anytime = base_step
            .node
            .anytime()
            .expect("position() only matches anytime nodes");
        // Defense in depth for direct API callers: the macro pipeline rejects
        // this at configuration time (config.rs validate_anytime_graph).
        let Some(max_refines) = anytime.max_refines else {
            return Err(CuError::from(format!(
                "Task '{}': a foreground anytime task needs anytime.max_refines to expand into a static plan.",
                base_step.node.get_id()
            )));
        };
        base_step.phase = CuStepPhase::AnytimeBase;
        let output_pack = base_step.output_msg_pack.clone().ok_or_else(|| {
            CuError::from(format!(
                "Task '{}': an anytime task needs an output to refine.",
                base_step.node.get_id()
            ))
        })?;
        let output_index = output_pack.culist_index;
        let node_id = base_step.node_id;
        let node = base_step.node.clone();
        let task_type = base_step.task_type;

        let refine_step = || {
            CuExecutionUnit::Step(Box::new(CuExecutionStep {
                node_id,
                node: node.clone(),
                task_type,
                phase: CuStepPhase::AnytimeRefine,
                input_msg_indices_types: Vec::new(),
                output_msg_pack: Some(output_pack.clone()),
            }))
        };

        // Earliest step consuming the node's output; refine steps never match
        // (their inputs are empty), so already-expanded nodes stay inert here.
        let consumer_pos = plan.steps[base_pos + 1..]
            .iter()
            .position(|unit| {
                matches!(
                    unit,
                    CuExecutionUnit::Step(step) if step
                        .input_msg_indices_types
                        .iter()
                        .any(|input| input.culist_index == output_index)
                )
            })
            .map(|offset| base_pos + 1 + offset)
            .unwrap_or(base_pos + 1);

        let mut tail = plan.steps.split_off(base_pos + 1);
        let suffix = tail.split_off(consumer_pos - base_pos - 1);
        let gap = tail;

        // max_refines >= 1 is enforced by AnytimeConfig::validate.
        let mut remaining = max_refines.max(1);
        remaining -= 1;
        plan.steps.push(refine_step());
        for gap_unit in gap {
            plan.steps.push(gap_unit);
            if remaining > 0 {
                remaining -= 1;
                plan.steps.push(refine_step());
            }
        }
        for _ in 0..remaining {
            plan.steps.push(refine_step());
        }
        plan.steps.extend(suffix);
    }
}

//tests
#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::Node;
    use crate::context::CuContext;
    use crate::cutask::CuSinkTask;
    use crate::cutask::{CuSrcTask, Freezable};
    use crate::monitoring::NoMonitor;
    use crate::reflect::Reflect;
    use bincode::Encode;
    use core::cell::Cell;
    use cu29_traits::{ErasedCuStampedData, ErasedCuStampedDataSet, MatchingTasks};
    use serde_derive::{Deserialize, Serialize};
    #[cfg(all(feature = "std", feature = "async-cl-io"))]
    use std::sync::mpsc::{Receiver, SyncSender, sync_channel};
    #[cfg(feature = "std")]
    use std::sync::{Arc, Mutex};

    struct CountingSnapshot<'a> {
        calls: &'a Cell<usize>,
        value: u32,
        fail: bool,
    }

    impl Freezable for CountingSnapshot<'_> {
        fn freeze<E: bincode::enc::Encoder>(&self, encoder: &mut E) -> Result<(), EncodeError> {
            self.calls.set(self.calls.get() + 1);
            self.value.encode(encoder)?;
            if self.fail {
                Err(EncodeError::OtherString(
                    "intentional freeze failure".to_string(),
                ))
            } else {
                Ok(())
            }
        }
    }

    #[derive(Default)]
    struct SnapshotValue(u32);

    impl Freezable for SnapshotValue {
        fn thaw<D: bincode::de::Decoder>(&mut self, decoder: &mut D) -> Result<(), DecodeError> {
            self.0 = u32::decode(decoder)?;
            Ok(())
        }
    }

    #[test]
    fn keyframe_frames_freeze_once_and_roll_back_only_failed_frame() {
        let calls = Cell::new(0);
        let mut keyframe = KeyFrame::new();
        keyframe
            .serialized_tasks
            .try_reserve_exact(MIN_KEYFRAME_CAPTURE_CAPACITY)
            .unwrap();
        keyframe.reset(7, CuTime::from_nanos(70));
        keyframe
            .add_frozen_task(&CountingSnapshot {
                calls: &calls,
                value: 11,
                fail: false,
            })
            .unwrap();
        let committed_len = keyframe.serialized_tasks.len();

        let failing = CountingSnapshot {
            calls: &calls,
            value: 99,
            fail: true,
        };
        assert!(keyframe.add_frozen_task(&failing).is_err());
        assert_eq!(keyframe.serialized_tasks.len(), committed_len);

        keyframe
            .add_frozen_task(&CountingSnapshot {
                calls: &calls,
                value: 22,
                fail: false,
            })
            .unwrap();
        assert_eq!(calls.get(), 3, "each append must call freeze exactly once");
        let first_payload_len = bincode::encode_to_vec(11u32, bincode::config::standard())
            .unwrap()
            .len();
        let second_payload_len = bincode::encode_to_vec(22u32, bincode::config::standard())
            .unwrap()
            .len();
        assert_eq!(
            keyframe.serialized_tasks.len(),
            KEYFRAME_PAYLOAD_HEADER.len()
                + 2 * KEYFRAME_FRAME_HEADER_LEN
                + first_payload_len
                + second_payload_len,
            "component frames carry only a length prefix"
        );

        let mut frames = KeyFramePayloadReader::new(&keyframe).unwrap();
        let mut first = SnapshotValue::default();
        thaw_keyframe_component(&mut first, frames.next_frame().unwrap()).unwrap();
        let mut second = SnapshotValue::default();
        thaw_keyframe_component(&mut second, frames.next_frame().unwrap()).unwrap();
        frames.finish().unwrap();
        assert_eq!((first.0, second.0), (11, 22));
    }

    #[test]
    fn distributed_keyframe_preserves_serial_wire_and_restore_order() {
        let serial_calls = Cell::new(0);
        let mut serial = KeyFrame::new();
        serial.serialized_tasks.reserve(256);
        serial.reset(17, CuTime::from_nanos(123));
        serial
            .add_frozen_task(&CountingSnapshot {
                calls: &serial_calls,
                value: 11,
                fail: false,
            })
            .unwrap();
        serial
            .add_frozen_task(&CountingSnapshot {
                calls: &serial_calls,
                value: 22,
                fail: false,
            })
            .unwrap();

        let distributed_calls = Cell::new(0);
        let mut distributed = KeyFrame::distributed(&[128, 128]);
        distributed.reset_distributed(17, CuTime::from_nanos(123), 1);
        for component in 0..2 {
            let (offset, _) = distributed_region(&distributed.serialized_tasks, component).unwrap();
            assert_eq!(
                (distributed.serialized_tasks.as_ptr() as usize + offset)
                    % DISTRIBUTED_REGION_ALIGN,
                0,
            );
        }
        let capture_ptr = distributed.serialized_tasks.as_mut_ptr();
        let capture_len = distributed.serialized_tasks.len();
        unsafe {
            KeyFrame::freeze_region(
                capture_ptr,
                capture_len,
                1,
                &CountingSnapshot {
                    calls: &distributed_calls,
                    value: 22,
                    fail: false,
                },
            )
            .unwrap();
            KeyFrame::freeze_region(
                capture_ptr,
                capture_len,
                0,
                &CountingSnapshot {
                    calls: &distributed_calls,
                    value: 11,
                    fail: false,
                },
            )
            .unwrap();
        }

        let config = bincode::config::standard();
        assert_eq!(
            bincode::encode_to_vec(&distributed, config).unwrap(),
            bincode::encode_to_vec(&serial, config).unwrap(),
        );
        let mut frames = KeyFramePayloadReader::new(&distributed).unwrap();
        let mut first = SnapshotValue::default();
        thaw_keyframe_component(&mut first, frames.next_frame().unwrap()).unwrap();
        let mut second = SnapshotValue::default();
        thaw_keyframe_component(&mut second, frames.next_frame().unwrap()).unwrap();
        frames.finish().unwrap();
        assert_eq!((first.0, second.0), (11, 22));
        assert_eq!(distributed_calls.get(), 2);
    }

    #[cfg(all(feature = "std", feature = "memory_monitoring"))]
    #[test]
    fn arena_reset_and_distributed_capture_do_not_allocate() {
        let calls = Cell::new(0);
        let mut slots = allocate_slots::<Msgs>(1);
        slots[0].prepare_keyframes(&[128]);
        let mut slot = slots.pop().unwrap();

        let allocations = crate::monitoring::ScopedAllocCounter::new();
        slot.reset(3);
        slot.keyframe_mut()
            .unwrap()
            .reset_distributed(3, CuTime::from_nanos(30), 1);
        let (capture_ptr, capture_len) = slot.keyframe_capture();
        unsafe {
            KeyFrame::freeze_region(
                capture_ptr,
                capture_len,
                0,
                &CountingSnapshot {
                    calls: &calls,
                    value: 42,
                    fail: false,
                },
            )
            .unwrap();
        }

        assert_eq!(allocations.allocated(), 0);
        assert_eq!(calls.get(), 1);
    }

    #[cfg(feature = "std")]
    #[test]
    fn arena_slots_wrap_without_moving_storage() {
        let mut slots = allocate_slots::<Msgs>(2);
        let pointers = slots
            .iter_mut()
            .map(CuSlotLease::as_ptr)
            .collect::<Vec<_>>();

        for generation in 1..=4 {
            slots.rotate_left(1);
            for slot in &mut slots {
                let index = slot.index();
                slot.reset((generation * 2 + index) as u64);
                assert_eq!(slot.generation(), generation as u64);
                assert_eq!(slot.as_ptr(), pointers[index]);
            }
        }
    }

    #[cfg(all(feature = "std", feature = "memory_monitoring"))]
    #[test]
    fn preallocated_keyframe_append_does_not_allocate() {
        let calls = Cell::new(0);
        let mut keyframe = KeyFrame::new();
        keyframe
            .serialized_tasks
            .try_reserve_exact(MIN_KEYFRAME_CAPTURE_CAPACITY)
            .unwrap();
        keyframe.reset(3, CuTime::from_nanos(30));

        let allocations = crate::monitoring::ScopedAllocCounter::new();
        keyframe
            .add_frozen_task(&CountingSnapshot {
                calls: &calls,
                value: 42,
                fail: false,
            })
            .unwrap();

        assert_eq!(allocations.allocated(), 0);
        assert_eq!(calls.get(), 1);
    }

    #[test]
    fn keyframe_reader_rejects_legacy_payload_clearly() {
        let keyframe = KeyFrame::from_serialized(0, CuTime::default(), vec![0, 1, 2]);
        let error = match KeyFramePayloadReader::new(&keyframe) {
            Ok(_) => panic!("legacy payload unexpectedly accepted"),
            Err(error) => error,
        };
        assert!(error.to_string().contains("legacy keyframe payload"));
    }

    #[derive(Reflect)]
    pub struct TestSource {}

    impl Freezable for TestSource {}

    impl CuSrcTask for TestSource {
        type Resources<'r> = ();
        type Output<'m> = ();
        fn new(_config: Option<&ComponentConfig>, _resources: Self::Resources<'_>) -> CuResult<Self>
        where
            Self: Sized,
        {
            Ok(Self {})
        }

        fn process(&mut self, _ctx: &CuContext, _empty_msg: &mut Self::Output<'_>) -> CuResult<()> {
            Ok(())
        }
    }

    #[derive(Reflect)]
    pub struct TestSink {}

    impl Freezable for TestSink {}

    impl CuSinkTask for TestSink {
        type Resources<'r> = ();
        type Input<'m> = ();

        fn new(_config: Option<&ComponentConfig>, _resources: Self::Resources<'_>) -> CuResult<Self>
        where
            Self: Sized,
        {
            Ok(Self {})
        }

        fn process(&mut self, _ctx: &CuContext, _input: &Self::Input<'_>) -> CuResult<()> {
            Ok(())
        }
    }

    // Those should be generated by the derive macro
    type Tasks = (TestSource, TestSink);
    type TestRuntime = CuRuntime<Tasks, (), Msgs, NoMonitor, 2>;
    const TEST_NBCL: usize = 2;

    #[derive(Debug, Encode, Decode, Serialize, Deserialize, Default)]
    struct Msgs(());

    impl ErasedCuStampedDataSet for Msgs {
        fn cumsgs(&self) -> Vec<&dyn ErasedCuStampedData> {
            Vec::new()
        }
    }

    impl MatchingTasks for Msgs {
        fn get_all_task_ids() -> &'static [&'static str] {
            &[]
        }
    }

    impl CuListZeroedInit for Msgs {
        fn init_zeroed(&mut self) {}
    }

    #[derive(Debug, Encode, Decode, Serialize, Deserialize, Default)]
    struct IntMsgs(i32);

    impl ErasedCuStampedDataSet for IntMsgs {
        fn cumsgs(&self) -> Vec<&dyn ErasedCuStampedData> {
            Vec::new()
        }
    }

    impl MatchingTasks for IntMsgs {
        fn get_all_task_ids() -> &'static [&'static str] {
            &[]
        }
    }

    impl CuListZeroedInit for IntMsgs {
        fn init_zeroed(&mut self) {}
    }

    #[cfg(not(feature = "async-cl-io"))]
    #[derive(Debug, Encode, Decode, Serialize, Deserialize, Default)]
    struct DistributedIntMsgs(i32);

    #[cfg(not(feature = "async-cl-io"))]
    impl ErasedCuStampedDataSet for DistributedIntMsgs {
        fn cumsgs(&self) -> Vec<&dyn ErasedCuStampedData> {
            Vec::new()
        }
    }

    #[cfg(not(feature = "async-cl-io"))]
    impl MatchingTasks for DistributedIntMsgs {
        fn get_all_task_ids() -> &'static [&'static str] {
            &[]
        }
    }

    #[cfg(not(feature = "async-cl-io"))]
    impl CuListZeroedInit for DistributedIntMsgs {
        const DISTRIBUTED: bool = true;

        fn init_zeroed(&mut self) {}
    }

    #[cfg(feature = "std")]
    fn tasks_instanciator(
        all_instances_configs: &[Option<&ComponentConfig>],
        _resources: &mut ResourceManager,
        _thread_pools: &[Option<Arc<rayon::ThreadPool>>],
    ) -> CuResult<Tasks> {
        Ok((
            TestSource::new(all_instances_configs[0], ())?,
            TestSink::new(all_instances_configs[1], ())?,
        ))
    }

    #[cfg(not(feature = "std"))]
    fn tasks_instanciator(
        all_instances_configs: &[Option<&ComponentConfig>],
        _resources: &mut ResourceManager,
    ) -> CuResult<Tasks> {
        Ok((
            TestSource::new(all_instances_configs[0], ())?,
            TestSink::new(all_instances_configs[1], ())?,
        ))
    }

    fn monitor_instanciator(
        _config: &CuConfig,
        metadata: CuMonitoringMetadata,
        runtime: CuMonitoringRuntime,
    ) -> NoMonitor {
        NoMonitor::new(metadata, runtime).expect("NoMonitor::new should never fail")
    }

    fn bridges_instanciator(_config: &CuConfig, _resources: &mut ResourceManager) -> CuResult<()> {
        Ok(())
    }

    fn resources_instanciator(_config: &CuConfig) -> CuResult<ResourceManager> {
        Ok(ResourceManager::new(&[]))
    }

    #[derive(Debug)]
    struct FakeWriter {}

    impl<E: Encode> WriteStream<E> for FakeWriter {
        fn log(&mut self, _obj: &E) -> CuResult<()> {
            Ok(())
        }
    }

    #[cfg(not(feature = "async-cl-io"))]
    #[derive(Debug)]
    struct RecordingSyncWriter {
        ids: Arc<Mutex<Vec<u64>>>,
        last_log_bytes: usize,
        fail_on: Option<u64>,
    }

    #[cfg(not(feature = "async-cl-io"))]
    impl WriteStream<CopperList<IntMsgs>> for RecordingSyncWriter {
        fn log(&mut self, culist: &CopperList<IntMsgs>) -> CuResult<()> {
            self.ids.lock().unwrap().push(culist.id);
            if self.fail_on == Some(culist.id) {
                return Err(CuError::from(format!(
                    "logger failed for CopperList #{}",
                    culist.id
                )));
            }
            Ok(())
        }

        fn last_log_bytes(&self) -> Option<usize> {
            Some(self.last_log_bytes)
        }
    }

    #[cfg(feature = "std")]
    #[derive(Debug)]
    struct RecordingSemanticSink {
        ids: Arc<Mutex<Vec<u64>>>,
    }

    #[cfg(feature = "std")]
    impl WriteStream<CopperList<IntMsgs>> for RecordingSemanticSink {
        fn log(&mut self, culist: &CopperList<IntMsgs>) -> CuResult<()> {
            assert_eq!(culist.get_state(), CopperListState::BeingSerialized);
            self.ids.lock().unwrap().push(culist.id);
            Ok(())
        }

        fn last_log_bytes(&self) -> Option<usize> {
            Some(23)
        }
    }

    #[cfg(feature = "std")]
    impl WriteStream<CopperList<Msgs>> for RecordingSemanticSink {
        fn log(&mut self, culist: &CopperList<Msgs>) -> CuResult<()> {
            assert_eq!(culist.get_state(), CopperListState::BeingSerialized);
            self.ids.lock().unwrap().push(culist.id);
            Ok(())
        }

        fn last_log_bytes(&self) -> Option<usize> {
            Some(23)
        }
    }

    #[cfg(feature = "std")]
    #[derive(Debug)]
    struct RecordingKeyFrameSink {
        ids: Arc<Mutex<Vec<u64>>>,
    }

    #[cfg(feature = "std")]
    impl WriteStream<KeyFrame> for RecordingKeyFrameSink {
        fn log(&mut self, keyframe: &KeyFrame) -> CuResult<()> {
            self.ids.lock().unwrap().push(keyframe.culistid);
            Ok(())
        }

        fn last_log_bytes(&self) -> Option<usize> {
            Some(29)
        }
    }

    #[test]
    fn test_runtime_instantiation() {
        let mut config = CuConfig::default();
        let graph = config.get_graph_mut(None).unwrap();
        graph.add_node(Node::new("a", "TestSource")).unwrap();
        graph.add_node(Node::new("b", "TestSink")).unwrap();
        graph.connect(0, 1, "()").unwrap();
        let runtime: CuResult<TestRuntime> =
            CuRuntimeBuilder::<Tasks, (), Msgs, NoMonitor, TEST_NBCL, _, _, _, _, _>::new(
                RobotClock::default(),
                &config,
                crate::config::DEFAULT_MISSION_ID,
                CuRuntimeParts::new(
                    #[cfg(feature = "static-config")]
                    &[None, None],
                    tasks_instanciator,
                    &[],
                    &[],
                    #[cfg(feature = "std")]
                    &crate::parallel_rt::DISABLED_PARALLEL_RT_METADATA,
                    monitor_instanciator,
                    bridges_instanciator,
                ),
                FakeWriter {},
                FakeWriter {},
                OutputRequirements::new(true, true),
            )
            .try_with_resources_instantiator(resources_instanciator)
            .and_then(|builder| builder.build());
        assert!(runtime.is_ok());
    }

    #[cfg(feature = "std")]
    #[test]
    fn downstream_requirements_are_independent_from_local_logging() {
        let mut config = CuConfig::default();
        config.logging = Some(crate::config::LoggingConfig {
            enable_task_logging: false,
            enable_keyframe_logging: false,
            keyframe_interval: Some(1),
            ..Default::default()
        });
        let graph = config.get_graph_mut(None).unwrap();
        graph.add_node(Node::new("a", "TestSource")).unwrap();
        graph.add_node(Node::new("b", "TestSink")).unwrap();
        graph.connect(0, 1, "()").unwrap();

        let copperlist_ids = Arc::new(Mutex::new(Vec::new()));
        let keyframe_ids = Arc::new(Mutex::new(Vec::new()));
        let mut runtime: TestRuntime =
            CuRuntimeBuilder::<Tasks, (), Msgs, NoMonitor, TEST_NBCL, _, _, _, _, _>::new(
                RobotClock::default(),
                &config,
                crate::config::DEFAULT_MISSION_ID,
                CuRuntimeParts::new(
                    #[cfg(feature = "static-config")]
                    &[None, None],
                    tasks_instanciator,
                    &[],
                    &[],
                    #[cfg(feature = "std")]
                    &crate::parallel_rt::DISABLED_PARALLEL_RT_METADATA,
                    monitor_instanciator,
                    bridges_instanciator,
                ),
                RecordingSemanticSink {
                    ids: copperlist_ids.clone(),
                },
                RecordingKeyFrameSink {
                    ids: keyframe_ids.clone(),
                },
                OutputRequirements::new(true, false).union(OutputRequirements::new(false, true)),
            )
            .try_with_resources_instantiator(resources_instanciator)
            .and_then(|builder| builder.build())
            .unwrap();

        runtime
            .keyframes_manager
            .try_reset(0, &runtime.clock)
            .unwrap();
        let copperlist = runtime.copperlists_manager.create().unwrap();
        copperlist.change_state(CopperListState::Processing);
        runtime
            .copperlists_manager
            .end_of_processing_with_keyframes(0, &mut runtime.keyframes_manager)
            .unwrap();
        runtime.copperlists_manager.finish_pending().unwrap();

        assert_eq!(*copperlist_ids.lock().unwrap(), vec![0]);
        assert_eq!(*keyframe_ids.lock().unwrap(), vec![0]);
    }

    #[test]
    fn test_rate_target_period_rejects_zero() {
        let err = rate_target_period(0).expect_err("zero rate target should fail");
        assert!(
            err.to_string()
                .contains("Runtime rate target cannot be zero"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn test_loop_rate_limiter_advances_to_next_period_when_on_time() {
        let (clock, mock) = RobotClock::mock();
        let mut limiter = LoopRateLimiter::from_rate_target_hz(100, &clock).unwrap();
        assert_eq!(limiter.next_deadline(), CuTime::from_nanos(10_000_000));

        mock.set_value(10_000_000);
        limiter.mark_tick(&clock);

        assert_eq!(limiter.next_deadline(), CuTime::from_nanos(20_000_000));
    }

    #[test]
    fn test_loop_rate_limiter_skips_missed_periods_without_resetting_phase() {
        let (clock, mock) = RobotClock::mock();
        let mut limiter = LoopRateLimiter::from_rate_target_hz(100, &clock).unwrap();

        mock.set_value(35_000_000);
        limiter.mark_tick(&clock);

        assert_eq!(limiter.next_deadline(), CuTime::from_nanos(40_000_000));
    }

    #[test]
    fn test_loop_rate_limiter_reports_lateness_and_skipped_periods() {
        // (now, lateness, skipped periods, next deadline) in ms, for a 10 ms deadline.
        for (now, lateness, skipped_periods, next_deadline) in [
            (9, 0, 0, 20),
            (10, 0, 0, 20),
            (19, 9, 0, 20),
            (20, 10, 1, 30),
            (35, 25, 2, 40),
        ] {
            for overran in [false, true] {
                let (clock, mock) = RobotClock::mock();
                let mut limiter = LoopRateLimiter::from_rate_target_hz(100, &clock).unwrap();
                mock.set_value(now * 1_000_000);

                assert_eq!(
                    limiter.record_tick(&clock, overran),
                    CuLoopTick {
                        lateness: CuDuration::from_millis(lateness),
                        skipped_periods,
                        overran,
                    }
                );
                assert_eq!(
                    limiter.next_deadline(),
                    CuTime::from_nanos(next_deadline * 1_000_000)
                );
            }
        }
    }

    #[test]
    fn test_loop_rate_limiter_reports_overrun_when_the_deadline_already_passed() {
        let (clock, mock) = RobotClock::mock();
        let mut limiter = LoopRateLimiter::from_rate_target_hz(100, &clock).unwrap();
        mock.set_value(35_000_000);

        let tick = limiter.wait_for_tick(&clock);

        assert!(tick.overran);
        assert_eq!(tick.skipped_periods, 2);
    }

    #[cfg(feature = "std")]
    fn observe_output_slot_wait(
        wait: &mut OutputSlotWait,
        clock: &RobotClock,
        mock: &cu29_clock::RobotClockMock,
        blocked_at_ms: u64,
        returned_at_ms: u64,
    ) {
        mock.set_value(blocked_at_ms * 1_000_000);
        wait.slot_wait_started(clock);
        mock.set_value(returned_at_ms * 1_000_000);
        wait.slot_returned(clock);
    }

    #[cfg(feature = "std")]
    #[test]
    fn test_output_slot_wait_measures_wait_for_arena_slot() {
        let (clock, mock) = RobotClock::mock();
        let mut wait = OutputSlotWait::default();

        // A launch that never waited reports no wait.
        wait.slot_returned(&clock);
        assert_eq!(wait.take_for_launch(None), CuDuration::MIN);

        // A wait that returns another slot first keeps the original start.
        mock.set_value(3_000_000);
        wait.slot_wait_started(&clock);
        observe_output_slot_wait(&mut wait, &clock, &mock, 20, 50);
        assert_eq!(wait.take_for_launch(None), CuDuration::from_millis(47));

        // The measurement belongs to that launch only.
        assert_eq!(wait.take_for_launch(None), CuDuration::MIN);
    }

    #[cfg(feature = "std")]
    #[test]
    fn test_output_slot_wait_excludes_rate_limiter_and_lane_waits() {
        let (clock, mock) = RobotClock::mock();
        let limiter = LoopRateLimiter::from_rate_target_hz(100, &clock).unwrap();
        let mut wait = OutputSlotWait::default();

        // The slot comes back before the 10 ms rate deadline.
        observe_output_slot_wait(&mut wait, &clock, &mock, 1, 9);
        assert_eq!(wait.take_for_launch(Some(&limiter)), CuDuration::MIN);

        // Only the part after the rate deadline counts.
        observe_output_slot_wait(&mut wait, &clock, &mock, 1, 25);
        assert_eq!(
            wait.take_for_launch(Some(&limiter)),
            CuDuration::from_millis(15)
        );

        // A launch that still waits for execution capacity was not delayed by output.
        observe_output_slot_wait(&mut wait, &clock, &mock, 30, 45);
        wait.discard();
        assert_eq!(wait.take_for_launch(None), CuDuration::MIN);
    }

    #[cfg(all(feature = "std", feature = "high-precision-limiter"))]
    #[test]
    fn test_loop_rate_limiter_spin_window_is_fixed_scheduler_window() {
        let (clock, _) = RobotClock::mock();
        let limiter = LoopRateLimiter::from_rate_target_hz(1_000, &clock).unwrap();
        assert_eq!(limiter.spin_window(), CuDuration::from(200_000));

        let fast = LoopRateLimiter::from_rate_target_hz(10_000, &clock).unwrap();
        assert_eq!(fast.spin_window(), CuDuration::from(200_000));
    }

    #[cfg(not(feature = "async-cl-io"))]
    #[test]
    fn test_copperlists_manager_lifecycle() {
        let mut config = CuConfig::default();
        let graph = config.get_graph_mut(None).unwrap();
        graph.add_node(Node::new("a", "TestSource")).unwrap();
        graph.add_node(Node::new("b", "TestSink")).unwrap();
        graph.connect(0, 1, "()").unwrap();

        let mut runtime: TestRuntime =
            CuRuntimeBuilder::<Tasks, (), Msgs, NoMonitor, TEST_NBCL, _, _, _, _, _>::new(
                RobotClock::default(),
                &config,
                crate::config::DEFAULT_MISSION_ID,
                CuRuntimeParts::new(
                    #[cfg(feature = "static-config")]
                    &[None, None],
                    tasks_instanciator,
                    &[],
                    &[],
                    #[cfg(feature = "std")]
                    &crate::parallel_rt::DISABLED_PARALLEL_RT_METADATA,
                    monitor_instanciator,
                    bridges_instanciator,
                ),
                FakeWriter {},
                FakeWriter {},
                OutputRequirements::new(true, true),
            )
            .try_with_resources_instantiator(resources_instanciator)
            .and_then(|builder| builder.build())
            .unwrap();

        // Now emulates the generated runtime
        {
            let copperlists = &mut runtime.copperlists_manager;
            let culist0 = copperlists
                .create()
                .expect("Ran out of space for copper lists");
            let id = culist0.id;
            assert_eq!(id, 0);
            culist0.change_state(CopperListState::Processing);
            assert_eq!(copperlists.available_copper_lists().unwrap(), 1);
        }

        {
            let copperlists = &mut runtime.copperlists_manager;
            let culist1 = copperlists
                .create()
                .expect("Ran out of space for copper lists");
            let id = culist1.id;
            assert_eq!(id, 1);
            culist1.change_state(CopperListState::Processing);
            assert_eq!(copperlists.available_copper_lists().unwrap(), 0);
        }

        {
            let copperlists = &mut runtime.copperlists_manager;
            let culist2 = copperlists.create();
            assert!(culist2.is_err());
            assert_eq!(copperlists.available_copper_lists().unwrap(), 0);
            // Free in order, should let the top of the stack be serialized and freed.
            let _ = copperlists.end_of_processing(1);
            assert_eq!(copperlists.available_copper_lists().unwrap(), 1);
        }

        // Readd a CL
        {
            let copperlists = &mut runtime.copperlists_manager;
            let culist2 = copperlists
                .create()
                .expect("Ran out of space for copper lists");
            let id = culist2.id;
            assert_eq!(id, 2);
            culist2.change_state(CopperListState::Processing);
            assert_eq!(copperlists.available_copper_lists().unwrap(), 0);
            // Free out of order, the #0 first
            let _ = copperlists.end_of_processing(0);
            // Should not free up the top of the stack
            assert_eq!(copperlists.available_copper_lists().unwrap(), 0);

            // Free up the top of the stack
            let _ = copperlists.end_of_processing(2);
            // This should free up 2 CLs

            assert_eq!(copperlists.available_copper_lists().unwrap(), 2);
        }
    }

    #[cfg(not(feature = "async-cl-io"))]
    #[test]
    fn test_sync_copperlists_accessors_passthrough_to_inner_manager() {
        let mut copperlists = SyncCopperListsManager::<IntMsgs, 2>::new(None).unwrap();

        assert_eq!(copperlists.next_cl_id(), 0);
        assert_eq!(copperlists.last_cl_id(), 0);
        assert!(copperlists.peek().is_none());

        {
            let culist = copperlists.create().unwrap();
            culist.msgs.0 = 11;
            assert_eq!(culist.id, 0);
            assert_eq!(culist.get_state(), CopperListState::Initialized);
        }

        assert_eq!(copperlists.next_cl_id(), 1);
        assert_eq!(copperlists.last_cl_id(), 0);
        let peeked = copperlists.peek().unwrap();
        assert_eq!(peeked.id, 0);
        assert_eq!(peeked.msgs.0, 11);
        assert_eq!(peeked.get_state(), CopperListState::Initialized);
    }

    #[cfg(not(feature = "async-cl-io"))]
    #[test]
    fn test_sync_reclaimed_slot_reuse_reinitializes_state_but_preserves_payload_storage() {
        let mut copperlists = SyncCopperListsManager::<IntMsgs, 1>::new(None).unwrap();

        {
            let culist = copperlists.create().unwrap();
            culist.msgs.0 = 41;
            culist.change_state(CopperListState::Processing);
            assert_eq!(culist.id, 0);
        }

        copperlists.end_of_processing(0).unwrap();
        assert_eq!(copperlists.available_copper_lists().unwrap(), 1);

        let reused = copperlists.create().unwrap();
        assert_eq!(reused.id, 1);
        assert_eq!(reused.get_state(), CopperListState::Initialized);
        assert_eq!(reused.msgs.0, 41);
    }

    #[cfg(all(not(feature = "async-cl-io"), debug_assertions))]
    #[test]
    #[should_panic(expected = "sync end_of_processing expected exactly one active CopperList #99")]
    fn test_sync_end_of_processing_unknown_id_panics_in_debug() {
        let mut copperlists = SyncCopperListsManager::<IntMsgs, 2>::new(None).unwrap();

        {
            let culist = copperlists.create().unwrap();
            culist.msgs.0 = 10;
            culist.change_state(CopperListState::Processing);
        }
        {
            let culist = copperlists.create().unwrap();
            culist.msgs.0 = 20;
            culist.change_state(CopperListState::Processing);
        }

        let _ = copperlists.end_of_processing(99);
    }

    #[cfg(all(not(feature = "async-cl-io"), debug_assertions))]
    #[test]
    #[should_panic(expected = "sync end_of_processing expected CopperList #0 to be Processing")]
    fn test_sync_end_of_processing_wrong_state_panics_in_debug() {
        let mut copperlists = SyncCopperListsManager::<IntMsgs, 1>::new(None).unwrap();

        {
            let culist = copperlists.create().unwrap();
            culist.msgs.0 = 10;
            assert_eq!(culist.get_state(), CopperListState::Initialized);
        }

        let _ = copperlists.end_of_processing(0);
    }

    #[cfg(not(feature = "async-cl-io"))]
    #[test]
    fn test_sync_end_of_processing_serializes_done_suffix_from_newest_to_oldest() {
        let ids = Arc::new(Mutex::new(Vec::new()));
        let mut copperlists =
            SyncCopperListsManager::<IntMsgs, 2>::new(Some(Box::new(RecordingSyncWriter {
                ids: ids.clone(),
                last_log_bytes: 17,
                fail_on: None,
            })))
            .unwrap();

        {
            let culist = copperlists.create().unwrap();
            culist.msgs.0 = 10;
            culist.change_state(CopperListState::Processing);
        }
        {
            let culist = copperlists.create().unwrap();
            culist.msgs.0 = 20;
            culist.change_state(CopperListState::Processing);
        }

        copperlists.end_of_processing(0).unwrap();
        assert!(ids.lock().unwrap().is_empty());
        assert_eq!(copperlists.available_copper_lists().unwrap(), 0);

        copperlists.end_of_processing(1).unwrap();

        assert_eq!(*ids.lock().unwrap(), vec![1, 0]);
        assert_eq!(copperlists.available_copper_lists().unwrap(), 2);
    }

    #[cfg(not(feature = "async-cl-io"))]
    #[test]
    fn test_sync_end_of_processing_updates_logger_counters_on_success() {
        let ids = Arc::new(Mutex::new(Vec::new()));
        let mut copperlists =
            SyncCopperListsManager::<IntMsgs, 1>::new(Some(Box::new(RecordingSyncWriter {
                ids: ids.clone(),
                last_log_bytes: 17,
                fail_on: None,
            })))
            .unwrap();
        let io_cache = crate::monitoring::CuMsgIoCache::<1>::default();

        {
            let culist = copperlists.create().unwrap();
            culist.msgs.0 = 10;
            culist.change_state(CopperListState::Processing);
        }

        {
            let capture = crate::monitoring::start_copperlist_io_capture(&io_cache);
            capture.select_slot(0);
            crate::monitoring::record_payload_handle_bytes(32);
        }

        copperlists.end_of_processing(0).unwrap();

        assert_eq!(*ids.lock().unwrap(), vec![0]);
        assert_eq!(copperlists.last_encoded_bytes, 17);
        assert_eq!(copperlists.last_handle_bytes, 32);
        assert_eq!(copperlists.available_copper_lists().unwrap(), 1);
    }

    #[cfg(feature = "std")]
    #[test]
    fn test_sync_manager_accepts_nonserializing_semantic_sink() {
        let ids = Arc::new(Mutex::new(Vec::new()));
        let mut copperlists =
            SyncCopperListsManager::<IntMsgs, 1>::new(Some(Box::new(RecordingSemanticSink {
                ids: ids.clone(),
            })))
            .unwrap();

        let culist = copperlists.create().unwrap();
        culist.change_state(CopperListState::Processing);
        copperlists.end_of_processing(0).unwrap();

        assert_eq!(*ids.lock().unwrap(), vec![0]);
        assert_eq!(copperlists.last_encoded_bytes, 23);
        assert_eq!(copperlists.last_handle_bytes, 0);
    }

    #[cfg(feature = "std")]
    #[test]
    fn test_keyframe_manager_accepts_nonserializing_semantic_sink() {
        let ids = Arc::new(Mutex::new(Vec::new()));
        let mut keyframes = KeyFramesManager::new(
            Some(Box::new(RecordingKeyFrameSink { ids: ids.clone() })),
            1,
        )
        .unwrap();

        keyframes.try_reset(7, &RobotClock::default()).unwrap();
        keyframes.end_of_processing(7).unwrap();

        assert_eq!(*ids.lock().unwrap(), vec![7]);
        assert_eq!(keyframes.last_encoded_bytes, 29);
    }

    #[cfg(not(feature = "async-cl-io"))]
    #[test]
    fn test_sync_end_of_processing_preserves_slot_on_logger_error() {
        let ids = Arc::new(Mutex::new(Vec::new()));
        let mut copperlists =
            SyncCopperListsManager::<IntMsgs, 1>::new(Some(Box::new(RecordingSyncWriter {
                ids: ids.clone(),
                last_log_bytes: 17,
                fail_on: Some(0),
            })))
            .unwrap();

        {
            let culist = copperlists.create().unwrap();
            culist.change_state(CopperListState::Processing);
        }

        let err = copperlists.end_of_processing(0).unwrap_err();

        assert!(
            err.to_string().contains("logger failed for CopperList #0"),
            "unexpected error: {err}"
        );
        assert_eq!(*ids.lock().unwrap(), vec![0]);
        assert_eq!(copperlists.available_copper_lists().unwrap(), 0);
        assert_eq!(copperlists.last_encoded_bytes, 0);
        assert_eq!(copperlists.last_handle_bytes, 0);

        let peeked = copperlists.peek().unwrap();
        assert_eq!(peeked.id, 0);
        assert_eq!(peeked.get_state(), CopperListState::BeingSerialized);
    }

    #[cfg(all(not(feature = "async-cl-io"), feature = "std", debug_assertions))]
    #[test]
    #[should_panic(expected = "sync slot completion expected CopperList #7 to be Processing")]
    fn test_sync_submit_slot_wrong_state_panics_in_debug() {
        let mut copperlists = SyncCopperListsManager::<DistributedIntMsgs, 1>::new(None).unwrap();
        let mut culist = copperlists.acquire_iteration_slot().unwrap();
        culist.reset(7);

        let _ = copperlists.submit_slot(culist);
    }

    #[cfg(all(feature = "std", feature = "async-cl-io"))]
    #[derive(Debug, Default)]
    struct RecordingWriter {
        ids: Arc<Mutex<Vec<u64>>>,
    }

    #[cfg(all(feature = "std", feature = "async-cl-io"))]
    impl WriteStream<CopperList<Msgs>> for RecordingWriter {
        fn log(&mut self, culist: &CopperList<Msgs>) -> CuResult<()> {
            assert_eq!(culist.get_state(), CopperListState::BeingSerialized);
            self.ids.lock().unwrap().push(culist.id);
            std::thread::sleep(std::time::Duration::from_millis(2));
            Ok(())
        }
    }

    #[cfg(feature = "std")]
    #[derive(Debug)]
    struct OrderedCopperListSink {
        events: Arc<Mutex<Vec<&'static str>>>,
    }

    #[cfg(feature = "std")]
    impl WriteStream<CopperList<Msgs>> for OrderedCopperListSink {
        fn log(&mut self, _culist: &CopperList<Msgs>) -> CuResult<()> {
            self.events.lock().unwrap().push("copperlist");
            Ok(())
        }
    }

    #[cfg(feature = "std")]
    #[derive(Debug)]
    struct OrderedKeyFrameSink {
        events: Arc<Mutex<Vec<&'static str>>>,
    }

    #[cfg(all(feature = "std", feature = "async-cl-io"))]
    #[derive(Debug)]
    struct BlockingKeyFrameSink {
        events: Arc<Mutex<Vec<&'static str>>>,
        started: SyncSender<()>,
        release: Arc<Mutex<Receiver<()>>>,
    }

    #[cfg(all(feature = "std", feature = "async-cl-io"))]
    impl WriteStream<KeyFrame> for BlockingKeyFrameSink {
        fn log(&mut self, _keyframe: &KeyFrame) -> CuResult<()> {
            self.events.lock().unwrap().push("keyframe");
            self.started
                .send(())
                .map_err(|_| CuError::from("failed to signal keyframe writer start"))?;
            self.release
                .lock()
                .unwrap()
                .recv()
                .map_err(|_| CuError::from("failed to release keyframe writer"))
        }
    }

    #[cfg(feature = "std")]
    impl WriteStream<KeyFrame> for OrderedKeyFrameSink {
        fn log(&mut self, _keyframe: &KeyFrame) -> CuResult<()> {
            self.events.lock().unwrap().push("keyframe");
            Ok(())
        }
    }

    #[cfg(feature = "std")]
    #[test]
    fn slot_output_writes_keyframe_then_copperlist_before_recycling() {
        let events = Arc::new(Mutex::new(Vec::new()));
        let mut manager = SyncCopperListsManager::<Msgs, 1>::new_with_keyframes(
            Some(Box::new(OrderedCopperListSink {
                events: Arc::clone(&events),
            })),
            Some(Box::new(OrderedKeyFrameSink {
                events: Arc::clone(&events),
            })),
        )
        .unwrap();
        let mut slot = allocate_slots::<Msgs>(1).pop().unwrap();
        slot.prepare_keyframes(&[128]);
        slot.reset(0);
        slot.keyframe_mut()
            .unwrap()
            .reset_distributed(0, CuTime::default(), 1);
        let (capture_ptr, capture_len) = slot.keyframe_capture();
        unsafe {
            KeyFrame::freeze_region(capture_ptr, capture_len, 0, &SnapshotValue(42)).unwrap();
        }
        slot.change_state(CopperListState::Processing);
        let index = slot.index();
        let generation = slot.generation();

        let recycled = match manager.submit_slot(slot).unwrap() {
            OwnedCopperListSubmission::Recycled(slot) => slot,
            OwnedCopperListSubmission::Pending => panic!("sync output retained slot"),
        };

        assert_eq!(*events.lock().unwrap(), vec!["keyframe", "copperlist"]);
        assert_eq!(recycled.index(), index);
        assert_eq!(recycled.generation(), generation);
        assert_eq!(recycled.get_state(), CopperListState::Free);
    }

    #[cfg(feature = "async-cl-io")]
    #[test]
    fn idle_output_worker_drains_structured_records_without_a_copperlist() {
        use cu29_log::{CuLogEntry, CuLogLevel};
        use cu29_traits::UnifiedLogType;
        use cu29_unifiedlog::{LogStream, NoopLogger};
        let local = LogStream::new(
            UnifiedLogType::StructuredLogLine,
            Arc::new(Mutex::new(NoopLogger::new())),
            2048,
        )
        .unwrap();
        let (sent, received) = sync_channel(2);
        let mut text = BufferedStructuredLog::new(local, move |bytes| {
            sent.send((
                std::thread::current().name().map(str::to_owned),
                bytes.to_vec(),
            ))
            .unwrap();
        });
        let mut manager = AsyncCopperListsManager::<Msgs, 2>::with_outputs(
            Some(Box::new(RecordingWriter::default())),
            None,
            Some(text.clone()),
            #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
            None,
        )
        .unwrap();
        let entry = CuLogEntry::new(77, CuLogLevel::Info);
        let expected = bincode::encode_to_vec(&entry, bincode::config::standard()).unwrap();
        for _ in 0..2 {
            text.log(&entry).unwrap();
            let (thread, bytes) = received
                .recv_timeout(std::time::Duration::from_secs(2))
                .unwrap();
            assert_eq!(thread.as_deref(), Some("cu-output"));
            assert_eq!(bytes, expected);
        }
        manager.close_output().unwrap();
    }

    #[cfg(all(feature = "std", feature = "async-cl-io"))]
    #[test]
    fn async_slot_is_reclaimed_only_after_keyframe_and_copperlist_output() {
        let events = Arc::new(Mutex::new(Vec::new()));
        let (started_tx, started_rx) = sync_channel(1);
        let (release_tx, release_rx) = sync_channel(1);
        let mut manager = AsyncCopperListsManager::<Msgs, 2>::new_with_keyframes(
            Some(Box::new(OrderedCopperListSink {
                events: Arc::clone(&events),
            })),
            Some(Box::new(BlockingKeyFrameSink {
                events: Arc::clone(&events),
                started: started_tx,
                release: Arc::new(Mutex::new(release_rx)),
            })),
        )
        .unwrap();
        manager.prepare_keyframes(&[128]);
        let mut slot = manager.acquire_iteration_slot().unwrap();
        slot.reset(0);
        slot.keyframe_mut()
            .unwrap()
            .reset_distributed(0, CuTime::default(), 1);
        let (capture_ptr, capture_len) = slot.keyframe_capture();
        unsafe {
            KeyFrame::freeze_region(capture_ptr, capture_len, 0, &SnapshotValue(42)).unwrap();
        }
        slot.change_state(CopperListState::Processing);
        let index = slot.index();
        let generation = slot.generation();

        assert!(matches!(
            manager.submit_slot(slot).unwrap(),
            OwnedCopperListSubmission::Pending
        ));
        started_rx
            .recv_timeout(std::time::Duration::from_secs(1))
            .unwrap();
        assert!(manager.try_reclaim_slot().unwrap().is_none());
        assert_eq!(*events.lock().unwrap(), vec!["keyframe"]);

        release_tx.send(()).unwrap();
        let recycled = manager.wait_reclaim_slot().unwrap();
        assert_eq!(*events.lock().unwrap(), vec!["keyframe", "copperlist"]);
        assert_eq!(recycled.index(), index);
        assert_eq!(recycled.generation(), generation);
        assert_eq!(recycled.get_state(), CopperListState::Free);
    }

    #[cfg(all(feature = "std", feature = "async-cl-io"))]
    #[derive(Debug)]
    struct BlockingWriter {
        ids: Arc<Mutex<Vec<u64>>>,
        started: SyncSender<()>,
        release: Arc<Mutex<Receiver<()>>>,
    }

    #[cfg(all(feature = "std", feature = "async-cl-io"))]
    impl WriteStream<CopperList<Msgs>> for BlockingWriter {
        fn log(&mut self, culist: &CopperList<Msgs>) -> CuResult<()> {
            self.ids.lock().unwrap().push(culist.id);
            self.started
                .send(())
                .map_err(|_| CuError::from("failed to signal blocking writer start"))?;
            self.release
                .lock()
                .unwrap()
                .recv()
                .map_err(|_| CuError::from("failed to release blocking writer"))
        }
    }

    #[cfg(all(feature = "std", feature = "async-cl-io"))]
    #[test]
    fn stalled_writer_delays_the_launch_that_needs_its_arena_slot() {
        let (started_tx, started_rx) = sync_channel(1);
        let (release_tx, release_rx) = sync_channel(1);
        let mut manager = AsyncCopperListsManager::<Msgs, 2>::new(Some(Box::new(BlockingWriter {
            ids: Arc::default(),
            started: started_tx,
            release: Arc::new(Mutex::new(release_rx)),
        })))
        .unwrap();
        let mut free_copperlists: [Option<CuSlotLease<Msgs>>; 2] = [None, None];
        for slot in manager.take_execution_slots() {
            let index = slot.index();
            free_copperlists[index] = Some(slot);
        }
        let (clock, mock) = RobotClock::mock();
        let mut wait = OutputSlotWait::default();

        let mut culist = free_copperlists[0].take().unwrap();
        culist.reset(0);
        culist.change_state(CopperListState::Processing);
        assert!(matches!(
            manager.submit_slot(culist).unwrap(),
            OwnedCopperListSubmission::Pending
        ));
        started_rx
            .recv_timeout(std::time::Duration::from_secs(5))
            .unwrap();

        // CopperList 2 reuses arena slot 0, which the stalled writer still owns.
        mock.set_value(5_000_000);
        assert!(manager.try_reclaim_slot().unwrap().is_none());
        assert!(free_copperlists[0].is_none() && manager.has_pending_slots());
        wait.slot_wait_started(&clock);

        mock.set_value(52_000_000);
        release_tx.send(()).unwrap();
        let slot = manager.wait_reclaim_slot().unwrap();
        assert_eq!(slot.index(), 0);
        free_copperlists[0] = Some(slot);
        wait.slot_returned(&clock);

        assert_eq!(wait.take_for_launch(None), CuDuration::from_millis(47));
        assert_eq!(manager.dropped_copperlists_total(), 0);
        manager.return_execution_slots(free_copperlists.into_iter().flatten().collect());
        manager.close_output().unwrap();
    }

    #[cfg(all(feature = "std", feature = "async-cl-io"))]
    #[test]
    fn combined_handoff_rejects_a_pair_before_freezing_when_buffers_are_full() {
        let events = Arc::new(Mutex::new(Vec::new()));
        let (started_tx, started_rx) = sync_channel(1);
        let (release_tx, release_rx) = sync_channel(1);
        let mut manager = AsyncCopperListsManager::<Msgs, 4>::new_with_keyframes(
            Some(Box::new(OrderedCopperListSink {
                events: events.clone(),
            })),
            Some(Box::new(BlockingKeyFrameSink {
                events: events.clone(),
                started: started_tx,
                release: Arc::new(Mutex::new(release_rx)),
            })),
        )
        .unwrap();
        let mut keyframes = KeyFramesManager::capture_only(true, 1).unwrap();
        let calls = Cell::new(0);
        let snapshot = CountingSnapshot {
            calls: &calls,
            value: 42,
            fail: false,
        };
        keyframes.begin_capture_preallocation();
        keyframes.include_capture_capacity(&snapshot).unwrap();
        keyframes.finish_capture_preallocation().unwrap();
        calls.set(0);
        let clock = RobotClock::default();
        for id in 0..3 {
            manager.poll_keyframes(&mut keyframes).unwrap();
            keyframes.try_reset(id, &clock).unwrap();
            keyframes.freeze_task(id, &snapshot).unwrap();
            let culist = manager.create().unwrap();
            assert_eq!(culist.id, id);
            culist.change_state(CopperListState::Processing);
            manager
                .end_of_processing_with_keyframes(id, &mut keyframes)
                .unwrap();
            if id == 0 {
                started_rx
                    .recv_timeout(std::time::Duration::from_secs(5))
                    .unwrap();
            }
        }
        assert_eq!(calls.get(), 2);
        assert_eq!(manager.dropped_copperlists_total(), 1);
        assert_eq!(manager.dropped_keyframes_total(), 1);
        assert_eq!(manager.arena.free.len(), 2);
        assert_eq!(*events.lock().unwrap(), ["keyframe"]);
        release_tx.send(()).unwrap();
        started_rx
            .recv_timeout(std::time::Duration::from_secs(5))
            .unwrap();
        release_tx.send(()).unwrap();
        manager.reclaim_keyframes(&mut keyframes).unwrap();
        assert_eq!(manager.arena.free.len(), 4);
        assert_eq!(keyframes.spares.len(), 2);
        assert_eq!(
            *events.lock().unwrap(),
            ["keyframe", "copperlist", "keyframe", "copperlist"]
        );
        manager.close_output().unwrap();
    }

    #[cfg(all(
        feature = "std",
        feature = "async-cl-io",
        feature = "memory_monitoring"
    ))]
    #[test]
    fn paired_serial_handoff_reuses_preallocated_capture_and_slot_storage() {
        let mut manager = AsyncCopperListsManager::<Msgs, 4>::new_with_keyframes(
            Some(Box::new(FakeWriter {})),
            Some(Box::new(FakeWriter {})),
        )
        .unwrap();
        let mut keyframes = KeyFramesManager::capture_only(true, 1).unwrap();
        keyframes.begin_capture_preallocation();
        keyframes
            .include_capture_capacity(&SnapshotValue(42))
            .unwrap();
        keyframes.finish_capture_preallocation().unwrap();
        let clock = RobotClock::default();
        // Warm up thread-local accounting before measuring the producer.
        let _ = crate::monitoring::ScopedAllocCounter::new();
        let allocations = crate::monitoring::ScopedAllocCounter::new();
        for id in 0..32 {
            manager.poll_keyframes(&mut keyframes).unwrap();
            keyframes.try_reset(id, &clock).unwrap();
            keyframes.freeze_task(id, &SnapshotValue(42)).unwrap();
            manager
                .create()
                .unwrap()
                .change_state(CopperListState::Processing);
            manager
                .end_of_processing_with_keyframes(id, &mut keyframes)
                .unwrap();
            manager.finish_pending().unwrap();
        }
        assert_eq!(allocations.allocated(), 0);
        manager.close_output().unwrap();
    }

    #[cfg(all(feature = "std", feature = "async-cl-io"))]
    type OutputTestGate = (SyncSender<()>, Arc<Mutex<Receiver<()>>>);

    #[cfg(feature = "std")]
    #[derive(Debug)]
    struct FaultOutputSink {
        logs: Arc<std::sync::atomic::AtomicUsize>,
        flushes: Arc<std::sync::atomic::AtomicUsize>,
        failure: u8,
        fail_flush: bool,
        #[cfg(feature = "async-cl-io")]
        gate: Option<OutputTestGate>,
    }

    #[cfg(feature = "std")]
    impl<E: Encode> WriteStream<E> for FaultOutputSink {
        fn log(&mut self, _: &E) -> CuResult<()> {
            self.logs.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            #[cfg(feature = "async-cl-io")]
            if let Some((started, release)) = &self.gate {
                started.send(()).unwrap();
                release
                    .lock()
                    .unwrap()
                    .recv_timeout(std::time::Duration::from_secs(5))
                    .unwrap();
            }
            match self.failure {
                1 => Err(CuError::from("original sink error").add_cause("original sink cause")),
                2 => panic!("injected output panic"),
                _ => Ok(()),
            }
        }
        fn flush(&mut self) -> CuResult<()> {
            self.flushes
                .fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            if self.failure == 3 {
                panic!("injected flush panic");
            }
            if self.fail_flush {
                Err(CuError::from("injected flush failure"))
            } else {
                Ok(())
            }
        }
    }

    #[cfg(feature = "std")]
    #[test]
    fn inline_close_attempts_both_flushes_and_preserves_both_errors() {
        let flushes = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let sink = || FaultOutputSink {
            logs: Arc::new(std::sync::atomic::AtomicUsize::new(0)),
            flushes: flushes.clone(),
            failure: 0,
            fail_flush: true,
            #[cfg(feature = "async-cl-io")]
            gate: None,
        };
        let mut manager = SyncCopperListsManager::<Msgs, 2>::new_with_keyframes(
            Some(Box::new(sink())),
            Some(Box::new(sink())),
        )
        .unwrap();
        let error = manager.close_output().unwrap_err().to_string();
        assert!(error.contains("injected flush failure"));
        assert!(error.contains("cleanup also failed"));
        assert_eq!(flushes.load(std::sync::atomic::Ordering::Relaxed), 2);
        assert!(manager.sink.is_none() && manager.keyframe_sink.is_none());
    }

    #[cfg(feature = "std")]
    #[test]
    fn failed_inline_slot_is_retained_for_execution_cleanup() {
        let mut manager = SyncCopperListsManager::<Msgs, 1>::new(Some(Box::new(FaultOutputSink {
            logs: Arc::new(std::sync::atomic::AtomicUsize::new(0)),
            flushes: Arc::new(std::sync::atomic::AtomicUsize::new(0)),
            failure: 1,
            fail_flush: false,
            #[cfg(feature = "async-cl-io")]
            gate: None,
        })))
        .unwrap();
        let mut slot = allocate_slots::<Msgs>(1).pop().unwrap();
        slot.reset(0);
        slot.change_state(CopperListState::Processing);
        assert!(manager.submit_slot(slot).is_err());
        let returned = manager.take_execution_slots();
        assert_eq!(returned.len(), 1);
        assert_eq!(returned[0].get_state(), CopperListState::Free);
        manager.return_execution_slots(returned);
        assert_eq!(manager.arena.free.len(), 1);
        manager.close_output().unwrap();
    }

    #[cfg(feature = "std")]
    #[test]
    fn flush_panic_still_flushes_the_other_sink() {
        let flushes = Arc::new(std::sync::atomic::AtomicUsize::new(0));
        let sink = |failure| FaultOutputSink {
            logs: Arc::new(std::sync::atomic::AtomicUsize::new(0)),
            flushes: flushes.clone(),
            failure,
            fail_flush: false,
            #[cfg(feature = "async-cl-io")]
            gate: None,
        };
        let mut manager = SyncCopperListsManager::<Msgs, 2>::new_with_keyframes(
            Some(Box::new(sink(3))),
            Some(Box::new(sink(0))),
        )
        .unwrap();
        assert!(
            manager
                .close_output()
                .unwrap_err()
                .to_string()
                .contains("flush panicked")
        );
        assert_eq!(flushes.load(std::sync::atomic::Ordering::Relaxed), 2);
    }

    #[cfg(all(feature = "std", feature = "async-cl-io"))]
    #[test]
    fn failed_output_drains_pending_pairs_joins_flushes_and_conserves_all_buffers() {
        for failure in [1, 2] {
            let logs = Arc::new(std::sync::atomic::AtomicUsize::new(0));
            let flushes = Arc::new(std::sync::atomic::AtomicUsize::new(0));
            let (started_tx, started_rx) = sync_channel(1);
            let (release_tx, release_rx) = sync_channel(1);
            let mut manager = AsyncCopperListsManager::<Msgs, 4>::new_with_keyframes(
                Some(Box::new(FaultOutputSink {
                    logs: logs.clone(),
                    flushes: flushes.clone(),
                    failure,
                    fail_flush: true,
                    gate: Some((started_tx, Arc::new(Mutex::new(release_rx)))),
                })),
                Some(Box::new(FaultOutputSink {
                    logs: logs.clone(),
                    flushes: flushes.clone(),
                    failure: 0,
                    fail_flush: true,
                    gate: None,
                })),
            )
            .unwrap();
            let mut keyframes = KeyFramesManager::capture_only(true, 1).unwrap();
            for id in 0..2 {
                keyframes.try_reset(id, &RobotClock::default()).unwrap();
                let culist = manager.create().unwrap();
                culist.change_state(CopperListState::Processing);
                manager
                    .end_of_processing_with_keyframes(id, &mut keyframes)
                    .unwrap();
                if id == 0 {
                    started_rx
                        .recv_timeout(std::time::Duration::from_secs(5))
                        .unwrap();
                }
            }
            assert_eq!(manager.pending_count, 2);
            let running = manager.worker_running.as_ref().unwrap().clone();
            release_tx.send(()).unwrap();
            let error = manager.close_output().unwrap_err().to_string();
            if failure == 1 {
                assert!(error.contains("original sink error"));
                assert!(error.contains("original sink cause"));
            } else {
                assert!(error.contains("sink panicked"));
            }
            assert!(error.contains("injected flush failure"));
            assert_eq!(
                logs.load(std::sync::atomic::Ordering::Relaxed),
                2,
                "queued work after a fault must not reach either sink"
            );
            assert_eq!(flushes.load(std::sync::atomic::Ordering::Relaxed), 2);
            assert_eq!(manager.pending_count, 0);
            assert_eq!(manager.arena.free.len(), 4);
            assert!(
                manager
                    .arena
                    .free
                    .iter()
                    .all(|slot| slot.get_state() == CopperListState::Free)
            );
            assert_eq!(manager.returned_keyframes.len(), 2);
            assert!(manager.worker_handle.is_none());
            assert!(!running.load(Ordering::Acquire));
        }
    }

    #[test]
    fn disabled_keyframes_allocate_no_capture_buffers() {
        let keyframes = KeyFramesManager::new(None, 1).unwrap();

        assert!(keyframes.inner.is_none());
        assert!(!keyframes.captures_keyframe(0));
        #[cfg(all(feature = "std", feature = "async-cl-io"))]
        {
            assert!(keyframes.spares.is_empty());
        }
    }

    #[cfg(all(feature = "std", feature = "memory_monitoring"))]
    #[test]
    fn disabled_keyframe_manager_allocates_nothing() {
        let allocations = crate::monitoring::ScopedAllocCounter::new();
        let keyframes = KeyFramesManager::new(None, 1).unwrap();

        assert_eq!(allocations.allocated(), 0);
        assert!(keyframes.inner.is_none());
    }

    #[cfg(feature = "std")]
    #[test]
    fn test_discard_current_preserves_completed_output_and_reuses_slot() {
        let events = Arc::new(Mutex::new(Vec::new()));
        let mut copperlists =
            CopperListsManager::<Msgs, 3>::new(Some(Box::new(OrderedCopperListSink {
                events: events.clone(),
            })))
            .unwrap();

        let culist = copperlists.create().unwrap();
        culist.change_state(CopperListState::Processing);
        copperlists.end_of_processing(0).unwrap();

        let culist = copperlists.create().unwrap();
        assert_eq!(culist.id, 1);
        culist.change_state(CopperListState::Processing);
        copperlists.discard_current();
        copperlists.discard_current();
        copperlists.finish_pending().unwrap();
        assert!(copperlists.peek().is_none());
        assert_eq!(copperlists.available_copper_lists().unwrap(), 3);
        assert_eq!(*events.lock().unwrap(), vec!["copperlist"]);

        // Failed iterations retain their IDs; the next completed list has a gap.
        let culist = copperlists.create().unwrap();
        assert_eq!(culist.id, 2);
        culist.change_state(CopperListState::Processing);
        copperlists.end_of_processing(2).unwrap();
        copperlists.finish_pending().unwrap();
        assert_eq!(copperlists.available_copper_lists().unwrap(), 3);
        assert_eq!(*events.lock().unwrap(), vec!["copperlist", "copperlist"]);
    }

    #[cfg(all(feature = "std", feature = "async-cl-io"))]
    #[test]
    fn test_async_copperlists_manager_flushes_in_order() {
        let ids = Arc::new(Mutex::new(Vec::new()));
        let mut copperlists = CopperListsManager::<Msgs, 5>::new(Some(Box::new(RecordingWriter {
            ids: ids.clone(),
        })))
        .unwrap();

        for expected_id in 0..4 {
            let culist = copperlists.create().unwrap();
            assert_eq!(culist.id, expected_id);
            culist.change_state(CopperListState::Processing);
            copperlists.end_of_processing(expected_id).unwrap();
        }

        copperlists.finish_pending().unwrap();
        assert_eq!(copperlists.available_copper_lists().unwrap(), 5);
        assert_eq!(*ids.lock().unwrap(), vec![0, 1, 2, 3]);
        assert_eq!(copperlists.dropped_copperlists_total(), 0);
    }

    #[cfg(all(feature = "std", feature = "async-cl-io"))]
    #[test]
    fn test_async_handoff_drops_without_exhausting_execution_slot() {
        let ids = Arc::new(Mutex::new(Vec::new()));
        let (started_tx, started_rx) = sync_channel(1);
        let (release_tx, release_rx) = sync_channel(1);
        let mut copperlists = CopperListsManager::<Msgs, 2>::new(Some(Box::new(BlockingWriter {
            ids: ids.clone(),
            started: started_tx,
            release: Arc::new(Mutex::new(release_rx)),
        })))
        .unwrap();

        let first = copperlists.create().unwrap();
        first.change_state(CopperListState::Processing);
        copperlists.end_of_processing(0).unwrap();
        started_rx
            .recv_timeout(std::time::Duration::from_secs(1))
            .unwrap();

        let second = copperlists.create().unwrap();
        second.change_state(CopperListState::Processing);
        copperlists.end_of_processing(1).unwrap();

        assert_eq!(copperlists.dropped_copperlists_total(), 1);
        assert_eq!(copperlists.available_copper_lists().unwrap(), 1);
        assert_eq!(*ids.lock().unwrap(), vec![0]);

        release_tx.send(()).unwrap();
        copperlists.finish_pending().unwrap();
        assert_eq!(copperlists.available_copper_lists().unwrap(), 2);
    }

    #[cfg(all(feature = "std", feature = "async-cl-io"))]
    #[test]
    fn test_async_slot_handoff_returns_dropped_copperlist_to_caller() {
        let ids = Arc::new(Mutex::new(Vec::new()));
        let (started_tx, started_rx) = sync_channel(1);
        let (release_tx, release_rx) = sync_channel(1);
        let mut copperlists = CopperListsManager::<Msgs, 2>::new(Some(Box::new(BlockingWriter {
            ids: ids.clone(),
            started: started_tx,
            release: Arc::new(Mutex::new(release_rx)),
        })))
        .unwrap();

        let mut first = copperlists.acquire_iteration_slot().unwrap();
        first.reset(0);
        first.change_state(CopperListState::Processing);
        assert!(matches!(
            copperlists.submit_slot(first).unwrap(),
            OwnedCopperListSubmission::Pending
        ));
        started_rx
            .recv_timeout(std::time::Duration::from_secs(1))
            .unwrap();

        let mut second = copperlists.acquire_iteration_slot().unwrap();
        second.reset(1);
        second.change_state(CopperListState::Processing);
        let recycled = match copperlists.submit_slot(second).unwrap() {
            OwnedCopperListSubmission::Recycled(culist) => culist,
            OwnedCopperListSubmission::Pending => panic!("saturated handoff accepted CopperList"),
        };

        assert_eq!(recycled.id, 1);
        assert_eq!(recycled.get_state(), CopperListState::Free);
        assert_eq!(copperlists.dropped_copperlists_total(), 1);
        assert_eq!(*ids.lock().unwrap(), vec![0]);

        release_tx.send(()).unwrap();
        let completed = copperlists.finish_pending_slots().unwrap();
        assert_eq!(completed.len(), 1);
        assert_eq!(completed[0].id, 0);
    }

    #[cfg(all(feature = "std", feature = "async-cl-io"))]
    #[test]
    fn test_async_output_requires_a_spare_execution_slot() {
        let error =
            match CopperListsManager::<Msgs, 1>::new(Some(Box::new(RecordingWriter::default()))) {
                Ok(_) => panic!("async output unexpectedly accepted a single CopperList slot"),
                Err(error) => error,
            };

        assert!(error.to_string().contains("require 2 CopperLists"));
    }

    #[cfg(all(feature = "std", feature = "async-cl-io"))]
    #[test]
    fn test_async_create_reinitializes_reclaimed_slot_state_but_preserves_payload_storage() {
        let mut copperlists = CopperListsManager::<IntMsgs, 1>::new(None).unwrap();

        {
            let culist = copperlists.create().unwrap();
            assert_eq!(culist.id, 0);
            assert_eq!(culist.get_state(), CopperListState::Initialized);
            culist.msgs.0 = 41;
            culist.change_state(CopperListState::Processing);
        }

        copperlists.end_of_processing(0).unwrap();
        assert_eq!(copperlists.available_copper_lists().unwrap(), 1);

        let reused = copperlists.create().unwrap();
        assert_eq!(reused.id, 1);
        assert_eq!(reused.get_state(), CopperListState::Initialized);
        assert_eq!(reused.msgs.0, 41);
    }

    #[cfg(all(feature = "std", feature = "async-cl-io", debug_assertions))]
    #[test]
    #[should_panic(expected = "async end_of_processing expected CopperList #0 to be Processing")]
    fn test_async_end_of_processing_wrong_state_panics_in_debug() {
        let mut copperlists = CopperListsManager::<IntMsgs, 1>::new(None).unwrap();

        let culist = copperlists.create().unwrap();
        assert_eq!(culist.id, 0);
        assert_eq!(culist.get_state(), CopperListState::Initialized);

        let _ = copperlists.end_of_processing(0);
    }

    #[test]
    fn test_runtime_task_input_order() {
        let mut config = CuConfig::default();
        let graph = config.get_graph_mut(None).unwrap();
        let src1_id = graph.add_node(Node::new("a", "Source1")).unwrap();
        let src2_id = graph.add_node(Node::new("b", "Source2")).unwrap();
        let sink_id = graph.add_node(Node::new("c", "Sink")).unwrap();

        assert_eq!(src1_id, 0);
        assert_eq!(src2_id, 1);

        // note that the source2 connection is before the source1
        let src1_type = "src1_type";
        let src2_type = "src2_type";
        graph.connect(src2_id, sink_id, src2_type).unwrap();
        graph.connect(src1_id, sink_id, src1_type).unwrap();

        let src1_edge_id = *graph.get_src_edges(src1_id).unwrap().first().unwrap();
        let src2_edge_id = *graph.get_src_edges(src2_id).unwrap().first().unwrap();
        // the edge id depends on the order the connection is created, not
        // on the node id, and that is what determines the input order
        assert_eq!(src1_edge_id, 1);
        assert_eq!(src2_edge_id, 0);

        let runtime = compute_runtime_plan(graph).unwrap();
        let sink_step = runtime
            .steps
            .iter()
            .find_map(|step| match step {
                CuExecutionUnit::Step(step) if step.node_id == sink_id => Some(step),
                _ => None,
            })
            .unwrap();

        // since the src2 connection was added before src1 connection, the src2 type should be
        // first
        assert_eq!(sink_step.input_msg_indices_types[0].msg_type, src2_type);
        assert_eq!(sink_step.input_msg_indices_types[1].msg_type, src1_type);
    }

    #[test]
    fn test_runtime_output_ports_unique_ordered() {
        let mut config = CuConfig::default();
        let graph = config.get_graph_mut(None).unwrap();
        let src_id = graph.add_node(Node::new("src", "Source")).unwrap();
        let dst_a_id = graph.add_node(Node::new("dst_a", "SinkA")).unwrap();
        let dst_b_id = graph.add_node(Node::new("dst_b", "SinkB")).unwrap();
        let dst_a2_id = graph.add_node(Node::new("dst_a2", "SinkA2")).unwrap();
        let dst_c_id = graph.add_node(Node::new("dst_c", "SinkC")).unwrap();

        graph.connect(src_id, dst_a_id, "msg::A").unwrap();
        graph.connect(src_id, dst_b_id, "msg::B").unwrap();
        graph.connect(src_id, dst_a2_id, "msg::A").unwrap();
        graph.connect(src_id, dst_c_id, "msg::C").unwrap();

        let runtime = compute_runtime_plan(graph).unwrap();
        let src_step = runtime
            .steps
            .iter()
            .find_map(|step| match step {
                CuExecutionUnit::Step(step) if step.node_id == src_id => Some(step),
                _ => None,
            })
            .unwrap();

        let output_pack = src_step.output_msg_pack.as_ref().unwrap();
        assert_eq!(output_pack.msg_types, vec!["msg::A", "msg::B", "msg::C"]);

        let dst_a_step = runtime
            .steps
            .iter()
            .find_map(|step| match step {
                CuExecutionUnit::Step(step) if step.node_id == dst_a_id => Some(step),
                _ => None,
            })
            .unwrap();
        let dst_b_step = runtime
            .steps
            .iter()
            .find_map(|step| match step {
                CuExecutionUnit::Step(step) if step.node_id == dst_b_id => Some(step),
                _ => None,
            })
            .unwrap();
        let dst_a2_step = runtime
            .steps
            .iter()
            .find_map(|step| match step {
                CuExecutionUnit::Step(step) if step.node_id == dst_a2_id => Some(step),
                _ => None,
            })
            .unwrap();
        let dst_c_step = runtime
            .steps
            .iter()
            .find_map(|step| match step {
                CuExecutionUnit::Step(step) if step.node_id == dst_c_id => Some(step),
                _ => None,
            })
            .unwrap();

        assert_eq!(dst_a_step.input_msg_indices_types[0].src_port, 0);
        assert_eq!(dst_b_step.input_msg_indices_types[0].src_port, 1);
        assert_eq!(dst_a2_step.input_msg_indices_types[0].src_port, 0);
        assert_eq!(dst_c_step.input_msg_indices_types[0].src_port, 2);
    }

    #[test]
    fn test_runtime_plan_distinguishes_channel_distinct_outputs() {
        let mut config = CuConfig::default();
        let graph = config.get_graph_mut(None).unwrap();
        let src_id = graph.add_node(Node::new("cam", "Cam")).unwrap();
        let sink_id = graph.add_node(Node::new("sink", "Sink")).unwrap();

        // Two outputs sharing the same message type, distinguished only by
        // their bridge channel (e.g. a stereo camera publishing `Image` on
        // `left` and `right`). Regression test for #791.
        graph
            .connect_ext(
                src_id,
                sink_id,
                "msg::Image",
                None,
                Some("left".to_string()),
                None,
            )
            .unwrap();
        graph
            .connect_ext(
                src_id,
                sink_id,
                "msg::Image",
                None,
                Some("right".to_string()),
                None,
            )
            .unwrap();

        let runtime = compute_runtime_plan(graph).unwrap();

        let src_step = runtime
            .steps
            .iter()
            .find_map(|step| match step {
                CuExecutionUnit::Step(step) if step.node_id == src_id => Some(step),
                _ => None,
            })
            .unwrap();
        let output_pack = src_step.output_msg_pack.as_ref().unwrap();
        assert_eq!(output_pack.msg_types, vec!["msg::Image", "msg::Image"]);
        assert_eq!(
            output_pack.src_channels,
            vec![Some("left".to_string()), Some("right".to_string())]
        );

        let sink_step = runtime
            .steps
            .iter()
            .find_map(|step| match step {
                CuExecutionUnit::Step(step) if step.node_id == sink_id => Some(step),
                _ => None,
            })
            .unwrap();

        assert_eq!(sink_step.input_msg_indices_types.len(), 2);
        let ports: Vec<usize> = sink_step
            .input_msg_indices_types
            .iter()
            .map(|input| input.src_port)
            .collect();
        assert_eq!(ports, vec![0, 1]);
    }

    #[test]
    fn test_runtime_output_ports_fanout_single() {
        let mut config = CuConfig::default();
        let graph = config.get_graph_mut(None).unwrap();
        let src_id = graph.add_node(Node::new("src", "Source")).unwrap();
        let dst_a_id = graph.add_node(Node::new("dst_a", "SinkA")).unwrap();
        let dst_b_id = graph.add_node(Node::new("dst_b", "SinkB")).unwrap();

        graph.connect(src_id, dst_a_id, "i32").unwrap();
        graph.connect(src_id, dst_b_id, "i32").unwrap();

        let runtime = compute_runtime_plan(graph).unwrap();
        let src_step = runtime
            .steps
            .iter()
            .find_map(|step| match step {
                CuExecutionUnit::Step(step) if step.node_id == src_id => Some(step),
                _ => None,
            })
            .unwrap();

        let output_pack = src_step.output_msg_pack.as_ref().unwrap();
        assert_eq!(output_pack.msg_types, vec!["i32"]);
    }

    #[test]
    fn test_runtime_output_ports_include_nc_outputs() {
        let mut config = CuConfig::default();
        let graph = config.get_graph_mut(None).unwrap();
        let src_id = graph.add_node(Node::new("src", "Source")).unwrap();
        let dst_id = graph.add_node(Node::new("dst", "Sink")).unwrap();
        graph.connect(src_id, dst_id, "msg::A").unwrap();
        graph
            .get_node_mut(src_id)
            .expect("missing source node")
            .add_nc_output("msg::B", usize::MAX);

        let runtime = compute_runtime_plan(graph).unwrap();
        let src_step = runtime
            .steps
            .iter()
            .find_map(|step| match step {
                CuExecutionUnit::Step(step) if step.node_id == src_id => Some(step),
                _ => None,
            })
            .unwrap();
        let dst_step = runtime
            .steps
            .iter()
            .find_map(|step| match step {
                CuExecutionUnit::Step(step) if step.node_id == dst_id => Some(step),
                _ => None,
            })
            .unwrap();

        let output_pack = src_step.output_msg_pack.as_ref().unwrap();
        assert_eq!(output_pack.msg_types, vec!["msg::A", "msg::B"]);
        assert_eq!(dst_step.input_msg_indices_types[0].src_port, 0);
    }

    #[test]
    fn test_runtime_plan_infers_regular_task_when_outputs_are_nc_only() {
        let txt = r#"(
            tasks: [
                (id: "src", type: "a"),
                (id: "regular", type: "b"),
            ],
            cnx: [
                (src: "src", dst: "regular", msg: "msg::A"),
                (src: "regular", dst: "__nc__", msg: "msg::B"),
            ]
        )"#;
        let config = CuConfig::deserialize_ron(txt).unwrap();
        let graph = config.get_graph(None).unwrap();
        let regular_id = graph.get_node_id_by_name("regular").unwrap();

        let runtime = compute_runtime_plan(graph).unwrap();
        let regular_step = runtime
            .steps
            .iter()
            .find_map(|step| match step {
                CuExecutionUnit::Step(step) if step.node_id == regular_id => Some(step),
                _ => None,
            })
            .unwrap();

        assert_eq!(regular_step.task_type, CuTaskType::Regular);
        assert_eq!(
            regular_step.output_msg_pack.as_ref().unwrap().msg_types,
            vec!["msg::B"]
        );
    }

    #[test]
    fn test_runtime_output_ports_respect_connection_order_with_nc() {
        let txt = r#"(
            tasks: [(id: "src", type: "a"), (id: "sink", type: "b")],
            cnx: [
                (src: "src", dst: "__nc__", msg: "msg::A"),
                (src: "src", dst: "sink", msg: "msg::B"),
            ]
        )"#;
        let config = CuConfig::deserialize_ron(txt).unwrap();
        let graph = config.get_graph(None).unwrap();
        let src_id = graph.get_node_id_by_name("src").unwrap();
        let dst_id = graph.get_node_id_by_name("sink").unwrap();

        let runtime = compute_runtime_plan(graph).unwrap();
        let src_step = runtime
            .steps
            .iter()
            .find_map(|step| match step {
                CuExecutionUnit::Step(step) if step.node_id == src_id => Some(step),
                _ => None,
            })
            .unwrap();
        let dst_step = runtime
            .steps
            .iter()
            .find_map(|step| match step {
                CuExecutionUnit::Step(step) if step.node_id == dst_id => Some(step),
                _ => None,
            })
            .unwrap();

        let output_pack = src_step.output_msg_pack.as_ref().unwrap();
        assert_eq!(output_pack.msg_types, vec!["msg::A", "msg::B"]);
        assert_eq!(dst_step.input_msg_indices_types[0].src_port, 1);
    }

    #[cfg(feature = "std")]
    #[test]
    fn test_runtime_output_ports_respect_connection_order_with_nc_from_file() {
        let txt = r#"(
            tasks: [(id: "src", type: "a"), (id: "sink", type: "b")],
            cnx: [
                (src: "src", dst: "__nc__", msg: "msg::A"),
                (src: "src", dst: "sink", msg: "msg::B"),
            ]
        )"#;
        let tmp = tempfile::NamedTempFile::new().unwrap();
        std::fs::write(tmp.path(), txt).unwrap();
        let config = crate::config::read_configuration(tmp.path().to_str().unwrap()).unwrap();
        let graph = config.get_graph(None).unwrap();
        let src_id = graph.get_node_id_by_name("src").unwrap();
        let dst_id = graph.get_node_id_by_name("sink").unwrap();

        let runtime = compute_runtime_plan(graph).unwrap();
        let src_step = runtime
            .steps
            .iter()
            .find_map(|step| match step {
                CuExecutionUnit::Step(step) if step.node_id == src_id => Some(step),
                _ => None,
            })
            .unwrap();
        let dst_step = runtime
            .steps
            .iter()
            .find_map(|step| match step {
                CuExecutionUnit::Step(step) if step.node_id == dst_id => Some(step),
                _ => None,
            })
            .unwrap();

        let output_pack = src_step.output_msg_pack.as_ref().unwrap();
        assert_eq!(output_pack.msg_types, vec!["msg::A", "msg::B"]);
        assert_eq!(dst_step.input_msg_indices_types[0].src_port, 1);
    }

    #[test]
    fn test_runtime_output_ports_respect_connection_order_with_nc_primitives() {
        let txt = r#"(
            tasks: [(id: "src", type: "a"), (id: "sink", type: "b")],
            cnx: [
                (src: "src", dst: "__nc__", msg: "i32"),
                (src: "src", dst: "sink", msg: "bool"),
            ]
        )"#;
        let config = CuConfig::deserialize_ron(txt).unwrap();
        let graph = config.get_graph(None).unwrap();
        let src_id = graph.get_node_id_by_name("src").unwrap();
        let dst_id = graph.get_node_id_by_name("sink").unwrap();

        let runtime = compute_runtime_plan(graph).unwrap();
        let src_step = runtime
            .steps
            .iter()
            .find_map(|step| match step {
                CuExecutionUnit::Step(step) if step.node_id == src_id => Some(step),
                _ => None,
            })
            .unwrap();
        let dst_step = runtime
            .steps
            .iter()
            .find_map(|step| match step {
                CuExecutionUnit::Step(step) if step.node_id == dst_id => Some(step),
                _ => None,
            })
            .unwrap();

        let output_pack = src_step.output_msg_pack.as_ref().unwrap();
        assert_eq!(output_pack.msg_types, vec!["i32", "bool"]);
        assert_eq!(dst_step.input_msg_indices_types[0].src_port, 1);
    }

    #[test]
    fn test_runtime_plan_diamond_case1() {
        // more complex topology that tripped the scheduler
        let mut config = CuConfig::default();
        let graph = config.get_graph_mut(None).unwrap();
        let cam0_id = graph
            .add_node(Node::new("cam0", "tasks::IntegerSrcTask"))
            .unwrap();
        let inf0_id = graph
            .add_node(Node::new("inf0", "tasks::Integer2FloatTask"))
            .unwrap();
        let broadcast_id = graph
            .add_node(Node::new("broadcast", "tasks::MergingSinkTask"))
            .unwrap();

        // case 1 order
        graph.connect(cam0_id, broadcast_id, "i32").unwrap();
        graph.connect(cam0_id, inf0_id, "i32").unwrap();
        graph.connect(inf0_id, broadcast_id, "f32").unwrap();

        let edge_cam0_to_broadcast = *graph.get_src_edges(cam0_id).unwrap().first().unwrap();
        let edge_cam0_to_inf0 = graph.get_src_edges(cam0_id).unwrap()[1];

        assert_eq!(edge_cam0_to_inf0, 0);
        assert_eq!(edge_cam0_to_broadcast, 1);

        let runtime = compute_runtime_plan(graph).unwrap();
        let broadcast_step = runtime
            .steps
            .iter()
            .find_map(|step| match step {
                CuExecutionUnit::Step(step) if step.node_id == broadcast_id => Some(step),
                _ => None,
            })
            .unwrap();

        assert_eq!(broadcast_step.input_msg_indices_types[0].msg_type, "i32");
        assert_eq!(broadcast_step.input_msg_indices_types[1].msg_type, "f32");
    }

    #[test]
    fn test_runtime_plan_diamond_case2() {
        // more complex topology that tripped the scheduler variation 2
        let mut config = CuConfig::default();
        let graph = config.get_graph_mut(None).unwrap();
        let cam0_id = graph
            .add_node(Node::new("cam0", "tasks::IntegerSrcTask"))
            .unwrap();
        let inf0_id = graph
            .add_node(Node::new("inf0", "tasks::Integer2FloatTask"))
            .unwrap();
        let broadcast_id = graph
            .add_node(Node::new("broadcast", "tasks::MergingSinkTask"))
            .unwrap();

        // case 2 order
        graph.connect(cam0_id, inf0_id, "i32").unwrap();
        graph.connect(cam0_id, broadcast_id, "i32").unwrap();
        graph.connect(inf0_id, broadcast_id, "f32").unwrap();

        let edge_cam0_to_inf0 = *graph.get_src_edges(cam0_id).unwrap().first().unwrap();
        let edge_cam0_to_broadcast = graph.get_src_edges(cam0_id).unwrap()[1];

        assert_eq!(edge_cam0_to_broadcast, 0);
        assert_eq!(edge_cam0_to_inf0, 1);

        let runtime = compute_runtime_plan(graph).unwrap();
        let broadcast_step = runtime
            .steps
            .iter()
            .find_map(|step| match step {
                CuExecutionUnit::Step(step) if step.node_id == broadcast_id => Some(step),
                _ => None,
            })
            .unwrap();

        assert_eq!(broadcast_step.input_msg_indices_types[0].msg_type, "i32");
        assert_eq!(broadcast_step.input_msg_indices_types[1].msg_type, "f32");
    }

    // --- anytime plan expansion ---

    use crate::config::AnytimeConfig;

    fn anytime_node(id: &str, max_refines: Option<u32>) -> Node {
        let mut node = Node::new(id, "tasks::AnytimeTask");
        node.set_anytime(Some(AnytimeConfig {
            max_refines,
            ..Default::default()
        }));
        node
    }

    /// Renders the plan as `(node_id, phase)` pairs for compact assertions.
    fn plan_shape(plan: &CuExecutionLoop) -> Vec<(NodeId, CuStepPhase)> {
        plan.steps
            .iter()
            .map(|unit| match unit {
                CuExecutionUnit::Step(step) => (step.node_id, step.phase),
                CuExecutionUnit::Loop(_) => panic!("no loops expected"),
            })
            .collect()
    }

    /// A manual step, bypassing the planner heuristic so gap placement is
    /// deterministic: `inputs`/`output` are copperlist indices.
    fn manual_step(node: Node, node_id: NodeId, inputs: &[u32], output: u32) -> CuExecutionUnit {
        CuExecutionUnit::Step(Box::new(CuExecutionStep {
            node_id,
            node,
            task_type: CuTaskType::Regular,
            phase: CuStepPhase::default(),
            input_msg_indices_types: inputs
                .iter()
                .map(|&culist_index| CuInputMsg {
                    culist_index,
                    msg_type: "msg::A".to_string(),
                    src_port: 0,
                    edge_id: 0,
                    connection_order: 0,
                    delivery: Default::default(),
                })
                .collect(),
            output_msg_pack: Some(CuOutputPack {
                culist_index: output,
                msg_types: vec!["msg::A".to_string()],
                src_channels: vec![None],
            }),
        }))
    }

    #[test]
    fn test_anytime_expansion_contiguous_without_gap() {
        // src -> any -> sink through the real planner: no independent steps
        // between the node and its consumer, so every refine sits before it.
        let mut config = CuConfig::default();
        let graph = config.get_graph_mut(None).unwrap();
        let src_id = graph.add_node(Node::new("src", "tasks::Src")).unwrap();
        let any_id = graph.add_node(anytime_node("any", Some(3))).unwrap();
        let sink_id = graph.add_node(Node::new("sink", "tasks::Sink")).unwrap();
        graph.connect(src_id, any_id, "msg::A").unwrap();
        graph.connect(any_id, sink_id, "msg::B").unwrap();

        let mut plan = compute_runtime_plan(graph).unwrap();
        expand_anytime_steps(&mut plan).unwrap();

        assert_eq!(
            plan_shape(&plan),
            vec![
                (src_id, CuStepPhase::Whole),
                (any_id, CuStepPhase::AnytimeBase),
                (any_id, CuStepPhase::AnytimeRefine),
                (any_id, CuStepPhase::AnytimeRefine),
                (any_id, CuStepPhase::AnytimeRefine),
                (sink_id, CuStepPhase::Whole),
            ]
        );

        // Refine steps read no input and write the base step's output slot.
        let (base_pack, refine_steps): (Option<CuOutputPack>, Vec<&CuExecutionStep>) = {
            let mut base_pack = None;
            let mut refines = Vec::new();
            for unit in &plan.steps {
                if let CuExecutionUnit::Step(step) = unit {
                    match step.phase {
                        CuStepPhase::AnytimeBase => base_pack = step.output_msg_pack.clone(),
                        CuStepPhase::AnytimeRefine => refines.push(step.as_ref()),
                        CuStepPhase::Whole => {}
                    }
                }
            }
            (base_pack, refines)
        };
        let base_pack = base_pack.unwrap();
        for refine in refine_steps {
            assert!(refine.input_msg_indices_types.is_empty());
            let pack = refine.output_msg_pack.as_ref().unwrap();
            assert_eq!(pack.culist_index, base_pack.culist_index);
        }
    }

    #[test]
    fn test_anytime_expansion_interleaves_with_gap_steps() {
        // Manual plan: [any(base at 1), gapA, gapB, consumer], R = 4.
        // Expected: base, r, gapA, r, gapB, r, r, consumer.
        let mut plan = CuExecutionLoop {
            steps: vec![
                manual_step(anytime_node("any", Some(4)), 0, &[], 0),
                manual_step(Node::new("gap_a", "t"), 1, &[], 1),
                manual_step(Node::new("gap_b", "t"), 2, &[], 2),
                manual_step(Node::new("consumer", "t"), 3, &[0], 3),
            ],
            loop_count: None,
        };
        expand_anytime_steps(&mut plan).unwrap();
        assert_eq!(
            plan_shape(&plan),
            vec![
                (0, CuStepPhase::AnytimeBase),
                (0, CuStepPhase::AnytimeRefine),
                (1, CuStepPhase::Whole),
                (0, CuStepPhase::AnytimeRefine),
                (2, CuStepPhase::Whole),
                (0, CuStepPhase::AnytimeRefine),
                (0, CuStepPhase::AnytimeRefine),
                (3, CuStepPhase::Whole),
            ]
        );
    }

    #[test]
    fn test_anytime_expansion_fewer_refines_than_gaps() {
        // R = 2 with two gap steps: later gap steps get no quantum after them.
        let mut plan = CuExecutionLoop {
            steps: vec![
                manual_step(anytime_node("any", Some(2)), 0, &[], 0),
                manual_step(Node::new("gap_a", "t"), 1, &[], 1),
                manual_step(Node::new("gap_b", "t"), 2, &[], 2),
                manual_step(Node::new("consumer", "t"), 3, &[0], 3),
            ],
            loop_count: None,
        };
        expand_anytime_steps(&mut plan).unwrap();
        assert_eq!(
            plan_shape(&plan),
            vec![
                (0, CuStepPhase::AnytimeBase),
                (0, CuStepPhase::AnytimeRefine),
                (1, CuStepPhase::Whole),
                (0, CuStepPhase::AnytimeRefine),
                (2, CuStepPhase::Whole),
                (3, CuStepPhase::Whole),
            ]
        );
    }

    #[test]
    fn test_anytime_expansion_without_consumer() {
        // No step consumes the node's output: refines sit right after the base.
        let mut plan = CuExecutionLoop {
            steps: vec![
                manual_step(anytime_node("any", Some(2)), 0, &[], 0),
                manual_step(Node::new("other", "t"), 1, &[], 1),
            ],
            loop_count: None,
        };
        expand_anytime_steps(&mut plan).unwrap();
        assert_eq!(
            plan_shape(&plan),
            vec![
                (0, CuStepPhase::AnytimeBase),
                (0, CuStepPhase::AnytimeRefine),
                (0, CuStepPhase::AnytimeRefine),
                (1, CuStepPhase::Whole),
            ]
        );
    }

    #[test]
    fn test_anytime_expansion_two_nodes_interleave() {
        // Two anytime nodes: each expands independently; the second node's base
        // and quanta land in the first node's gap and vice versa.
        let mut plan = CuExecutionLoop {
            steps: vec![
                manual_step(anytime_node("any_a", Some(2)), 0, &[], 0),
                manual_step(anytime_node("any_b", Some(2)), 1, &[], 1),
                manual_step(Node::new("consumer", "t"), 2, &[0, 1], 2),
            ],
            loop_count: None,
        };
        expand_anytime_steps(&mut plan).unwrap();
        // A expands first: base_a, r_a, [b], r_a, consumer. B then expands in
        // place, treating A's second quantum as its gap step.
        assert_eq!(
            plan_shape(&plan),
            vec![
                (0, CuStepPhase::AnytimeBase),
                (0, CuStepPhase::AnytimeRefine),
                (1, CuStepPhase::AnytimeBase),
                (1, CuStepPhase::AnytimeRefine),
                (0, CuStepPhase::AnytimeRefine),
                (1, CuStepPhase::AnytimeRefine),
                (2, CuStepPhase::Whole),
            ]
        );
    }

    #[test]
    fn test_anytime_expansion_requires_max_refines() {
        let mut plan = CuExecutionLoop {
            steps: vec![
                manual_step(anytime_node("any", None), 0, &[], 0),
                manual_step(Node::new("consumer", "t"), 1, &[0], 1),
            ],
            loop_count: None,
        };
        let err = expand_anytime_steps(&mut plan).unwrap_err();
        assert!(err.to_string().contains("needs anytime.max_refines"));
    }
}
