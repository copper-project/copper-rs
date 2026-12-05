//! Per-logger accepted payload counters and Linux page-cache estimates.
use cu29_clock::CuTime;
#[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
use cu29_clock::RobotClock;
use cu29_traits::UnifiedLogType;
#[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
use std::sync::atomic::{
    AtomicU64,
    Ordering::{Acquire, Relaxed},
};
use std::sync::{Arc, Mutex};

pub const LOG_TYPES: [UnifiedLogType; 9] = {
    use UnifiedLogType::*;
    [
        Empty,
        StructuredLogLine,
        CopperList,
        FrozenTasks,
        LastEntry,
        RuntimeLifecycle,
        StreamContinuity,
        ApplicationMetadata,
        ValueDecodeCatalog,
    ]
};

#[derive(Clone, Copy, Default, Debug)]
pub struct LogTypeStats {
    pub records: u64,
    pub bytes: u64,
    pub bytes_per_second: u64,
}
#[derive(Clone, Copy, Debug)]
pub struct PageCacheStats {
    pub dirty_bytes: u64,
    pub writeback_bytes: u64,
}

/// Known properties of the log's backing storage. By default all properties are unknown.
#[non_exhaustive]
#[derive(Clone, Copy, Debug, Default)]
pub struct StorageProfile {
    /// Configured sustained sequential write rate for the local log volume, in bytes per second.
    pub sustained_write_bytes_per_second: Option<core::num::NonZeroU64>,
}

#[non_exhaustive]
#[derive(Clone, Debug)]
pub struct LogIoSample {
    /// Execution time on the clock supplied to the logger monitor.
    pub time: CuTime,
    /// Estimated milliseconds to drain queued local records and outstanding slab writes.
    pub estimated_drain_ms: Option<u64>,
    pub by_type: [LogTypeStats; LOG_TYPES.len()],
    /// Both counts come from the same completed page-cache scan.
    pub page_cache: Option<PageCacheStats>,
    /// Percentage of elapsed wall time the backing device spent doing I/O from all sources.
    pub device_busy_percent: Option<u8>,
    /// Completed writes across the backing block device per second of robot time.
    pub device_write_bytes_per_second: Option<u64>,
    /// Configured sustained sequential write rate for the local log volume.
    pub sustained_write_bytes_per_second: Option<core::num::NonZeroU64>,
}

#[derive(Debug, Default)]
pub(crate) struct SampleSlot {
    pub sample: Option<LogIoSample>,
    #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
    pub storage: StorageProfile,
    #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
    pub clock: Option<RobotClock>,
    #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
    pub generation: u64,
}

#[derive(Debug, Clone)]
pub struct LogIoMonitor {
    pub(crate) latest: Arc<Mutex<SampleSlot>>,
    #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
    pub(crate) pressure: Arc<Pressure>,
    #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
    pub(crate) counts: Arc<[[AtomicU64; 2]; LOG_TYPES.len()]>,
}

#[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
#[derive(Debug, Default)]
pub(crate) struct Pressure {
    pub lag_ms: AtomicU64,
    pub submitted: AtomicU64,
    /// Encoded byte position across all streams captured before the last completed slab checkpoint.
    pub drained: AtomicU64,
    pub rate: AtomicU64,
    pub record_bytes: AtomicU64,
    pub service_ns: AtomicU64,
}
impl LogIoMonitor {
    #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
    /// Configure background durability checkpoints and initialize the local output queue count.
    pub fn set_shedding_lag_target_ms(&self, ms: u32) {
        self.pressure.submitted.store(
            self.counts[UnifiedLogType::CopperList as usize][0].load(Relaxed),
            Relaxed,
        );
        self.pressure.lag_ms.store(u64::from(ms), Relaxed);
    }

    #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
    /// Account for a retained CopperList handed to the local output worker.
    pub fn copperlist_submitted(&self) {
        self.pressure.submitted.fetch_add(1, Relaxed);
    }

    #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
    /// Update the cost of one queued record after the worker finishes writing it.
    pub fn record_output_service(&self, elapsed: std::time::Duration, encoded: u64) {
        self.pressure.record_bytes.store(encoded, Relaxed);
        self.pressure
            .service_ns
            .store(elapsed.as_nanos().min(u64::MAX as u128) as u64, Relaxed);
    }

    #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
    /// Fraction of ordinary records to shed given the remaining drain time budget.
    pub fn drop_target(&self) -> f64 {
        let Some((lag_ms, record_ms)) = self.drain_times_ms() else {
            return 0.0;
        };
        let target = self.pressure.lag_ms.load(Relaxed);
        admission_fraction(lag_ms, record_ms, target)
    }

    /// Estimated time from stopping production through syncing the retained local output.
    #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
    pub fn estimated_drain_ms(&self) -> Option<u64> {
        self.drain_times_ms().map(|(lag, _)| lag.ceil() as u64)
    }

    #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
    fn drain_times_ms(&self) -> Option<(f64, f64)> {
        if self.pressure.lag_ms.load(Relaxed) == 0 {
            return None;
        }
        let rate = core::num::NonZeroU64::new(self.pressure.rate.load(Acquire))?;
        let records = self.counts[UnifiedLogType::CopperList as usize][0].load(Relaxed);
        let bytes: u64 = self.counts.iter().map(|c| c[1].load(Relaxed)).sum();
        let queued = self
            .pressure
            .submitted
            .load(Relaxed)
            .saturating_sub(records) as f64;
        let ms_per_byte = 1000.0 / rate.get() as f64;
        let disk_ms = ms_per_byte * self.pressure.record_bytes.load(Relaxed) as f64;
        let worker_ms = self.pressure.service_ns.load(Relaxed) as f64 / 1e6;
        let unconfirmed_ms =
            ms_per_byte * bytes.saturating_sub(self.pressure.drained.load(Relaxed)) as f64;
        // Encoding and writeback overlap. Either stage can determine the drain time.
        let lag_ms = (unconfirmed_ms + queued * disk_ms).max(queued * worker_ms);
        Some((lag_ms, disk_ms.max(worker_ms)))
    }

    pub fn latest(&self) -> Option<LogIoSample> {
        let sample = self.latest.try_lock().ok()?.sample.clone();
        #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
        let sample = sample.map(|mut sample| {
            // The sampler can be blocked in fdatasync while the producer keeps submitting.
            sample.estimated_drain_ms = self.estimated_drain_ms();
            sample
        });
        sample
    }

    #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
    pub(crate) fn accepted(&self, kind: UnifiedLogType, bytes: u64) {
        let counters = &self.counts[kind as usize];
        counters[0].fetch_add(1, Relaxed);
        counters[1].fetch_add(bytes, Relaxed);
    }
}

#[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
fn admission_fraction(lag_ms: f64, record_ms: f64, target_ms: u64) -> f64 {
    // One oversized record can make progress when the pipeline is empty.
    let limit_ms = (target_ms as f64).max(record_ms);
    if lag_ms + record_ms <= limit_ms {
        return 0.0;
    }
    if record_ms == 0.0 {
        return 1.0;
    }
    ((lag_ms + record_ms - limit_ms) / record_ms).min(1.0)
}

#[cfg(all(test, feature = "mmap-writeback-stats", target_os = "linux"))]
#[test]
fn admission_accounts_for_pending_work_and_allows_one_oversized_record() {
    assert_eq!(admission_fraction(0.0, 500.0, 200), 0.0);
    assert_eq!(admission_fraction(200.0, 100.0, 200), 1.0);
    assert_eq!(admission_fraction(150.0, 100.0, 200), 0.5);
    assert_eq!(admission_fraction(100.0, 50.0, 200), 0.0);
}

#[cfg(all(test, feature = "mmap-writeback-stats", target_os = "linux"))]
#[test]
fn drain_estimate_follows_worker_queue_and_confirmed_slab_writes() {
    let io = LogIoMonitor {
        latest: Default::default(),
        pressure: Default::default(),
        counts: Default::default(),
    };
    io.set_shedding_lag_target_ms(200);
    assert_eq!(io.estimated_drain_ms(), None);
    io.pressure.rate.store(1_000_000, Relaxed);
    io.record_output_service(std::time::Duration::from_millis(10), 150_000);
    io.copperlist_submitted();
    io.accepted(UnifiedLogType::StructuredLogLine, 50_000);
    assert_eq!(io.estimated_drain_ms(), Some(200));
    assert_eq!(io.drop_target(), 1.0);
    io.accepted(UnifiedLogType::CopperList, 150_000);
    assert_eq!(io.estimated_drain_ms(), Some(200));
    io.pressure.drained.store(200_000, Relaxed);
    assert_eq!(io.estimated_drain_ms(), Some(0));
    assert_eq!(io.drop_target(), 0.0);
    io.record_output_service(std::time::Duration::from_millis(250), 150_000);
    io.copperlist_submitted();
    assert_eq!(io.estimated_drain_ms(), Some(250));
}
