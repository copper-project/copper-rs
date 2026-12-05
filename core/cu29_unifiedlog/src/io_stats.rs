//! Per-logger accepted payload counters and Linux page-cache estimates.
use cu29_clock::CuTime;
#[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
use cu29_clock::RobotClock;
use cu29_traits::UnifiedLogType;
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
    pub by_type: [LogTypeStats; LOG_TYPES.len()],
    /// Both counts come from the same completed page-cache scan.
    pub page_cache: Option<PageCacheStats>,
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
    pub(crate) counts: Arc<[[std::sync::atomic::AtomicU64; 2]; LOG_TYPES.len()]>,
}

impl LogIoMonitor {
    pub fn latest(&self) -> Option<LogIoSample> {
        self.latest.try_lock().ok()?.sample.clone()
    }

    #[cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
    pub(crate) fn accepted(&self, kind: UnifiedLogType, bytes: u64) {
        use std::sync::atomic::Ordering::Relaxed;
        let counters = &self.counts[kind as usize];
        counters[0].fetch_add(1, Relaxed);
        counters[1].fetch_add(bytes, Relaxed);
    }
}
