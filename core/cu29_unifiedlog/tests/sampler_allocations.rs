//! Measure both sides of the mmap sampler across real sampling intervals.
#![cfg(all(feature = "mmap-writeback-stats", target_os = "linux"))]
use cu29_unifiedlog::{CapacityPolicy, UnifiedLogWrite, UnifiedLogger, UnifiedLoggerBuilder};
use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
use std::time::{Duration, Instant};

struct Counter;
static ALLOCATIONS: AtomicUsize = AtomicUsize::new(0);

#[global_allocator]
static ALLOCATOR: Counter = Counter;

// SAFETY: allocation and deallocation use the same unmodified System layout.
unsafe impl GlobalAlloc for Counter {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        ALLOCATIONS.fetch_add(1, Relaxed);
        unsafe { System.alloc(layout) }
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }
}

// Keep this test in its own binary so other tests cannot touch the counter.
#[test]
fn scans_and_section_acquisitions_use_no_heap_after_startup() {
    use cu29_traits::UnifiedLogType;
    let dir = tempfile::tempdir().unwrap();
    let UnifiedLogger::Write(mut logger) = UnifiedLoggerBuilder::new()
        .file_base_name(&dir.path().join("alloc.copper"))
        .preallocated_size(8192)
        .capacity(64 * 8192, CapacityPolicy::Grow)
        .write(true)
        .create(true)
        .build()
        .unwrap()
    else {
        unreachable!()
    };
    let (clock, mock) = cu29_clock::RobotClock::mock();
    let monitor = logger.monitor_io(&clock, &Default::default()).unwrap();
    let deadline = Instant::now() + Duration::from_secs(10);
    let sample = || loop {
        if let Some(sample) = monitor.latest() {
            break sample;
        }
        assert!(Instant::now() < deadline);
        std::thread::sleep(Duration::from_millis(10));
    };
    let first = sample();
    assert_eq!(first.sustained_write_bytes_per_second, None);
    let before = ALLOCATIONS.load(Relaxed);
    for _ in 0..64 {
        let mut section = logger
            .add_section(UnifiedLogType::CopperList, 2048)
            .unwrap();
        logger.try_flush_section(&mut section).unwrap();
    }
    std::thread::sleep(Duration::from_millis(150));
    assert_eq!(sample().time, first.time);
    mock.increment(cu29_clock::CuDuration::from_secs(1));
    while sample().time != clock.now() {
        assert!(Instant::now() < deadline);
        std::thread::sleep(Duration::from_millis(10));
    }
    assert_eq!(ALLOCATIONS.load(Relaxed) - before, 0);
}
