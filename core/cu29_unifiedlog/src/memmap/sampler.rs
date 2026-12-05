//! Slab registration and sampling use storage embedded in mappings and fixed windows.
use super::MappedFile;
use crate::io_stats::{LOG_TYPES, LogIoMonitor, LogIoSample, LogTypeStats, PageCacheStats};
use cu29_clock::{CuDuration, CuTime};
use heapless::Deque;
use linux_raw_sys::general::{__NR_cachestat, cachestat, cachestat_range};
use std::fs::File;
use std::io::{self, Write};
use std::os::fd::{AsRawFd, FromRawFd};
use std::os::unix::ffi::OsStrExt;
use std::os::unix::fs::MetadataExt;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::sync::atomic::{
    AtomicBool, AtomicPtr,
    Ordering::{AcqRel, Acquire, Relaxed, Release},
};
use std::time::{Duration, Instant};

const PERIOD: CuDuration = CuDuration::from_millis(100);
// Leave several checkpoints within the requested drain budget while batching slab syncs.
const MAX_CHECKPOINT_MS: u64 = 500;
const WINDOW: CuDuration = CuDuration::from_secs(5);
// One extra point on each side of the five-second window for timer jitter.
pub(super) const HISTORY: usize = (WINDOW.as_millis() / PERIOD.as_millis()) as usize + 2;

pub(super) fn record<T, const N: usize>(history: &mut Deque<(CuTime, T), N>, value: (CuTime, T)) {
    if history
        .back()
        .is_some_and(|(last, _)| value.0 - *last < PERIOD)
    {
        return;
    }
    if history.is_full() {
        history.pop_front();
    }
    let _ = history.push_back(value);
}

// One slow sync includes fixed latency. Estimate the rate for subsequent bytes
// from a five-checkpoint median. Adjacent slow syncs can belong to one stall.
fn update_drain_rate(recent: &mut [u64; 5], measured: u64) -> u64 {
    if recent[0] == 0 {
        recent.fill(measured);
    } else {
        recent.rotate_left(1);
        recent[4] = measured;
    }
    let mut sorted = *recent;
    sorted.sort_unstable();
    sorted[2]
}

pub(super) struct Sampler {
    pub stats: LogIoMonitor,
    registrations: Arc<Registrations>,
    growing: bool,
    pub(super) supports_checkpoints: bool,
}

impl Sampler {
    pub fn new(path: PathBuf, growing: bool) -> io::Result<Self> {
        let supports_checkpoints = growing
            && File::open(&path)
                .ok()
                .and_then(|file| pages(&file))
                .is_some();
        let stats = LogIoMonitor {
            latest: Default::default(),
            counts: Default::default(),
            pressure: Default::default(),
        };
        let worker = stats.clone();
        let registrations = Arc::new(Registrations::default());
        let active = registrations.clone();
        let mut device = super::device_stats::DeviceStats::open(&path);
        let prefix = path.with_extension("");

        std::thread::Builder::new()
            .name("cu-log-io".into())
            .spawn(move || {
                // SAFETY: sysconf takes a constant and has no pointer arguments.
                let page = unsafe { libc::sysconf(libc::_SC_PAGESIZE) };
                let extension = path.extension().and_then(|s| s.to_str()).unwrap_or("");
                let mut history = Deque::<_, HISTORY>::new();
                let mut drain_rate = None;
                let mut recent_rates = [0u64; 5];
                let mut last_sample: Option<(u64, CuTime)> = None;
                let mut last_poll = Instant::now();
                loop {
                    let lag_ms = worker.pressure.lag_ms.load(Relaxed);
                    let period = if lag_ms == 0 {
                        PERIOD
                    } else {
                        CuDuration::from_millis((lag_ms / 4).clamp(10, MAX_CHECKPOINT_MS))
                    };
                    std::thread::sleep(Duration::from(period).saturating_sub(last_poll.elapsed()));
                    last_poll = Instant::now();
                    if active.stop.load(Acquire) {
                        break;
                    }
                    let (generation, now, sustained_write_bytes_per_second) = {
                        let Ok(slot) = worker.latest.lock() else {
                            break;
                        };
                        let Some(clock) = &slot.clock else { continue };
                        (
                            slot.generation,
                            clock.now(),
                            slot.storage.sustained_write_bytes_per_second,
                        )
                    };
                    if last_sample.is_none_or(|(id, last)| id != generation || now < last) {
                        history.clear();
                        device.reset();
                        drain_rate = sustained_write_bytes_per_second.map(|r| r.get());
                        recent_rates.fill(drain_rate.unwrap_or(0));
                    } else if lag_ms == 0
                        && last_sample.is_some_and(|(_, last)| now - last < period)
                    {
                        continue;
                    }
                    last_sample = Some((generation, now));
                    let enabled = lag_ms > 0;
                    let total = std::array::from_fn::<_, { LOG_TYPES.len() }, _>(|i| {
                        worker.counts[i][1].load(Relaxed)
                    });
                    let (device_write_bytes_per_second, device_busy_percent) =
                        device.sample(now, last_poll);
                    let checkpoint = Instant::now();
                    let pages = (growing && page > 0)
                        .then(|| scan(&prefix, extension, &active.pending, enabled))
                        .flatten();
                    let sync_time = checkpoint.elapsed();
                    let backlog = pages.map(|(d, w)| (d * page as u64, w * page as u64));
                    let (start, previous) = *history.front().unwrap_or(&(now, total));
                    let elapsed_ms = (now - start).as_millis();
                    let by_type = std::array::from_fn(|i| {
                        let delta = total[i].wrapping_sub(previous[i]);
                        LogTypeStats {
                            records: worker.counts[i][0].load(Relaxed),
                            bytes: total[i],
                            bytes_per_second: bytes_per_second(delta, elapsed_ms).unwrap_or(0),
                        }
                    });
                    record(&mut history, (now, total));
                    while history.len() > 1 && (now - history.get(1).unwrap().0) >= WINDOW {
                        history.pop_front();
                    }
                    let current = backlog.map(|(dirty, writing)| dirty + writing);
                    if let Ok(mut slot) = worker.latest.lock()
                        && slot.generation == generation
                    {
                        if enabled && let Some(bytes) = current {
                            if bytes > 0 && !sync_time.is_zero() {
                                let measured =
                                    (bytes as f64 / sync_time.as_secs_f64()).max(1.0) as u64;
                                drain_rate = Some(update_drain_rate(&mut recent_rates, measured));
                            }
                            if let Some(rate) = drain_rate {
                                worker.pressure.drained.store(total.iter().sum(), Relaxed);
                                worker.pressure.rate.store(rate, Release);
                            }
                        } else {
                            // A stats-only pass can publish a rate but cannot confirm bytes.
                            worker
                                .pressure
                                .rate
                                .store(current.and(drain_rate).unwrap_or(0), Release);
                        }
                        slot.sample = Some(LogIoSample {
                            device_write_bytes_per_second,
                            device_busy_percent,
                            sustained_write_bytes_per_second,
                            time: now,
                            estimated_drain_ms: None,
                            by_type,
                            page_cache: backlog.map(|(dirty_bytes, writeback_bytes)| {
                                PageCacheStats {
                                    dirty_bytes,
                                    writeback_bytes,
                                }
                            }),
                        });
                    }
                }
            })?;
        Ok(Self {
            stats,
            registrations,
            growing,
            supports_checkpoints,
        })
    }

    pub fn track(&self, map: &Arc<MappedFile>) {
        if self.growing && map.tracked.swap(2, AcqRel) == 0 {
            self.registrations.pending.push(map.clone());
        }
    }
}

impl Drop for Sampler {
    fn drop(&mut self) {
        self.registrations
            .stop
            .store(true, std::sync::atomic::Ordering::Release);
    }
}

#[derive(Default)]
struct Registrations {
    pending: Slabs,
    stop: AtomicBool,
}

/// Each linked mapping owns one Arc count. Only an inactive-to-active transition
/// or the single scanner may enqueue a mapping, so it belongs to at most one list.
#[derive(Default)]
struct Slabs(AtomicPtr<MappedFile>);

impl Slabs {
    fn push(&self, map: Arc<MappedFile>) {
        let ptr = Arc::into_raw(map).cast_mut();
        // SAFETY: the list owns this strong reference until pop. Only the owner
        // of this unlinked node writes its link before publishing the head.
        let next = unsafe { &(*ptr).next };
        let mut head = self.0.load(Relaxed);
        loop {
            next.store(head, Relaxed);
            match self.0.compare_exchange_weak(head, ptr, AcqRel, Relaxed) {
                Ok(_) => return,
                Err(actual) => head = actual,
            }
        }
    }

    fn take(&self) -> Self {
        Self(AtomicPtr::new(self.0.swap(core::ptr::null_mut(), AcqRel)))
    }

    fn pop(&mut self) -> Option<Arc<MappedFile>> {
        let head = self.0.get_mut();
        if head.is_null() {
            return None;
        }
        // SAFETY: exclusive access to a detached list transfers its one strong
        // reference back into an Arc before advancing to the next owned node.
        let map = unsafe { Arc::from_raw(*head) };
        *head = map.next.load(Relaxed);
        Some(map)
    }
}

impl Drop for Slabs {
    fn drop(&mut self) {
        while self.pop().is_some() {}
    }
}

pub(super) fn bytes_per_second(bytes: u64, elapsed_ms: u64) -> Option<u64> {
    let elapsed = core::num::NonZeroU64::new(elapsed_ms)?;
    Some(match bytes.checked_mul(1000) {
        Some(scaled) => scaled / elapsed,
        None => {
            u64::try_from(u128::from(bytes) * 1000 / u128::from(elapsed.get())).unwrap_or(u64::MAX)
        }
    })
}

fn scan(prefix: &Path, extension: &str, pending: &Slabs, flush: bool) -> Option<(u64, u64)> {
    // Detach one generation. Re-registered regions belong to the next scan.
    let mut slabs = pending.take();
    let mut total = Some((0, 0));
    while let Some(map) = slabs.pop() {
        map.tracked.swap(1, AcqRel);
        if Arc::strong_count(&map) == 1 {
            continue;
        }
        let live = Arc::strong_count(&map) > 2;
        let counts = slab_pages(prefix, extension, &map, flush);
        total = total
            .zip(counts)
            .map(|((d, w), (dirty, writeback))| (d + dirty, w + writeback));
        if !live
            && counts == Some((0, 0))
            && map.tracked.compare_exchange(1, 0, AcqRel, Relaxed).is_ok()
        {
            continue;
        }
        pending.push(map);
    }
    total
}

fn slab_pages(prefix: &Path, extension: &str, map: &MappedFile, flush: bool) -> Option<(u64, u64)> {
    let mut buf = [0u8; libc::PATH_MAX as usize];
    let mut path = &mut buf[..];
    path.write_all(prefix.as_os_str().as_bytes()).ok()?;
    write!(path, "_{}.{extension}\0", map.index).ok()?;
    // SAFETY: the path ends in NUL and fits the buffer. open returns an owned fd.
    let fd = unsafe { libc::open(buf.as_ptr().cast(), libc::O_RDONLY | libc::O_CLOEXEC) };
    if fd < 0 {
        return None;
    }
    // SAFETY: open succeeded and ownership is transferred exactly once.
    let file = unsafe { File::from_raw_fd(fd) };
    let meta = file.metadata().ok()?;
    if (meta.dev(), meta.ino()) != map.identity {
        return None;
    }
    let counts = pages(&file)?;
    if flush {
        // Wait only on the sampler thread. Publication of a completed checkpoint
        // covers the encoded byte position captured before this scan started.
        file.sync_data().ok()?;
    }
    Some(counts)
}

fn pages(file: &File) -> Option<(u64, u64)> {
    let range = cachestat_range { off: 0, len: 0 };
    let mut out = std::mem::MaybeUninit::<cachestat>::uninit();
    // SAFETY: the FD is open and both buffers have the kernel UAPI layout.
    unsafe {
        if libc::syscall(
            libc::c_long::from(__NR_cachestat),
            file.as_raw_fd(),
            &range,
            out.as_mut_ptr(),
            0_u32,
        ) != 0
        {
            return None;
        }
        let value = out.assume_init();
        Some((value.nr_dirty, value.nr_writeback))
    }
}

#[test]
fn drain_rate_rejects_one_slow_checkpoint_and_tracks_repeated_slowdowns() {
    let mut recent = [0; 5];
    assert_eq!(update_drain_rate(&mut recent, 60), 60);
    assert_eq!(update_drain_rate(&mut recent, 3), 60);
    assert_eq!(update_drain_rate(&mut recent, 4), 60);
    assert_eq!(update_drain_rate(&mut recent, 55), 55);
    assert_eq!(update_drain_rate(&mut recent, 60), 55);
    assert_eq!(update_drain_rate(&mut recent, 60), 55);
    assert_eq!(update_drain_rate(&mut recent, 5), 55);
    assert_eq!(update_drain_rate(&mut recent, 5), 55);
    assert_eq!(update_drain_rate(&mut recent, 5), 5);
}
