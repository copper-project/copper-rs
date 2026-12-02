//! Only the sampler opens and scans a slab. The allocator sends one weak reference per mapping.
use super::{MappedFile, slab_path};
use crate::io_stats::{LOG_TYPES, LogIoMonitor, LogIoSample, LogTypeStats, PageCacheStats};
use linux_raw_sys::general::{__NR_cachestat, cachestat, cachestat_range};
use std::collections::{BTreeMap, VecDeque};
use std::fs::File;
use std::io;
use std::os::fd::AsRawFd;
use std::os::unix::fs::MetadataExt;
use std::path::{Path, PathBuf};
use std::sync::atomic::Ordering::{AcqRel, Relaxed};
use std::sync::{Arc, Weak, mpsc};
use std::time::{Duration, Instant};

const PERIOD: Duration = Duration::from_millis(100);
const WINDOW: Duration = Duration::from_secs(5);
const SCAN_LIMIT: usize = 4;

pub(super) struct Sampler {
    pub stats: LogIoMonitor,
    registrations: mpsc::Sender<(usize, Weak<MappedFile>)>,
}

impl Sampler {
    pub fn new(path: PathBuf, growing: bool) -> io::Result<Self> {
        let stats = LogIoMonitor {
            latest: Default::default(),
            counts: Default::default(),
        };
        let worker = stats.clone();
        let (registrations, rx) = mpsc::channel();
        std::thread::Builder::new()
            .name("cu-log-io".into())
            .spawn(move || {
                // SAFETY: sysconf takes a constant and has no pointer arguments.
                let page = unsafe { libc::sysconf(libc::_SC_PAGESIZE) };
                let mut device = super::device_stats::DeviceStats::open(&path);
                let mut slabs = BTreeMap::new();
                let mut cursor = 0;
                let mut history = VecDeque::new();
                let mut deadline = Instant::now() + PERIOD;
                loop {
                    if Instant::now() < deadline {
                        match rx.recv_timeout(deadline.saturating_duration_since(Instant::now())) {
                            Ok((index, map)) => {
                                slabs.insert(index, map);
                                continue;
                            }
                            Err(mpsc::RecvTimeoutError::Disconnected) => break,
                            Err(mpsc::RecvTimeoutError::Timeout) => {}
                        }
                    }
                    let pages = (growing && page > 0)
                        .then(|| scan(&path, &mut slabs, &mut cursor))
                        .flatten();
                    let now = Instant::now();
                    let (device_write_bytes_per_second, device_busy_peak_bytes_per_second) =
                        device.sample(now);
                    let backlog = pages.map(|(d, w)| (d * page as u64, w * page as u64));
                    let total = std::array::from_fn::<_, { LOG_TYPES.len() }, _>(|i| {
                        worker.counts[i][1].load(Relaxed)
                    });
                    let (start, previous, base) =
                        *history.front().unwrap_or(&(now, total, backlog));
                    let elapsed_ms = now.duration_since(start).as_millis() as u64;
                    let mut input_bytes = 0u64;
                    let by_type = std::array::from_fn(|i| {
                        let delta = total[i].wrapping_sub(previous[i]);
                        input_bytes = input_bytes.saturating_add(delta);
                        LogTypeStats {
                            records: worker.counts[i][0].load(Relaxed),
                            bytes: total[i],
                            bytes_per_second: bytes_per_second(delta, elapsed_ms).unwrap_or(0),
                        }
                    });
                    let drain = backlog.zip(base).and_then(|((d, w), (pd, pw))| {
                        let current = d + w;
                        let previous = pd + pw;
                        let drained = if current >= previous {
                            input_bytes.checked_sub(current - previous)?
                        } else {
                            input_bytes.saturating_add(previous - current)
                        };
                        bytes_per_second(drained, elapsed_ms)
                    });
                    if backlog.is_none() {
                        history.clear();
                    }
                    history.push_back((now, total, backlog));
                    while history.len() > 1 && now.duration_since(history[1].0) >= WINDOW {
                        history.pop_front();
                    }
                    if let Ok(mut slot) = worker.latest.try_lock() {
                        *slot = Some(LogIoSample {
                            device_write_bytes_per_second,
                            device_busy_peak_bytes_per_second,
                            time: now,
                            by_type,
                            page_cache: backlog.map(|(dirty_bytes, writeback_bytes)| {
                                PageCacheStats {
                                    dirty_bytes,
                                    writeback_bytes,
                                }
                            }),
                            drain_bytes_per_second: drain,
                        });
                    }
                    deadline += PERIOD;
                    if deadline <= now {
                        deadline = now + PERIOD;
                    }
                }
            })?;
        Ok(Self {
            stats,
            registrations,
        })
    }

    pub fn track(&self, index: usize, map: &Arc<MappedFile>) {
        if map.tracked.swap(2, AcqRel) == 0 {
            let _ = self.registrations.send((index, Arc::downgrade(map)));
        }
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

fn scan(
    path: &Path,
    slabs: &mut BTreeMap<usize, Weak<MappedFile>>,
    cursor: &mut usize,
) -> Option<(u64, u64)> {
    let mut total = (0, 0);
    let complete = slabs.len() <= SCAN_LIMIT;
    let mut keys = [0; SCAN_LIMIT];
    let mut count = 0;
    for (&key, _) in slabs
        .range(*cursor..)
        .chain(slabs.range(..*cursor))
        .take(SCAN_LIMIT)
    {
        keys[count] = key;
        count += 1;
    }
    for &i in &keys[..count] {
        *cursor = i + 1;
        let Some(map) = slabs[&i].upgrade() else {
            slabs.remove(&i);
            continue;
        };
        map.tracked.swap(1, AcqRel);
        // Storage and the scanner each own a reference. A live section can write again.
        let live = Arc::strong_count(&map) > 2;
        let file = File::open(slab_path(path, i).ok()?).ok()?;
        let meta = file.metadata().ok()?;
        if (meta.dev(), meta.ino()) != map.identity {
            return None;
        }
        let (dirty, writeback) = pages(&file)?;
        total.0 += dirty;
        total.1 += writeback;
        // An acquisition during the scan sets state 2, keeping the slab on the next pass.
        if !live
            && dirty + writeback == 0
            && map.tracked.compare_exchange(1, 0, AcqRel, Relaxed).is_ok()
        {
            slabs.remove(&i);
        }
    }
    complete.then_some(total)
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
