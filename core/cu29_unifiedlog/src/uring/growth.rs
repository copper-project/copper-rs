//! Check demand at section boundaries, with at most one sparse resize in flight.
use super::{PAGE, Queue, RESIZE};
use cu29_traits::{CuError, CuResult};
use io_uring::{opcode, types};
use std::fs::File;
use std::io;
use std::os::fd::AsRawFd;
use std::time::{Duration, Instant};

const MIN_WINDOW: Duration = Duration::from_millis(100);
const LEAD: Duration = Duration::from_secs(4);

#[derive(Clone, Copy, Debug, Default)]
pub struct GrowthStats {
    pub background_extensions: u64,
    pub catch_up_extensions: u64,
    pub background_errors: u64,
}

pub(super) struct Growth {
    increment: u64,
    limit: u64,
    pub(super) length: u64,
    pending: Option<u64>,
    sample: (Instant, u64),
    supported: bool,
}

// Linux can send SIGXFSZ when a speculative resize crosses RLIMIT_FSIZE.
// Sample the soft limit before replacing the log, away from the write path.
pub(super) fn file_limit() -> CuResult<u64> {
    let mut limit = libc::rlimit64 {
        rlim_cur: 0,
        rlim_max: 0,
    };
    // SAFETY: limit is writable storage for a complete rlimit64.
    if unsafe { libc::getrlimit64(libc::RLIMIT_FSIZE, &mut limit) } != 0 {
        return Err(CuError::new_with_cause(
            "Cannot read log file size limit",
            std::io::Error::last_os_error(),
        ));
    }
    let bytes = limit.rlim_cur.min(i64::MAX as u64);
    if bytes < PAGE as u64 {
        return Err("Log file size limit is below one page".into());
    }
    Ok(bytes - bytes % PAGE as u64)
}

impl Growth {
    pub(super) fn new(increment: u64, limit: u64) -> Self {
        Self {
            increment,
            limit,
            length: increment.min(limit),
            pending: None,
            sample: (Instant::now(), PAGE as u64),
            supported: true,
        }
    }

    fn rounded_end(&self, end: u64) -> u64 {
        end.checked_next_multiple_of(self.increment)
            .unwrap_or(self.limit)
            .min(self.limit)
    }

    fn target(&self, end: u64, length: u64, delta: u64, elapsed: Duration) -> Option<u64> {
        if delta == 0 || elapsed.is_zero() || length >= self.limit {
            return None;
        }
        let projected =
            (u128::from(delta) * LEAD.as_nanos()).div_ceil(elapsed.max(MIN_WINDOW).as_nanos());
        let lead = u64::try_from(projected)
            .unwrap_or(u64::MAX)
            .max(self.increment);
        if length.saturating_sub(end) >= lead.div_ceil(2) {
            return None;
        }
        Some(self.rounded_end(end.saturating_add(lead)))
    }

    pub(super) fn complete(&mut self, result: i32, stats: &mut GrowthStats) {
        let next = self.pending.take().expect("unexpected resize completion");
        if result == 0 {
            self.length = next;
            stats.background_extensions += 1;
        } else {
            stats.background_errors += 1;
            if matches!(-result, libc::EINVAL | libc::EOPNOTSUPP | libc::ENOSYS) {
                self.supported = false;
            }
        }
    }
}

impl Queue {
    fn resize(&mut self, next: u64) -> io::Result<()> {
        debug_assert!(self.growth.pending.is_none());
        let entry = opcode::Ftruncate::new(types::Fd(self.direct.file.as_raw_fd()), next)
            .build()
            .flags(io_uring::squeue::Flags::ASYNC)
            .user_data(RESIZE);
        // SAFETY: Queue owns the descriptor and the request has no user buffers.
        unsafe { self.ring.submission().push(&entry) }
            .map_err(|_| io::Error::other("io_uring submission queue full"))?;
        self.growth.pending = Some(next);
        super::retry_interrupted(|| self.ring.submit())?;
        Ok(())
    }

    pub(super) fn finish_resize(&mut self) -> CuResult<()> {
        self.checked(|queue| {
            while queue.growth.pending.is_some() {
                queue.wait()?;
            }
            Ok(())
        })
    }

    // Return the next byte offset that needs a check. Never publish a section
    // beyond confirmed length or let an older truncate race a synchronous one.
    pub(super) fn reserve(&mut self, file: &File, end: u64) -> CuResult<u64> {
        if end > self.growth.limit {
            return Err("io_uring log exceeds file size limit".into());
        }
        self.finish_resize()?;
        let growth = &mut self.growth;
        if end > growth.length {
            let required = growth.rounded_end(end);
            file.set_len(required)
                .map_err(|e| CuError::new_with_cause("Cannot extend io_uring log", e))?;
            growth.length = required;
            self.stats.growth.catch_up_extensions += 1;
        }
        if !growth.supported || growth.length == growth.limit {
            return Ok(growth.length + 1);
        }
        let now = Instant::now();
        let (then, start) = growth.sample;
        growth.sample = (now, end);
        let length = growth.length;
        if let Some(next) = growth.target(end, length, end - start, now - then) {
            self.checked(|queue| queue.resize(next))?;
            return Ok(length + 1);
        }
        Ok(end.midpoint(length) + 1)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unsupported_resize_preserves_confirmed_length() {
        let mut growth = Growth::new(4096, 16384);
        let mut stats = GrowthStats::default();
        growth.pending = Some(8192);
        growth.complete(-libc::EINVAL, &mut stats);
        assert_eq!(growth.length, 4096);
        assert!(!growth.supported);
        assert!(growth.pending.is_none());
        assert_eq!(stats.background_errors, 1);
    }

    #[test]
    #[ignore = "requires io_uring, direct I/O and 16 MiB locked memory"]
    fn catch_up_waits_for_earlier_resize_and_enforces_limit() {
        let dir = super::super::tests::log_dir();
        let path = dir.path().join("resize.copper");
        let page = PAGE as u64;
        let mut queue = Queue::new(&path, Growth::new(page, 5 * page)).unwrap();
        let file = File::options().write(true).open(&path).unwrap();
        file.set_len(page).unwrap();
        queue.resize(2 * page).unwrap();
        queue.reserve(&file, 5 * page).unwrap();
        assert!(queue.growth.pending.is_none());
        assert_eq!(queue.stats.growth.catch_up_extensions, 1);
        assert!(queue.reserve(&file, 5 * page + 1).is_err());
        assert_eq!(file.metadata().unwrap().len(), 5 * page);
    }

    #[test]
    fn growth_tracks_demand_with_hysteresis() {
        let mib = 1 << 20;
        let growth = Growth::new(mib, i64::MAX as u64);
        let end = 100 * mib;
        let second = Duration::from_secs(1);
        assert_eq!(growth.target(end, end, 0, second), None);
        assert_eq!(
            growth.target(end, end, 8 * mib, second),
            Some(end + 32 * mib)
        );
        assert_eq!(growth.target(end, end + 16 * mib, 8 * mib, second), None);
        assert_eq!(
            growth.target(end, end + 16 * mib, 8 * mib, second / 2),
            Some(end + 64 * mib)
        );
        assert_eq!(growth.target(end, end, 1, second), Some(end + mib));
        assert_eq!(
            growth.target(end, end, mib, Duration::from_millis(20)),
            Some(end + 40 * mib)
        );
    }

    #[test]
    fn high_rates_keep_four_seconds_of_headroom() {
        let gib = 1 << 30;
        let growth = Growth::new(gib / 4, i64::MAX as u64);
        let end = 128 * gib;
        let second = Duration::from_secs(1);
        for rate in [2, 8, 12, 32, 64] {
            let bytes = rate * gib;
            assert_eq!(growth.target(end, end + 2 * bytes, bytes, second), None);
            assert_eq!(
                growth.target(end, end + 2 * bytes - 1, bytes, second),
                Some(end + 4 * bytes)
            );
        }
    }

    #[test]
    #[cfg(all(feature = "mmap", target_pointer_width = "64"))]
    #[ignore = "requires io_uring, direct I/O and a 60 GiB sparse mapping"]
    fn reader_sees_only_committed_data_with_large_sparse_lookahead() {
        use crate::{UnifiedLogRead, UnifiedLogWrite, UnifiedLoggerRead};
        use cu29_traits::UnifiedLogType;

        let root =
            std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../target/uring-tests");
        std::fs::create_dir_all(&root).unwrap();
        let dir = tempfile::tempdir_in(root).unwrap();
        let path = dir.path().join("lookahead.copper");
        let (mut logger, monitor) = crate::uring::create(&path, PAGE).unwrap();
        let mut section = logger
            .add_section(UnifiedLogType::CopperList, PAGE)
            .unwrap();
        section.append(42u8).unwrap();
        logger.try_flush_section(&mut section).unwrap();
        drop(section);

        // Feed the projection a synthetic 12 GiB/s sample. Only
        // the sparse length changes, never the allocator or published bounds.
        {
            let mut queue = monitor.0.queue.lock().unwrap();
            queue.finish_resize().unwrap();
            let sample = 12 << 30;
            let next = queue
                .growth
                .target(sample, sample, sample, Duration::from_secs(1))
                .unwrap();
            assert_eq!(next, 60 << 30);
            queue.resize(next).unwrap();
            queue.finish_resize().unwrap();
        }
        let next = 60 << 30;
        assert_eq!(path.metadata().unwrap().len(), next);
        let mut reader = UnifiedLoggerRead::new(&path).unwrap();
        assert_eq!(reader.raw_main_header().sections_end, 512 + PAGE as u64);
        assert_eq!(
            reader
                .read_next_section_type(UnifiedLogType::CopperList)
                .unwrap()
                .unwrap(),
            [42]
        );
        drop(reader);
        drop(logger);
        assert_eq!(path.metadata().unwrap().len(), 512 + PAGE as u64);
    }

    #[test]
    fn growth_respects_file_limits_even_when_projection_exceeds_u64() {
        let page = PAGE as u64;
        let limit = 5 * page;
        let growth = Growth::new(3 * page, limit);
        assert_eq!(growth.rounded_end(3 * page + 1), limit);
        assert_eq!(
            growth.target(page, limit, page, Duration::from_millis(20)),
            None
        );
        let max = i64::MAX as u64 + 1 - page;
        let growth = Growth::new(page, max);
        assert_eq!(
            growth.target(max - page, max - page, max / 2, Duration::from_millis(20)),
            Some(max)
        );
    }
}
