//! Linux block completions for the device containing the log.
use super::sampler::{HISTORY, bytes_per_second, record};
use core::num::NonZeroU64;
use cu29_clock::{CuDuration, CuTime};
use heapless::Deque;
use std::{
    fs::File,
    os::unix::fs::{FileExt, MetadataExt},
    path::Path,
};

#[derive(Clone, Copy)]
struct Counts {
    written: u64,
    busy_ms: u64,
    reads: u64,
    discards: u64,
}

impl Counts {
    fn read(file: &File) -> Option<Self> {
        let mut buf = [0; 512];
        let n = file.read_at(&mut buf, 0).ok()?;
        let fields = std::str::from_utf8(&buf[..n])
            .ok()?
            .split_ascii_whitespace();
        let mut values = [0u64; 17];
        let mut count = 0;
        for (slot, field) in values.iter_mut().zip(fields) {
            *slot = field.parse().ok()?;
            count += 1;
        }
        (count >= 11).then_some(Self {
            written: values[6].checked_mul(512)?,
            busy_ms: values[9],
            reads: values[0],
            discards: values[11],
        })
    }
}

#[derive(Default)]
pub(super) struct DeviceStats {
    file: Option<File>,
    history: Deque<(CuTime, Counts), HISTORY>,
    peak: Option<NonZeroU64>,
}

impl DeviceStats {
    pub fn open(slab: &Path) -> Self {
        let file = (|| {
            let dev = slab.metadata().ok()?.dev();
            let path = std::fs::canonicalize(format!(
                "/sys/dev/block/{}:{}",
                libc::major(dev),
                libc::minor(dev)
            ))
            .ok()?;
            let disk = if path.join("partition").exists() {
                path.parent()?
            } else {
                &path
            };
            File::open(disk.join("stat")).ok()
        })();
        Self {
            file,
            ..Self::default()
        }
    }

    pub(super) fn reset(&mut self) {
        self.history.clear();
        self.peak = None;
    }

    pub fn sample(&mut self, now: CuTime) -> (Option<u64>, Option<NonZeroU64>) {
        let Some(counts) = self.file.as_ref().and_then(Counts::read) else {
            self.history.clear();
            return (None, None);
        };
        self.observe(now, counts)
    }

    fn observe(&mut self, now: CuTime, counts: Counts) -> (Option<u64>, Option<NonZeroU64>) {
        record(&mut self.history, (now, counts));
        while self.history.len() > 1
            && now - self.history.get(1).unwrap().0 >= CuDuration::from_secs(5)
        {
            self.history.pop_front();
        }
        let (start, old) = *self.history.front().unwrap();
        let elapsed = (now - start).as_millis();
        if elapsed == 0 {
            return (None, self.peak);
        }
        let Some(bytes) = counts.written.checked_sub(old.written) else {
            self.history.clear();
            self.peak = None;
            return (None, None);
        };
        let busy = counts.busy_ms.saturating_sub(old.busy_ms);
        // Require a substantial write-only transfer and multiple timer ticks before
        // using device-active time as a bandwidth reference. Includes other writers.
        if bytes >= 1048576
            && busy >= 50
            && counts.reads == old.reads
            && counts.discards == old.discards
        {
            let rate = bytes_per_second(bytes, busy).and_then(NonZeroU64::new);
            self.peak = self.peak.max(rate);
        }
        (bytes_per_second(bytes, elapsed), self.peak)
    }
}

#[test]
fn low_traffic_does_not_establish_device_capacity() {
    let mut device = DeviceStats::default();
    let now = CuTime::MIN;
    let mut c = Counts {
        written: 0,
        busy_ms: 0,
        reads: 0,
        discards: 0,
    };
    device.observe(now, c);
    c.written = 1536;
    c.busy_ms = 1;
    assert_eq!(
        device.observe(now + CuDuration::from_secs(1), c),
        (Some(1536), None)
    );
    c.written = 1_000_000_000;
    c.busy_ms = 100;
    assert_eq!(
        device.observe(now + CuDuration::from_secs(2), c),
        (Some(500_000_000), NonZeroU64::new(10_000_000_000))
    );
}
