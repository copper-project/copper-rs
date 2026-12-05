//! Linux block I/O statistics for the device containing the log.
use super::sampler::{HISTORY, bytes_per_second, record};
use cu29_clock::{CuDuration, CuTime};
use heapless::Deque;
use std::{
    fs::File,
    os::unix::fs::{FileExt, MetadataExt},
    path::Path,
    time::Instant,
};

#[derive(Clone, Copy)]
struct Counters {
    written: u64,
    busy_ms: u64,
    wall: Instant,
}

#[derive(Default)]
pub(super) struct DeviceStats {
    file: Option<File>,
    history: Deque<(CuTime, Counters), HISTORY>,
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
    }

    pub fn sample(&mut self, now: CuTime, wall: Instant) -> (Option<u64>, Option<u8>) {
        let mut buf = [0; 512];
        let counters = self.file.as_ref().and_then(|file| {
            let n = file.read_at(&mut buf, 0).ok()?;
            let mut fields = std::str::from_utf8(&buf[..n])
                .ok()?
                .split_ascii_whitespace();
            // Fields 7 and 10 count completed 512-byte sectors and milliseconds doing I/O.
            let written = fields.nth(6)?.parse::<u64>().ok()?.checked_mul(512)?;
            let busy_ms = fields.nth(2)?.parse().ok()?;
            Some(Counters {
                written,
                busy_ms,
                wall,
            })
        });
        let Some(current) = counters else {
            self.reset();
            return (None, None);
        };
        if self
            .history
            .back()
            .is_some_and(|(_, old)| current.written < old.written || current.busy_ms < old.busy_ms)
        {
            self.reset();
        }
        let (start, old) = self.history.front().copied().unwrap_or((now, current));
        let writes = bytes_per_second(current.written - old.written, (now - start).as_millis());
        let elapsed_ms = wall.duration_since(old.wall).as_millis();
        let busy = (elapsed_ms > 0).then(|| {
            let busy_ms = u128::from(current.busy_ms - old.busy_ms);
            ((100 * busy_ms + elapsed_ms / 2) / elapsed_ms).min(100) as u8
        });
        record(&mut self.history, (now, current));
        while self.history.len() > 1
            && now - self.history.get(1).unwrap().0 >= CuDuration::from_secs(5)
        {
            self.history.pop_front();
        }
        (writes, busy)
    }
}

#[cfg(test)]
#[test]
fn measures_whole_device_busy_against_wall_time() {
    use std::{io::Write, time::Duration};
    let mut stat = tempfile::tempfile().unwrap();
    let mut device = DeviceStats {
        file: Some(stat.try_clone().unwrap()),
        ..DeviceStats::default()
    };
    let wall = Instant::now();
    let mut sample = |secs: u64, sectors, busy| {
        stat.set_len(0).unwrap();
        std::io::Seek::rewind(&mut stat).unwrap();
        writeln!(stat, "0 0 0 0 0 0 {sectors} 0 0 {busy} 0").unwrap();
        device.sample(
            CuTime::MIN + CuDuration::from_secs(secs * 2),
            wall + Duration::from_secs(secs),
        )
    };
    assert_eq!(sample(0, 10, 100), (None, None));
    assert_eq!(sample(1, 14, 850), (Some(1024), Some(75)));
    assert_eq!(sample(2, 14, 1), (None, None));
    assert_eq!(sample(3, 14, 1), (Some(0), Some(0)));
    assert_eq!(sample(4, 14, 2501), (Some(0), Some(100)));
}
