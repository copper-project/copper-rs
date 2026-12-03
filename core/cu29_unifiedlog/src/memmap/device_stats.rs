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

/// Measure a fresh slab before storage creation truncates it for normal use.
pub(super) fn calibrate(path: &Path, size: usize) -> std::io::Result<Option<NonZeroU64>> {
    use std::io::{Read, Write};
    use std::time::{Duration, Instant};

    let mut file = File::options()
        .write(true)
        .create(true)
        .truncate(true)
        .open(path)?;
    file.set_len(size as u64)?;
    let mut data = vec![0; size.min(1024 * 1024)];
    File::open("/dev/urandom")?.read_exact(&mut data)?;
    let start = Instant::now();
    let mut written = 0;
    while written < size {
        let len = data.len().min(size - written);
        file.write_all(&data[..len])?;
        written += len;
        if start.elapsed() >= Duration::from_secs(2) {
            break;
        }
    }
    file.sync_data()?;
    Ok(NonZeroU64::new(
        (written as f64 / start.elapsed().as_secs_f64()) as u64,
    ))
}

#[derive(Default)]
pub(super) struct DeviceStats {
    file: Option<File>,
    history: Deque<(CuTime, u64), HISTORY>,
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

    pub fn sample(&mut self, now: CuTime) -> Option<u64> {
        let mut buf = [0; 512];
        let written = self.file.as_ref().and_then(|file| {
            let n = file.read_at(&mut buf, 0).ok()?;
            std::str::from_utf8(&buf[..n])
                .ok()?
                .split_ascii_whitespace()
                .nth(6)?
                .parse::<u64>()
                .ok()?
                .checked_mul(512)
        });
        let Some(written) = written else {
            self.reset();
            return None;
        };
        if self.history.back().is_some_and(|(_, old)| written < *old) {
            self.reset();
        }
        record(&mut self.history, (now, written));
        while self.history.len() > 1
            && now - self.history.get(1).unwrap().0 >= CuDuration::from_secs(5)
        {
            self.history.pop_front();
        }
        let (start, old) = *self.history.front()?;
        bytes_per_second(written - old, (now - start).as_millis())
    }
}
