//! Unpaced storage comparison with identical records through final sync.
#[cfg(not(target_os = "linux"))]
fn main() {
    eprintln!("io_uring requires Linux");
}

#[cfg(target_os = "linux")]
fn main() -> Result<(), Box<dyn std::error::Error>> {
    linux::run()
}

#[cfg(target_os = "linux")]
mod linux {
    use clap::{Parser, ValueEnum};
    use cu29::prelude::*;
    use std::os::unix::fs::MetadataExt;
    use std::path::{Path, PathBuf};
    use std::sync::{Arc, Mutex};
    use std::time::Instant;

    #[derive(Debug, Clone, Copy, ValueEnum)]
    enum Backend {
        Mmap,
        Uring,
        Staged,
    }

    #[derive(Parser)]
    struct Args {
        directory: PathBuf,
        #[arg(value_enum)]
        backend: Backend,
        #[arg(long,default_value_t=1024,value_parser=clap::value_parser!(u32).range(1..=16384))]
        frame_kib: u32,
        #[arg(long,default_value_t=1024,value_parser=clap::value_parser!(u32).range(1..))]
        total_mib: u32,
        /// Report payload and block device throughput per window of this many MiB
        #[arg(long,value_parser=clap::value_parser!(u32).range(1..))]
        window_mib: Option<u32>,
    }

    fn usage() -> std::io::Result<(f64, libc::c_long)> {
        let mut out = std::mem::MaybeUninit::uninit();
        // SAFETY: getrusage initializes the structure on success.
        if unsafe { libc::getrusage(libc::RUSAGE_SELF, out.as_mut_ptr()) } != 0 {
            return Err(std::io::Error::last_os_error());
        }
        let r = unsafe { out.assume_init() };
        let seconds = |t: libc::timeval| t.tv_sec as f64 + t.tv_usec as f64 / 1e6;
        Ok((seconds(r.ru_utime) + seconds(r.ru_stime), r.ru_minflt))
    }

    struct Windows {
        stat: PathBuf,
        step: u64,
        start: Instant,
        last: f64,
        bytes: u64,
        sectors: Option<u64>,
    }

    fn sectors(path: &Path) -> Option<u64> {
        std::fs::read_to_string(path)
            .ok()?
            .split_whitespace()
            .nth(6)?
            .parse()
            .ok()
    }

    impl Windows {
        fn new(dir: &Path, window: Option<u32>) -> std::io::Result<Self> {
            let dev = dir.metadata()?.dev();
            let stat = PathBuf::from(format!(
                "/sys/dev/block/{}:{}/stat",
                libc::major(dev),
                libc::minor(dev)
            ));
            Ok(Self {
                step: window.map_or(u64::MAX, |n| u64::from(n) << 20),
                bytes: 0,
                sectors: sectors(&stat),
                stat,
                start: Instant::now(),
                last: 0.,
            })
        }
        fn report(&mut self, bytes: u64) {
            let now = self.start.elapsed().as_secs_f64();
            let dt = now - self.last;
            let current = sectors(&self.stat);
            let device = current.zip(self.sectors).map_or(f64::NAN, |(end, start)| {
                end.saturating_sub(start) as f64 / 2048. / dt
            });
            let rate = (bytes - self.bytes) as f64 / 1048576. / dt;
            println!(
                "{now:.4} s {:.1} MiB payload {rate:.1} MiB/s device {device:.1} MiB/s",
                bytes as f64 / 1048576.
            );
            self.bytes = bytes;
            self.sectors = current;
            self.last = now;
        }
    }

    const SLAB: usize = 256 << 20;
    const SECTION: usize = 32 << 20;

    fn write<S: SectionStorage, L: UnifiedLogWrite<S>>(
        logger: L,
        frames: &[CuHandle<Vec<u8>>],
        count: u64,
        backend: Backend,
        windows: &mut Windows,
    ) -> CuResult<()> {
        let mut stream = LogStream::new(
            UnifiedLogType::CopperList,
            Arc::new(Mutex::new(logger)),
            SECTION,
        )?;
        for id in 0..count {
            let frame = &frames[id as usize % frames.len()];
            // Sequence and format tag. With the 5-byte large Vec length this
            // gives a 16-byte prefix and preserves 4-byte memory alignment.
            let header = (id.to_le_bytes(), *b"raw");
            if matches!(backend, Backend::Staged) {
                stream.log(&(header, &frame[..]))?;
            } else {
                stream.log(&(header, frame))?;
            }
            let bytes = (id + 1) * frame.len() as u64;
            if bytes - windows.bytes >= windows.step && id + 1 < count {
                windows.report(bytes);
            }
        }
        WriteStream::<u8>::flush(&mut stream)
    }

    fn verify(
        path: &Path,
        frames: &[CuHandle<Vec<u8>>],
        count: u64,
    ) -> Result<(), Box<dyn std::error::Error>> {
        let mut reader = UnifiedLoggerRead::new(path)?;
        assert!(reader.raw_main_header().clean_close);
        let mut id = 0u64;
        while let Some(data) = reader.read_next_section_type(UnifiedLogType::CopperList)? {
            let mut rest = data.as_slice();
            while !rest.is_empty() {
                let ((seq, tag, frame), used) =
                    bincode::borrow_decode_from_slice::<([u8; 8], [u8; 3], &[u8]), _>(
                        rest,
                        bincode::config::standard(),
                    )?;
                assert_eq!(seq, id.to_le_bytes());
                assert_eq!(&tag, b"raw");
                assert!(
                    frame == &frames[id as usize % frames.len()][..],
                    "bad frame {id}"
                );
                rest = &rest[used..];
                id += 1;
            }
        }
        assert_eq!(id, count);
        Ok(())
    }

    pub fn run() -> Result<(), Box<dyn std::error::Error>> {
        let args = Args::parse();
        let dir = tempfile::tempdir_in(&args.directory)?;
        let path = dir.path().join("frames.copper");
        let size = args.frame_kib as usize * 1024;
        let count = (u64::from(args.total_mib) << 20).div_ceil(size as u64);
        let per_section = (SECTION - 1024) / (size + 16);
        let needed = count.div_ceil(per_section as u64) * SECTION as u64 + SLAB as u64;
        if fs2::available_space(dir.path())? < needed {
            return Err("Insufficient space for benchmark".into());
        }
        let pool = CuHostMemoryPool::new("storage-bench", 16, || vec![0u8; size])?;
        let mut frames = Vec::new();
        let mut state = 12345u64;
        for _ in 0..16 {
            let mut frame = pool.acquire().ok_or("Pool exhausted")?;
            frame.with_inner_mut(|bytes| {
                for chunk in bytes.as_chunks_mut::<8>().0 {
                    state ^= state << 13;
                    state ^= state >> 7;
                    state ^= state << 17;
                    chunk.copy_from_slice(&state.to_le_bytes());
                }
            });
            frames.push(frame);
        }
        let mut windows = Windows::new(dir.path(), args.window_mib)?;
        let before = usage()?;
        let start = Instant::now();
        windows.start = start;
        let stats = match args.backend {
            Backend::Mmap => {
                let UnifiedLogger::Write(logger) = UnifiedLoggerBuilder::new()
                    .file_base_name(&path)
                    .write(true)
                    .create(true)
                    .preallocated_size(SLAB)
                    .build()?
                else {
                    unreachable!()
                };
                write(logger, &frames, count, args.backend, &mut windows)?;
                uring::WriteStats::default()
            }
            _ => {
                let (logger, monitor) = uring::create(&path, SLAB)?;
                write(logger, &frames, count, args.backend, &mut windows)?;
                monitor.stats()?
            }
        };
        let stop = start.elapsed();
        for entry in dir.path().read_dir()? {
            let file = entry?;
            if file.file_type()?.is_file() {
                std::fs::File::open(file.path())?.sync_data()?;
            }
        }
        let elapsed = start.elapsed();
        let after = usage()?;
        if args.window_mib.is_some() {
            windows.report(count * size as u64);
        }
        let mib = count as f64 * size as f64 / 1048576.;
        println!(
            "{:?} {} KiB {mib:.1} MiB synced {:.1} MiB/s CPU {:.3} s/GiB faults {:.0}/GiB sync {:.2} ms shared {:.1} MiB (buffered {:.1} MiB) staged {:.1} MiB",
            args.backend,
            args.frame_kib,
            mib / elapsed.as_secs_f64(),
            (after.0 - before.0) * 1024. / mib,
            (after.1 - before.1) as f64 * 1024. / mib,
            (elapsed - stop).as_secs_f64() * 1000.,
            stats.shared_bytes as f64 / 1048576.,
            stats.buffered_shared_bytes as f64 / 1048576.,
            stats.staged_bytes as f64 / 1048576.
        );
        if !matches!(args.backend, Backend::Mmap) {
            println!(
                "Extensions  background {}  synchronous {}  errors {}",
                stats.growth.background_extensions,
                stats.growth.catch_up_extensions,
                stats.growth.background_errors,
            );
        }
        verify(&path, &frames, count)?;
        println!("{count} verified frames");
        Ok(())
    }
}
