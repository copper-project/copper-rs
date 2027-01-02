//! Headless onboard compute with simulated camera and MCU inputs.
#[cfg(not(target_os = "linux"))]
fn main() {
    eprintln!("The io_uring comparison requires Linux");
}

#[cfg(target_os = "linux")]
mod autonomy_bridge;
#[cfg(target_os = "linux")]
mod compute_tasks;
#[cfg(target_os = "linux")]
mod messages;

#[cfg(target_os = "linux")]
fn main() -> Result<(), Box<dyn std::error::Error>> {
    linux::run()
}

#[cfg(target_os = "linux")]
mod linux {
    use crate::{compute_tasks as tasks, messages};
    use cu_sensor_payloads::{CuDepthMapFormat, CuImage, CuImageBufferFormat};
    use cu_zed::{ZedConfidenceMap, ZedDepthMap, ZedRasterFormat, ZedStereoImages};
    use cu29::prelude::*;
    use cu29::units::si::{f32::Velocity, velocity::meter_per_second};
    use std::path::Path;
    use std::sync::{Arc, Mutex};
    use std::time::{Duration, Instant};

    #[copper_runtime(
        config = "flight_controller.ron",
        subsystem = "compute",
        sim_mode = true
    )]
    struct Compute {}

    const WIDTH: u32 = 320;
    const HEIGHT: u32 = 240;
    const PIXELS: usize = (WIDTH * HEIGHT) as usize;
    const SLAB: usize = 64 << 20;

    fn writes() -> Result<u64, Box<dyn std::error::Error>> {
        Ok(std::fs::read_to_string("/proc/self/io")?
            .lines()
            .find_map(|line| line.strip_prefix("syscw: "))
            .ok_or("No syscw counter")?
            .parse()?)
    }

    fn usage() -> std::io::Result<libc::rusage> {
        let mut out = std::mem::MaybeUninit::uninit();
        // SAFETY: getrusage initializes the output on success.
        if unsafe { libc::getrusage(libc::RUSAGE_SELF, out.as_mut_ptr()) } != 0 {
            return Err(std::io::Error::last_os_error());
        }
        // SAFETY: getrusage succeeded.
        Ok(unsafe { out.assume_init() })
    }

    fn seconds(t: libc::timeval) -> f64 {
        t.tv_sec as f64 + t.tv_usec as f64 / 1e6
    }

    fn capture(pool: &CuHostMemoryPool<Vec<u8>>, seq: u64, eye: u8) -> CuResult<CuImage<Vec<u8>>> {
        let mut handle = pool.acquire().ok_or("Stereo pool exhausted")?;
        handle.with_inner_mut(|bytes| bytes.fill((seq as u8).wrapping_add(eye)));
        let mut image = CuImage::new(
            CuImageBufferFormat {
                width: WIDTH,
                height: HEIGHT,
                stride: WIDTH * 4,
                pixel_format: *b"RGBA",
            },
            handle,
        );
        image.seq = seq;
        Ok(image)
    }

    fn record<S: SectionStorage + 'static, L: UnifiedLogWrite<S> + 'static>(
        logger: L,
        frames: u64,
        pace: bool,
        dir: &Path,
    ) -> Result<(), Box<dyn std::error::Error>> {
        let pool = CuHostMemoryPool::new("stereo", 48, || vec![0u8; PIXELS * 4])?;
        let depth_pool = CuHostMemoryPool::new("depth", 24, || vec![0u16; PIXELS])?;
        let mut confidence = ZedConfidenceMap::new(
            ZedRasterFormat {
                width: WIDTH,
                height: HEIGHT,
                stride: WIDTH,
            },
            CuHandle::new_detached(vec![0.25f32; PIXELS]),
        );
        let (clock, mock) = RobotClock::mock();
        let mut callback = |_: default::SimStep<'_>| SimOverride::ExecuteByRuntime;
        let mut app = default::Compute::builder()
            .with_clock(clock.clone())
            .with_logger::<S, L>(Arc::new(Mutex::new(logger)))
            .with_sim_callback(&mut callback)
            .build()?
            .start(&mut callback)?;
        let mut times = Vec::with_capacity(frames as usize);
        let writes_before = writes()?;
        let before = usage()?;
        let start = Instant::now();
        for seq in 0..frames {
            if pace {
                std::thread::sleep(
                    (start + Duration::from_secs_f64(seq as f64 / 30.))
                        .saturating_duration_since(Instant::now()),
                );
            }
            let tick = Instant::now();
            mock.increment(CuDuration::from_nanos(33_333_334));
            let tov = Tov::Time(clock.now());
            let stereo = ZedStereoImages {
                left: capture(&pool, seq, 0)?,
                right: capture(&pool, seq, 1)?,
            };
            let mut depth = depth_pool.acquire().ok_or("Depth pool exhausted")?;
            depth.with_inner_mut(|samples| samples.fill(2000 + (seq % 500) as u16));
            let depth = ZedDepthMap::from_integer(
                CuDepthMapFormat {
                    width: WIDTH,
                    height: HEIGHT,
                    stride: WIDTH,
                },
                depth,
            );
            confidence.seq = seq;
            let mut step = |step: default::SimStep<'_>| match step {
                default::SimStep::Zed(CuTaskCallbackState::Process(_, out)) => {
                    out.0.set_payload(stereo.clone());
                    out.0.tov = tov;
                    out.1.set_payload(depth.clone());
                    out.1.tov = tov;
                    out.2.set_payload(confidence.clone());
                    out.2.tov = tov;
                    SimOverride::ExecutedBySim
                }
                default::SimStep::AutonomyRxContext { msg, .. } => {
                    msg.set_payload(messages::AutonomyContext {
                        sequence: seq,
                        active: true,
                        desired_speed: Velocity::new::<meter_per_second>(2.),
                        ..Default::default()
                    });
                    msg.tov = tov;
                    SimOverride::ExecutedBySim
                }
                default::SimStep::AutonomyTxCommand { .. } => SimOverride::ExecutedBySim,
                _ => SimOverride::ExecuteByRuntime,
            };
            app.run_one_iteration(&mut step)?;
            times.push(tick.elapsed());
        }
        drop(app.stop(&mut callback)?);
        let stop = start.elapsed();
        for file in dir.read_dir()? {
            let file = file?;
            if file.file_type()?.is_file() {
                std::fs::File::open(file.path())?.sync_data()?;
            }
        }
        let elapsed = start.elapsed();
        let after = usage()?;
        println!("write_calls={}", writes()? - writes_before);
        times.sort_unstable();
        println!(
            "wall_s={:.4} user_s={:.4} sys_s={:.4} minor={} major={} out_blocks={} sync_ms={:.2} p50_ms={:.3} p99_ms={:.3}",
            elapsed.as_secs_f64(),
            seconds(after.ru_utime) - seconds(before.ru_utime),
            seconds(after.ru_stime) - seconds(before.ru_stime),
            after.ru_minflt - before.ru_minflt,
            after.ru_majflt - before.ru_majflt,
            after.ru_oublock - before.ru_oublock,
            (elapsed - stop).as_secs_f64() * 1000.,
            times[times.len() / 2].as_secs_f64() * 1000.,
            times[times.len() * 99 / 100].as_secs_f64() * 1000.
        );
        Ok(())
    }

    fn verify(path: &Path, frames: u64) -> Result<(), Box<dyn std::error::Error>> {
        let mut reader = UnifiedLoggerRead::new(path)?;
        assert!(reader.raw_main_header().clean_close);
        let mut seq = 0u64;
        let mut encoded = 0usize;
        let mut predictions = 0;
        while let Some(data) = reader.read_next_section_type(UnifiedLogType::CopperList)? {
            encoded += data.len();
            let mut rest = &data[..];
            while !rest.is_empty() {
                let (cl, n) = bincode::decode_from_slice::<default::CuList, _>(
                    rest,
                    bincode::config::standard(),
                )?;
                let stereo = cl
                    .msgs
                    .get_zed_output_0()
                    .payload()
                    .ok_or("Missing stereo frame")?;
                for (eye, image) in [&stereo.left, &stereo.right].into_iter().enumerate() {
                    assert_eq!(image.seq, seq);
                    assert_eq!(image.buffer_handle.len(), PIXELS * 4);
                    assert!(
                        image
                            .buffer_handle
                            .iter()
                            .all(|&b| b == (seq as u8).wrapping_add(eye as u8))
                    );
                }
                let depth = cl
                    .msgs
                    .get_zed_output_1()
                    .payload()
                    .ok_or("Missing depth")?;
                assert!(
                    depth
                        .buffer_handle
                        .iter()
                        .all(|&v| v == 2000 + (seq % 500) as u16)
                );
                assert_eq!(depth.buffer_handle.len(), PIXELS);
                let confidence = cl
                    .msgs
                    .get_zed_output_2()
                    .payload()
                    .ok_or("Missing confidence")?;
                assert_eq!(confidence.seq, seq);
                assert_eq!(confidence.buffer_handle.len(), PIXELS);
                assert!(confidence.buffer_handle.iter().all(|&v| v == 0.25));
                predictions += usize::from(cl.msgs.get_vitfly_output().payload().is_some());
                rest = &rest[n..];
                seq += 1;
            }
        }
        println!(
            "frames={seq} predictions={predictions} encoded_mib={:.3}",
            encoded as f64 / 1048576.
        );
        assert_eq!(seq, frames);
        assert_eq!(predictions as u64, frames);
        Ok(())
    }

    pub fn run() -> Result<(), Box<dyn std::error::Error>> {
        let mut args = std::env::args().skip(1);
        let backend = args.next().ok_or("Expected mmap or uring")?;
        let frames = args.next().unwrap_or_else(|| "300".into()).parse::<u64>()?;
        if !(1..=10000).contains(&frames) {
            return Err("Expected 1 to 10000 frames".into());
        }
        let pace = match (args.next().as_deref(), args.next()) {
            (None, None) => false,
            (Some("paced"), None) => true,
            _ => return Err("Expected [mmap|uring] [frame count] [paced]".into()),
        };
        std::fs::create_dir_all("logs")?;
        let dir = tempfile::tempdir_in("logs")?;
        let path = dir.path().join("compute.copper");
        match backend.as_str() {
            "mmap" => {
                let UnifiedLogger::Write(logger) = UnifiedLoggerBuilder::new()
                    .file_base_name(&path)
                    .write(true)
                    .create(true)
                    .preallocated_size(SLAB)
                    .build()?
                else {
                    unreachable!()
                };
                record(logger, frames, pace, dir.path())?;
            }
            "uring" => {
                let (logger, monitor) = uring::create(&path, SLAB)?;
                record(logger, frames, pace, dir.path())?;
                println!("{:?}", monitor.stats()?);
            }
            _ => return Err("Expected mmap or uring".into()),
        }
        verify(&path, frames)
    }
}
