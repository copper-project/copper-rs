use clap::Parser;
use cu29::prelude::*;
use std::path::PathBuf;
use std::time::{Duration, Instant};
mod calibration;
mod tasks;

#[copper_runtime(config = "benchmark.ron")]
struct App {}

/// Exercise Copper logging at a fixed offered payload bandwidth and verify the recovered log.
#[derive(Parser)]
struct Args {
    #[cfg(all(feature = "uring", target_os = "linux"))]
    #[arg(long, conflicts_with = "calibrate_gib")]
    /// Use the Linux io_uring bulk writer.
    uring: bool,
    #[cfg(all(feature = "uring", target_os = "linux"))]
    #[arg(long,conflicts_with_all=["calibrate_gib","f32_payload"])]
    /// Reuse an immutable handle-backed byte payload.
    frozen: bool,
    /// Directory for Copper slab files
    #[arg(default_value = "logs")]
    directory: PathBuf,
    /// Measure a single sequential write of this many GiB and exit
    #[arg(long, value_parser = clap::value_parser!(u64).range(1..=(u64::MAX >> 30)), conflicts_with_all = ["config", "hz", "f32_payload", "shedding_lag_target_ms", "sustained_write_mib_s", "keyframe_interval", "mib_per_second", "slab_mib", "max_drops", "seconds"])]
    calibrate_gib: Option<u64>,
    /// Runtime configuration for the compiled stress-test graph
    #[arg(long)]
    config: Option<String>,
    /// Scheduled Copper iterations per second
    #[arg(long, default_value_t = 30, value_parser = clap::value_parser!(u64).range(1..=10000))]
    hz: u64,
    /// Encode the payload as individual f32 values instead of a byte buffer
    #[arg(long)]
    f32_payload: bool,
    /// Shed ordinary CopperLists to target this stop-to-disk drain time in milliseconds (0 disables shedding)
    #[arg(long)]
    shedding_lag_target_ms: Option<u32>,
    /// Override the sustained volume bandwidth for this run in whole MiB/s
    #[arg(long, value_parser = clap::value_parser!(u32).range(1..))]
    sustained_write_mib_s: Option<u32>,
    /// Offered payload in MiB/s (defaults to the configured sustained rate, otherwise 80 MiB/s)
    #[arg(long, value_parser = clap::value_parser!(u64).range(1..=(u64::MAX >> 20)))]
    mib_per_second: Option<u64>,
    /// Capture task state every N CopperLists
    #[arg(long, value_parser = clap::value_parser!(u32).range(1..))]
    keyframe_interval: Option<u32>,
    /// Override mmap slab size or io_uring growth increment in MiB
    #[arg(long, value_parser = clap::value_parser!(u64).range(1..))]
    slab_mib: Option<u64>,
    /// Fail if the runtime drops more than this many CopperLists
    #[arg(long)]
    max_drops: Option<u64>,
    /// Stop after this many seconds (default: run until quit)
    #[arg(long, value_parser = clap::value_parser!(u64).range(1..=3600))]
    seconds: Option<u64>,
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args = Args::parse();
    std::fs::create_dir_all(&args.directory)?;
    if let Some(gib) = args.calibrate_gib {
        return calibration::measure(&args.directory, gib).map_err(Into::into);
    }
    let original =
        <App as CuApplication<memmap::MmapSectionStorage, UnifiedLoggerWrite>>::get_original_config(
        );
    let mut config = if let Some(filename) = &args.config {
        let features: &[&str] = if cfg!(feature = "consolemon") {
            &["consolemon"]
        } else {
            &[]
        };
        cu29::config::read_configuration_with_features(filename, features)?
    } else {
        CuConfig::deserialize_ron(&original)?
    };
    let logging = config.logging.get_or_insert_with(Default::default);
    logging.sustained_write_mib_s = args.sustained_write_mib_s.or(logging.sustained_write_mib_s);
    logging.keyframe_interval = args.keyframe_interval.or(logging.keyframe_interval);
    #[cfg(all(feature = "uring", target_os = "linux"))]
    if args.uring {
        if args.shedding_lag_target_ms.unwrap_or(0) > 0 {
            return Err("io_uring does not support mmap writeback shedding".into());
        }
        logging.shedding_lag_target_ms = Some(0);
    }
    let lag_ms = args
        .shedding_lag_target_ms
        .or(logging.shedding_lag_target_ms)
        .unwrap_or(
            if cfg!(all(
                feature = "async-cl-io",
                feature = "writeback-stats",
                target_os = "linux"
            )) {
                200
            } else {
                0
            },
        );
    if lag_ms > 0
        && !cfg!(all(
            feature = "async-cl-io",
            feature = "writeback-stats",
            target_os = "linux"
        ))
    {
        return Err(
            "a positive writeback lag target requires Linux, async-cl-io and writeback-stats"
                .into(),
        );
    }
    cu29::install_shutdown_handler()?;
    let path = tempfile::Builder::new()
        .prefix("stresstest-")
        .suffix(".copper")
        .tempfile_in(&args.directory)?
        .into_temp_path();
    let clock = RobotClock::new();
    let sustained_rate = logging.sustained_write_rate();
    if let Some(mb_s) = logging.sustained_write_mib_s {
        println!("Configured sustained volume bandwidth: {mb_s} MiB/s");
    }
    let target = args
        .mib_per_second
        .map(|rate| rate << 20)
        .or(sustained_rate.map(|rate| rate.get()))
        .unwrap_or(80 << 20);
    let element_bytes = if args.f32_payload { 4 } else { 1 };
    let bytes = (target / args.hz / element_bytes).max(1) * element_bytes;
    if bytes > u64::from(u32::MAX) - 4096 {
        return Err("payload exceeds the Copper section format; increase --hz".into());
    }
    let record_bytes = bytes + 4096;
    let slab_mib = match args.slab_mib {
        Some(mib) => mib,
        #[cfg(all(feature = "uring", target_os = "linux"))]
        None if args.uring => 256,
        None => target
            .checked_mul(10)
            .ok_or("ten-second slab size overflow")?
            .div_ceil(1 << 20),
    };
    let slab_bytes = slab_mib
        .checked_mul(1 << 20)
        .and_then(|n| usize::try_from(n).ok())
        .ok_or("slab size exceeds the address space")?;
    logging.slab_size_mib = Some(slab_mib);
    let offered_mib = (bytes * args.hz) as f64 / 1048576.0;
    println!(
        "Offering {offered_mib:.2} MiB/s at {} Hz {}",
        args.hz,
        args.seconds
            .map_or_else(|| "until quit".into(), |s| format!("for {s} s"))
    );
    logging.shedding_lag_target_ms = Some(lag_ms);
    // Batch multiple records without requiring multi-GiB section reads during verification.
    let section_mib = (record_bytes * 4)
        .min(1 << 30)
        .max(record_bytes)
        .div_ceil(1 << 20)
        .max(8);
    logging.section_size_mib = Some(section_mib);
    let graph = config.get_graph_mut(None)?;
    let source = graph.get_node_mut(0).unwrap();
    source.set_param("payload_bytes", bytes);
    if args.f32_payload {
        source.set_param("f32_elements", bytes / element_bytes);
    }

    #[cfg(all(feature = "uring", target_os = "linux"))]
    if args.frozen {
        source.set_param("frozen_bytes", bytes);
    }
    #[cfg(all(feature = "uring", target_os = "linux"))]
    if args.uring {
        println!("Log growth {slab_mib} MiB, CopperList sections {section_mib} MiB");
        let (logger, stats) = uring::create(&path, slab_bytes)?;
        let result = run(args, path, clock, config, logger);
        println!("Direct I/O {:?}", stats.stats()?);
        return result;
    }
    println!("Log geometry: {slab_mib} MiB slabs, {section_mib} MiB CopperList sections");
    let opened = UnifiedLoggerBuilder::new()
        .file_base_name(&path)
        .write(true)
        .create(true)
        .preallocated_size(slab_bytes)
        .build()?;
    let UnifiedLogger::Write(logger) = opened else {
        unreachable!("write logger requested")
    };

    run(args, path, clock, config, logger)
}

fn run<S: SectionStorage + 'static, L: UnifiedLogWrite<S> + 'static>(
    args: Args,
    path: tempfile::TempPath,
    clock: RobotClock,
    config: CuConfig,
    logger: L,
) -> Result<(), Box<dyn std::error::Error>> {
    let logging = config
        .logging
        .as_ref()
        .ok_or("Missing logging configuration")?;
    let lag_ms = logging.shedding_lag_target_ms.unwrap_or(0);
    #[cfg(all(feature = "writeback-stats", target_os = "linux"))]
    let sustained_rate = logging.sustained_write_rate();
    let replay_config = config
        .get_graph(None)?
        .get_node(0)
        .unwrap()
        .get_instance_config()
        .unwrap()
        .clone();
    let bytes = replay_config
        .get::<u64>("payload_bytes")?
        .ok_or("Missing payload size")?;
    let offered_mib = (bytes * args.hz) as f64 / 1048576.;
    let keyframe_interval = logging.enable_keyframe_logging.then(|| {
        u64::from(
            logging
                .keyframe_interval
                .unwrap_or(cu29::config::DEFAULT_KEYFRAME_INTERVAL),
        )
    });
    let logger = std::sync::Arc::new(std::sync::Mutex::new(logger));

    #[cfg(all(feature = "writeback-stats", target_os = "linux"))]
    let monitor = {
        let mut storage = io_stats::StorageProfile::default();
        storage.sustained_write_bytes_per_second = sustained_rate;
        logger
            .lock()
            .map_err(|_| "logger lock poisoned")?
            .monitor_io(&clock, &storage)
    };
    let app = App::builder()
        .with_clock(clock)
        .with_logger::<S, L>(logger)
        .with_config(config)
        .build()?;
    let mut app = app.start()?;
    let start = Instant::now();
    let limit = args.seconds.map(|s| s * args.hz);
    let mut ticks = 0u64;
    let mut late = 0;
    while limit.is_none_or(|limit| ticks < limit) && !cu29::shutdown_requested() {
        let release = start + Duration::from_secs_f64(ticks as f64 / args.hz as f64);
        std::thread::sleep(release.saturating_duration_since(Instant::now()));
        if let Err(error) = app.run_one_iteration() {
            if cfg!(feature = "consolemon") && error.message() == "Exiting..." {
                break;
            }
            return Err(error.into());
        }
        ticks += 1;
        late += u64::from(Instant::now() > release + Duration::from_secs_f64(1.0 / args.hz as f64));
    }
    let stop = Instant::now();
    #[cfg(all(feature = "writeback-stats", target_os = "linux"))]
    let estimate = monitor.as_ref().and_then(|m| m.estimated_drain_ms());
    #[cfg(not(all(feature = "writeback-stats", target_os = "linux")))]
    let estimate: Option<u64> = None;
    let mut stopped = app.stop()?.into_inner();
    let manager = &stopped.copper_runtime_mut().copperlists_manager;
    let drops = manager.dropped_copperlists_total();
    let dropped_keyframes = manager.dropped_keyframes_total();
    #[cfg(feature = "async-cl-io")]
    let (policy_drops, reserve_drops) = (
        manager.writeback_policy_drops(),
        manager.keyframe_reserve_drops(),
    );
    stopped.log_shutdown_completed()?;
    drop(stopped);
    let stem = path.file_stem().unwrap().to_string_lossy();
    let mut slabs = Vec::new();
    for index in 0.. {
        let slab = path.with_file_name(format!("{stem}_{index}.copper"));
        match std::fs::File::open(&slab) {
            Ok(file) => file.sync_data()?,
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => break,
            Err(error) => return Err(error.into()),
        }
        slabs.push(slab);
    }
    let drain_ms = stop.elapsed().as_millis();
    let elapsed = start.elapsed().as_secs_f64();
    let estimate = estimate.map_or_else(|| "unavailable".to_string(), |ms| format!("{ms} ms"));
    println!("Stop through final sync: {drain_ms} ms (estimated {estimate}, target {lag_ms} ms)");
    #[cfg(feature = "async-cl-io")]
    {
        println!("CopperLists shed for writeback lag: {policy_drops}");
        println!("CopperLists dropped for keyframe reservation: {reserve_drops}");
        println!(
            "Other CopperList drops: {}",
            drops - policy_drops - reserve_drops
        );
    }
    let mut reader = UnifiedLoggerRead::new(&path)?;
    assert!(reader.raw_main_header().clean_close);
    let mut ids = Vec::new();
    let mut keyframes = Vec::new();
    let mut encoded = 0;
    loop {
        let (header, bytes) = reader.raw_read_section()?;
        match header.entry_type {
            UnifiedLogType::LastEntry => break,
            UnifiedLogType::CopperList => {
                encoded += bytes.len();
                let mut rest = &bytes[..];
                while !rest.is_empty() {
                    let (cl, used) = bincode::decode_from_slice::<default::CuList, _>(
                        rest,
                        bincode::config::standard(),
                    )?;
                    ids.push((
                        cl.id,
                        cl.msgs
                            .get_src_output()
                            .payload()
                            .ok_or("missing benchmark payload")?
                            .marker,
                    ));
                    rest = &rest[used..];
                }
            }
            UnifiedLogType::FrozenTasks => {
                let mut rest = &bytes[..];
                while !rest.is_empty() {
                    let (kf, used) = bincode::decode_from_slice::<cu29::curuntime::KeyFrame, _>(
                        rest,
                        bincode::config::standard(),
                    )?;
                    keyframes.push((kf.culistid, tasks::replay_keyframe(&kf, &replay_config)?));
                    rest = &rest[used..];
                }
            }
            _ => {}
        }
    }
    assert!(ids.windows(2).all(|w| w[0].0 < w[1].0));
    if let Some(interval) = keyframe_interval {
        assert!(
            ticks == 0 || !keyframes.is_empty(),
            "no recoverable keyframes"
        );
        assert_eq!(
            keyframes.len() as u64 + dropped_keyframes,
            ticks.div_ceil(interval),
            "unaccounted keyframes"
        );
        assert!(keyframes.iter().all(|(id, _)| id.is_multiple_of(interval)));
        assert!(keyframes.windows(2).all(|w| w[0].0 < w[1].0));
    }
    for &(id, replayed) in &keyframes {
        let index = ids
            .binary_search_by_key(&id, |record| record.0)
            .expect("keyframe requires its CopperList");
        assert_eq!(
            ids[index].1, replayed,
            "replayed marker differs at CopperList {id}"
        );
    }
    println!(
        "Recovered and replayed {} keyframes, {dropped_keyframes} dropped",
        keyframes.len()
    );
    assert_eq!(ids.len() as u64 + drops, ticks);
    println!(
        "{ticks} offered, {} recovered, {drops} dropped, {late} deadline misses",
        ids.len()
    );
    println!(
        "Offered {offered_mib:.2} MiB/s; recovered {:.2} payload MiB/s and {:.2} encoded MiB/s through sync ({elapsed:.3} s)",
        ids.len() as f64 * bytes as f64 / 1048576.0 / elapsed,
        encoded as f64 / 1048576.0 / elapsed
    );
    drop(reader);
    for slab in slabs {
        std::fs::remove_file(slab)?;
    }
    path.close()?;
    if args.max_drops.is_some_and(|limit| drops > limit) {
        return Err(format!("{drops} dropped CopperLists exceeded --max-drops").into());
    }
    Ok(())
}
