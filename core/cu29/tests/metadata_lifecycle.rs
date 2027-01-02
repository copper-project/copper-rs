#![cfg(feature = "mmap")]
use cu29::prelude::*;
use std::sync::atomic::{AtomicU8, Ordering};
use std::sync::{Arc, Mutex};
static TEST_LOGGER: Mutex<()> = Mutex::new(());
static FAILURE: AtomicU8 = AtomicU8::new(0);
fn fail(operation: u8) -> CuResult<()> {
    if FAILURE.load(Ordering::Relaxed) == operation {
        Err(CuError::from("injected lifecycle failure"))
    } else {
        Ok(())
    }
}
#[derive(Reflect)]
struct Source;
impl Freezable for Source {}
impl CuSrcTask for Source {
    type Resources<'r> = ();
    type Output<'m> = output_msg!(u32);
    fn new(config: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        assert_eq!(config.unwrap().get_value::<[u8; 2]>("axes")?, Some([3, 7]));
        fail(1)?;
        Ok(Self)
    }
    fn start(&mut self, _: &CuContext) -> CuResult<()> {
        fail(2)
    }
    fn stop(&mut self, _: &CuContext) -> CuResult<()> {
        fail(3)
    }
    fn process(&mut self, _: &CuContext, output: &mut Self::Output<'_>) -> CuResult<()> {
        assert_ne!(FAILURE.load(Ordering::Relaxed), 5, "injected process panic");
        fail(4)?;
        output.set_payload(42);
        Ok(())
    }
}
#[derive(Reflect)]
struct Sink;
impl Freezable for Sink {}
impl CuSinkTask for Sink {
    type Resources<'r> = ();
    type Input<'m> = input_msg!(u32);
    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self)
    }
    fn process(&mut self, _: &CuContext, _: &Self::Input<'_>) -> CuResult<()> {
        Ok(())
    }
}
struct FatalMonitor;
impl CuMonitor for FatalMonitor {
    fn new(metadata: CuMonitoringMetadata, _: CuMonitoringRuntime) -> CuResult<Self> {
        // Float parameters must also build from flash-backed static configs.
        let config = metadata.monitor_config().unwrap();
        assert_eq!(config.get::<f32>("gain")?, Some(0.5));
        let topology = metadata.topology();
        assert_eq!(topology.nodes.len(), 2);
        assert_eq!(topology.connections[0].src, "source");
        assert_eq!(topology.connections[0].dst, "sink");
        Ok(Self)
    }
    fn process_copperlist(&self, _: &CuContext, _: CopperListView<'_>) -> CuResult<()> {
        Ok(())
    }
    fn process_error(&self, _: ComponentId, _: CuComponentState, _: &CuError) -> Decision {
        Decision::Shutdown
    }
}
#[copper_runtime(config = "tests/metadata_lifecycle.ron")]
struct App {}
fn logger(path: &std::path::Path) -> Arc<Mutex<UnifiedLoggerWrite>> {
    let UnifiedLogger::Write(logger) = UnifiedLoggerBuilder::new()
        .file_base_name(path)
        .preallocated_size(65536)
        .write(true)
        .create(true)
        .build()
        .unwrap()
    else {
        unreachable!()
    };
    Arc::new(Mutex::new(logger))
}
fn events(path: &std::path::Path) -> Vec<(SectionContext, RuntimeLifecycleEvent)> {
    let mut reader = UnifiedLoggerRead::new(path).unwrap();
    let metadata = reader.application_metadata().unwrap().unwrap();
    assert_eq!(
        metadata.effective_config_ron.is_empty(),
        cfg!(feature = "static-config")
    );
    let mut events = Vec::new();
    loop {
        let (header, content) = reader.raw_read_section().unwrap();
        if header.entry_type == UnifiedLogType::LastEntry {
            break;
        }
        if header.entry_type == UnifiedLogType::RuntimeLifecycle {
            assert!(!header.is_open);
            let mut bytes = content.as_slice();
            while !bytes.is_empty() {
                let (record, used) = bincode::decode_from_slice::<RuntimeLifecycleRecord, _>(
                    bytes,
                    bincode::config::standard(),
                )
                .unwrap();
                events.push((header.context, record.event));
                bytes = &bytes[used..];
            }
        }
    }
    events
}
#[test]
fn successful_restart_and_failed_transitions_record_exact_lifecycle() {
    let _guard = TEST_LOGGER.lock().unwrap();
    let root =
        std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../target/lifecycle-tests");
    std::fs::create_dir_all(&root).unwrap();
    let dir = tempfile::TempDir::new_in(root).unwrap();
    for operation in 0..=4 {
        FAILURE.store(operation, Ordering::Relaxed);
        let path = dir.path().join(format!("operation{operation}.copper"));
        let logger = logger(&path);
        let app = App::builder()
            .with_logger::<memmap::MmapSectionStorage, UnifiedLoggerWrite>(logger.clone())
            .with_resources(|_| {
                assert!(
                    UnifiedLoggerRead::new(&path)
                        .unwrap()
                        .application_metadata()
                        .unwrap()
                        .is_some()
                );
                Ok(cu29::resource::ResourceManager::new(&[]))
            })
            .build();
        if operation == 1 {
            assert!(app.is_err());
        } else {
            let started = app.unwrap().start();
            if operation == 2 {
                let error = match started {
                    Ok(_) => panic!("start should fail"),
                    Err(error) => error,
                };
                FAILURE.store(0, Ordering::Relaxed);
                drop(error.app.stop().unwrap());
            } else {
                let mut running = started.unwrap();
                let iteration = running.run_one_iteration();
                assert_eq!(iteration.is_err(), operation == 4);
                let stopped = running.stop();
                if operation == 3 {
                    let error = match stopped {
                        Ok(_) => panic!("stop should fail"),
                        Err(error) => error,
                    };
                    FAILURE.store(0, Ordering::Relaxed);
                    drop(error.app.stop().unwrap());
                } else {
                    let stopped = stopped.unwrap();
                    if operation == 0 {
                        drop(stopped.start().unwrap().stop().unwrap());
                    } else {
                        drop(stopped);
                    }
                }
            }
        }
        drop(logger);
        let saved = events(&path);
        if operation == 1 {
            assert!(saved.is_empty());
            continue;
        }
        assert!(matches!(
            saved[0].1,
            RuntimeLifecycleEvent::Instantiated { .. }
        ));
        assert!(matches!(
            saved.last().unwrap().1,
            RuntimeLifecycleEvent::ShutdownCompleted
        ));
        assert!(saved.iter().all(|(context, _)| context.run_id == 1));
        let failures = saved
            .iter()
            .filter_map(|(_, event)| {
                if let RuntimeLifecycleEvent::LifecycleFailed { operation, .. } = event {
                    Some(*operation)
                } else {
                    None
                }
            })
            .collect::<Vec<_>>();
        assert_eq!(
            failures,
            match operation {
                0 => vec![],
                2 => vec![RuntimeLifecycleOperation::Start],
                3 => vec![RuntimeLifecycleOperation::Stop],
                4 => vec![RuntimeLifecycleOperation::Iteration],
                _ => unreachable!(),
            }
        );
        assert_eq!(
            saved
                .iter()
                .filter(|(_, event)| *event == RuntimeLifecycleEvent::MissionStarted)
                .count(),
            if operation == 0 {
                2
            } else if operation == 2 {
                0
            } else {
                1
            }
        );
    }
    for mode in ["unwind", "stop", "run"] {
        let path = dir.path().join(format!("panic-{mode}.copper"));
        let panic_logger = logger(&path);
        let build = || {
            App::builder()
                .with_logger::<memmap::MmapSectionStorage, UnifiedLoggerWrite>(panic_logger.clone())
                .build()
                .unwrap()
        };
        FAILURE.store(5, Ordering::Relaxed);
        match mode {
            "unwind" => assert!(
                std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                    let mut app = build().start().unwrap();
                    app.run_one_iteration().unwrap();
                }))
                .is_err()
            ),
            "stop" => {
                let mut app = build().start().unwrap();
                assert!(
                    std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                        app.run_one_iteration().unwrap();
                    }))
                    .is_err()
                );
                let mut app = app.into_inner();
                app.set_stop_reason(RuntimeStopReason::Panic);
                #[allow(deprecated)]
                app.stop_all_tasks().unwrap();
            }
            "run" => {
                let failure = match build().run_until_shutdown() {
                    Ok(_) => panic!("run should fail"),
                    Err(failure) => failure,
                };
                assert!(
                    failure
                        .error
                        .to_string()
                        .contains("Panic while running one iteration")
                );
                drop(failure);
            }
            _ => unreachable!(),
        }
        FAILURE.store(0, Ordering::Relaxed);
        drop(panic_logger);
        let saved = events(&path);
        if mode != "stop" {
            assert!(
                saved
                    .iter()
                    .any(|(_, event)| matches!(event, RuntimeLifecycleEvent::Panic { .. }))
            );
        }
        assert!(saved.iter().any(|(_, event)| *event
            == RuntimeLifecycleEvent::MissionStopped {
                reason: RuntimeStopReason::Panic
            }));
        assert!(matches!(
            saved.last().unwrap().1,
            RuntimeLifecycleEvent::ShutdownCompleted
        ));
    }

    let path = dir.path().join("interleaved.copper");
    let shared = logger(&path);
    let build = || {
        App::builder()
            .with_logger::<memmap::MmapSectionStorage, UnifiedLoggerWrite>(shared.clone())
            .build()
            .unwrap()
            .start()
            .unwrap()
    };
    let mut first = build();
    let mut second = build();
    first.run_one_iteration().unwrap();
    second.run_one_iteration().unwrap();
    drop(first.stop().unwrap());
    second.run_one_iteration().unwrap();
    drop(second.stop().unwrap());
    drop(shared);
    let saved = events(&path);
    for run_id in [1, 2] {
        let events = saved
            .iter()
            .filter(|(context, _)| context.run_id == run_id)
            .collect::<Vec<_>>();
        assert!(matches!(
            events[0].1,
            RuntimeLifecycleEvent::Instantiated { .. }
        ));
        assert!(matches!(
            events.last().unwrap().1,
            RuntimeLifecycleEvent::ShutdownCompleted
        ));
    }
    FAILURE.store(0, Ordering::Relaxed);
}

#[cfg(feature = "async-cl-io")]
#[test]
fn structured_rollover_returns_while_the_output_allocator_is_locked() {
    use std::sync::mpsc::channel;
    use std::time::Duration;

    let _guard = TEST_LOGGER.lock().unwrap();
    FAILURE.store(0, Ordering::Relaxed);
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("structured.copper");
    let logger = logger(&path);
    let app = App::builder()
        .with_logger::<memmap::MmapSectionStorage, UnifiedLoggerWrite>(logger.clone())
        .build()
        .unwrap()
        .start()
        .unwrap();

    // The output worker holds this mutex during a section seal and header
    // publication. Three records force the generated 40 KiB text stream to rotate.
    let allocator = logger.lock().unwrap();
    let (started, ready) = channel();
    let (completed, received) = channel();
    let payload = "x".repeat(16_000);
    std::thread::scope(|scope| {
        let payload = &payload;
        scope.spawn(move || {
            started.send(()).unwrap();
            for id in 9001..=9003 {
                let mut entry = CuLogEntry::new(id, CuLogLevel::Info);
                entry.params.push(to_value(payload).unwrap());
                log(&mut entry).unwrap();
            }
            let _ = completed.send(());
        });
        ready.recv().unwrap();
        let admitted = received.recv_timeout(Duration::from_secs(2));
        drop(allocator);
        assert!(
            admitted.is_ok(),
            "structured producer waited for the output allocator"
        );
    });
    drop(app.stop().unwrap());
    drop(logger);

    let mut reader = UnifiedLoggerRead::new(&path).unwrap();
    let mut saved = Vec::new();
    while let Some(bytes) = reader
        .read_next_section_type(UnifiedLogType::StructuredLogLine)
        .unwrap()
    {
        let mut remaining = bytes.as_slice();
        while !remaining.is_empty() {
            let (entry, used): (CuLogEntry, _) =
                bincode::decode_from_slice(remaining, bincode::config::standard()).unwrap();
            if (9001..=9003).contains(&entry.msg_index) {
                assert_eq!(entry.params.as_slice(), &[to_value(&payload).unwrap()]);
                saved.push(entry.msg_index);
            }
            remaining = &remaining[used..];
        }
    }
    assert_eq!(saved, [9001, 9002, 9003]);
}

#[cfg(all(feature = "signal-handler", any(unix, windows)))]
#[test]
fn interrupt_during_build_closes_log() {
    use std::process::Command;
    use std::time::{Duration, Instant};

    const CHILD_LOG: &str = "CU29_TEST_STARTUP_INTERRUPT_LOG";
    if let Some(path) = std::env::var_os(CHILD_LOG) {
        cu29::install_shutdown_handler().unwrap();
        FAILURE.store(5, Ordering::Relaxed); // Fail if the run loop processes an iteration.
        let app = App::builder()
            .with_log_path(std::path::Path::new(&path), Some(65536))
            .unwrap()
            .with_resources(|_| {
                #[cfg(unix)]
                assert!(
                    Command::new("kill")
                        .args(["-INT", &std::process::id().to_string()])
                        .status()
                        .unwrap()
                        .success()
                );
                #[cfg(windows)]
                {
                    #[link(name = "Kernel32")]
                    unsafe extern "system" {
                        fn GenerateConsoleCtrlEvent(event: u32, group: u32) -> i32;
                    }
                    // SAFETY: CTRL_BREAK_EVENT targets only the child's private console.
                    assert_ne!(unsafe { GenerateConsoleCtrlEvent(1, 0) }, 0);
                }
                let deadline = Instant::now() + Duration::from_secs(10);
                while !cu29::shutdown_requested() {
                    assert!(Instant::now() < deadline, "interrupt was not delivered");
                    std::thread::sleep(Duration::from_millis(5));
                }
                Ok(cu29::resource::ResourceManager::new(&[]))
            })
            .build()
            .unwrap();
        drop(app.run_until_shutdown().unwrap());
        return;
    }

    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("startup.copper");
    let mut child = Command::new(std::env::current_exe().unwrap());
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        child.creation_flags(0x10); // CREATE_NEW_CONSOLE
    }
    assert!(
        child
            .args(["--exact", "interrupt_during_build_closes_log"])
            .env(CHILD_LOG, &path)
            .status()
            .unwrap()
            .success()
    );
    assert!(
        UnifiedLoggerRead::new(&path)
            .unwrap()
            .raw_main_header()
            .clean_close
    );
}
