//! An interrupt received while tasks are built stops the app through its normal path.
#![cfg(all(unix, feature = "std", feature = "signal-handler"))]

use cu29::prelude::*;
use std::process::Command;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::{Duration, Instant};

static PROCESSED: AtomicUsize = AtomicUsize::new(0);

#[derive(Reflect)]
struct InterruptedSource;
impl Freezable for InterruptedSource {}
impl CuSrcTask for InterruptedSource {
    type Resources<'r> = ();
    type Output<'m> = output_msg!(u32);

    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        let status = Command::new("kill")
            .args(["-INT", &std::process::id().to_string()])
            .status()
            .map_err(|error| CuError::new_with_cause("failed to send SIGINT", error))?;
        if !status.success() {
            return Err(CuError::from("failed to send SIGINT"));
        }
        let deadline = Instant::now() + Duration::from_secs(10);
        while !cu29::shutdown_requested() {
            if Instant::now() > deadline {
                return Err(CuError::from("the interrupt was not recorded"));
            }
            std::thread::sleep(Duration::from_millis(5));
        }
        Ok(Self)
    }

    fn process(&mut self, _: &CuContext, output: &mut Self::Output<'_>) -> CuResult<()> {
        PROCESSED.fetch_add(1, Ordering::Release);
        output.set_payload(42);
        Ok(())
    }
}

#[copper_runtime(config = "tests/shutdown_during_build.ron")]
struct App {}

#[test]
fn test_interrupt_during_build_closes_the_log() {
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../target/shutdown-during-build-tests");
    std::fs::create_dir_all(&root).unwrap();
    let dir = tempfile::TempDir::new_in(root).unwrap();
    let path = dir.path().join("recording.copper");

    let app = App::builder()
        .with_log_path(&path, None)
        .unwrap()
        .build()
        .unwrap();
    let stopped = app.run_until_shutdown().unwrap();
    drop(stopped);

    assert_eq!(PROCESSED.load(Ordering::Acquire), 0);
    let log = UnifiedLoggerRead::new(&path).unwrap();
    assert!(log.raw_main_header().clean_close);
}
