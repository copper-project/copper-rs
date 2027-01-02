//! Regression test for Hang 1 of #1935:
//! When two workers fail on different CopperLists and the second failure is on
//! an older CopperList, the parallel dispatcher must supersede the higher
//! `failed_clid` and return the older CopperList's error instead of waiting
//! forever for the failed older CopperList to commit.
#![cfg(feature = "parallel-rt")]

use cu29::prelude::*;
use std::cell::Cell;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, RecvTimeoutError};
use std::time::{Duration, Instant};

static SOURCE_WORKER_EXITED: AtomicBool = AtomicBool::new(false);

struct SignalOnThreadExit(Cell<bool>);

impl Drop for SignalOnThreadExit {
    fn drop(&mut self) {
        if self.0.get() {
            SOURCE_WORKER_EXITED.store(true, Ordering::Release);
        }
    }
}

thread_local! {
    static EXIT_SIGNAL: SignalOnThreadExit = const { SignalOnThreadExit(Cell::new(false)) };
}

#[derive(Reflect)]
struct Source;
impl Freezable for Source {}
impl CuSrcTask for Source {
    type Resources<'r> = ();
    type Output<'m> = output_msg!(u32);

    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self)
    }

    fn process(&mut self, ctx: &CuContext, output: &mut Self::Output<'_>) -> CuResult<()> {
        if ctx.cl_id() == 1 {
            // Arm the thread-local Drop guard so `SOURCE_WORKER_EXITED` is set
            // only AFTER this worker finishes `monitor.process_error()`, calls
            // `lanes.publish_error(1, ...)`, and exits the worker loop.
            EXIT_SIGNAL.with(|sig| sig.0.set(true));
            return Err(CuError::from("source failed on clid 1"));
        }
        output.set_payload(ctx.cl_id() as u32);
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

    fn process(&mut self, ctx: &CuContext, _input: &Self::Input<'_>) -> CuResult<()> {
        if ctx.cl_id() == 0 {
            // Wait deterministically until the source worker thread has exited
            // (guaranteeing `lanes.publish_error(1, ...)` already ran), then
            // fail on older clid 0.
            let deadline = Instant::now() + Duration::from_secs(5);
            while !SOURCE_WORKER_EXITED.load(Ordering::Acquire) {
                assert!(
                    Instant::now() < deadline,
                    "timed out waiting for source worker to publish clid 1 error and exit"
                );
                std::thread::yield_now();
            }
            return Err(CuError::from("sink failed on clid 0"));
        }
        Ok(())
    }
}

struct ShutdownOnError;
impl CuMonitor for ShutdownOnError {
    fn new(_: CuMonitoringMetadata, _: CuMonitoringRuntime) -> CuResult<Self> {
        Ok(Self)
    }
    fn process_copperlist(&self, _: &CuContext, _: CopperListView<'_>) -> CuResult<()> {
        Ok(())
    }
    fn process_error(&self, _: ComponentId, _: CuComponentState, _: &CuError) -> Decision {
        Decision::Shutdown
    }
}

#[copper_runtime(config = "tests/parallel_failure_order.ron")]
struct App {}

#[test]
fn older_clid_failure_supersedes_newer_clid_failure_without_hanging() -> CuResult<()> {
    SOURCE_WORKER_EXITED.store(false, Ordering::Release);
    let mut app = App::builder().build()?.start()?;
    let run_result = std::thread::scope(|scope| {
        let (done, shutdown) = mpsc::channel::<()>();
        scope.spawn(move || {
            if let Err(RecvTimeoutError::Timeout) = shutdown.recv_timeout(Duration::from_secs(10)) {
                eprintln!(
                    "parallel dispatcher hung on out-of-order worker failures (#1935 hang 1)"
                );
                std::process::abort();
            }
        });
        let res = app.run_until(|| false);
        drop(done);
        res
    });
    let err = run_result.expect_err("run_until() must return the older CopperList failure");
    assert!(
        err.to_string().contains("sink failed on clid 0"),
        "expected older clid 0 error, got: {err}"
    );
    app.stop()?;
    Ok(())
}
