//! The parallel dispatcher keeps launching when CopperLists complete around the
//! rate deadline. This is a stress test: it cannot fail on a correct dispatcher,
//! but it can miss a race.
#![cfg(feature = "parallel-rt")]

use cu29::prelude::*;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::{Duration, Instant};

const COPPERLISTS: u64 = 40_000;
const PERIOD_NS: u64 = 20_000;

static PROCESSED: AtomicU64 = AtomicU64::new(0);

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
        // Sweep the completion time across the whole period.
        let busy = Duration::from_nanos(ctx.cl_id() * 7919 % PERIOD_NS);
        let start = Instant::now();
        while start.elapsed() < busy {
            std::hint::spin_loop();
        }
        if PROCESSED.fetch_add(1, Ordering::Relaxed) + 1 == COPPERLISTS {
            return Err("deadline test complete".into());
        }
        output.set_payload(42);
        Ok(())
    }
}

struct FatalMonitor;
impl CuMonitor for FatalMonitor {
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
#[copper_runtime(config = "tests/parallel_rate_deadline.ron")]
struct App {}

#[test]
fn dispatcher_does_not_hang_at_the_rate_deadline() -> CuResult<()> {
    // A hung dispatcher no longer checks the stop condition, so only
    // another thread can end the test.
    std::thread::spawn(|| {
        let mut last = u64::MAX;
        loop {
            let processed = PROCESSED.load(Ordering::Relaxed);
            if processed == last {
                eprintln!("dispatcher hung after {processed} CopperLists");
                std::process::abort();
            }
            last = processed;
            std::thread::sleep(Duration::from_secs(10));
        }
    });

    // The 1.3 continuous loop exits on a monitor shutdown decision.
    let result = App::builder().build()?.run_until_shutdown();
    assert!(result.is_err());
    assert_eq!(PROCESSED.load(Ordering::Relaxed), COPPERLISTS);
    Ok(())
}
