//! The parallel dispatcher keeps launching when CopperLists complete around the
//! rate deadline. This is a stress test: it cannot fail on a correct dispatcher,
//! but it can miss a race.
#![cfg(feature = "parallel-rt")]

use cu29::prelude::*;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::mpsc::{self, RecvTimeoutError};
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
        PROCESSED.fetch_add(1, Ordering::Relaxed);
        output.set_payload(42);
        Ok(())
    }
}

#[copper_runtime(config = "tests/parallel_rate_deadline.ron")]
struct App {}

#[test]
fn dispatcher_does_not_hang_at_the_rate_deadline() -> CuResult<()> {
    // A hung dispatcher no longer checks the `run_until` predicate, so only
    // another thread can end the test.
    let mut app = App::builder().build()?.start()?;
    std::thread::scope(|scope| {
        let (done, shutdown) = mpsc::channel::<()>();
        scope.spawn(move || {
            let mut last = PROCESSED.load(Ordering::Relaxed);
            while let Err(RecvTimeoutError::Timeout) =
                shutdown.recv_timeout(Duration::from_secs(10))
            {
                let processed = PROCESSED.load(Ordering::Relaxed);
                if processed == last {
                    eprintln!("dispatcher hung after {processed} CopperLists");
                    std::process::abort();
                }
                last = processed;
            }
        });

        let result = app.run_until(|| PROCESSED.load(Ordering::Relaxed) >= COPPERLISTS);
        drop(done);
        result
    })?;
    app.stop()?;
    Ok(())
}
