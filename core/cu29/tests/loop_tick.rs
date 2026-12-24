//! Rate-limited run loops report late and skipped periods to the monitor.
#![cfg(feature = "std")]

use cu29::app::CuAppLifecycle;
use cu29::monitoring::CuLoopTick;
use cu29::prelude::*;
use std::sync::Mutex;
use std::sync::atomic::{AtomicU64, Ordering};
use std::time::Duration;

const OVERRUN_CLID: u64 = 2;
const COPPERLISTS: u64 = 6;

static PROCESSED: AtomicU64 = AtomicU64::new(0);
static TICKS: Mutex<Vec<(u64, CuLoopTick)>> = Mutex::new(Vec::new());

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
        PROCESSED.fetch_add(1, Ordering::Relaxed);
        if ctx.cl_id() == OVERRUN_CLID {
            std::thread::sleep(Duration::from_millis(35));
            return Err(CuError::from("injected failure after an overrun"));
        }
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

struct TickMonitor;
impl CuMonitor for TickMonitor {
    fn new(_: CuMonitoringMetadata, _: CuMonitoringRuntime) -> CuResult<Self> {
        Ok(Self)
    }

    fn process_copperlist(&self, _: &CuContext, _: CopperListView<'_>) -> CuResult<()> {
        Ok(())
    }

    fn observe_loop_tick(&self, culistid: u64, tick: CuLoopTick) {
        TICKS.lock().unwrap().push((culistid, tick));
    }

    fn process_error(&self, _: ComponentId, _: CuComponentState, _: &CuError) -> Decision {
        Decision::Abort
    }
}

#[copper_runtime(config = "tests/loop_tick.ron")]
struct App {}

fn run(
    app: CuAppLifecycle<NoopSectionStorage, NoopLogger, App>,
) -> CuResult<Vec<(u64, CuLoopTick)>> {
    PROCESSED.store(0, Ordering::Relaxed);
    TICKS.lock().unwrap().clear();
    let mut app = app.start()?;
    app.run_until(|| PROCESSED.load(Ordering::Relaxed) >= COPPERLISTS)?;
    app.stop()?;
    Ok(std::mem::take(&mut *TICKS.lock().unwrap()))
}

// One test: both runs share the statics the monitor and the source write to.
#[test]
fn rate_limited_loop_reports_overrun_of_aborted_copperlist() -> CuResult<()> {
    let ticks = run(App::builder().build()?)?;

    assert!(
        ticks.windows(2).all(|pair| pair[1].0 == pair[0].0 + 1),
        "one tick per CopperList: {ticks:?}"
    );
    let (_, late) = ticks
        .iter()
        .find(|(clid, _)| *clid == OVERRUN_CLID + 1)
        .expect("tick after the aborted CopperList");
    assert!(late.overran, "{late:?}");
    assert!(late.skipped_periods >= 2, "{late:?}");
    assert!(late.lateness >= CuDuration::from_millis(20), "{late:?}");
    assert!(
        ticks.iter().any(|(_, tick)| !tick.overran),
        "some ticks waited for their deadline: {ticks:?}"
    );

    #[cfg(not(feature = "static-config"))]
    {
        let mut config = CuConfig::deserialize_ron(&App::original_config())?;
        config.runtime.as_mut().unwrap().rate_target_hz = None;
        let ticks = run(App::builder().with_config(config).build()?)?;
        assert!(ticks.is_empty(), "no rate target, no ticks: {ticks:?}");
    }
    Ok(())
}
