use cu29::prelude::*;
use std::sync::atomic::{AtomicBool, Ordering};

static FINISHED: AtomicBool = AtomicBool::new(false);
const ITERATIONS: u64 = 1024;

fn check(id: u64, input: &CuMsg<u64>, delay: u64) {
    let source = id.checked_sub(delay);
    assert_eq!(
        input.tov,
        source.map_or(Tov::None, |n| Tov::Time(CuTime::from_nanos(n)))
    );
    assert_eq!(
        input.payload().copied(),
        source.filter(|n| !n.is_multiple_of(17))
    );
}

fn publish(id: u64, output: &mut CuMsg<u64>) {
    output.tov = Tov::Time(CuTime::from_nanos(id));
    if id.is_multiple_of(17) {
        output.clear_payload();
    } else {
        output.set_payload(id);
    }
}

#[derive(Reflect)]
pub struct Stage<const DELAY: u64>;

impl<const DELAY: u64> Freezable for Stage<DELAY> {}

impl<const DELAY: u64> CuTask for Stage<DELAY> {
    type Resources<'r> = ();
    type Input<'m> = input_msg!(u64);
    type Output<'m> = output_msg!(u64);

    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self)
    }

    fn process(
        &mut self,
        ctx: &CuContext,
        input: &Self::Input<'_>,
        output: &mut Self::Output<'_>,
    ) -> CuResult<()> {
        let id = ctx.cl_id();
        check(id, input, DELAY);
        publish(id, output);
        if id == ITERATIONS - 1 {
            FINISHED.store(true, Ordering::Release);
        }
        Ok(())
    }
}

#[derive(Reflect)]
pub struct Join;
impl Freezable for Join {}

impl CuTask for Join {
    type Resources<'r> = ();
    type Input<'m> = input_msg!('m, u64, u64);
    type Output<'m> = output_msg!(u64);

    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self)
    }

    fn process(
        &mut self,
        ctx: &CuContext,
        input: &Self::Input<'_>,
        output: &mut Self::Output<'_>,
    ) -> CuResult<()> {
        let id = ctx.cl_id();
        check(id, input.0, 2);
        check(id, input.1, 4);
        publish(id, output);
        Ok(())
    }
}

#[derive(Reflect)]
pub struct Observe;
impl Freezable for Observe {}

impl CuSinkTask for Observe {
    type Resources<'r> = ();
    type Input<'m> = input_msg!(u64);

    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self)
    }

    fn process(&mut self, ctx: &CuContext, input: &Self::Input<'_>) -> CuResult<()> {
        check(ctx.cl_id(), input, 0);
        Ok(())
    }
}

#[copper_runtime(config = "copperconfig.ron")]
struct Feedback {}

fn exercise<A>(app: CuStdAppLifecycle<A>) -> CuResult<()>
where
    A: CuManagedApplication<memmap::MmapSectionStorage, UnifiedLoggerWrite>,
{
    FINISHED.store(false, Ordering::Relaxed);
    let mut running = app.start()?;
    for _ in 0..16 {
        running.run_one_iteration()?;
    }
    running.run_until(|| FINISHED.load(Ordering::Acquire))?;
    running.stop()?;
    Ok(())
}

fn main() -> CuResult<()> {
    let logs = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("logs");
    std::fs::create_dir_all(&logs)
        .map_err(|e| CuError::new_with_cause("Create logs directory", e))?;
    run_missions(&logs)
}

fn run_missions(logs: &std::path::Path) -> CuResult<()> {
    exercise(
        Nested::Feedback::builder()
            .with_log_path(logs.join("nested.copper"), Some(1024 * 1024))?
            .build()?,
    )?;
    exercise(
        Short::Feedback::builder()
            .with_log_path(logs.join("short.copper"), Some(1024 * 1024))?
            .build()?,
    )?;
    println!("Both feedback missions verified {ITERATIONS} iterations.");
    Ok(())
}

#[test]
fn feedback_survives_wrap_and_dispatch_handoff() -> CuResult<()> {
    let logs =
        tempfile::tempdir().map_err(|e| CuError::new_with_cause("Create test directory", e))?;
    run_missions(logs.path())
}
