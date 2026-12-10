use cu29::prelude::*;

#[derive(Reflect)]
pub struct Counter;

impl Freezable for Counter {}

impl CuSrcTask for Counter {
    type Resources<'r> = ();
    type Output<'m> = output_msg!(u64);

    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self)
    }

    fn process(&mut self, ctx: &CuContext, output: &mut Self::Output<'_>) -> CuResult<()> {
        output.set_payload(ctx.cl_id());
        output.tov = Tov::Time(ctx.now());
        Ok(())
    }
}

#[derive(Reflect)]
pub struct DisplayValue;

impl Freezable for DisplayValue {}

impl CuSinkTask for DisplayValue {
    type Resources<'r> = ();
    type Input<'m> = input_msg!(u64);

    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self)
    }

    fn process(&mut self, ctx: &CuContext, input: &Self::Input<'_>) -> CuResult<()> {
        let id = ctx.cl_id();
        assert_eq!(input.payload().copied(), id.checked_sub(1));
        match input.payload() {
            Some(source) => println!("CopperList {id} received {source}"),
            None => println!("CopperList {id} starts empty"),
        }
        Ok(())
    }
}

#[copper_runtime(config = "copperconfig.ron")]
struct App {}

fn main() -> CuResult<()> {
    let logs = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("logs");
    std::fs::create_dir_all(&logs)
        .map_err(|e| CuError::new_with_cause("Create logs directory", e))?;
    let app = App::builder()
        .with_log_path(logs.join("counter.copper"), Some(1024 * 1024))?
        .build()?;
    let mut running = app.start()?;
    for _ in 0..8 {
        running.run_one_iteration()?;
    }
    running.stop()?;
    Ok(())
}
