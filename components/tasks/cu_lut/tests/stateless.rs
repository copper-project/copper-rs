#![cfg(feature = "std")]
use cu_lut::{CuLut, embed};
use cu29::prelude::*;

embed!(Gain: [f32; 1] => [f32; 1] = "tests/data/gain.lut");
type GainTask = CuLut<Gain>;

#[derive(Reflect)]
struct Source;
impl Freezable for Source {}
impl CuSrcTask for Source {
    type Resources<'r> = ();
    type Output<'m> = output_msg!([f32; 1]);
    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self)
    }
    fn process(&mut self, _: &CuContext, output: &mut Self::Output<'_>) -> CuResult<()> {
        output.set_payload([0.25]);
        Ok(())
    }
}

#[derive(Reflect)]
struct Sink;
impl Freezable for Sink {}
impl CuSinkTask for Sink {
    type Resources<'r> = ();
    type Input<'m> = input_msg!([f32; 1]);
    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self)
    }
    fn process(&mut self, _: &CuContext, input: &Self::Input<'_>) -> CuResult<()> {
        assert_eq!(input.payload(), Some(&[0.5]));
        Ok(())
    }
}

#[copper_runtime(config = "tests/stateless.ron")]
struct LutApp {}

#[test]
fn runtime_executes_stateless_lookup() -> CuResult<()> {
    let (clock, _mock) = RobotClock::mock();
    let app = LutApp::builder().with_clock(clock).build()?;
    let mut running = app.start()?;
    running.run_one_iteration()?;
    running.stop()?;
    Ok(())
}
