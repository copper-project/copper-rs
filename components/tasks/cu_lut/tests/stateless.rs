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

#[cfg(feature = "rerun")]
#[test]
fn task_view_clears_the_marker_when_the_sample_disappears() -> CuResult<()> {
    use cu29::app::{CurrentRuntimeCopperList, DebugRepresentationContext};
    let (clock, _) = RobotClock::mock();
    let app = LutApp::builder().with_clock(clock).build()?;
    assert!(default::LutApp::represented_task_type("gain").is_some());
    let mut messages = default::CuStampedDataSet::default();
    for (id, query, result) in [
        (3, Some([0.25]), Some([0.5])),
        (4, Some([-1.]), None),
        (1, None, None),
    ] {
        *messages.0.0.payload_mut() = query;
        *messages.0.1.payload_mut() = result;
        let snapshot = app.inner().represent_task(
            "gain",
            &messages,
            &DebugRepresentationContext {
                entity_path: "gain",
                culistid: id,
                time_ns: 0,
            },
        )?;
        assert!(snapshot.blueprint.is_some());
        assert!(snapshot.entities.iter().any(|e| e.path == "gain/lut_curve"));
        assert_eq!(
            snapshot.entities.iter().any(|e| e.path == "gain/lut_query"),
            result.is_some()
        );
    }
    Ok(())
}
