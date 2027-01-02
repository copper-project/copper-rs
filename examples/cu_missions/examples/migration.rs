//! Run with `cargo run -p cu-missions --example migration`.
//! Preview three frames, record three more, then start a fresh preview.
use cu29::bincode::de::Decoder;
use cu29::bincode::enc::Encoder;
use cu29::bincode::error::{DecodeError, EncodeError};
use cu29::bincode::{Decode, Encode};
use cu29::prelude::*;

#[copper_runtime(config = "examples/migration.ron")]
struct App {}

fn main() -> CuResult<()> {
    let mut runner = AppRunner::builder().build()?;
    runner.start(AppMission::Preview)?;
    println!("Preview");
    if three_frames(&mut runner)? == CuRunExit::Requested {
        runner.transition_to(AppMission::Record)?;
        println!("Record");
        if three_frames(&mut runner)? == CuRunExit::Requested {
            runner.transition_to(AppMission::Preview)?;
            println!("Preview again");
            three_frames(&mut runner)?;
        }
    }
    runner.stop()
}

fn three_frames(runner: &mut AppRunner<'_>) -> CuResult<CuRunExit> {
    let mut frames = 0..3;
    runner.run_until(|| frames.next().is_none())
}

#[derive(Reflect)]
struct FrameCounter {
    frame: u64,
}

impl Freezable for FrameCounter {
    // Live transition. Copper has already constructed the destination.
    fn migrate(&mut self, next: &mut Self) -> CuResult<()> {
        next.frame = self.frame;
        Ok(())
    }

    // Keyframes for replay use separate hooks.
    fn freeze<E: Encoder>(&self, encoder: &mut E) -> Result<(), EncodeError> {
        Encode::encode(&self.frame, encoder)
    }

    fn thaw<D: Decoder>(&mut self, decoder: &mut D) -> Result<(), DecodeError> {
        self.frame = Decode::decode(decoder)?;
        Ok(())
    }
}

impl CuSrcTask for FrameCounter {
    type Resources<'r> = ();
    type Output<'m> = output_msg!(u64);

    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self { frame: 0 })
    }

    fn process(&mut self, _: &CuContext, output: &mut Self::Output<'_>) -> CuResult<()> {
        self.frame += 1;
        output.set_payload(self.frame);
        // Console output is only for this desktop demo.
        println!("  frame {}", self.frame);
        Ok(())
    }
}
