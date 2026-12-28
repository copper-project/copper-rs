use crate::car::Controls;
use crate::drivetrain::{BRAKE_AMPS, CURRENT_LIMIT, GEAR, RADIUS};
use cu_vesc::Drive;
use cu29::prelude::*;

// Simulated four-pole motor, two electrical revolutions per shaft turn.
pub const ERPM_PER_MPS: f32 = 2. * 60. * GEAR / (std::f32::consts::TAU * RADIUS);
impl From<Controls> for Drive {
    fn from(c: Controls) -> Self {
        let amps = if c.pedal < 0. {
            BRAKE_AMPS
        } else {
            CURRENT_LIMIT
        };
        Self {
            servo: (500. - 400. * c.steer.clamp(-1., 1.)).round() as u16,
            milliamps: (1000. * amps * c.pedal.clamp(-1., 1.)).round() as i32,
        }
    }
}
impl From<Drive> for Controls {
    fn from(d: Drive) -> Self {
        let amps = if d.milliamps < 0 {
            BRAKE_AMPS
        } else {
            CURRENT_LIMIT
        };
        Self {
            steer: (500. - d.servo as f32) / 400.,
            pedal: d.milliamps as f32 / (1000. * amps),
        }
    }
}

#[derive(Default, Reflect, serde::Serialize, serde::Deserialize)]
pub struct BrakeLatch {
    pub stopped: bool,
}
freeze_state!(
    BrakeLatch,
    fn migrate(&mut self, next: &mut Self) -> CuResult<()> {
        next.stopped = self.stopped;
        Ok(())
    }
);

impl CuTask for BrakeLatch {
    type Resources<'r> = ();
    type Input<'m> = input_msg!(Controls);
    type Output<'m> = output_msg!(Controls);
    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self::default())
    }
    fn process(
        &mut self,
        _: &CuContext,
        command: &Self::Input<'_>,
        out: &mut Self::Output<'_>,
    ) -> CuResult<()> {
        out.tov = command.tov;
        self.stopped |= command.payload().is_none();
        if self.stopped {
            out.set_payload(Controls {
                steer: 0.,
                pedal: -1.,
            });
        } else if let Some(c) = command.payload() {
            out.set_payload(*c);
        }

        Ok(())
    }
}

#[derive(Default, Reflect)]
pub struct DriveAdapter;
impl Freezable for DriveAdapter {}

impl CuTask for DriveAdapter {
    type Resources<'r> = ();
    type Input<'m> = input_msg!(Controls);
    type Output<'m> = output_msg!(Drive);
    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self)
    }
    fn process(
        &mut self,
        _: &CuContext,
        input: &Self::Input<'_>,
        out: &mut Self::Output<'_>,
    ) -> CuResult<()> {
        out.tov = input.tov;
        *out.payload_mut() = input.payload().copied().map(Drive::from);

        Ok(())
    }
}

#[test]
fn missing_command_latches_full_braking_across_migration() {
    let ctx = CuContext::new_with_clock();
    let mut survey = BrakeLatch::default();
    let mut out = CuMsg::new(None);
    let command = CuMsg::new(Some(Controls {
        steer: 0.5,
        pedal: 0.2,
    }));
    survey.process(&ctx, &command, &mut out).unwrap();
    assert_eq!(out.payload(), command.payload());
    survey.process(&ctx, &CuMsg::new(None), &mut out).unwrap();
    let mut race = BrakeLatch::default();
    survey.migrate(&mut race).unwrap();
    race.process(&ctx, &command, &mut out).unwrap();
    let drive = Drive::from(*out.payload().unwrap());
    assert_eq!((drive.servo, drive.milliamps), (500, -64000));
}
