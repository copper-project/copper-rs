use super::localization::VehicleState;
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
pub struct MissionSupervisor {
    pub stopped: bool,
    racing: bool,
}
freeze_state!(MissionSupervisor);

impl CuTask for MissionSupervisor {
    type Resources<'r> = ();
    type Input<'m> = input_msg!('m, Controls, Controls, VehicleState);
    type Output<'m> = output_msg!(Controls);
    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self::default())
    }
    fn process(
        &mut self,
        _: &CuContext,
        (survey, race, pose): &Self::Input<'_>,
        out: &mut Self::Output<'_>,
    ) -> CuResult<()> {
        self.racing |= pose.payload().is_some();
        let command = if self.racing { race } else { survey };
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
        Ok(Self::default())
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
fn race_failure_latches_full_braking_even_with_survey_available() {
    let ctx = CuContext::new_with_clock();
    let mut supervisor = MissionSupervisor::default();
    let mut out = CuMsg::new(None);
    let survey = CuMsg::new(Some(Controls {
        steer: 0.5,
        pedal: 0.2,
    }));
    let race = CuMsg::new(Some(Controls {
        steer: -0.1,
        pedal: 0.4,
    }));
    let pose = CuMsg::new(Some(VehicleState::default()));
    supervisor
        .process(&ctx, &(&survey, &race, &CuMsg::new(None)), &mut out)
        .unwrap();
    assert_eq!(out.payload(), survey.payload());
    supervisor
        .process(&ctx, &(&survey, &race, &pose), &mut out)
        .unwrap();
    assert_eq!(out.payload(), race.payload());
    for command in [&CuMsg::new(None), &race] {
        supervisor
            .process(&ctx, &(&survey, command, &pose), &mut out)
            .unwrap();
        let drive = Drive::from(*out.payload().unwrap());
        assert_eq!((drive.servo, drive.milliamps), (500, -64000));
    }
}
