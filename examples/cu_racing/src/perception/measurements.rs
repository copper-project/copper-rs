//! Convert VESC telemetry to SI units in the sensor frame.
use crate::control::actuation::ERPM_PER_MPS;
use bincode::{Decode, Encode};
use cu_sensor_payloads::ImuPayload;
use cu_vesc::Feedback;
use cu29::prelude::*;
use cu29::units::si::{f32::Velocity, velocity::meter_per_second};

#[derive(Default, Debug, Clone, Encode, Decode, serde::Serialize, serde::Deserialize, Reflect)]
pub struct Measurements {
    pub speed: Velocity,
    pub imu: ImuPayload,
}

#[derive(Reflect)]
pub struct DecodeFeedback;
impl Freezable for DecodeFeedback {}

impl CuTask for DecodeFeedback {
    type Resources<'r> = ();
    type Input<'m> = input_msg!(Feedback);
    type Output<'m> = output_msg!(Measurements);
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
        let Some(f) = input.payload().filter(|f| f.fault == 0) else {
            out.clear_payload();
            return Ok(());
        };
        out.set_payload(Measurements {
            speed: Velocity::new::<meter_per_second>(
                (f.erpm as f32 / ERPM_PER_MPS * 100.).round() / 100.,
            ),
            imu: ImuPayload::from_raw(
                f.accel_g.map(|a| a * 9.80665),
                f.gyro_dps.map(f32::to_radians),
                20.,
            ),
        });
        Ok(())
    }
}

#[test]
fn signed_speed_units_and_invalid_feedback() {
    let ctx = CuContext::new_with_clock();
    let mut out = CuMsg::new(None);
    for sign in [1., -1.] {
        let mut input = CuMsg::new(Some(Feedback {
            erpm: (sign * ERPM_PER_MPS).round() as i32,
            accel_g: [0., 0., 1.],
            gyro_dps: [180., 0., 0.],
            ..Default::default()
        }));
        input.tov = Tov::Time(CuTime::from_millis(4));
        DecodeFeedback.process(&ctx, &input, &mut out).unwrap();
        assert_eq!(out.tov, input.tov);
        let m = out.payload().unwrap();
        assert_eq!(m.speed.value, sign);
        assert_eq!(m.imu.accel_z.value, 9.80665);
        assert_eq!(m.imu.gyro_x.value, std::f32::consts::PI);
        if sign > 0. {
            input.clear_payload();
        } else {
            input.payload_mut().as_mut().unwrap().fault = 1;
        }
        DecodeFeedback.process(&ctx, &input, &mut out).unwrap();
        assert!(out.payload().is_none());
    }
}
