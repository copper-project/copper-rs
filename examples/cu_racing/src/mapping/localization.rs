//! Survey dead reckoning using the IMU and shaft speed.
use crate::{perception::corridor::Observation, perception::measurements::Measurements};
use bevy::math::{Quat, Vec3};
use bincode::{Decode, Encode};
use cu29::prelude::*;
use cu29::units::si::{f32::Length, length::meter};

const DT: f32 = 1. / crate::car::HZ as f32;

#[derive(Default, Debug, Clone, Encode, Decode, serde::Serialize, serde::Deserialize, Reflect)]
pub struct VehicleState {
    // Bevy survey frame, in meters and meters per second. Forward is -Z.
    #[bincode(with_serde)]
    pub position: Vec3,
    #[bincode(with_serde)]
    pub rotation: Quat,
    #[bincode(with_serde)]
    pub velocity: Vec3,
    pub distance: Length,
    pub(crate) missing: usize,
}
impl VehicleState {
    pub(crate) fn lost(&self) -> bool {
        // More than 200 ms without a usable corridor or scan match.
        self.missing > 50
    }

    fn predict(&mut self, f: &Measurements) {
        let imu = &f.imu;
        let shaft = f.speed.value;
        self.missing += 1;

        // Convert forward / left / up into right / up / back.
        let w = Vec3::new(-imu.gyro_y.value, imu.gyro_z.value, -imu.gyro_x.value);
        let a = Vec3::new(-imu.accel_y.value, imu.accel_z.value, -imu.accel_x.value);
        self.rotation = (self.rotation * Quat::from_scaled_axis(w * DT)).normalize();
        self.velocity += (self.rotation * a - Vec3::Y * 9.80665) * DT;

        let front = self.rotation * Vec3::NEG_Z;
        let speed = self.velocity.dot(front);
        self.velocity += front * (shaft - speed).clamp(-0.5, 0.5) * 0.08;
        let right = self.rotation * Vec3::X;
        let up = self.rotation * Vec3::Y;
        self.velocity -= right * (self.velocity.dot(right) + 0.15 * w.y) * 0.05;
        self.velocity -= up * self.velocity.dot(up) * 0.05;
        self.position += self.velocity * DT;
        self.distance += Length::new::<meter>(speed * DT);
    }
}

#[derive(Default, Reflect, serde::Serialize, serde::Deserialize)]
pub struct SurveyOdometry {
    pub state: VehicleState,
}
crate::state::freeze_state!(SurveyOdometry);

impl CuTask for SurveyOdometry {
    type Resources<'r> = ();
    type Input<'m> = input_msg!('m, Measurements, Observation);
    type Output<'m> = output_msg!(VehicleState);
    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self::default())
    }
    fn process(
        &mut self,
        _: &CuContext,
        (measurements, corridor): &Self::Input<'_>,
        out: &mut Self::Output<'_>,
    ) -> CuResult<()> {
        out.tov = measurements.tov;
        out.clear_payload();
        if let Some(f) = measurements.payload() {
            self.state.predict(f);
            if matches!(corridor.payload(), Some(Observation::Visible(_))) {
                self.state.missing = 0;
            }
            out.set_payload(self.state.clone());
        }

        Ok(())
    }
}
#[test]
fn gravity_cancellation_and_body_frame_motion() {
    let mut state = VehicleState::default();
    let mut f = Measurements::default();
    f.imu.accel_z.value = 9.80665;
    for _ in 0..250 {
        state.predict(&f);
    }
    assert_eq!(state.position, Vec3::ZERO);
    state.velocity = Vec3::NEG_Z;
    f.speed.value = 1.;
    for _ in 0..250 {
        state.predict(&f);
    }
    assert!((state.position.z + 1.).abs() < 1e-5);
    f.imu.gyro_z.value = std::f32::consts::FRAC_PI_2;
    for _ in 0..250 {
        state.predict(&f);
    }
    assert!((state.rotation * Vec3::NEG_Z - Vec3::NEG_X).length() < 1e-5);
}
