//! Convert simulated chassis measurements to VESC sensor axes and wire units.
use crate::car::HZ;
use bevy::prelude::{Quat, Vec3};

pub(crate) const TICK_US: u64 = (1_000_000. / HZ) as u64;
const _: () = assert!(TICK_US as f64 * HZ == 1_000_000.);

pub(crate) fn sensor_axes(v: Vec3) -> [f32; 3] {
    [-v.z, -v.x, v.y].map(|x| (x * 1000.).round() / 1000.)
}

pub(crate) fn specific_force(q: Quat, v: Vec3, previous: Vec3) -> Vec3 {
    q.inverse() * ((v - previous) * HZ as f32 + Vec3::Y * 9.80665)
}

/// Avian boundary. Shaft speed in m/s, body specific force in m/s² and angular velocity in rad/s.
pub(crate) fn feedback(shaft: f32, specific: Vec3, omega: Vec3) -> cu_vesc::Feedback {
    cu_vesc::Feedback {
        erpm: (shaft * crate::control::actuation::ERPM_PER_MPS).round() as i32,
        decivolts: 111,
        fault: 0,
        accel_g: sensor_axes(specific).map(|a| a / 9.80665),
        gyro_dps: sensor_axes(omega).map(f32::to_degrees),
    }
}
