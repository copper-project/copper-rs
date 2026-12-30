//! Survey dead reckoning and scan-to-map localization share the same IMU integration.
use crate::{
    mapping::Road, mapping::track_builder::CompletedTrack, perception::corridor::Observation,
    perception::measurements::Measurements,
};
use bevy::math::{Mat3, Quat, Vec3, Vec3Swizzles};
use bincode::{Decode, Encode};
use cu_hokuyo::{BEAMS, Scan};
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
    pub station: usize,
    pub(crate) missing: usize,
    ticks: usize,
}
impl VehicleState {
    pub(crate) fn lost(&self) -> bool {
        // More than 200 ms without a usable corridor or scan match.
        self.missing > 50
    }

    fn predict(&mut self, f: &Measurements, survey: bool) -> f32 {
        let imu = &f.imu;
        let shaft = f.speed.value;
        self.missing += 1;
        self.ticks += 1;

        // Convert forward / left / up into right / up / back.
        let w = Vec3::new(-imu.gyro_y.value, imu.gyro_z.value, -imu.gyro_x.value);
        let a = Vec3::new(-imu.accel_y.value, imu.accel_z.value, -imu.accel_x.value);
        self.rotation = (self.rotation * Quat::from_scaled_axis(w * DT)).normalize();
        self.velocity += (self.rotation * a - Vec3::Y * 9.80665) * DT;

        let front = self.rotation * Vec3::NEG_Z;
        let speed = self.velocity.dot(front);
        let weight = if survey { 0.08 } else { 0.001 };
        self.velocity += front * (shaft - speed).clamp(-0.5, 0.5) * weight;
        if survey {
            let right = self.rotation * Vec3::X;
            let up = self.rotation * Vec3::Y;
            self.velocity -= right * (self.velocity.dot(right) + 0.15 * w.y) * 0.05;
            self.velocity -= up * self.velocity.dot(up) * 0.05;
        }
        self.position += self.velocity * DT;
        self.distance += Length::new::<meter>(speed * DT);

        w.y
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
            self.state.predict(f, true);
            if matches!(corridor.payload(), Some(Observation::Visible(_))) {
                self.state.missing = 0;
            }
            out.set_payload(self.state.clone());
        }

        Ok(())
    }
}
#[derive(Default, Reflect, serde::Serialize, serde::Deserialize)]
pub struct Localization {
    pub state: VehicleState,
    #[reflect(ignore)]
    pub road: Option<Road>,
    #[serde(skip)]
    pub matches: Vec<(Vec3, Vec3)>,
}
crate::state::freeze_state!(Localization);

impl CuTask for Localization {
    type Resources<'r> = ();
    type Input<'m> = input_msg!('m, Measurements, Scan, CompletedTrack);
    type Output<'m> = output_msg!(VehicleState);
    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self::default())
    }
    fn process(
        &mut self,
        _: &CuContext,
        (measurements, scan, track_event): &Self::Input<'_>,
        out: &mut Self::Output<'_>,
    ) -> CuResult<()> {
        out.tov = measurements.tov;
        out.clear_payload();
        if let Some(track) = track_event.payload() {
            // The survey integrated the crossing sample. Predict from it with this new sample.
            self.road = Some(track.road.clone());
            self.state = track.start.clone();
        }
        if let (Some(road), Some(f)) = (&self.road, measurements.payload()) {
            let yaw = self.state.predict(f, false);
            if let Some(scan) = scan.payload().filter(|s| s.ranges_mm.len() == BEAMS)
                && self.state.register(scan, yaw, road, &mut self.matches)
            {
                self.state.missing = 0;
            }
        } else {
            return Ok(());
        }
        out.set_payload(self.state.clone());

        Ok(())
    }
}
impl VehicleState {
    // Robust point-to-line ICP. The inertial prior regularizes translation
    // along straight walls, where the laser cannot measure forward motion.
    fn register(
        &mut self,
        scan: &Scan,
        yaw: f32,
        road: &[crate::track::Section],
        matches: &mut Vec<(Vec3, Vec3)>,
    ) -> bool {
        let n = road.len();
        let base = crate::track::nearest_station(road, self.position, self.station);
        self.station = base;
        // Walls constrain horizontal pose only. Tie vertical drift to the
        // surveyed elevation profile, without changing horizontal dynamics.
        self.position.y = road[base].center.y;
        self.velocity.y *= 0.95;
        let mut correction = Vec3::ZERO;
        for _ in 0..3 {
            let mut h = Mat3::from_diagonal(Vec3::new(0.6, 0.6, 16.));
            let mut b = Vec3::ZERO;
            matches.clear();
            for i in (0..BEAMS).step_by(8) {
                let d = scan.ranges_mm[i] as f32 * 0.001;
                if !(0.06..4.5).contains(&d) {
                    continue;
                }
                let age = (self.ticks as u64 * crate::sensors::TICK_US
                    % crate::lidar::SCAN_PERIOD_US) as f32
                    * 1e-6
                    + (BEAMS - 1 - i) as f32
                        * (crate::lidar::SWEEP_US as f32 * 1e-6 / (BEAMS - 1) as f32);
                let ray = Quat::from_rotation_y(cu_hokuyo::bearing(i)) * Vec3::NEG_Z;
                let rel = Quat::from_rotation_y(correction.z - age * yaw)
                    * self.rotation
                    * (crate::lidar::LASER_OFFSET + d * ray)
                    - self.velocity * age;
                let point = self.position + rel + Vec3::new(correction.x, 0., correction.y);
                let mut best = 0.32f32.powi(2);
                let mut pair = None;
                for j in 0..101 {
                    let station = (base + n + j - 50) % n;
                    let section = road[station];
                    let normal = section.right;
                    let [left, right] = section.limits;
                    let cross = (point - section.center).dot(normal);
                    let side = usize::from(cross >= (right - left) * 0.5);
                    let wall = section.wall(side);
                    let dist = point.xz().distance_squared(wall.xz());
                    if dist < best {
                        best = dist;
                        pair = Some((station, side, wall));
                    }
                }
                if let Some((station, side, wall)) = pair {
                    let section = road[station];
                    let before = road[(station + n - 2) % n];
                    let after = road[(station + 2) % n];
                    let normal = if (before.limits[side] - after.limits[side]).abs() < 0.02 {
                        section.right
                    } else {
                        (after.wall(side) - before.wall(side))
                            .cross(Vec3::Y)
                            .normalize_or(section.right)
                    };
                    let residual = (wall - point).dot(normal);
                    let row = Vec3::new(normal.x, normal.z, rel.cross(normal).y);
                    let weight = 0.05 / residual.abs().max(0.05);
                    let a = row * weight;
                    h += Mat3::from_cols(row * a.x, row * a.y, row * a.z);
                    b += a * residual;
                    matches.push((point, wall));
                }
            }
            if matches.len() < 12 {
                return false;
            }
            correction += h.inverse() * b;
        }
        let delta = Vec3::new(correction.x, 0., correction.y).clamp_length_max(0.12);
        self.position += delta * 0.55;
        self.velocity += delta * 1.2;
        self.rotation =
            Quat::from_rotation_y(correction.z.clamp(-0.03, 0.03) * 0.18) * self.rotation;
        true
    }
}

#[test]
fn gravity_cancellation_and_body_frame_motion() {
    let mut state = VehicleState::default();
    let mut f = Measurements::default();
    f.imu.accel_z.value = 9.80665;
    for _ in 0..250 {
        state.predict(&f, true);
    }
    assert_eq!(state.position, Vec3::ZERO);
    state.velocity = Vec3::NEG_Z;
    f.speed.value = 1.;
    for _ in 0..250 {
        state.predict(&f, true);
    }
    assert!((state.position.z + 1.).abs() < 1e-5);
    f.imu.gyro_z.value = std::f32::consts::FRAC_PI_2;
    for _ in 0..250 {
        state.predict(&f, false);
    }
    assert!((state.rotation * Vec3::NEG_Z - Vec3::NEG_X).length() < 1e-5);
}
