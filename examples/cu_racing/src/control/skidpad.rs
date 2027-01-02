//! Skidpad sensor fusion and circle control.
use crate::car::Controls;
use crate::lidar::LASER_OFFSET;
use crate::perception::measurements::Measurements;
use bevy::math::{Mat3, Quat, Vec2, Vec3, Vec3Swizzles};
use cu_hokuyo::{BEAMS, Scan, bearing};
use cu29::prelude::*;
use std::f32::consts::TAU;

// Surveyed panel centerlines in the pad frame (right and back, meters).
pub(crate) const PANELS: [(Vec2, Vec2); 6] = [
    (Vec2::new(-8., -5.), Vec2::new(-8., 2.)),
    (Vec2::new(-8., 2.), Vec2::new(-5., 6.)),
    (Vec2::new(-4., -7.), Vec2::new(2., -7.)),
    (Vec2::new(3., -6.), Vec2::new(6., -3.)),
    (Vec2::new(6., -2.), Vec2::new(6., 4.)),
    (Vec2::new(-3., 7.), Vec2::new(3., 7.)),
];
pub(crate) const DT: f32 = 1. / crate::car::HZ as f32;
pub(crate) const G: Vec3 = Vec3::new(0., 9.80665, 0.);
const RADIUS: f32 = 3.;
pub(crate) const CENTER: Vec2 = Vec2::new(-RADIUS, 0.);
pub(crate) const BRAKE: Controls = Controls {
    steer: 0.,
    pedal: -1.,
};

#[derive(Clone, Copy, Default, Debug, Reflect, serde::Serialize, serde::Deserialize)]
pub(crate) struct Pose {
    pub(crate) p: Vec3,
    pub(crate) q: Quat,
    pub(crate) v: Vec3,
}

impl Pose {
    pub(crate) fn predict(&mut self, force: Vec3, gyro: Vec3, dt: f32) {
        self.q = (self.q * Quat::from_scaled_axis(gyro * dt)).normalize();
        let acceleration = self.q * force - G;
        self.v += acceleration * dt;
        self.p += self.v * dt;
    }

    pub(crate) fn lateral_g(&self, force: Vec3) -> f32 {
        -(force - self.q.inverse() * G).x / G.y
    }

    pub(crate) fn body_velocity(&self) -> Vec3 {
        self.q.inverse() * self.v
    }

    fn register(&mut self, scan: &Scan, lag_us: u64, gyro: Vec3) -> bool {
        let mut correction = Vec3::ZERO;
        for _ in 0..3 {
            let mut h = Mat3::ZERO;
            let mut b = Vec3::ZERO;
            let mut matches = 0;
            let yaw = Quat::from_rotation_y(correction.z);
            for (i, range) in scan.ranges_mm.iter().copied().enumerate().step_by(6) {
                if !(60..=10000).contains(&range) {
                    continue;
                }
                let age = lag_us as f32 * 1e-6 + (1080 - i) as f32 * (0.01875 / 1080.);
                let ray = Quat::from_rotation_y(bearing(i)) * Vec3::NEG_Z;
                let rel = yaw
                    * self.q
                    * Quat::from_scaled_axis(-gyro * age)
                    * (LASER_OFFSET + ray * (f32::from(range) * 0.001))
                    - self.v * age;
                let point = (self.p + rel).xz() + correction.xy();
                let Some((normal, nearest)) = panel_match(point) else {
                    continue;
                };
                let residual = (nearest - point).dot(normal);
                let row = Vec3::new(normal.x, normal.y, rel.z * normal.x - rel.x * normal.y);
                let weighted = row * (0.06 / residual.abs().max(0.06));
                h += Mat3::from_cols(row * weighted.x, row * weighted.y, row * weighted.z);
                b += weighted * residual;
                matches += 1;
            }
            // A single wall cannot constrain translation along it.
            if matches < 16 || h.determinant() <= 1. {
                return false;
            }
            correction += h.inverse() * b;
        }
        let delta = Vec3::new(correction.x, 0., correction.y);
        if delta.length() > 0.4 || correction.z.abs() > 0.12 {
            return false;
        }
        self.p += delta * 0.65;
        self.v += delta * 1.8;
        self.q = (Quat::from_rotation_y(correction.z * 0.65) * self.q).normalize();
        true
    }
}

fn panel_match(point: Vec2) -> Option<(Vec2, Vec2)> {
    let mut best = 0.35_f32.powi(2);
    let mut result = None;
    for (a, b) in PANELS {
        let segment = b - a;
        let fraction = (point - a).dot(segment) / segment.length_squared();
        if !(0.02..=0.98).contains(&fraction) {
            continue;
        }
        let nearest = a + segment * fraction;
        let distance = nearest.distance_squared(point);
        if distance < best {
            best = distance;
            result = Some((segment.perp().normalize(), nearest));
        }
    }
    result
}

#[derive(Default, serde::Serialize, serde::Deserialize)]
enum Maneuver {
    #[default]
    Idle,
    Circle {
        angle: f32,
        swept: f32,
    },
    Braking,
    Finished,
    Lost,
}

impl Maneuver {
    fn command(&mut self, pose: &Pose, locked: bool) -> Option<Controls> {
        match self {
            Self::Idle => None,
            Self::Lost | Self::Finished => Some(BRAKE),
            Self::Braking => {
                if pose.v.xz().length() < 0.10 {
                    *self = Self::Finished;
                }
                Some(BRAKE)
            }
            Self::Circle { angle, swept } => {
                if !locked {
                    *self = Self::Lost;
                    return Some(BRAKE);
                }
                let radial = pose.p.xz() - CENTER;
                let next = (-radial.y).atan2(radial.x);
                *swept += (next - *angle + TAU / 2.).rem_euclid(TAU) - TAU / 2.;
                *angle = next;
                let remaining = (TAU - *swept) * RADIUS;
                if remaining < 0.11 {
                    *self = Self::Braking;
                    return Some(BRAKE);
                }
                let target = *angle + 0.28;
                let point = CENTER + RADIUS * Vec2::new(target.cos(), -target.sin());
                let offset = point - pose.p.xz();
                let local = pose.q.inverse() * Vec3::new(offset.x, 0., offset.y);
                let steer = (-2. * (crate::car::LF + crate::car::LR) * local.x)
                    .atan2(local.xz().length_squared())
                    / crate::car::STEERING_LOCK.raw();
                let target_speed = (2. * remaining).sqrt().clamp(0.30, 1.6);
                let pedal = 0.04 + 0.55 * (target_speed + pose.body_velocity().z);
                Some(Controls {
                    steer: steer.clamp(-1., 1.),
                    pedal: pedal.clamp(-0.45, 0.35),
                })
            }
        }
    }
}

#[derive(
    Clone,
    Copy,
    Debug,
    Default,
    PartialEq,
    Eq,
    Reflect,
    serde::Serialize,
    serde::Deserialize,
    bincode::Encode,
    bincode::Decode,
)]
pub(crate) enum Phase {
    #[default]
    Manual,
    Circle,
    Braking,
    Finished,
    Lost,
}

#[derive(
    Clone,
    Copy,
    Debug,
    Default,
    Reflect,
    serde::Serialize,
    serde::Deserialize,
    bincode::Encode,
    bincode::Decode,
)]
pub(crate) struct Estimate {
    #[bincode(with_serde)]
    pub(crate) pose: Pose,
    pub(crate) tracking: bool,
    pub(crate) phase: Phase,
}

#[derive(
    Clone,
    Copy,
    Debug,
    Default,
    Reflect,
    serde::Serialize,
    serde::Deserialize,
    bincode::Encode,
    bincode::Decode,
)]
pub(crate) struct Operator {
    pub(crate) manual: Controls,
    pub(crate) toggle: bool,
}

#[derive(Reflect)]
pub(crate) struct OperatorSource;
impl Freezable for OperatorSource {}
impl CuSrcTask for OperatorSource {
    type Resources<'r> = ();
    type Output<'m> = output_msg!(Operator);
    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self)
    }
    fn process(&mut self, _: &CuContext, out: &mut Self::Output<'_>) -> CuResult<()> {
        out.clear_payload();
        Ok(())
    }
}

#[derive(Default, Reflect, serde::Serialize, serde::Deserialize)]
pub(crate) struct Skidpad {
    fused: Pose,
    last_match: Option<CuTime>,
    last_imu: Option<CuTime>,
    #[reflect(ignore)]
    maneuver: Maneuver,
}
crate::state::freeze_state!(Skidpad);

impl Skidpad {
    fn toggle(&mut self, tracking: bool) {
        match self.maneuver {
            Maneuver::Circle { .. } | Maneuver::Braking => self.maneuver = Maneuver::Idle,
            _ if tracking
                && self.fused.p.xz().length() < 0.45
                && self.fused.v.xz().length() < 0.15
                && (self.fused.q * Vec3::NEG_Z).z < -0.9 =>
            {
                let radial = self.fused.p.xz() - CENTER;
                let angle = (-radial.y).atan2(radial.x);
                self.maneuver = Maneuver::Circle { angle, swept: 0. };
            }
            _ => {}
        }
    }

    fn phase(&self) -> Phase {
        match self.maneuver {
            Maneuver::Idle => Phase::Manual,
            Maneuver::Circle { .. } => Phase::Circle,
            Maneuver::Braking => Phase::Braking,
            Maneuver::Finished => Phase::Finished,
            Maneuver::Lost => Phase::Lost,
        }
    }
}

pub(crate) fn body_imu(f: &Measurements) -> (Vec3, Vec3) {
    let m = &f.imu;
    (
        Vec3::new(-m.accel_y.value, m.accel_z.value, -m.accel_x.value),
        Vec3::new(-m.gyro_y.value, m.gyro_z.value, -m.gyro_x.value),
    )
}

impl CuTask for Skidpad {
    type Resources<'r> = ();
    type Input<'m> = input_msg!('m, Measurements, Scan, Operator);
    type Output<'m> = output_msg!(Controls, Estimate);
    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self::default())
    }
    fn process(
        &mut self,
        _: &CuContext,
        (measurements, laser, operator): &Self::Input<'_>,
        (drive, estimate): &mut Self::Output<'_>,
    ) -> CuResult<()> {
        drive.tov = measurements.tov;
        estimate.tov = measurements.tov;
        let (Some(f), Tov::Time(now)) = (measurements.payload(), measurements.tov) else {
            drive.set_payload(BRAKE);
            estimate.clear_payload();
            self.maneuver = Maneuver::Lost;
            return Ok(());
        };
        let (force, gyro) = body_imu(f);
        let dt = self.last_imu.replace(now).map_or(DT, |last| {
            if now > last {
                (now - last).as_micros() as f32 * 1e-6
            } else {
                0.
            }
        });
        if dt <= 0. || dt > 0.025 {
            self.maneuver = Maneuver::Lost;
            drive.set_payload(BRAKE);
            estimate.clear_payload();
            return Ok(());
        }
        self.fused.predict(force, gyro, dt);
        if let (Some(scan), Tov::Range(range)) = (laser.payload(), laser.tov)
            && scan.ranges_mm.len() == BEAMS
            && range.end <= now
            && (now - range.end).as_micros() <= crate::lidar::SCAN_PERIOD_US
            && self
                .fused
                .register(scan, (now - range.end).as_micros(), gyro)
        {
            self.last_match = Some(range.end);
        }
        let tracking = self
            .last_match
            .is_some_and(|last| (now - last).as_millis() <= 100);
        if let Some(operator) = operator.payload() {
            if operator.toggle {
                self.toggle(tracking);
            }
            drive.set_payload(
                self.maneuver
                    .command(&self.fused, tracking)
                    .unwrap_or(operator.manual),
            );
        } else {
            drive.set_payload(BRAKE);
            self.maneuver = Maneuver::Lost;
        }
        estimate.set_payload(Estimate {
            pose: self.fused,
            tracking,
            phase: self.phase(),
        });
        Ok(())
    }
}
