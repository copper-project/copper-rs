//! Local survey frame starts at the grid. No simulator pose or course input.
#[cfg(feature = "pursuit")]
pub(crate) mod racing_line;
use crate::drivetrain::{BRAKE_AMPS, CURRENT_LIMIT, GEAR, RADIUS};
#[cfg(all(feature = "twin", not(feature = "pursuit")))]
use crate::optimizer::PredictedPose;
use crate::{car::Controls, track::Section};
use bevy::prelude::*;
use bincode::{Decode, Encode};
use cu_hokuyo::Scan;
use cu_sensor_payloads::ImuPayload;
use cu_vesc::{Drive, Feedback};
use cu29::prelude::{
    ComponentConfig, CuContext, CuMsg, CuResult, CuTask, Freezable, input_msg, output_msg,
};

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

const DT: f32 = 0.004;

#[derive(Default, serde::Serialize, serde::Deserialize)]
pub struct Mission {
    pub position: Vec3,
    pub rotation: Quat,
    pub velocity: Vec3,
    survey_bonus: f32,
    pub trace: Vec<Vec3>,
    pub distance: f32,
    steer: f32,
    pub road: Vec<Section>,
    #[cfg(feature = "pursuit")]
    #[serde(skip)]
    pub racing_line: Vec<Vec3>,

    missing: usize,
    pub stopped: bool,
    #[serde(skip)]
    pub matches: Vec<(Vec3, Vec3)>,
    ticks: usize,
    station: usize,
}

// Keep 3 m of preview at corner entry plus 0.8 m for response delay.
fn survey_speed(sight: f32, steer: f32) -> f32 {
    let braking_distance = (sight - 3.8).max(0.);
    let limit = (3.0_f32.powi(2) + 2. * 3. * braking_distance)
        .sqrt()
        .min(4.);
    3. + (limit - 3.) * (1. - steer.abs() / 0.12).clamp(0., 1.)
}

impl Mission {
    fn update(&mut self, scan: Option<&Scan>, imu: &ImuPayload, shaft: f32) {
        self.missing += 1;
        self.ticks += 1;

        // Convert forward / left / up into right / up / back.
        let w = Vec3::new(-imu.gyro_y.value, imu.gyro_z.value, -imu.gyro_x.value);
        let a = Vec3::new(-imu.accel_y.value, imu.accel_z.value, -imu.accel_x.value);
        self.rotation = (self.rotation * Quat::from_scaled_axis(w * DT)).normalize();
        self.velocity += (self.rotation * a - Vec3::Y * 9.80665) * DT;

        let front = self.rotation * Vec3::NEG_Z;
        let speed = self.velocity.dot(front);
        let weight = if self.road.is_empty() { 0.08 } else { 0.001 };
        self.velocity += front * (shaft - speed).clamp(-0.5, 0.5) * weight;
        if self.road.is_empty() {
            let right = self.rotation * Vec3::X;
            let up = self.rotation * Vec3::Y;
            self.velocity -= right * (self.velocity.dot(right) + 0.15 * w.y) * 0.05;
            self.velocity -= up * self.velocity.dot(up) * 0.05;
        }
        self.position += self.velocity * DT;
        self.distance += speed * DT;
        if let Some(scan) = scan
            && scan.ranges_mm.len() == 1081
        {
            if !self.road.is_empty() {
                if self.register(scan, w.y) {
                    self.missing = 0;
                }
            } else if self.survey(scan) {
                self.missing = 0;
            }
        }
        if self.missing > 12 {
            self.survey_bonus = 0.;
        }
        self.stopped |= self.missing > 50;
    }

    fn survey(&mut self, scan: &Scan) -> bool {
        let side = |step: usize| {
            let mut samples: [u16; 9] = scan.ranges_mm[step - 4..=step + 4].try_into().unwrap();
            samples.sort_unstable();
            samples[4] as f32 * 0.001
        };
        let (l, r) = (side(900), side(180));
        // A crest can lift the scan plane clear of one border. Use the
        // near wall and nominal corridor width until both return.
        let midpoint = |left: f32, right: f32| {
            let ok = |x: f32| (0.06..2.2).contains(&x);
            match (ok(left), ok(right)) {
                (true, true) => Some((right - left) * 0.5),
                (true, false) => Some(1.2 - left),
                (false, true) => Some(right - 1.2),
                _ => None,
            }
        };
        let Some(offset) = midpoint(l, r) else {
            self.survey_bonus = 0.;
            return false;
        };
        let ahead = midpoint(side(800) * 0.9063, side(280) * 0.9063).unwrap_or(offset);
        self.steer = (-1.25 * offset - 1.5 * (ahead - offset)).clamp(-1., 1.);
        // Two fans at ±12° see both walls about 5.8 m away on a straight.
        // A close wall, lost return or large steering correction removes
        // the speed bonus. Increase it by at most 2 m/s² at 40 Hz.
        let mut sight = side(492).min(side(588)) * 12_f32.to_radians().cos();
        // A straight can extend beyond the scanner range. Only actual
        // returns in the central fan shorten the preview.
        for step in [516, 540, 564] {
            let range = side(step);
            if range > 0. {
                sight = sight.min(range);
            }
        }
        let target = survey_speed(sight, self.steer);
        self.survey_bonus = (self.survey_bonus + 0.05).min(target - 3.);
        let center = self.position + self.rotation * Vec3::new(offset, 0., -0.12);
        if self.trace.last().is_none_or(|p| p.distance(center) > 0.075) {
            self.trace.push(center);
        }
        if self.distance > 30.
            && center.x.abs() < 6.
            && center.z.abs() < 6.
            && (self.rotation * Vec3::NEG_Z).z < -0.9
            && center.z < 0.
            && self.trace[self.trace.len() - 2].z >= 0.
        {
            self.distance = 0.;
            let offset = center - self.trace[0];
            self.position -= offset;
            let n = self.trace.len() - 1;
            for (i, p) in self.trace.iter_mut().enumerate() {
                *p -= offset * (i as f32 / n as f32);
            }
            self.road = resample(&self.trace);
            #[cfg(feature = "pursuit")]
            {
                self.racing_line = racing_line::solve(&self.road);
            }
            self.trace.clear();
        }
        true
    }

    // Robust point-to-line ICP. The inertial prior regularizes translation
    // along straight walls, where the laser cannot measure forward motion.
    fn register(&mut self, scan: &Scan, yaw: f32) -> bool {
        let n = self.road.len();
        let base = crate::track::nearest_station(&self.road, self.position, self.station);
        self.station = base;
        // Walls constrain horizontal pose only. Tie vertical drift to the
        // surveyed elevation profile, without changing horizontal dynamics.
        self.position.y = self.road[base].center.y;
        self.velocity.y *= 0.95;
        let mut correction = Vec3::ZERO;
        for _ in 0..3 {
            let mut h = Mat3::from_diagonal(Vec3::new(0.6, 0.6, 16.));
            let mut b = Vec3::ZERO;
            self.matches.clear();
            for i in (0..1081).step_by(8) {
                let d = scan.ranges_mm[i] as f32 * 0.001;
                if !(0.06..4.5).contains(&d) {
                    continue;
                }
                let age =
                    (self.ticks * 4 % 25) as f32 * 0.001 + (1080 - i) as f32 * (0.01875 / 1080.);
                let ray = Quat::from_rotation_y(cu_hokuyo::bearing(i)) * Vec3::NEG_Z;
                let rel = Quat::from_rotation_y(correction.z - age * yaw)
                    * self.rotation
                    * (Vec3::new(0., 0.13, -0.12) + d * ray)
                    - self.velocity * age;
                let point = self.position + rel + Vec3::new(correction.x, 0., correction.y);
                let mut best = 0.32f32.powi(2);
                let mut pair = None;
                for j in 0..101 {
                    let section = self.road[(base + n + j - 50) % n];
                    let normal = section.right;
                    let wall = section.center
                        + normal * 1.2 * (point - section.center).dot(normal).signum();
                    let dist = point.xz().distance_squared(wall.xz());
                    if dist < best {
                        best = dist;
                        pair = Some((normal, wall));
                    }
                }
                if let Some((normal, wall)) = pair {
                    let residual = (wall - point).dot(normal);
                    let row = Vec3::new(normal.x, normal.z, rel.cross(normal).y);
                    let weight = 0.05 / residual.abs().max(0.05);
                    let a = row * weight;
                    h += Mat3::from_cols(row * a.x, row * a.y, row * a.z);
                    b += a * residual;
                    self.matches.push((point, wall));
                }
            }
            if self.matches.len() < 12 {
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

pub(crate) const STATION_SPACING: f32 = 0.1;

fn resample(points: &[Vec3]) -> Vec<Section> {
    let mut arc = vec![0.];
    for w in points.windows(2) {
        arc.push(arc.last().unwrap() + w[0].distance(w[1]));
    }
    let len = *arc.last().unwrap();
    let n = (len / STATION_SPACING).round() as usize;
    let mut p: Vec<_> = (0..n)
        .map(|i| {
            let s = i as f32 * len / n as f32;
            let j = arc.partition_point(|&a| a <= s) - 1;
            points[j].lerp(points[j + 1], (s - arc[j]) / (arc[j + 1] - arc[j]))
        })
        .collect();
    for _ in 0..3 {
        p = (0..n)
            .map(|i| (0..9).map(|j| p[(i + n + j - 4) % n]).sum::<Vec3>() / 9.)
            .collect();
    }
    (0..n)
        .map(|i| Section {
            center: p[i],
            right: (p[(i + 1) % n] - p[(i + n - 1) % n])
                .cross(Vec3::Y)
                .normalize(),
        })
        .collect()
}

pub(crate) trait Race:
    bevy::reflect::TypePath + Send + Sync + Default + Encode + Decode<()>
{
    type Calibration: Default + Send + Sync + 'static;
    #[cfg(any(test, feature = "twin"))]
    const LABEL: &'static str;
    fn command(
        &mut self,
        state: &Mission,
        calibration: &Self::Calibration,
        #[cfg(all(feature = "twin", not(feature = "pursuit")))] prediction: Option<
            &mut Vec<PredictedPose>,
        >,
    ) -> Option<Controls>;
}

#[cfg(not(feature = "pursuit"))]
impl Race for crate::optimizer::Optimizer {
    type Calibration = crate::optimizer::Model;
    #[cfg(any(test, feature = "twin"))]
    const LABEL: &'static str = "LIDAR   2 s MPCC";
    fn command(
        &mut self,
        m: &Mission,
        model: &Self::Calibration,
        #[cfg(feature = "twin")] prediction: Option<&mut Vec<PredictedPose>>,
    ) -> Option<Controls> {
        let body = m.rotation.inverse() * m.velocity;
        let mut nav = cu_racing_driver::predictor::State::default();
        nav.east = -m.position.z;
        nav.north = -m.position.x;
        nav.yaw = crate::optimizer::heading(m.rotation);
        nav.forward = -body.z;
        nav.left = -body.x;
        let c = self.drive(
            &nav,
            &m.road,
            model,
            #[cfg(feature = "twin")]
            prediction,
        )?;
        Some(Controls {
            steer: c.angle.get::<cu29::units::si::angle::radian>() / 0.4189,
            pedal: c.pedal,
        })
    }
}

/// Pure pursuit of the optimized survey line, with a conservative speed target.
#[derive(Default, Encode, Decode, bevy::reflect::TypePath)]
#[cfg(feature = "pursuit")]
pub(crate) struct PurePursuit;
#[cfg(feature = "pursuit")]
impl Race for PurePursuit {
    type Calibration = ();
    #[cfg(any(test, feature = "twin"))]
    const LABEL: &'static str = "LIDAR   Pure pursuit";
    fn command(&mut self, m: &Mission, _: &()) -> Option<Controls> {
        let speed = -(m.rotation.inverse() * m.velocity).z;
        let lookahead = (0.65 + 0.14 * speed).clamp(0.8, 1.6);
        let n = m.racing_line.len();
        let target = (1..=30)
            .map(|i| m.racing_line[(m.station + i) % n] - m.position)
            .find(|d| d.length() >= lookahead)?;
        let local = m.rotation.inverse() * target;
        if local.z >= 0. {
            return None;
        }
        let angle =
            (-2. * (crate::car::LF + crate::car::LR) * local.x).atan2(local.xz().length_squared());
        let grade = (m.rotation * Vec3::NEG_Z).y;
        Some(Controls {
            steer: (angle / 0.4189).clamp(-1., 1.),
            pedal: (0.55 * (4. - speed) + 0.04 + 0.65 * grade).clamp(-0.6, 0.45),
        })
    }
}

#[derive(cu29::prelude::Reflect)]
#[reflect(no_field_bounds, from_reflect = false)]
pub(crate) struct Driver<C: Race> {
    #[reflect(ignore)]
    pub mission: Mission,
    #[reflect(ignore)]
    control: C,
    #[reflect(ignore)]
    calibration: C::Calibration,
    #[cfg(all(feature = "twin", not(feature = "pursuit")))]
    #[reflect(ignore)]
    pub prediction: Option<Vec<PredictedPose>>,
}

#[cfg(any(test, feature = "twin"))]
impl<C: Race> Driver<C> {
    pub fn status(&self) -> &'static str {
        match &self.mission {
            m if m.stopped => "LIDAR   Stopped",
            m if m.road.is_empty() => "SURVEY",
            _ => C::LABEL,
        }
    }
}
impl<C: Race> Freezable for Driver<C> {
    fn freeze<E: bincode::enc::Encoder>(
        &self,
        e: &mut E,
    ) -> Result<(), bincode::error::EncodeError> {
        bincode::serde::Compat(&self.mission).encode(e)?;
        self.control.encode(e)
    }
    fn thaw<D: bincode::de::Decoder>(
        &mut self,
        d: &mut D,
    ) -> Result<(), bincode::error::DecodeError> {
        self.mission = bincode::serde::Compat::decode(d)?.0;
        #[cfg(feature = "pursuit")]
        {
            self.mission.racing_line = racing_line::solve(&self.mission.road);
        }
        self.control = Decode::decode(&mut d.with_context(()))?;
        Ok(())
    }
}
impl<C: Race + 'static> CuTask for Driver<C> {
    type Resources<'r> = ();
    type Input<'m> = input_msg!('m, Scan, Feedback);
    type Output<'m> = output_msg!(Drive);
    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self {
            mission: default(),
            control: default(),
            calibration: default(),
            #[cfg(all(feature = "twin", not(feature = "pursuit")))]
            prediction: None,
        })
    }
    fn process(
        &mut self,
        _: &CuContext,
        input: &Self::Input<'_>,
        out: &mut Self::Output<'_>,
    ) -> CuResult<()> {
        let m = &mut self.mission;
        out.tov = input.1.tov;
        let mut command = None;
        if let Some(f) = input.1.payload().filter(|f| f.fault == 0) {
            let speed = (f.erpm as f32 / ERPM_PER_MPS * 100.).round() / 100.;
            let imu = ImuPayload::from_raw(
                f.accel_g.map(|a| a * 9.80665),
                f.gyro_dps.map(f32::to_radians),
                20.,
            );
            m.update(input.0.payload(), &imu, speed);
            if !m.stopped {
                command = if !m.road.is_empty() {
                    self.control.command(
                        m,
                        &self.calibration,
                        #[cfg(all(feature = "twin", not(feature = "pursuit")))]
                        self.prediction.as_mut(),
                    )
                } else {
                    let grade = (m.rotation * Vec3::NEG_Z).y;
                    let pedal = if m.trace.is_empty() {
                        0.
                    } else {
                        (0.55 * (3. + m.survey_bonus - speed) + 0.04 + 0.65 * grade)
                            .clamp(-0.45, 0.35)
                    };
                    Some(Controls {
                        steer: m.steer,
                        pedal,
                    })
                };
            }
        }
        m.stopped |= command.is_none();
        out.set_payload(
            command
                .unwrap_or(Controls {
                    steer: 0.,
                    pedal: -1.,
                })
                .into(),
        );
        Ok(())
    }
}

#[cfg(not(feature = "pursuit"))]
pub(crate) type Mpcc = Driver<crate::optimizer::Optimizer>;
#[cfg(feature = "pursuit")]
pub(crate) type Pursuit = Driver<PurePursuit>;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn survey_only_accelerates_with_clear_preview() {
        let mut mission = Mission::default();
        let mut scan = Scan {
            ranges_mm: vec![0; 1081],
        };
        for step in [180, 900] {
            scan.ranges_mm[step - 4..=step + 4].fill(1200);
        }
        for step in [492, 588] {
            scan.ranges_mm[step - 4..=step + 4].fill(5750);
        }
        for step in [540, 492, 588] {
            for _ in 0..21 {
                assert!(mission.survey(&scan));
            }
            assert_eq!(mission.survey_bonus, 1.);
            scan.ranges_mm[step - 4..=step + 4].fill(if step == 540 { 3500 } else { 0 });
            assert!(mission.survey(&scan));
            assert_eq!(mission.survey_bonus, 0.);
            scan.ranges_mm[step - 4..=step + 4].fill(if step == 540 { 0 } else { 5750 });
        }
        assert_eq!(survey_speed(6., 0.2), 3.);
        assert!(survey_speed(4.3, 0.) > 3. && survey_speed(4.3, 0.) < 4.);
    }
}
