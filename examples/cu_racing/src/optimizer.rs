//! Two-second shooting controller for the visual simulator and lap campaigns.
use crate::car::Controls;
use crate::{
    SkidpadResponses,
    car::{Aerodynamics, Alignment, START},
    predictor::State,
    tires::Tires,
};
use bevy::prelude::{Quat, Vec3, Vec3Swizzles};
use cu_racing_driver::track::Drive;
use cu29::units::si::angle::radian;
use cu29::units::si::f32::Angle;
#[cfg(test)]
use std::time::Instant;
pub(crate) struct Model {
    tires: Tires<'static>,
    aero: Aerodynamics,
    alignment: Alignment,
}
impl Default for Model {
    fn default() -> Self {
        Self {
            tires: SkidpadResponses::embedded().tires,
            aero: Aerodynamics::default(),
            alignment: Alignment::default(),
        }
    }
}

#[derive(Clone)]
pub(crate) struct Estimate {
    pub(crate) body: State,
    pub(crate) pending: [Drive; 2],
}

impl Default for Estimate {
    fn default() -> Self {
        Self {
            body: State {
                position: START,
                rotation: Quat::IDENTITY,
                velocity: Vec3::ZERO,
                omega: Vec3::ZERO,
                motor: Default::default(),
                steering: 0.,
            },
            pending: Default::default(),
        }
    }
}
pub(crate) fn heading(q: Quat) -> f32 {
    let nose = q * Vec3::NEG_Z;
    (-nose.x).atan2(-nose.z)
}
impl Estimate {
    pub(crate) fn observe(&mut self, n: &cu_racing_driver::predictor::State) {
        let s = &mut self.body;
        let delta = n.yaw - heading(s.rotation);
        let correction = Quat::from_rotation_y(delta);
        s.rotation = (correction * s.rotation).normalize();
        s.omega = correction * s.omega;
        // Correct only the rate residual. Differentiating the whole heading
        // and low-pass filtering it delays the rapid yaw change on turn-in.
        s.omega.y += 0.3
            * (delta.sin().atan2(delta.cos()) / cu_racing_driver::predictor::DT).clamp(-12., 12.);
        s.position.x = -n.north;
        s.position.z = -n.east;
        // Preserve predicted vertical velocity in the road frame.
        let planar = s.rotation * Vec3::new(-n.left, 0., -n.forward);
        let up = s.rotation * Vec3::Y;
        s.velocity = planar + up * ((s.velocity.y - planar.y) / up.y);
    }
    #[cfg(test)]
    pub(crate) fn issue<const STEPS: usize>(&mut self, c: Drive, m: &Model) {
        self.try_issue::<STEPS>(c, m).unwrap();
    }
    fn try_issue<const STEPS: usize>(&mut self, c: Drive, m: &Model) -> Result<(), &'static str> {
        let [applied, next] = self.pending;
        self.pending = [next, c];
        let input = Controls {
            steer: applied.angle.get::<radian>() / 0.4189,
            pedal: applied.pedal,
        };
        self.body
            .tick::<STEPS>(input, &m.tires, &m.alignment, &m.aero)
    }
}

pub(crate) const FULL: usize = crate::drivetrain::MOTOR_STEPS;
pub(crate) const FAST: usize = 4;
// Follow each predicted position along the locally nearest road sections.
#[derive(Clone, Copy)]
pub(crate) struct Grade<'a> {
    pub(crate) road: &'a [crate::track::Section],
    pub(crate) index: usize,
}
impl Grade<'_> {
    pub(crate) fn gravity(&mut self, p: Vec3) -> Vec3 {
        let n = self.road.len();
        let distance = |i: usize| (self.road[i].center - p).xz().length_squared();
        loop {
            let i = self.index;
            let a = (i + n - 1) % n;
            let b = (i + 1) % n;
            if distance(a) < distance(i) {
                self.index = a;
            } else if distance(b) < distance(i) {
                self.index = b;
            } else {
                let tangent = (self.road[b].center - self.road[a].center).normalize();
                let h = tangent.with_y(0.).normalize();
                return (-h * tangent.y - Vec3::Y * tangent.xz().length()) * 9.81;
            }
        }
    }
}

pub(crate) fn propagate(
    s: &mut State,
    c: Drive,
    ticks: usize,
    m: &Model,
    grade: &mut Option<Grade>,
) -> Result<(), &'static str> {
    let input = Controls {
        steer: c.angle.get::<radian>() / 0.4189,
        pedal: c.pedal,
    };
    let dt = ticks as f32 / 250.;
    let gravity = grade
        .as_mut()
        .map_or(Vec3::NEG_Y * 9.81, |g| g.gravity(s.position));
    match ticks {
        1 => s.advance::<FAST>(input, &m.tires, &m.alignment, &m.aero, dt, gravity),
        2 => s.advance::<4>(input, &m.tires, &m.alignment, &m.aero, dt, gravity),
        3 => s.advance::<6>(input, &m.tires, &m.alignment, &m.aero, dt, gravity),
        4 => s.advance::<8>(input, &m.tires, &m.alignment, &m.aero, dt, gravity),
        _ => unreachable!(),
    }
}

const HORIZON: usize = 500;
const N: usize = HORIZON.div_ceil(PERIOD);
const PERIOD: usize = 5;
type Inputs = [[f32; 2]; N];

pub(crate) struct Optimizer {
    model: Model,
    estimate: Estimate,
    survey: Vec<crate::track::Section>,
    index: usize,
    warm: Inputs,
    issued: Drive,
    tick: usize,
    #[cfg(test)]
    times: Vec<f64>,
    #[cfg(test)]
    slip: f32,
}

impl Optimizer {
    pub(crate) fn new() -> Self {
        Self::from_survey(crate::laguna::course().road)
    }

    pub(crate) fn from_survey(survey: Vec<crate::track::Section>) -> Self {
        Self {
            model: Model::default(),
            estimate: Estimate::default(),
            survey,
            index: 0,
            warm: [[0., 0.]; N],
            issued: Drive::default(),
            tick: 0,
            #[cfg(test)]
            times: Vec::new(),
            #[cfg(test)]
            slip: 0.,
        }
    }

    pub(crate) fn started(&self) -> bool {
        self.tick > 0
    }

    pub(crate) fn drive(&mut self, packet: &cu_gnss_imu::Navigation) -> Option<Drive> {
        let mut nav = cu_racing_driver::predictor::State::default();
        nav.observe(packet, None);
        if self.tick == 0 {
            self.estimate.body.rotation = Quat::from_rotation_y(nav.yaw);
        }
        self.estimate.observe(&nav);
        #[cfg(test)]
        if nav.forward.hypot(nav.left) >= 1. {
            self.slip = self.slip.max(nav.left.atan2(nav.forward).abs());
        }
        if self.tick.is_multiple_of(PERIOD) {
            #[cfg(test)]
            let now = Instant::now();
            let mut g = Grade {
                road: &self.survey,
                index: self.index,
            };
            g.gravity(self.estimate.body.position);
            self.index = g.index;
            let (best, c) = solve(
                &self.estimate,
                &self.model,
                g,
                &self.warm,
                self.tick / PERIOD,
            )?;
            self.issued = c;
            self.warm = best;
            self.warm.copy_within(1.., 0);
            #[cfg(test)]
            self.times.push(now.elapsed().as_secs_f64() * 1000.);
        }
        self.tick += 1;
        self.estimate
            .try_issue::<FULL>(self.issued, &self.model)
            .ok()?;
        Some(self.issued)
    }

    #[cfg(test)]
    pub(crate) fn report(mut self) {
        self.times.sort_unstable_by(f64::total_cmp);
        let n = self.times.len();
        let late = self.times.iter().filter(|&&ms| ms > 4.).count();
        eprintln!("{late}/{n} solves over 4 ms");
        let ms = [50, 99, 100].map(|p| self.times[(n * p).div_ceil(100) - 1]);
        eprintln!(
            "peak estimated slip {:.2} deg, solve ms p50/p99/max {ms:.3?}",
            self.slip.to_degrees()
        );
    }
}

fn solve(
    start: &Estimate,
    m: &Model,
    g: Grade,
    warm: &Inputs,
    iteration: usize,
) -> Option<(Inputs, Drive)> {
    let mut best = *warm;
    let mut score = f32::INFINITY;
    let mut first = Drive::default();
    let offset = iteration * 13 % 80;
    // Deterministic block coordinate search. Each successful trial updates
    // the incumbent. Rotate the distant block through the horizon.
    let mut evaluate = |candidate: Inputs, best: &mut Inputs| {
        if let Ok((cost, c)) = rollout(start, m, g, &candidate)
            && cost < score
        {
            score = cost;
            *best = candidate;
            first = c;
        }
    };
    evaluate(*warm, &mut best);
    for pedal in [-0.65, 0., 0.5] {
        evaluate([[0., pedal]; N], &mut best);
    }
    for (axis, begin, len, change) in [
        (1, 0, N, 1.),
        (1, 0, N, -0.4),
        (1, 0, 12, 0.45),
        (1, 0, 12, -0.45),
        (1, 0, 5, 1.),
        (1, 0, 5, -1.),
        (0, 0, 10, 0.025),
        (0, 0, 10, -0.025),
        (0, 0, 4, 0.009),
        (0, 0, 4, -0.009),
        (1, offset, 20, 0.6),
        (1, offset, 20, -0.6),
        (0, offset, 20, 0.04),
        (0, offset, 20, -0.04),
    ] {
        let mut candidate = best;
        for u in &mut candidate[begin..begin + len] {
            u[axis] = (u[axis] + change).clamp(-1., 1.);
        }
        if candidate != best {
            evaluate(candidate, &mut best);
        }
    }
    score.is_finite().then_some((best, first))
}

fn rollout(
    start: &Estimate,
    m: &Model,
    g: Grade,
    inputs: &Inputs,
) -> Result<(f32, Drive), &'static str> {
    let mut s = start.body.clone();
    let mut grade = Some(g);
    for c in start.pending {
        propagate(&mut s, c, 1, m, &mut grade)?;
    }
    let mut prev = start.pending[1];
    let mut cost = 0.;
    let mut first = Drive::default();
    for (i, &[trim, pedal]) in inputs.iter().enumerate() {
        let g = grade.as_mut().unwrap();
        g.gravity(s.position);
        let section = g.road[g.index];
        let right = section.right;
        let speed = s.velocity.xz().length();
        let error = (s.position - section.center).dot(right);
        let ahead = g.road[(g.index + 6) % g.road.len()].right;
        let curvature = right.cross(ahead).y / 0.6;
        // Parameterize steering around local curvature with feedback from
        // the predicted state. The free trim can reverse the steering.
        let angle = (trim
            + (0.33 + 0.003 * speed * speed) * curvature
            + 0.19 * error
            + 0.085 * s.velocity.dot(right)
            - 0.065 * (s.omega.y - speed * curvature))
            .clamp(-0.4189, 0.4189);
        let c = Drive {
            angle: Angle::new::<radian>(angle),
            pedal,
        };
        if i == 0 {
            first = c;
        }
        cost += 0.008 * (pedal - prev.pedal).powi(2)
            + 7.5 * (angle - prev.angle.get::<radian>()).powi(2);
        prev = c;
        let before = s.position;
        let mut ticks = PERIOD.min(HORIZON - start.pending.len() - i * PERIOD);
        let stride = match i {
            0..10 => 1,
            10..30 => 2,
            _ => 3,
        };
        while ticks > 0 {
            let step = ticks.min(stride);
            propagate(&mut s, c, step, m, &mut grade)?;
            ticks -= step;
        }
        let g = grade.as_mut().unwrap();
        g.gravity(s.position);
        let section = g.road[g.index];
        let local = s.rotation.inverse() * section.right;
        let e = (s.position - section.center).dot(section.right);
        let edge = e.abs() + 0.155 * local.x.abs() + 0.30 * local.z.abs();
        let excess = (edge - 0.82).max(0.);
        let progress = (s.position - before).dot(Vec3::Y.cross(section.right));
        cost +=
            0.02 * (0.48 * e * e + 0.08 * s.omega.y.powi(2) + 120. * excess * excess) - progress;
    }
    Ok((cost, first))
}

#[test]
fn launch_from_rest() {
    let ctrl = Optimizer::new();
    let grade = Grade {
        road: &ctrl.survey,
        index: 0,
    };
    let (plan, command) = solve(&ctrl.estimate, &ctrl.model, grade, &ctrl.warm, 0).unwrap();
    assert_eq!(command.pedal, 1.);
    let (cost, first) = rollout(&ctrl.estimate, &ctrl.model, grade, &plan).unwrap();
    assert_eq!(first.angle, command.angle);
    assert_eq!(first.pedal, command.pedal);
    assert!(
        cost < rollout(&ctrl.estimate, &ctrl.model, grade, &ctrl.warm)
            .unwrap()
            .0
    );
}

#[test]
fn invalid_forecast_is_rejected() {
    let ctrl = Optimizer::new();
    let mut start = ctrl.estimate;
    start.body.rotation = Quat::from_rotation_x(std::f32::consts::PI);
    let grade = Grade {
        road: &ctrl.survey,
        index: 0,
    };
    assert!(rollout(&start, &ctrl.model, grade, &ctrl.warm).is_err());
}
