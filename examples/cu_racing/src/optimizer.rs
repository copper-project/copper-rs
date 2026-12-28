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

#[cfg(feature = "twin")]
pub(crate) struct PredictedPose {
    pub position: Vec3,
    pub rotation: Quat,
}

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

#[derive(Clone, serde::Serialize, serde::Deserialize)]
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
        self.index = crate::track::nearest_station(self.road, p, self.index);
        let a = (self.index + n - 1) % n;
        let b = (self.index + 1) % n;
        let tangent = (self.road[b].center - self.road[a].center).normalize();
        let h = tangent.with_y(0.).normalize();
        (-h * tangent.y - Vec3::Y * tangent.xz().length()) * 9.81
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

#[derive(bincode::Encode, bincode::Decode, bevy::reflect::TypePath)]
pub(crate) struct Optimizer {
    #[bincode(with_serde)]
    estimate: Estimate,
    index: usize,
    warm: Inputs,
    issued: Drive,
    tick: usize,
}

impl Default for Optimizer {
    fn default() -> Self {
        Self {
            estimate: Estimate::default(),
            index: 0,
            warm: [[0., 0.]; N],
            issued: Drive::default(),
            tick: 0,
        }
    }
}

impl Optimizer {
    pub(crate) fn drive(
        &mut self,
        nav: &cu_racing_driver::predictor::State,
        road: &[crate::track::Section],
        model: &Model,
        #[cfg(feature = "twin")] prediction: Option<&mut Vec<PredictedPose>>,
    ) -> Option<Drive> {
        if self.tick == 0 {
            self.estimate.body.rotation = Quat::from_rotation_y(nav.yaw);
        }
        self.estimate.observe(nav);
        if self.tick.is_multiple_of(PERIOD) {
            let mut g = Grade {
                road,
                index: self.index,
            };
            g.gravity(self.estimate.body.position);
            self.index = g.index;
            let (best, c) = solve(&self.estimate, model, g, &self.warm, self.tick / PERIOD)?;
            // Only the replay instance requests poses. Trace the winning
            // inputs before the warm start shifts to the next control period.
            #[cfg(feature = "twin")]
            if let Some(path) = prediction {
                path.clear();
                let mut record = |s: &State| {
                    path.push(PredictedPose {
                        position: s.position,
                        rotation: s.rotation,
                    })
                };
                record(&self.estimate.body);
                if rollout(&self.estimate, model, g, &best, record).is_err() {
                    path.clear();
                }
            }
            self.issued = c;
            self.warm = best;
            self.warm.copy_within(1.., 0);
        }
        self.tick += 1;
        self.estimate.try_issue::<FULL>(self.issued, model).ok()?;
        Some(self.issued)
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
        if let Ok((cost, c)) = rollout(start, m, g, &candidate, |_| {})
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
    mut trace: impl FnMut(&State),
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
        trace(&s);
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
    let ctrl = Optimizer::default();
    let model = Model::default();
    let survey = crate::laguna::course();
    let grade = Grade {
        road: &survey.road,
        index: 0,
    };
    let (plan, command) = solve(&ctrl.estimate, &model, grade, &ctrl.warm, 0).unwrap();
    assert_eq!(command.pedal, 1.);
    let (cost, first) = rollout(&ctrl.estimate, &model, grade, &plan, |_| {}).unwrap();
    assert_eq!(first.angle, command.angle);
    assert_eq!(first.pedal, command.pedal);
    assert!(
        cost < rollout(&ctrl.estimate, &model, grade, &ctrl.warm, |_| {})
            .unwrap()
            .0
    );
}

#[test]
fn invalid_forecast_is_rejected() {
    let ctrl = Optimizer::default();
    let model = Model::default();
    let survey = crate::laguna::course();
    let mut start = ctrl.estimate;
    start.body.rotation = Quat::from_rotation_x(std::f32::consts::PI);
    let grade = Grade {
        road: &survey.road,
        index: 0,
    };
    assert!(rollout(&start, &model, grade, &ctrl.warm, |_| {}).is_err());
}
