//! MPCC searches steering and pedal inputs over a two-second horizon.
use crate::car::{Aerodynamics, Alignment, Controls, HZ, START, STEERING_LOCK};
use crate::mapping::localization::VehicleState;
use crate::racing_line::Reference;
use bevy::prelude::{Quat, Vec3, Vec3Swizzles};
use cu_racing::predictor::State;
use cu_racing::tires::Tires;
use cu29::units::si::angle::radian;
use cu29::units::si::f32::Angle;

#[cfg(any(feature = "twin", target_arch = "wasm32"))]
pub(crate) struct PredictedPose {
    pub position: Vec3,
    pub rotation: Quat,
}

/// Renderer-owned cache. No pose history is retained by the live controller.
#[cfg(any(feature = "twin", target_arch = "wasm32"))]
#[derive(Default)]
pub(crate) struct Prediction {
    pub poses: Vec<PredictedPose>,
    last_plan: usize,
}

pub(crate) struct Model {
    tires: Tires<'static>,
    aero: Aerodynamics,
    alignment: Alignment,
}
#[cfg(feature = "debug")]
impl Model {
    pub(crate) fn tire_view(&self) -> cu_rerun::Composition<'static> {
        use cu_lut::PlotLabels;
        use cu_rerun::{ContainerKind, container, horizontal};
        let gain = |id, title| PlotLabels {
            id,
            title,
            inputs: ["Load"],
            output: "Gain",
        };
        horizontal([
            container(
                ContainerKind::Tabs,
                [
                    self.tires.gain.channel::<0>().view(
                        gain("front_gain", "Front cornering"),
                        None,
                        None,
                    ),
                    self.tires.gain.channel::<1>().view(
                        gain("rear_gain", "Rear cornering"),
                        None,
                        None,
                    ),
                ],
            ),
            self.tires.traction.view(
                PlotLabels {
                    id: "traction",
                    title: "Traction",
                    inputs: ["Demand"],
                    output: "Ratio",
                },
                None,
                None,
            ),
        ])
    }
}

impl Default for Model {
    fn default() -> Self {
        Self {
            tires: Tires::new(
                include_bytes!("../assets/gain.lut"),
                include_bytes!("../assets/traction.lut"),
            )
            .expect("invalid tire tables"),
            aero: Aerodynamics::default(),
            alignment: Alignment::default(),
        }
    }
}

#[derive(
    Default, Clone, Copy, serde::Serialize, serde::Deserialize, bincode::Encode, bincode::Decode,
)]
struct Drive {
    angle: Angle,
    pedal: f32,
}

impl From<Drive> for Controls {
    fn from(command: Drive) -> Self {
        Self {
            steer: command.angle.raw() / STEERING_LOCK.raw(),
            pedal: command.pedal,
        }
    }
}

#[derive(serde::Serialize, serde::Deserialize)]
struct Estimate {
    body: State,
    pending: [Drive; 2],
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
fn heading(q: Quat) -> f32 {
    let nose = q * Vec3::NEG_Z;
    (-nose.x).atan2(-nose.z)
}
impl Estimate {
    fn observe(&mut self, nav: &VehicleState, yaw: f32) {
        let s = &mut self.body;
        let delta = yaw - heading(s.rotation);
        let correction = Quat::from_rotation_y(delta);
        s.rotation = (correction * s.rotation).normalize();
        s.omega = correction * s.omega;
        // Correct only the rate residual. Differentiating the whole heading
        // and low-pass filtering it delays the rapid yaw change on turn-in.
        s.omega.y += 0.3 * (delta.sin().atan2(delta.cos()) / (1. / HZ as f32)).clamp(-12., 12.);
        s.position.x = nav.position.x;
        s.position.z = nav.position.z;
        // Preserve predicted vertical velocity in the road frame.
        let body = nav.rotation.inverse() * nav.velocity;
        let planar = s.rotation * body.with_y(0.);
        let up = s.rotation * Vec3::Y;
        s.velocity = planar + up * ((s.velocity.y - planar.y) / up.y);
    }
    fn try_issue(&mut self, c: Drive, m: &Model) -> Result<(), &'static str> {
        let [applied, next] = self.pending;
        self.pending = [next, c];
        self.body.tick::<{ crate::drivetrain::MOTOR_STEPS }>(
            applied.into(),
            &m.tires,
            &m.alignment,
            &m.aero,
        )
    }
}

// Follow each predicted position along the locally nearest road sections.
#[derive(Clone, Copy)]
struct Grade<'a> {
    road: &'a [crate::track::Section],
    line: &'a [Vec3],
    tangents: &'a [Vec3],
    gate_targets: &'a [Option<usize>],
    index: usize,
}
impl Grade<'_> {
    fn tracking_error(&self, position: Vec3) -> f32 {
        (position - self.line[self.index]).dot(self.tangents[self.index].cross(Vec3::Y))
    }

    fn gravity(&mut self, p: Vec3) -> Vec3 {
        let n = self.road.len();
        self.index = crate::track::nearest_station(self.road, p, self.index);
        let a = (self.index + n - 1) % n;
        let b = (self.index + 1) % n;
        let tangent = (self.road[b].center - self.road[a].center).normalize();
        let h = tangent.with_y(0.).normalize();
        (-h * tangent.y - Vec3::Y * tangent.xz().length()) * 9.81
    }
}

fn propagate(
    s: &mut State,
    c: Drive,
    ticks: usize,
    m: &Model,
    grade: &mut Grade,
) -> Result<(), &'static str> {
    let input = c.into();
    let dt = ticks as f32 / HZ as f32;
    let gravity = grade.gravity(s.position);
    match ticks {
        1 | 2 => s.advance::<4>(input, &m.tires, &m.alignment, &m.aero, dt, gravity),
        3 => s.advance::<6>(input, &m.tires, &m.alignment, &m.aero, dt, gravity),
        _ => unreachable!(),
    }
}

const HORIZON: usize = 500;
const RECOVERY_HORIZON: usize = 155;
const N: usize = HORIZON.div_ceil(PERIOD);
const PERIOD: usize = 5;
type Inputs = [[f32; 2]; N];

const BLOCK: usize = 20;

fn block_offset<const POINTS: usize>(iteration: usize) -> usize {
    // Leave the last input alone. It is repeated when shifting the warm start.
    let starts = POINTS - BLOCK;
    // A stride of 13 would visit only ten starts at a three-second horizon.
    // Stagger successive passes to visit each start once per cycle.
    let phase = if starts.is_multiple_of(13) {
        iteration % starts / (starts / 13)
    } else {
        0
    };
    (iteration * 13 + phase) % starts
}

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
    #[cfg(any(feature = "twin", target_arch = "wasm32"))]
    pub(crate) fn predict_into(
        &self,
        road: &[crate::track::Section],
        reference: &Reference,
        model: &Model,
        prediction: &mut Prediction,
    ) {
        let plan = self.tick.div_ceil(PERIOD);
        if prediction.last_plan == plan {
            return;
        }
        prediction.last_plan = plan;
        let path = &mut prediction.poses;
        path.clear();
        if plan == 0 || road.is_empty() || road.len() != reference.points.len() {
            return;
        }
        // The solver has already shifted its warm start. Finish the current
        // command period before tracing those remaining inputs on the UI thread.
        let mut start = Estimate {
            body: self.estimate.body.clone(),
            pending: self.estimate.pending,
        };
        let mut record = |s: &State| {
            path.push(PredictedPose {
                position: s.position,
                rotation: s.rotation,
            })
        };
        record(&start.body);
        for _ in self.tick..self.tick.next_multiple_of(PERIOD) {
            if start.try_issue(self.issued, model).is_err() {
                path.clear();
                return;
            }
        }
        let grade = Grade {
            road,
            line: &reference.points,
            tangents: &reference.tangents,
            gate_targets: &reference.gate_targets,
            index: self.index,
        };
        if rollout(&start, model, grade, &self.warm, horizon(&start), record).is_err() {
            path.clear();
        }
    }

    pub(crate) fn drive(
        &mut self,
        nav: &VehicleState,
        road: &[crate::track::Section],
        reference: &Reference,
        model: &Model,
    ) -> Option<Controls> {
        if road.is_empty() || road.len() != reference.points.len() {
            return None;
        }
        let yaw = heading(nav.rotation);
        if self.tick == 0 {
            self.estimate.body.rotation = Quat::from_rotation_y(yaw);
        }
        self.estimate.observe(nav, yaw);
        if self.tick.is_multiple_of(PERIOD) {
            let mut g = Grade {
                road,
                line: &reference.points,
                tangents: &reference.tangents,
                gate_targets: &reference.gate_targets,
                index: self.index,
            };
            g.gravity(self.estimate.body.position);
            self.index = g.index;
            let (best, c, _horizon) =
                solve(&self.estimate, model, g, &self.warm, self.tick / PERIOD)?;
            self.issued = c;
            self.warm = best;
            self.warm.copy_within(1.., 0);
        }
        self.tick += 1;
        self.estimate.try_issue(self.issued, model).ok()?;
        Some(self.issued.into())
    }
}

fn horizon(start: &Estimate) -> usize {
    let recovering = start.body.velocity.xz().length_squared() < 0.90_f32.powi(2);
    // At a crawl, find a short, feasible move through the opening. The
    // ordinary horizon can reject every move based on a turn still far ahead.
    if recovering {
        RECOVERY_HORIZON
    } else {
        HORIZON
    }
}

fn solve(
    start: &Estimate,
    m: &Model,
    g: Grade,
    warm: &Inputs,
    iteration: usize,
) -> Option<(Inputs, Drive, usize)> {
    let mut best = *warm;
    let mut score = f32::INFINITY;
    let mut first = Drive::default();
    let horizon = horizon(start);
    let recovering = horizon == RECOVERY_HORIZON;
    // Deterministic block coordinate search. Each successful trial updates
    // the incumbent. Rotate the distant block through the horizon.
    let mut evaluate = |candidate: Inputs, best: &mut Inputs| {
        if let Ok((cost, c)) = rollout(start, m, g, &candidate, horizon, |_| {})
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
    ] {
        let mut candidate = best;
        for u in &mut candidate[begin..begin + len] {
            u[axis] = (u[axis] + change).clamp(-1., 1.);
        }
        if candidate != best {
            evaluate(candidate, &mut best);
        }
    }
    if recovering {
        // At low speed use the search budget near the car. A small trim on
        // an otherwise unchanged plan can leave both sides of a gate unreachable.
        for (trim, len) in [(-0.27, 16), (0.27, 16), (-0.10, 22), (0.10, 22)] {
            let mut candidate = [[0., -0.40]; N];
            for u in &mut candidate[..len] {
                *u = [trim, 0.40];
            }
            evaluate(candidate, &mut best);
        }
    } else {
        let offset = block_offset::<N>(iteration);
        for (axis, change) in [(1, 0.6), (1, -0.6), (0, 0.04), (0, -0.04)] {
            let mut candidate = best;
            for u in &mut candidate[offset..offset + BLOCK] {
                u[axis] = (u[axis] + change).clamp(-1., 1.);
            }
            if candidate != best {
                evaluate(candidate, &mut best);
            }
        }
    }
    score.is_finite().then_some((best, first, horizon))
}

fn rollout(
    start: &Estimate,
    m: &Model,
    mut g: Grade,
    inputs: &Inputs,
    horizon: usize,
    mut trace: impl FnMut(&State),
) -> Result<(f32, Drive), &'static str> {
    let mut s = start.body.clone();
    for c in start.pending {
        propagate(&mut s, c, 1, m, &mut g)?;
    }
    let mut prev = start.pending[1];
    let mut cost = 0.;
    let mut first = Drive::default();
    let recovering = horizon == RECOVERY_HORIZON;
    let inset_cap = if recovering { 0.10 } else { 0. };
    let progress_weight = if recovering { 2.5 } else { 1. };
    for (i, &[trim, pedal]) in inputs.iter().take(horizon.div_ceil(PERIOD)).enumerate() {
        g.gravity(s.position);
        let tangent = g.tangents[g.index];
        let right = tangent.cross(Vec3::Y);
        let speed = s.velocity.xz().length();
        let error = g.tracking_error(s.position);
        let ahead = g.tangents[(g.index + 6) % g.road.len()];
        let curvature = tangent.cross(ahead).y / 0.6;
        // Parameterize steering around local curvature with feedback from
        // the predicted state. The free trim can reverse the steering.
        let feedback = (0.33 + 0.003 * speed * speed) * curvature
            + 0.19 * error
            + 0.085 * s.velocity.dot(right)
            - 0.065 * (s.omega.y - speed * curvature);
        let gate = g.gate_targets.get(g.index).copied().flatten();
        let steer = if gate.is_some() || speed < 1.4 {
            let lookahead = gate.unwrap_or_else(|| (g.index + 10) % g.road.len());
            let mut goal = g.line[lookahead];
            if gate.is_some() {
                goal += Vec3::Y.cross(g.road[lookahead].right) * 0.65;
            }
            let target = s.rotation.inverse() * (goal - s.position);
            let through_opening = (-2. * (crate::car::LF + crate::car::LR) * target.x)
                .atan2(target.xz().length_squared());
            if target.z < -0.30 {
                let blend = if gate.is_some() {
                    1.
                } else {
                    (1.4 - speed) / 1.4
                };
                let damped = through_opening + 0.065 * s.velocity.dot(right) - 0.045 * s.omega.y;
                feedback + blend * (damped - feedback)
            } else {
                feedback
            }
        } else {
            feedback
        };
        let angle = (trim + steer).clamp(-STEERING_LOCK.raw(), STEERING_LOCK.raw());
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
        let mut ticks = PERIOD.min(horizon - start.pending.len() - i * PERIOD);
        let stride = match i {
            0..10 => 1,
            10..30 => 2,
            _ => 3,
        };
        while ticks > 0 {
            let step = ticks.min(stride);
            propagate(&mut s, c, step, m, &mut g)?;
            ticks -= step;
        }
        g.gravity(s.position);
        let section = g.road[g.index];
        trace(&s);
        let local = s.rotation.inverse() * section.right;
        let e = (s.position - section.center).dot(section.right);
        let mut excess = limit_excess(section.limits, e, local, inset_cap);
        let n = g.road.len();
        let front = s.rotation * Vec3::NEG_Z * 0.30;
        for (station, end) in [((g.index + 3) % n, front), ((g.index + n - 3) % n, -front)] {
            let end_section = g.road[station];
            if end_section.limits != section.limits {
                let end_error = (s.position + end - end_section.center).dot(end_section.right);
                let across = (s.rotation.inverse() * end_section.right).x;
                excess = excess.max(limit_excess(
                    end_section.limits,
                    end_error,
                    Vec3::new(across, 0., 0.),
                    inset_cap,
                ));
            }
        }
        let progress = (s.position - before).dot(g.tangents[g.index]);
        let lateral_cost = if recovering || gate.is_some() {
            0.48 * g.tracking_error(s.position).powi(2)
        } else {
            let preferred = (g.line[g.index] - section.center).dot(section.right);
            48. * valley_cost(section.limits, preferred, e, local)
        };
        if recovering && pedal > 0. && excess > inset_cap {
            return Err("Recovery would leave the measured corridor");
        }
        let mut approach_cost = 0.;
        if let Some(&Some(gate)) = g.gate_targets.get(g.index) {
            let throat = g.road[gate];
            let misalignment = (s.rotation * Vec3::NEG_Z).dot(throat.right);
            let midpoint = throat.point(0.5 * (throat.limits[1] - throat.limits[0]));
            let cross = (s.position - midpoint).dot(throat.right);
            approach_cost = 2. * misalignment * misalignment + 14. * cross * cross;
            // The opening constrains the whole truck from the moment its nose
            // reaches the tapered jamb until the tail has cleared the exit.
            let along = (s.position - midpoint).dot(Vec3::Y.cross(throat.right));
            if (-0.85..0.32).contains(&along) {
                let local = s.rotation.inverse() * throat.right;
                let half = 0.5 * (throat.limits[0] + throat.limits[1]);
                let taper = 0.18 * ((-along - 0.22) / 0.63).clamp(0., 1.);
                let footprint = cross.abs() + 0.155 * local.x.abs() + 0.30 * local.z.abs();
                let excess = (footprint - (half + taper - 0.10)).max(0.);
                approach_cost += 700. * excess * excess;
            }
        }
        cost += 0.02
            * (lateral_cost + 0.08 * s.omega.y.powi(2) + 120. * excess * excess + approach_cost)
            - progress_weight * progress;
    }
    Ok((cost, first))
}

fn valley_cost([left, right]: [f32; 2], preferred: f32, lateral: f32, local: Vec3) -> f32 {
    let footprint = 0.155 * local.x.abs() + 0.30 * local.z.abs();
    let error = lateral - preferred;
    let room = if error < 0. {
        left + preferred
    } else {
        right - preferred
    };
    // Keep the cost finite when the preferred line cannot fit at this yaw.
    // The footprint penalty still measures penetration past the real wall.
    (error / (room - footprint).max(0.05)).powi(4)
}

fn limit_excess([left, right]: [f32; 2], lateral: f32, local: Vec3, inset_cap: f32) -> f32 {
    // Recovery can tighten the footprint test in a wider corridor.
    let inset = (0.5 * (left + right) - 0.30).max(0.06).min(inset_cap);
    let left_excess = -lateral + 0.155 * local.x.abs() + 0.30 * local.z.abs() - (left - inset);
    let right_excess = lateral + 0.155 * local.x.abs() + 0.30 * local.z.abs() - (right - inset);
    left_excess.max(right_excess).max(0.)
}

#[test]
fn measured_limits_keep_the_nominal_penalty_and_constrain_each_side() {
    let normal = Vec3::new(0.8, 0., 0.6);
    for lateral in [-0.82_f32, -0.3, 0., 0.5, 0.94] {
        let old = (lateral.abs() + 0.155 * normal.x + 0.30 * normal.z - 0.82).max(0.);
        assert!((limit_excess([1.2; 2], lateral, normal, 0.38) - old).abs() < 1e-6);
    }
    assert_eq!(limit_excess([1.4, 0.32], -0.4, Vec3::X, 0.38), 0.);
    assert!(limit_excess([1.4, 0.32], 0.4, Vec3::X, 0.38) > 0.25);
    assert_eq!(limit_excess([0.32; 2], 0., Vec3::X, 0.38), 0.);
    assert!(limit_excess([0.32; 2], 0., Vec3::Z, 0.38) > 0.);
}

#[test]
fn racing_line_is_the_bottom_of_an_asymmetric_valley() {
    let limits = [1.2; 2];
    let preferred = 0.72;
    assert_eq!(valley_cost(limits, preferred, preferred, Vec3::X), 0.);
    let wide_side = valley_cost(limits, preferred, preferred - 0.15, Vec3::X);
    let narrow_side = valley_cost(limits, preferred, preferred + 0.15, Vec3::X);
    assert!(narrow_side > wide_side);
    for edge in [-1.045, 1.045] {
        assert!((valley_cost(limits, preferred, edge, Vec3::X) - 1.).abs() < 1e-5);
    }
}

#[test]
fn rotating_block_visits_each_start_once_per_cycle() {
    fn check<const POINTS: usize>() {
        let mut seen = [false; POINTS];
        for iteration in 0..POINTS - BLOCK {
            let start = block_offset::<POINTS>(iteration);
            assert_eq!(start, block_offset::<POINTS>(iteration + POINTS - BLOCK));
            assert!(start + BLOCK < POINTS);
            assert!(!seen[start]);
            seen[start] = true;
        }
    }
    check::<50>();
    check::<75>();
    check::<100>();
    check::<150>();
}

#[test]
fn launch_from_rest() {
    let ctrl = Optimizer::default();
    let model = Model::default();
    let survey = crate::laguna::course();
    let centerline: Vec<_> = survey.road.iter().map(|section| section.center).collect();
    let tangents: Vec<_> = survey.road.iter().map(|s| Vec3::Y.cross(s.right)).collect();
    let grade = Grade {
        road: &survey.road,
        line: &centerline,
        tangents: &tangents,
        gate_targets: &[],
        index: 0,
    };
    let (plan, command, horizon) = solve(&ctrl.estimate, &model, grade, &ctrl.warm, 0).unwrap();
    assert_eq!(command.pedal, 1.);
    let (cost, first) = rollout(&ctrl.estimate, &model, grade, &plan, horizon, |_| {}).unwrap();
    assert_eq!(first.angle, command.angle);
    assert_eq!(first.pedal, command.pedal);
    assert!(
        cost < rollout(&ctrl.estimate, &model, grade, &ctrl.warm, horizon, |_| {})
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
    let centerline: Vec<_> = survey.road.iter().map(|section| section.center).collect();
    let tangents: Vec<_> = survey.road.iter().map(|s| Vec3::Y.cross(s.right)).collect();
    let grade = Grade {
        road: &survey.road,
        line: &centerline,
        tangents: &tangents,
        gate_targets: &[],
        index: 0,
    };
    assert!(rollout(&start, &model, grade, &ctrl.warm, HORIZON, |_| {}).is_err());
}
