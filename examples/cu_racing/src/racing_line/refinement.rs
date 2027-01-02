//! Compare geometric candidates by predicted lap time and refine the fastest one.
use super::{
    CLEARANCES, Reference, Section, align_at_gates, gate_targets, geometric_candidate,
    offset_bounds, reference,
};
use crate::mapping::Road;
use bevy::prelude::*;
const GRAVITY: f32 = 9.81;

const ADHESION: f32 = crate::car::MU * GRAVITY;

#[derive(Clone, Copy)]
struct LapSegment {
    curvature: f32,
    length: f32,
    grade: f32,
    speed_squared: f32,
}

// A segment's friction and pedal limit depends only on the incoming squared
// speed. Most of the lap sees exactly the same input across local trials.
#[derive(Clone, Copy, Default)]
struct SpeedProfile {
    squared: f32,
    braking: SpeedLimit,
    drive: SpeedLimit,
}

#[derive(Clone, Copy)]
struct SpeedLimit {
    input: f32,
    limit: f32,
}

impl Default for SpeedLimit {
    fn default() -> Self {
        Self {
            input: f32::NAN,
            limit: 0.,
        }
    }
}

struct LapModel {
    speeds: [f32; 2],
    acceleration: [[f32; 2]; 16],
}

fn crest_speed(before: Vec3, after: Vec3) -> f32 {
    let length = (before.length() + after.length()) * 0.5;
    let curvature = (before.normalize_or_zero().y - after.normalize_or_zero().y) / length.max(0.1);
    // Preserve some normal load over short crests instead of planning
    // to corner at the speed where the suspension would unload.
    if curvature > 0.16 {
        (0.85 * GRAVITY / curvature).sqrt()
    } else {
        f32::INFINITY
    }
}

impl LapModel {
    fn calibrated() -> Self {
        use cu29::units::si::f32::{Acceleration, Velocity};
        use cu29::units::si::velocity::meter_per_second;

        let table = crate::Responses::TABLE;
        let (min, max, _) = table.axis::<0>();
        // Forward acceleration along speed, with zero slip, yaw rate and steering.
        let forward = table.channel::<6>();
        let curves = [0, 4].map(|pedal| {
            forward
                .line::<0>([4, 2, 2, pedal])
                .expect("skidpad pedal plane")
        });
        let acceleration = std::array::from_fn(|i| {
            let speed =
                Velocity::new::<meter_per_second>(min.raw().lerp(max.raw(), i as f32 / 15.));
            curves.each_ref().map(|curve| {
                let mut ax = [Acceleration::default()];
                assert!(curve.sample(&[speed], &mut ax));
                ax[0].raw()
            })
        });
        Self {
            speeds: [min.raw(), max.raw()],
            acceleration,
        }
    }

    fn longitudinal(&self, speed: f32, accelerating: bool) -> f32 {
        let [low, high] = self.speeds;
        let u = 15. * ((speed - low) / (high - low)).clamp(0., 1.);
        let i = (u as usize).min(14);
        let pedal = usize::from(accelerating);
        self.acceleration[i][pedal].lerp(self.acceleration[i + 1][pedal], u - i as f32)
    }

    fn segment(&self, line: &[Vec3], i: usize, step: usize) -> LapSegment {
        let n = line.len();
        let a = line[i] - line[(i + n - step) % n];
        let b = line[(i + step) % n] - line[i];
        let denom = a.xz().length() * b.xz().length() * (a + b).xz().length();
        let curvature = (2. * a.xz().perp_dot(b.xz()).abs()) / denom.max(1e-6);
        let edge = line[(i + 1) % n] - line[i];
        let length = edge.length().max(1e-4);
        let crest = crest_speed(a, b);
        LapSegment {
            curvature,
            length,
            grade: -GRAVITY * edge.y / length,
            speed_squared: (0.88 * ADHESION / curvature.max(1e-4))
                .min(self.speeds[1].min(crest).powi(2)),
        }
    }

    fn segments(&self, line: &[Vec3]) -> Vec<LapSegment> {
        let n = line.len();
        let step = 4.min((n - 1) / 2);
        (0..n).map(|i| self.segment(line, i, step)).collect()
    }

    fn lap_time(&self, line: &[Vec3]) -> f32 {
        let segments = self.segments(line);
        self.time_from_segments(
            &segments,
            &mut vec![SpeedProfile::default(); segments.len()],
        )
    }

    fn limit(&self, segment: &LapSegment, v2: f32, drive: bool, cache: &mut SpeedLimit) -> f32 {
        if cache.input != v2 {
            let lateral = v2 * segment.curvature / ADHESION;
            let available = (1. - lateral * lateral).max(0.).sqrt();
            let accel = self.longitudinal(v2.sqrt(), drive) * available + segment.grade;
            let signed = if drive { accel } else { -accel };
            cache.input = v2;
            cache.limit = (v2 + 2. * signed * segment.length).max(0.1);
        }
        cache.limit
    }

    fn time_from_segments(&self, segments: &[LapSegment], speed: &mut [SpeedProfile]) -> f32 {
        let n = segments.len();
        // On the second lap, once a speed is unchanged the rest of the
        // sweep would repeat the first lap with identical inputs.
        let mut next = segments[0].speed_squared;
        for wrap in [false, true] {
            for (segment, state) in segments.iter().zip(speed.iter_mut()).rev() {
                let cap = if wrap {
                    state.squared
                } else {
                    segment.speed_squared
                };
                next = cap.min(self.limit(segment, next, false, &mut state.braking));
                if wrap && next == cap {
                    break;
                }
                state.squared = next;
            }
        }
        let mut v2 = speed[0].squared;
        for wrap in [false, true] {
            for (i, segment) in segments.iter().enumerate() {
                let limit = self.limit(segment, v2, true, &mut speed[i].drive);
                let dest = &mut speed[if i + 1 == n { 0 } else { i + 1 }].squared;
                v2 = dest.min(limit);
                if wrap && v2 == *dest {
                    break;
                }
                *dest = v2;
            }
        }

        // Vectorize the independent square roots and divisions, preserving
        // scalar summation order so close trials keep the same winner.
        let mut seconds = 0.;
        let mut i = 0;
        let mut previous = speed[0].squared.sqrt();
        while i + 4 < n {
            let ends = Vec4::from_array(std::array::from_fn(|j| speed[i + j + 1].squared)).sqrt();
            let starts = Vec4::new(previous, ends.x, ends.y, ends.z);
            let lengths = Vec4::from_array(std::array::from_fn(|j| segments[i + j].length));
            for time in (2. * lengths / (starts + ends)).to_array() {
                seconds += time;
            }
            previous = ends.w;
            i += 4;
        }
        for j in i..n {
            let end = speed[(j + 1) % n].squared.sqrt();
            seconds += 2. * segments[j].length / (previous + end);
            previous = end;
        }
        seconds
    }
}

const RADII: [usize; 5] = [80, 55, 36, 23, 14];
const AMPLITUDES: [f32; 4] = [0.25, 0.10, 0.04, 0.016];

pub(crate) struct Search {
    road: Road,
    gates: Vec<Option<usize>>,
    model: LapModel,
    line: Vec<Vec3>,
    trial: Vec<Vec3>,
    bounds: Vec<[f32; 2]>,
    mobility: Vec<f32>,
    stations: Vec<usize>,
    segments: Vec<LapSegment>,
    trial_segments: Vec<LapSegment>,
    speed: Vec<SpeedProfile>,
    baseline: f32,
    best: f32,
    phase: usize,
    seed: u32,
}

impl Search {
    pub(crate) fn new(road: Road, base: &Reference) -> Self {
        let model = LapModel::calibrated();
        let segments = model.segments(&base.points);
        let n = road.len();
        let mut speed = vec![SpeedProfile::default(); n];
        let best = model.time_from_segments(&segments, &mut speed);
        let bounds = road
            .iter()
            .map(|s| offset_bounds(s, CLEARANCES[2]))
            .collect();
        let mobility = (0..n)
            .map(|i| {
                let distance = (0..8)
                    .find(|&d| {
                        [i + n - d, i + d]
                            .iter()
                            .any(|j| base.gate_targets.get(j % n).is_some_and(Option::is_some))
                    })
                    .unwrap_or(8);
                let t = distance as f32 / 8.;
                t * t * (3. - 2. * t)
            })
            .collect();
        Self {
            road,
            gates: base.gate_targets.clone(),
            model,
            line: base.points.clone(),
            trial: base.points.clone(),
            bounds,
            mobility,
            stations: Vec::new(),
            trial_segments: segments.clone(),
            segments,
            speed,
            baseline: best,
            best,
            phase: 0,
            seed: 1,
        }
    }

    pub(crate) fn finished(&self) -> bool {
        self.phase == RADII.len() * AMPLITUDES.len()
    }

    #[cfg(test)]
    fn reference(&self) -> Reference {
        reference(&self.road, self.line.clone(), self.gates.clone())
    }

    pub(crate) fn next_reference(&self, current: &Reference) -> Option<(Reference, f32)> {
        // Limit each published change everywhere on the loop so it can be
        // adopted mid-corner. Both lines use the same measured corridor.
        let shift = current
            .points
            .iter()
            .zip(&self.line)
            .map(|(old, new)| old.distance(*new))
            .fold(0., f32::max);
        if shift < 0.001 {
            return None;
        }
        let incumbent = self.model.lap_time(&current.points);
        let mut weight = (0.18 / shift).min(1.);
        for _ in 0..4 {
            let points = if weight == 1. {
                self.line.clone()
            } else {
                current
                    .points
                    .iter()
                    .zip(&self.line)
                    .map(|(old, new)| old.lerp(*new, weight))
                    .collect()
            };
            let candidate = reference(&self.road, points, self.gates.clone());
            let seconds = self.model.lap_time(&candidate.points);
            if seconds < incumbent
                && current
                    .tangents
                    .iter()
                    .zip(&candidate.tangents)
                    .all(|(old, new)| old.dot(*new) >= 0.985)
            {
                return Some((candidate, 1. - seconds / self.baseline));
            }
            weight *= 0.5;
        }
        None
    }

    /// Score one shuffled pass over the loop, keeping the best feasible line.
    pub(crate) fn refine(&mut self) {
        let n = self.road.len();
        let radius = RADII[self.phase / AMPLITUDES.len()].min((n - 1) / 2);
        let stride = (radius / 4).max(n.div_ceil(384));
        let pass = self.phase % AMPLITUDES.len();
        if pass == 0 {
            self.stations.clear();
            self.stations.extend((0..n).step_by(stride));
        }
        self.phase += 1;
        let fraction = AMPLITUDES[pass];
        let mut next = || {
            self.seed ^= self.seed << 13;
            self.seed ^= self.seed >> 17;
            self.seed ^= self.seed << 5;
            self.seed as usize
        };
        for j in (1..self.stations.len()).rev() {
            self.stations.swap(j, next() % (j + 1));
        }
        for &station in &self.stations {
            let middle = (station + next() % stride) % n;
            let [low, high] = self.bounds[middle];
            let amplitude = fraction * (high - low).min(2.);
            if amplitude < 0.003 || self.mobility[middle] == 0. {
                continue;
            }
            for (sign, shoulders) in [(-1., 0.), (1., 0.), (-1., 10.), (1., 10.)] {
                self.trial.copy_from_slice(&self.line);
                for j in 0..=2 * radius {
                    let i = (middle + n + j - radius) % n;
                    let x = j as f32 / radius as f32 - 1.;
                    let bump = (1. - x * x).powi(3) * (1. - shoulders * x * x);
                    let section = self.road[i];
                    let offset = (self.line[i] - section.center).dot(section.right);
                    let [low, high] = self.bounds[i];
                    let shifted = offset + sign * amplitude * bump * self.mobility[i];
                    self.trial[i] = section.point(shifted.clamp(low, high));
                }
                // The geometry outside the perturbation and its curvature
                // stencil is identical. Speed constraints still run over the lap.
                const STEP: usize = 4;
                self.trial_segments.copy_from_slice(&self.segments);
                let affected = radius + STEP;
                let changed =
                    (0..(2 * affected + 1).min(n)).map(|j| (middle + n + j - affected) % n);
                for i in changed.clone() {
                    self.speed[i] = SpeedProfile::default();
                    self.trial_segments[i] = self.model.segment(&self.trial, i, STEP);
                }
                let seconds = self
                    .model
                    .time_from_segments(&self.trial_segments, &mut self.speed);
                if seconds < self.best {
                    self.best = seconds;
                    std::mem::swap(&mut self.line, &mut self.trial);
                    std::mem::swap(&mut self.segments, &mut self.trial_segments);
                } else {
                    // The next trial starts from the incumbent geometry.
                    for i in changed {
                        self.speed[i] = SpeedProfile::default();
                    }
                }
            }
        }
    }
}

pub(crate) fn seed(road: &[Section]) -> Reference {
    let gates = gate_targets(road);
    let mut line = geometric_candidate(road, CLEARANCES[0]);
    if road.len() >= 20 {
        align_at_gates(road, &mut line, &gates, CLEARANCES[0]);
        let model = LapModel::calibrated();
        let mut best = model.lap_time(&line);
        for clearance in &CLEARANCES[1..] {
            let mut candidate = geometric_candidate(road, *clearance);
            align_at_gates(road, &mut candidate, &gates, *clearance);
            let seconds = model.lap_time(&candidate);
            if seconds < best {
                best = seconds;
                line = candidate;
            }
        }
    }
    reference(road, line, gates)
}

#[cfg(test)]
pub(crate) fn solve(road: &[Section]) -> Reference {
    let base = seed(road);
    if road.len() < 20 {
        return base;
    }
    let mut search = Search::new(std::sync::Arc::new(road.to_vec()), &base);
    while !search.finished() {
        search.refine();
    }
    search.reference()
}

#[test]
fn measured_response_distinguishes_driving_and_braking() {
    let model = LapModel::calibrated();
    assert!(model.longitudinal(5., true) > 0.);
    assert!(model.longitudinal(5., false) < 0.);
}

#[test]
fn a_crest_reserves_load_where_a_steady_grade_does_not() {
    let rise = Vec3::new(0., 0.04, -0.4);
    let fall = Vec3::new(0., -0.04, -0.4);
    assert!(crest_speed(rise, rise).is_infinite());
    assert!((3.5..4.5).contains(&crest_speed(rise, fall)));
}

#[test]
fn fastest_line_clips_an_isolated_apex_between_wide_entry_and_exit() {
    let mut road = Vec::new();
    let mut position = Vec3::ZERO;
    let mut first_bend = 0;
    let radius = 2.5;
    let steps = 40;
    let quarter = std::f32::consts::FRAC_PI_2;
    for corner in 0..4 {
        let yaw = corner as f32 * -quarter;
        let rotation = Quat::from_rotation_y(yaw);
        for _ in 0..120 {
            road.push(Section::new(position, rotation * Vec3::X));
            position += rotation * Vec3::NEG_Z * 0.1;
        }
        if corner == 0 {
            first_bend = road.len();
        }
        let pivot = position + rotation * Vec3::X * radius;
        for i in 0..steps {
            let right = Quat::from_rotation_y(yaw - quarter * i as f32 / steps as f32) * Vec3::X;
            road.push(Section::new(pivot - right * radius, right));
        }
        position = pivot - Quat::from_rotation_y(yaw - quarter) * Vec3::X * radius;
    }
    let line = solve(&road).points;
    let centerline: Vec<_> = road.iter().map(|s| s.center).collect();
    let model = LapModel::calibrated();
    let center_time = model.lap_time(&centerline);
    let line_time = model.lap_time(&line);
    assert!(
        line_time < center_time,
        "{line_time:.2} s vs. {center_time:.2} s"
    );
    let offsets: Vec<_> = road
        .iter()
        .zip(&line)
        .map(|(s, p)| (*p - s.center).dot(s.right))
        .collect();
    let entry = &offsets[first_bend - 22..first_bend];
    let apex = &offsets[first_bend + steps / 4..first_bend + 3 * steps / 4];
    let exit = &offsets[first_bend + steps..first_bend + steps + 22];
    assert!(
        entry.iter().any(|offset| *offset < -0.25)
            && apex.iter().any(|offset| *offset > 0.35)
            && exit.iter().any(|offset| *offset < -0.25),
        "entry {entry:.2?}, apex {apex:.2?}, exit {exit:.2?}"
    );
}

#[test]
fn refinement_matches_full_scalar_sweeps() {
    // Exercise all SIMD tails and perturbations across the lap seam.
    for n in 191..195 {
        let road = Road::new(
            (0..n)
                .map(|i| {
                    let t = i as f32 * std::f32::consts::TAU / n as f32;
                    let radial = Vec3::new(t.cos(), 0., t.sin());
                    Section::new(radial * (3. + 0.3 * (4. * t).cos()), -radial)
                })
                .collect(),
        );
        let mut search = Search::new(road.clone(), &seed(&road));
        while !search.finished() {
            search.refine();
            let model = &search.model;
            let segments = model.segments(&search.line);
            let mut speed: Vec<_> = segments.iter().map(|s| s.speed_squared).collect();
            for k in (0..2 * n).rev() {
                let i = k % n;
                let next = speed[(i + 1) % n];
                speed[i] = speed[i].min(model.limit(
                    &segments[i],
                    next,
                    false,
                    &mut SpeedLimit::default(),
                ));
            }
            for k in 0..2 * n {
                let i = k % n;
                let next = (i + 1) % n;
                speed[next] = speed[next].min(model.limit(
                    &segments[i],
                    speed[i],
                    true,
                    &mut SpeedLimit::default(),
                ));
            }
            let seconds: f32 = (0..n)
                .map(|i| 2. * segments[i].length / (speed[i].sqrt() + speed[(i + 1) % n].sqrt()))
                .sum();
            assert_eq!(search.best, seconds);
        }
    }
}

#[test]
#[ignore = "release benchmark of the survey-to-race optimizer"]
fn benchmark_refinement() {
    use std::time::Instant;

    let road = Road::new(crate::laguna::course().road);
    for _ in 0..3 {
        let start = Instant::now();
        let mut current = seed(&road);
        let mut search = Search::new(road.clone(), &current);
        let setup = start.elapsed();
        let start = Instant::now();
        let mut first = None;
        let mut updates = 0;
        while !search.finished() {
            search.refine();
            if let Some((line, _)) = search.next_reference(&current) {
                first.get_or_insert_with(|| start.elapsed());
                current = line;
                updates += 1;
            }
        }
        let elapsed = start.elapsed();
        let mut hash = blake3::Hasher::new();
        for p in &search.line {
            for x in p.to_array() {
                hash.update(&x.to_le_bytes());
            }
        }
        eprintln!(
            "Laguna {} stations, setup {setup:.2?}, first update {:.2?}, {} passes {elapsed:.2?}, {updates} updates, predicted {:.6} -> {:.6} s, line {}",
            road.len(),
            first.unwrap(),
            search.phase,
            search.baseline,
            search.best,
            hash.finalize()
        );
    }
}
