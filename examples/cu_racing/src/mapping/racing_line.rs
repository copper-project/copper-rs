//! Closed-loop line optimization from the measured corridor alone.
use super::{Road, Section};
use bevy::prelude::*;

const CLEARANCES: [f32; 3] = [0.70, 0.56, 0.44];
pub(crate) const NARROW_OPENING: f32 = 0.80;
const GRAVITY: f32 = 9.81;

#[derive(Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Reference {
    pub(crate) points: Vec<Vec3>,
    pub(crate) tangents: Vec<Vec3>,
    pub(crate) gate_targets: Vec<Option<usize>>,
}

#[derive(Default)]
struct Knot {
    center: Vec2,
    normal: Vec2,
    offset: f32,
    trial: f32,
    tangent: Vec2,
    length: f32,
    gradient: f32,
    bounds: [f32; 2],
}

fn offset_bounds(section: &Section, clearance: f32) -> [f32; 2] {
    let [left, right] = section.limits;
    let middle = (right - left) * 0.5;
    // Leave room for the chassis and tracking error. In a narrow gate the
    // reference passes through the center of the opening.
    let room = ((right + left) * 0.5 - clearance).max(0.);
    [middle - room, middle + room]
}

impl Knot {
    fn point(&self) -> Vec2 {
        self.center + self.normal * self.trial
    }
}

fn seed_from_constrictions(knots: &mut [Knot]) {
    let anchors: Vec<_> = knots
        .iter()
        .enumerate()
        .filter_map(|(i, knot)| {
            let offset = 0_f32.clamp(knot.bounds[0], knot.bounds[1]);
            (offset != 0.).then_some((i, offset))
        })
        .collect();
    let n = knots.len();
    for (i, &(start, a)) in anchors.iter().enumerate() {
        let (end, b) = anchors[(i + 1) % anchors.len()];
        let steps = (end + n - start - 1) % n + 1;
        for step in 0..steps {
            let k = &mut knots[(start + step) % n];
            let offset = a.lerp(b, step as f32 / steps as f32);
            k.offset = offset.clamp(k.bounds[0], k.bounds[1]);
            k.trial = k.offset;
        }
    }
}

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

fn is_narrow_gate(road: &[Section], i: usize) -> bool {
    let [left, right] = road[i].limits;
    left.max(right) < 0.50 && left + right <= NARROW_OPENING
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

pub(super) struct Search {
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
    pub(super) fn new(road: Road, base: &Reference) -> Self {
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

    pub(super) fn finished(&self) -> bool {
        self.phase == RADII.len() * AMPLITUDES.len()
    }

    #[cfg(test)]
    fn reference(&self) -> Reference {
        reference(&self.road, self.line.clone(), self.gates.clone())
    }

    pub(super) fn next_reference(&self, current: &Reference) -> Option<(Reference, f32)> {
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
    pub(super) fn refine(&mut self) {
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

fn gate_targets(road: &[Section]) -> Vec<Option<usize>> {
    let n = road.len();
    if n < 4 {
        return Vec::new();
    }
    let targets: Vec<_> = (0..n)
        .map(|i| {
            (0..=45)
                .rev()
                .map(|ahead| (i + n + ahead - 3) % n)
                .find(|&j| is_narrow_gate(road, j))
        })
        .collect();
    if targets.iter().any(Option::is_some) {
        targets
    } else {
        Vec::new()
    }
}

fn align_at_gates(road: &[Section], points: &mut [Vec3], gates: &[Option<usize>], clearance: f32) {
    for (i, gate) in gates.iter().enumerate() {
        let Some(gate) = *gate else { continue };
        let throat = road[gate];
        let midpoint = throat.point(0.5 * (throat.limits[1] - throat.limits[0]));
        let tangent = Vec3::Y.cross(throat.right);
        let point = points[i];
        let offset = (point - midpoint).dot(throat.right);
        let along = (point - midpoint).dot(tangent);
        let t = ((along + 4.2) / 2.0).clamp(0., 1.);
        let blend = t * t * (3. - 2. * t);
        let target = point - throat.right * (offset * blend);
        let section = road[i];
        let [low, high] = offset_bounds(&section, clearance);
        points[i] = section.point(
            (target - section.center)
                .dot(section.right)
                .clamp(low, high),
        );
    }
}

pub(super) fn seed(road: &[Section]) -> Reference {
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

fn reference(road: &[Section], line: Vec<Vec3>, gates: Vec<Option<usize>>) -> Reference {
    let n = line.len();
    let tangents = (0..n)
        .map(|i| {
            let chord = (line[(i + 4) % n] - line[(i + n - 4.min(n)) % n]).with_y(0.);
            chord.normalize_or(Vec3::Y.cross(road[i].right))
        })
        .collect();
    Reference {
        points: line,
        tangents,
        gate_targets: gates,
    }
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

fn geometric_candidate(road: &[Section], clearance: f32) -> Vec<Vec3> {
    // Roughly half-meter spacing. Distribute the remainder across the
    // loop so the last segment has the same weight as the others.
    let n = road.len() / 5;
    if n < 4 {
        return road.iter().map(|s| s.center).collect();
    }
    let mut knots: Vec<_> = (0..n)
        .map(|i| {
            let index = i * road.len() / n;
            let section = road[index];
            let nominal = offset_bounds(&section, clearance);
            let length = road.len();
            let [low, high] = (0..5).fold(nominal, |[low, high], j| {
                let [a, b] = offset_bounds(&road[(index + length + j - 2) % length], clearance);
                [low.max(a), high.min(b)]
            });
            Knot {
                center: section.center.xz(),
                normal: section.right.xz(),
                bounds: if low <= high { [low, high] } else { nominal },
                ..default()
            }
        })
        .collect();
    seed_from_constrictions(&mut knots);
    // Minimize half the squared changes in unit tangent plus a small
    // length penalty. Use a fixed number of accelerated projected steps.
    for step in 0..96 {
        for i in 0..n {
            let edge = knots[(i + 1) % n].point() - knots[i].point();
            let k = &mut knots[i];
            k.length = edge.length().max(0.01);
            k.tangent = edge / k.length;
            k.gradient = 0.;
        }
        for i in 0..n {
            let j = (i + 1) % n;
            let t = knots[i].tangent;
            let change = 2. * t - knots[(i + n - 1) % n].tangent - knots[j].tangent;
            // Differentiate normalization, then project each endpoint's
            // gradient onto its own measured cross-track direction.
            let force = (change - t * change.dot(t)) / knots[i].length + 0.01 * t;
            knots[i].gradient -= force.dot(knots[i].normal);
            knots[j].gradient += force.dot(knots[j].normal);
        }
        let momentum = step as f32 / (step + 3) as f32;
        for k in &mut knots {
            let next = (k.trial - 0.006 * k.gradient).clamp(k.bounds[0], k.bounds[1]);
            k.trial = next + momentum * (next - k.offset);
            k.offset = next;
        }
    }
    // A periodic cubic B-spline keeps the offset inside the bounds and
    // gives one target per localization station, including across the seam.
    road.iter()
        .enumerate()
        .map(|(i, s)| {
            let u = i as f32 * n as f32 / road.len() as f32;
            let j = u as usize;
            let t = u.fract();
            let v = 1. - t;
            let [a, b, c, d] = [j + n - 1, j, j + 1, j + 2].map(|k| knots[k % n].offset);
            let [low, high] = offset_bounds(s, clearance);
            s.point(
                ((a * v * v * v
                    + b * (4. - 6. * t * t + 3. * t * t * t)
                    + c * (4. - 6. * v * v + 3. * v * v * v)
                    + d * t * t * t)
                    / 6.)
                    .clamp(low, high),
            )
        })
        .collect()
}

#[cfg(test)]
pub(crate) fn check(road: &[Section], line: &[Vec3]) {
    assert_eq!(road.len(), line.len());
    for (s, p) in road.iter().zip(line) {
        let offset = (*p - s.center).dot(s.right);
        let [low, high] = offset_bounds(s, CLEARANCES[2]);
        assert!(offset >= low - 1e-5 && offset <= high + 1e-5);
    }
    // Measure heading changes on the final dense line including its seam.
    let bending = |path: &[Vec3]| {
        let n = path.len();
        (0..n)
            .map(|i| {
                let before = (path[i] - path[(i + n - 5) % n]).xz().normalize();
                let after = (path[(i + 5) % n] - path[i]).xz().normalize();
                before.distance_squared(after)
            })
            .sum::<f32>()
    };
    let reference = bending(&road.iter().map(|s| s.center).collect::<Vec<_>>());
    let optimized = bending(line);
    assert!(
        optimized < reference,
        "squared heading change {reference:.3} -> {optimized:.3}"
    );
}

#[test]
fn smooths_a_winding_loop_without_track_landmarks() {
    let points: Vec<_> = (0..633)
        .map(|i| {
            let t = i as f32 * std::f32::consts::TAU / 633.;
            let r = 10. + 0.35 * (12. * t).cos();
            Vec3::new(37. + r * t.cos(), 0., -5. + r * t.sin())
        })
        .collect();
    let samples: Vec<_> = points
        .into_iter()
        .map(|center| super::track_builder::SurveySample {
            center,
            walls: [None; 2],
        })
        .collect();
    let road = super::track_builder::resample(&samples);
    let line = solve(&road).points;
    check(&road, &line);
    assert_eq!(line, solve(&road).points);
    assert!(solve(&[]).points.is_empty());
}

#[test]
fn reaches_an_off_center_exit_from_a_wide_approach() {
    let mut road: Vec<_> = (0..7500)
        .map(|i| {
            let angle = i as f32 * std::f32::consts::TAU / 7500.;
            let radial = Vec3::new(angle.cos(), 0., angle.sin());
            let mut section = Section::new(120. * radial, -radial);
            section.limits = [50., 50.];
            section
        })
        .collect();
    // A single short opening near the extreme right of the corridor.
    for section in &mut road[1000..1004] {
        section.limits = [-49., 50.];
    }
    let line = solve(&road).points;
    for i in [900, 1000] {
        let offset = (line[i] - road[i].center).dot(road[i].right);
        assert!(offset > 49., "station {i}, offset {offset}");
    }
}

#[test]
fn a_narrow_opening_guides_the_straight_approach() {
    let model = LapModel::calibrated();
    assert!(model.longitudinal(5., true) > 0.);
    assert!(model.longitudinal(5., false) < 0.);
    let mut road: Vec<_> = (0..80)
        .map(|i| Section::new(Vec3::NEG_Z * (i as f32 * 0.1), Vec3::X))
        .collect();
    assert!(gate_targets(&road).is_empty());
    for s in &mut road[40..44] {
        s.limits = [0.32; 2];
    }
    let gates = gate_targets(&road);
    assert!(gates[29].is_some_and(|gate| (40..44).contains(&gate)));
    let mut line: Vec<_> = road.iter().map(|s| s.center + Vec3::X * 0.20).collect();
    align_at_gates(&road, &mut line, &gates, 0.44);
    assert!(line[35].x.abs() < 1e-5);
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
