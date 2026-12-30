//! A periodic racing line from the measured corridor alone.
use crate::track::Section;
use bevy::prelude::*;

mod refinement;
#[cfg(test)]
pub(crate) use refinement::solve;
pub(crate) use refinement::{Search, seed};

const CLEARANCES: [f32; 3] = [0.70, 0.56, 0.44];
pub(crate) const NARROW_OPENING: f32 = 0.80;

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

fn is_narrow_gate(road: &[Section], i: usize) -> bool {
    let [left, right] = road[i].limits;
    left.max(right) < 0.50 && left + right <= NARROW_OPENING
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
        .map(|center| crate::mapping::track_builder::SurveySample {
            center,
            walls: [None; 2],
        })
        .collect();
    let road = crate::mapping::track_builder::resample(&samples);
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
