//! Closed-loop line optimization from the measured corridor alone.
use super::Section;
use bevy::prelude::*;

// Leave at least 70 cm to the nominal wall for the chassis, localization
// error and pure pursuit cutting inside the target curve.
const LIMIT: f32 = 0.50;

#[derive(Default)]
struct Knot {
    center: Vec2,
    normal: Vec2,
    offset: f32,
    trial: f32,
    tangent: Vec2,
    length: f32,
    gradient: f32,
}

impl Knot {
    fn point(&self) -> Vec2 {
        self.center + self.normal * self.trial
    }
}

pub(super) fn solve(road: &[Section]) -> Vec<Vec3> {
    // Roughly half-meter spacing. Distribute the remainder across the
    // loop so the last segment has the same weight as the others.
    let n = road.len() / 5;
    if n < 4 {
        return road.iter().map(|s| s.center).collect();
    }
    let mut knots: Vec<_> = (0..n)
        .map(|i| {
            let section = road[i * road.len() / n];
            Knot {
                center: section.center.xz(),
                normal: section.right.xz(),
                ..default()
            }
        })
        .collect();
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
            let next = (k.trial - 0.006 * k.gradient).clamp(-LIMIT, LIMIT);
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
            s.point(
                (a * v * v * v
                    + b * (4. - 6. * t * t + 3. * t * t * t)
                    + c * (4. - 6. * v * v + 3. * v * v * v)
                    + d * t * t * t)
                    / 6.,
            )
        })
        .collect()
}

#[cfg(test)]
pub(crate) fn check(road: &[Section], line: &[Vec3]) {
    assert_eq!(road.len(), line.len());
    for (s, p) in road.iter().zip(line) {
        assert!(s.center.distance(*p) <= LIMIT + 1e-5);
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
    eprintln!("Squared heading change {reference:.3} -> {optimized:.3}");
    assert!(optimized < reference);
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
    let road = super::track_builder::resample(&points);
    let line = solve(&road);
    check(&road, &line);
    assert_eq!(line, solve(&road));
    assert!(solve(&[]).is_empty());
}
