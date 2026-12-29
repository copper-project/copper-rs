//! Closed, forward-running Laguna Seca centerline. See the design notes for
//! layout references, scale checks and the limits of the elevation model.
use crate::track::{Course, Section};
use bevy::prelude::*;

pub const LAP: f32 = 360.17;
pub const COUNT: usize = 3602;
pub const STEP: f32 = LAP / COUNT as f32;
const APEX: [usize; 12] = [2, 5, 8, 10, 13, 15, 18, 20, 21, 24, 26, 28];

// Plan coordinates, tangent heading in degrees, incoming and outgoing
// Bezier handle lengths. One common horizontal scale is solved below.
const KNOTS: &[[f32; 5]] = &[
    [400., 950., 0., 42., 60.], // grid
    [538., 948., -2., 42., 39.],
    [626., 932., -21., 32., 38.], // 1
    [763., 869., -28., 42., 30.],
    [817., 833., -61., 17., 17.],
    [807., 780., -139., 16., 18.], // 2 Andretti
    [747., 790., 139., 21., 49.],
    [576., 875., 169., 61., 36.],
    [510., 840., -104., 27., 50.], // 3
    [465., 631., -100., 60., 27.],
    [492., 563., -33., 22., 42.], // 4
    [694., 460., -12., 72., 69.],
    [918., 425., -9., 63., 30.],
    [969., 373., -83., 24., 25.], // 5
    [923., 276., -122., 57., 75.],
    [754., 22., -145., 30., 28.], // 6
    [628., 9., 176., 32., 37.],
    [375., 107., 156., 63., 22.],
    [308., 143., 161., 30., 28.], // 7
    [237., 157., 172., 25., 20.],
    [204., 184., 89., 15., 16.],  // 8 Corkscrew
    [195., 231., 138., 14., 24.], // 8A
    [109., 281., 162., 30., 42.],
    [33., 342., 117., 24., 18.],
    [38., 416., 52., 22., 42.], // 9 Rainey
    [163., 565., 49., 45., 17.],
    [188., 608., 90., 22., 32.], // 10
    [50., 794., 128., 54., 36.],
    [18., 860., 61., 33., 23.], // 11
    [86., 887., 12., 28., 85.],
    [345., 942., 11., 98., 24.],
];

fn plan() -> (Vec<Vec2>, [f32; KNOTS.len()]) {
    let mut points = Vec::new();
    let mut stations = [0.; KNOTS.len()];
    let mut length = 0.;
    let position = |k: [f32; 5]| Vec2::new(k[1] - 950., 400. - k[0]);
    let tangent = |k: [f32; 5]| -Vec2::from_angle(k[2].to_radians()).perp();
    let mut last = Vec2::ZERO;
    for (i, &a) in KNOTS.iter().enumerate() {
        let b = KNOTS[(i + 1) % KNOTS.len()];
        let p = position(a);
        let q = position(b);
        let c = p + tangent(a) * a[4];
        let d = q - tangent(b) * b[3];
        for j in 0..128 {
            let t = j as f32 / 128.;
            let u = 1. - t;
            let point = p * u.powi(3) + 3. * u * t * (u * c + t * d) + q * t.powi(3);
            length += last.distance(point);
            if j == 0 {
                stations[i] = length;
            }
            points.push(point);
            last = point;
        }
    }
    (points, stations)
}

// Heights are estimates except for the two published drops. Hermite grades
// keep the crest and landings continuous across segment boundaries.
fn elevation(s: f32, turns: &[f32; 12]) -> f32 {
    let crest = turns[7] - 3.;
    let profile = [
        (0., 0., 0.),
        (turns[0], 0.55, 0.),
        (turns[1], 0., 0.),
        (turns[3], 0., 0.),
        (turns[4], 0.32, 0.025),
        (turns[5], 2.05, 0.04),
        (turns[6], 5.15, 0.045),
        (crest, 5.4, 0.),
        (crest + 3., 5.18, -0.12),
        (crest + 8., 4.43, -0.18),
        (crest + 13.72, 3.6, -0.105),
        (turns[9], 2.08, -0.065),
        (turns[10], 0.6, -0.04),
        (turns[11], 0., 0.),
        (LAP, 0., 0.),
    ];
    for pair in profile.windows(2) {
        let (a, h, g) = pair[0];
        let (b, k, l) = pair[1];
        if s <= b {
            let t = (s - a) / (b - a);
            let u = 1. - t;
            return h + (k - h) * t * t * (3. - 2. * t) + (b - a) * t * u * (u * g - t * l);
        }
    }
    0.
}

pub fn course() -> Course {
    let (mut points, knots) = plan();
    points.push(Vec2::ZERO);
    let mut distance = vec![0.];
    for [a, b] in points.windows(2).map(|p| [p[0], p[1]]) {
        distance.push(distance.last().unwrap() + a.distance(b));
    }
    let total = *distance.last().unwrap();
    let mut turns = APEX.map(|i| knots[i] * LAP / total);
    // March along the plan by the horizontal component of each 3D step.
    // Reproject the turn stations after accounting for the grades.
    let mut centers = Vec::with_capacity(COUNT);
    for _ in 0..3 {
        let mut horizontal = vec![0.];
        let mut previous = 0.;
        for i in 1..=COUNT {
            let h = elevation(i as f32 * STEP, &turns);
            horizontal
                .push(horizontal.last().unwrap() + (STEP * STEP - (h - previous).powi(2)).sqrt());
            previous = h;
        }
        let scale = horizontal[COUNT] / total;
        centers.clear();
        for (i, &s) in horizontal[..COUNT].iter().enumerate() {
            let j = distance.partition_point(|&x| x * scale <= s) - 1;
            let t = (s / scale - distance[j]) / (distance[j + 1] - distance[j]);
            let p = points[j].lerp(points[j + 1], t) * scale;
            centers.push(Vec3::new(p.x, elevation(i as f32 * STEP, &turns), p.y));
        }
        turns = APEX.map(|i| horizontal.partition_point(|&x| x < knots[i] * scale) as f32 * STEP);
    }
    let road = centers
        .iter()
        .enumerate()
        .map(|(i, &center)| {
            let along = centers[(i + 1) % COUNT] - centers[(i + COUNT - 1) % COUNT];
            let mut section = Section::new(center, along.cross(Vec3::Y).normalize());
            // Allow a short cut across the right curb from Turn 8 to 8A.
            // Taper the rail back to its usual position over two meters.
            let s = i as f32 * STEP;
            let distance = (s - s.clamp(turns[7], turns[8])).abs();
            let t = (1. - distance / 2.).max(0.);
            section.limits[1] += 0.10 * t * t * (3. - 2. * t);
            section
        })
        .collect();
    Course {
        road,
        turns: turns.map(|s| (s / STEP).round() as usize).to_vec(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn corkscrew_clearance_is_local_to_the_right_rail() {
        let Course { road, turns } = course();
        let normal = crate::track::NOMINAL_LIMIT;
        for (i, section) in road.iter().enumerate() {
            let [left, right] = section.limits;
            assert_eq!(left, normal);
            if (turns[7]..=turns[8]).contains(&i) {
                assert_eq!(right, normal + 0.10);
            } else if i.abs_diff(i.clamp(turns[7], turns[8])) as f32 * STEP >= 2. {
                assert_eq!(right, normal);
            }
            let next = road[(i + 1) % COUNT];
            assert!((next.wall(1) - section.wall(1)).dot(next.center - section.center) > 0.);
        }
    }

    #[test]
    fn closed_lap_with_corkscrew_and_no_folded_shoulders() {
        let Course { road, turns } = course();
        assert_eq!(road[0].center, Vec3::ZERO);
        assert!(road[0].right.dot(Vec3::X) > 0.999);
        let hill = road[turns[8]];
        let recovery = course().recovery(hill.center - Vec3::Y * 9.);
        assert!(recovery.translation.distance(hill.center) < 0.08);
        assert!(recovery.forward().y < -0.15);
        let mut length = 0.;
        for (i, a) in road.iter().enumerate() {
            let b = road[(i + 1) % COUNT];
            let delta = b.center - a.center;
            length += delta.length();
            assert!((delta.length() - STEP).abs() < 0.001);
            for side in [-1., 1.] {
                let edge =
                    |k| crate::track::runoff_offset(&road, k, side, crate::track::HALF_WIDTH + 1.);
                assert!(
                    (b.point(edge((i + 1) % COUNT)) - a.point(edge(i))).dot(delta) > 0.,
                    "fold at {i}"
                );
            }
        }
        assert!((length - LAP).abs() < 0.01);
        let crest = turns[7] - 30;
        let exit = crest + 137;
        assert!((road[crest].center.y - road[exit].center.y - 1.8).abs() < 0.005);
        assert!((road[crest].center.y - road[turns[9]].center.y - 3.32).abs() < 0.005);
        for (i, apex) in turns.into_iter().enumerate() {
            let right = road[apex + 15].right.cross(road[apex - 15].right).y > 0.;
            assert_eq!(right, matches!(i, 2 | 3 | 6 | 8 | 10), "apex {i}");
        }
    }
}
