//! Offline closed-loop racing line search. From driver/ run
//! cargo run -r --example racing_line > /tmp/racing-line.csv
type Point = [f64; 2];

fn delta(a: Point, b: Point) -> Point {
    [a[0] - b[0], a[1] - b[1]]
}

// Signed circumcircle curvature and local arc length.
fn bend(a: Point, b: Point, c: Point) -> (f64, f64) {
    let [x, y] = delta(b, a);
    let [u, v] = delta(c, b);
    let ab = x.hypot(y);
    let bc = u.hypot(v);
    let k = 2. * (x * v - y * u) / (ab * bc * (x + u).hypot(y + v));
    (k, (ab + bc) * 0.5)
}

// Integrate absolute heading change and total variation of curvature.
// Opposing turns cost extra even if their net heading change is zero.
fn smoothness(line: &[Point]) -> (f64, f64) {
    let n = line.len();
    let at = |i: usize| bend(line[(i + n - 1) % n], line[i], line[(i + 1) % n]);
    let mut previous = at(n - 1).0;
    let mut turn = 0.;
    let mut variation = 0.;
    for i in 0..n {
        let (k, ds) = at(i);
        turn += k.abs() * ds;
        variation += (k - previous).abs();
        previous = k;
    }
    (turn, variation)
}

fn survey() -> Vec<Point> {
    include_str!("../laguna-v1.csv")
        .lines()
        .skip(1)
        .map(|row| {
            let (x, y) = row.split_once(',').unwrap();
            [x.parse().unwrap(), y.parse().unwrap()]
        })
        .collect()
}

use cu_racing_driver::curbs::INSIDE;

const LIMIT: f64 = 0.94;
// Preferred clip points within the surveyed strips. Keep a steering
// transition at each end and let the lap objective trade off successive bends.
const CLIPS: [usize; 11] = [91, 148, 201, 302, 379, 464, 484, 494, 542, 591, 648];

fn normal(p: &[Point], i: usize) -> Point {
    let n = p.len();
    let [x, y] = delta(p[(i + 1) % n], p[(i + n - 1) % n]);
    let len = x.hypot(y);
    [-y / len, x / len]
}

fn optimize(center: &[Point]) -> Vec<Point> {
    let n = center.len();
    let normals: Vec<_> = (0..n).map(|i| normal(center, i)).collect();
    let origin = center.iter().position(|p| *p == [0., 0.]).unwrap();
    let mut bounds = vec![[-0.61_f64, 0.61]; n];
    let mut apex = vec![0.; n];
    for ((begin, end, side), clip) in INSIDE.into_iter().zip(CLIPS) {
        let i = (origin + clip) % n;
        let [x, y] = normal(center, (i + n - 3) % n);
        let [u, v] = normal(center, (i + 3) % n);
        let tight = x * u + y * v < 30_f64.to_radians().cos();
        let target = if tight { LIMIT } else { 0.905 };
        apex[i] = side as f64 * target;
        for k in (begin as usize)..=end.ceil() as usize {
            let j = (origin + k) % n;
            let edge = (k as f32 - begin).min(end - k as f32);
            let limit = if edge > 1.0 { target } else { 0.68 };
            if side > 0 {
                bounds[j][1] = limit;
            } else {
                bounds[j][0] = -limit;
            }
        }
    }
    // Paint only on the shallow first bend.
    apex[(origin + 42) % n] = 0.61;
    let mut offsets = vec![0.; n];
    let mut trial = offsets.clone();
    let mut gradient = offsets.clone();
    let mut line = center.to_vec();
    let mut heading_gradient = vec![[0.; 2]; n];
    let mut heading = vec![0.; n];
    let mut turn = vec![0.; n];

    let position = |i: usize, d: f64| {
        [
            center[i][0] + d * normals[i][0],
            center[i][1] + d * normals[i][1],
        ]
    };

    // Accelerated projected gradient on the entire loop. All derivatives
    // use the same iterate, including across the arbitrary survey origin.
    for step in 0..12000 {
        for i in 0..n {
            line[i] = position(i, trial[i]);
        }
        for i in 0..n {
            let [x, y] = delta(line[(i + 1) % n], line[i]);
            let length_sq = x * x + y * y;
            heading_gradient[i] = [-y / length_sq, x / length_sq];
            heading[i] = y.atan2(x);
        }
        for i in 0..n {
            let d = heading[i] - heading[(i + n - 1) % n];
            turn[i] = d - std::f64::consts::TAU * (d / std::f64::consts::TAU).round();
        }
        // At roughly equal spacing, heading change approximates curvature.
        // Penalize its square and abrupt changes in successive turns.
        let derivative =
            |i: usize| turn[i] + 0.2 * (2. * turn[i] - turn[(i + n - 1) % n] - turn[(i + 1) % n]);
        gradient.fill(0.);
        for i in 0..n {
            let j = (i + 1) % n;
            let force = derivative(i) - derivative(j);
            let dot = |v: Point| v[0] * heading_gradient[i][0] + v[1] * heading_gradient[i][1];
            // Penalize actual path length rather than change in offset
            // from an arbitrary survey center.
            let [x, y] = delta(line[j], line[i]);
            let length = |v: Point| 0.004 * (v[0] * x + v[1] * y) / x.hypot(y);
            gradient[i] -= force * dot(normals[i]) + length(normals[i]);
            gradient[j] += force * dot(normals[j]) + length(normals[j]);
        }
        gradient[origin] += 0.08 * trial[origin];
        let momentum = step as f64 / (step as f64 + 3.);
        for i in 0..n {
            if apex[i] != 0. {
                gradient[i] += 2.5 * (trial[i] - apex[i]);
            }
            let next = (trial[i] - 0.0015 * gradient[i]).clamp(bounds[i][0], bounds[i][1]);
            trial[i] = next + momentum * (next - offsets[i]);
            offsets[i] = next;
        }
    }
    let points = |d: &[f64]| (0..n).map(|i| position(i, d[i])).collect::<Vec<_>>();
    let score = |d: &[f64]| {
        let candidate = points(d);
        let travel = time(&candidate);
        let miss: f64 = apex
            .iter()
            .zip(d)
            .filter(|(target, _)| **target != 0.)
            .map(|(target, actual)| (target - actual).powi(2))
            .sum();
        let (turn, variation) = smoothness(&candidate);
        travel + 18. * miss + d[origin] * d[origin] + 0.7 * turn + 1.5 * variation
    };
    // Compare smooth local changes by the cost of the entire closed lap.
    let mut best = score(&offsets);
    eprintln!("initial {:.3} s", time(&points(&offsets)));
    for (radius, step) in [(16, 0.08), (10, 0.04), (6, 0.02)] {
        for k in (0..n).step_by(radius / 2) {
            for sign in [-1., 1.] {
                let mut trial = offsets.clone();
                for j in 0..=2 * radius {
                    let i = (origin + n + k + j - radius) % n;
                    let x = j as f64 / radius as f64 - 1.;
                    trial[i] = (offsets[i] + sign * step * (1. - x * x).powi(3))
                        .clamp(bounds[i][0], bounds[i][1]);
                }
                let cost = score(&trial);
                if cost < best {
                    best = cost;
                    offsets = trial;
                }
            }
        }
    }
    points(&offsets)
}

fn time(line: &[Point]) -> f64 {
    let points: Vec<_> = line.iter().map(|p| p.map(|x| x as f32)).collect();
    cu_racing_driver::track::flying_lap_seconds(&points)
}

fn main() {
    let center = survey();
    let line = optimize(&center);
    eprintln!(
        "Predicted flying seconds, center {:.3}, racing {:.3}",
        time(&center),
        time(&line)
    );
    println!("east_m,north_m");
    for [x, y] in line {
        println!("{x:.6},{y:.6}");
    }
}

#[test]
fn reduces_bending_inside_reserved_corridor() {
    let road = survey();
    let line = optimize(&road);
    let total = |p: &[Point]| {
        (0..p.len())
            .map(|i| {
                let (k, ds) = bend(p[i], p[(i + 1) % p.len()], p[(i + 2) % p.len()]);
                k * k * ds
            })
            .sum::<f64>()
    };
    let (turn, variation) = smoothness(&line);
    // A time-only refinement measured 18.68 rad and 5.40 /m.
    assert!(turn < 18.5 && variation < 4.8, "{turn}, {variation}");
    assert!(time(&line) < time(&road));
    assert!(total(&line) < 0.9 * total(&road));

    for (p, q) in line.into_iter().zip(road) {
        let [x, y] = delta(p, q);
        assert!(x.hypot(y) <= LIMIT + 1e-6);
    }
}

#[test]
fn linked_turns_and_arbitrary_lap_origin() {
    let mut road = survey();
    let line = optimize(&road);
    let offset = |i| {
        let [x, y] = delta(line[i], road[i]);
        let [u, v] = normal(&road, i);
        x * u + y * v
    };
    // Stay left between T3 and T4, right between T5 and T6.
    assert!((174..=183).all(|i| offset(i) > 0.29));
    assert!((320..=360).all(|i| offset(i) < -0.29));
    // A single crossing between opposite turns.
    assert_eq!(
        (CLIPS[0]..CLIPS[1])
            .filter(|&i| offset(i) * offset(i + 1) < 0.)
            .count(),
        1
    );
    road.rotate_left(147);
    let mut rotated = optimize(&road);
    rotated.rotate_right(147);
    for (a, b) in rotated.into_iter().zip(line) {
        let [x, y] = delta(a, b);
        assert!(x.hypot(y) < 1e-8);
    }
}
