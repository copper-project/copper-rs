//! Offline planar minimum-curvature approximation. From driver/ run
//! cargo run -r --example racing_line > laguna-line-v1.csv
type Point = [f64; 2];

fn delta(a: Point, b: Point) -> Point {
    [a[0] - b[0], a[1] - b[1]]
}

// Squared circumcircle curvature weighted by local arc length.
#[cfg(test)]
fn cost(a: Point, b: Point, c: Point) -> f64 {
    let [x, y] = delta(b, a);
    let [u, v] = delta(c, b);
    let ab = x.hypot(y);
    let bc = u.hypot(v);
    let k = 2. * (x * v - y * u) / (ab * bc * (x + u).hypot(y + v));
    k * k * (ab + bc) * 0.5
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

const LIMIT: f64 = 0.30;

fn normal(p: &[Point], i: usize) -> Point {
    let n = p.len();
    let [x, y] = delta(p[(i + 1) % n], p[(i + n - 1) % n]);
    let len = x.hypot(y);
    [-y / len, x / len]
}

fn optimize(center: &[Point]) -> Vec<Point> {
    let n = center.len();
    let normals: Vec<_> = (0..n).map(|i| normal(center, i)).collect();
    let mut offsets = vec![0.; n];
    let mut trial = offsets.clone();
    let mut gradient = offsets.clone();
    let mut line = center.to_vec();
    let mut heading_gradient = vec![[0.; 2]; n];
    let mut heading = vec![0.; n];
    let mut turn = vec![0.; n];
    let mut straight = vec![0.; n];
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
            // Freeze weights from the survey, before moving any stations.
            if step == 0 {
                straight[i] = 1. / (1. + (turn[i] / 0.04).powi(4));
            }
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
            // Smoothed total variation charges for lateral travel along
            // straights. A detour to the middle and back costs twice.
            let diff = trial[j] - trial[i];
            let tv = 0.001 * (straight[i] + straight[j]) * diff / (diff * diff + 1e-6).sqrt();
            gradient[i] -= force * dot(normals[i]) + tv;
            gradient[j] += force * dot(normals[j]) + tv;
        }
        let momentum = step as f64 / (step as f64 + 3.);
        for i in 0..n {
            let next = (trial[i] - 0.005 * gradient[i]).clamp(-LIMIT, LIMIT);
            trial[i] = next + momentum * (next - offsets[i]);
            offsets[i] = next;
        }
    }
    (0..n).map(|i| position(i, offsets[i])).collect()
}

fn main() {
    println!("east_m,north_m");
    for [x, y] in optimize(&survey()) {
        println!("{x:.6},{y:.6}");
    }
}

#[test]
fn reduces_bending_inside_reserved_corridor() {
    let road = survey();
    let line = optimize(&road);
    let total = |p: &[Point]| {
        (0..p.len())
            .map(|i| cost(p[i], p[(i + 1) % p.len()], p[(i + 2) % p.len()]))
            .sum::<f64>()
    };
    assert!(total(&line) < 0.9 * total(&road));

    for (p, q) in line.into_iter().zip(road) {
        let [x, y] = delta(p, q);
        assert!(x.hypot(y) <= 0.300001);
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
    assert!((162..=183).all(|i| offset(i) > 0.29));
    assert!((320..=363).all(|i| offset(i) < -0.29));
    // A single crossing between opposite turns.
    assert_eq!(
        (216..282)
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
