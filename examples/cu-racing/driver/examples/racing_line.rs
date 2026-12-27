//! Offline planar minimum-curvature approximation. From driver/ run
//! cargo run -r --example racing_line > laguna-line-v1.csv
type Point = [f64; 2];

fn delta(a: Point, b: Point) -> Point {
    [a[0] - b[0], a[1] - b[1]]
}

// Squared circumcircle curvature weighted by local arc length.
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

fn optimize(center: &[Point]) -> Vec<Point> {
    // Reserve 35 cm for the footprint and 35 cm for estimation and tracking.
    const LIMIT: f64 = 0.30;
    let n = center.len();
    let mut line = center.to_vec();
    let mut offsets = vec![0.; n];
    // Cyclic coordinate descent. Moving one station changes three terms.
    // Keep the grid pinned and include both neighbors across the lap seam.
    for _ in 0..1500 {
        let mut largest = 0_f64;
        for i in 1..n {
            let [a, b, c, d] = [i + n - 2, i + n - 1, i + 1, i + 2].map(|j| line[j % n]);
            let [x, y] = delta(center[(i + 1) % n], center[i - 1]);
            let len = x.hypot(y);
            let point = |s: f64| [center[i][0] - s * y / len, center[i][1] + s * x / len];
            let objective = |s| {
                let p = point(s);
                cost(a, b, p) + cost(b, p, c) + cost(p, c, d)
            };
            // Estimate the local quadratic minimum and accept only improvements.
            let s = offsets[i];
            let h = 0.0001;
            let (lo, mid, hi) = (objective(s - h), objective(s), objective(s + h));
            let second = lo + hi - 2. * mid;
            if second > 0. {
                let next = (s + 0.5 * h * (lo - hi) / second).clamp(-LIMIT, LIMIT);
                if objective(next) < mid {
                    largest = largest.max((next - s).abs());
                    offsets[i] = next;
                    line[i] = point(next);
                }
            }
        }
        if largest < 1e-7 {
            break;
        }
    }
    line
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
    assert_eq!(line[0], road[0]);
    for (p, q) in line.into_iter().zip(road) {
        let [x, y] = delta(p, q);
        assert!(x.hypot(y) <= 0.300001);
    }
}
