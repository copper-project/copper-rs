//! Fixed survey in local ENU meters, sampled at approximately half-meter intervals.
//! Used for the visual overlay and offline line comparison.

use super::*;
use crate::predictor::{GRIP, drag, drive_limit, remaining};

#[derive(Clone, Copy, Default, Debug, Serialize, Deserialize, Encode, Decode, Reflect)]
pub struct Drive {
    /// Equivalent steering angle, positive left.
    pub angle: Angle,
    /// Normalized throttle or negative brake.
    pub pedal: f32,
}

#[derive(Reflect)]
struct Station {
    point: [f32; 2],
    control: [f32; 2],
}

#[derive(Reflect)]
struct SpeedPlan {
    road: Vec<Station>,
    profile: Vec<f32>,
    lengths: Vec<f32>,
}

const RACING_LINE: &str = include_str!("../laguna-line-v1.csv");

fn points(csv: &str) -> impl Iterator<Item = [f32; 2]> + '_ {
    csv.lines().skip(1).map(|row| {
        let (e, n) = row.split_once(',').expect("survey columns");
        [e.parse().expect("east"), n.parse().expect("north")]
    })
}

/// Survey and matched target coordinates in local ENU meters.
pub fn stations(racing_line: bool) -> impl Iterator<Item = ([f32; 2], [f32; 2])> {
    let survey = include_str!("../laguna-v1.csv");
    let targets = if racing_line { RACING_LINE } else { survey };
    points(survey).zip(points(targets))
}

/// Sample the same periodic steering curve for display at fractional survey stations.
pub fn racing_curve(subdivisions: usize) -> impl ExactSizeIterator<Item = [f32; 2]> {
    // The overlay needs only the target spline, without a survey or speed plan.
    let curve = fit(points(RACING_LINE).map(|p| (p, p)));
    (0..curve.len() * subdivisions).map(move |i| {
        sample(
            &curve,
            i / subdivisions,
            (i % subdivisions) as f32 / subdivisions as f32,
        )
    })
}

const STEPS: usize = 8;
// Reserve grip for tracking error and model mismatch. The planning
// circle is deliberately smaller than the predicted adhesion limit.
const CORNER_SHARE: f32 = 0.41;
const FORCE_SHARE: f32 = 0.84;
const BRAKE_SHARE: f32 = 0.38;

/// Offline flying-lap estimate for a closed line in ENU meters. Use the
/// onboard spline and tire model, without a standing start or actuator delays.
pub fn flying_lap_seconds(points: &[[f32; 2]]) -> f64 {
    assert!(points.len() >= 3);
    let plan = SpeedPlan::from_points(points.iter().map(|&p| (p, p)), GRIP);
    let n = plan.profile.len();
    // Constant acceleration per interval gives the exact time 2 ds/(v0+v1).
    (0..n)
        .map(|i| {
            let speed_sum = plan.profile[i].sqrt() + plan.profile[(i + 1) % n].sqrt();
            2. * f64::from(plan.lengths[i]) / f64::from(speed_sum)
        })
        .sum()
}

fn fit(points: impl Iterator<Item = ([f32; 2], [f32; 2])>) -> Vec<Station> {
    let mut road: Vec<_> = points
        .map(|(_, [east, north])| Station {
            point: [east, north],
            control: [east, north],
        })
        .collect();
    // Periodic interpolating cubic B-spline. Solve the cyclic system
    // C[i-1] + 4 C[i] + C[i+1] = 6 P[i] at startup. Diagonal dominance
    // contracts the maximum error by at least half on each sweep.

    let n = road.len();
    for _ in 0..24 {
        for i in 0..n {
            let a = &road[(i + n - 1) % n];
            let b = &road[i];
            let c = &road[(i + 1) % n];
            let control = std::array::from_fn(|axis| {
                (6. * b.point[axis] - a.control[axis] - c.control[axis]) * 0.25
            });
            road[i].control = control;
        }
    }
    road
}

fn sample(road: &[Station], i: usize, t: f32) -> [f32; 2] {
    let n = road.len();
    let [a, b, c, d] = [i + n - 1, i, i + 1, i + 2].map(|j| road[j % n].control);
    let u = 1. - t;
    let w = [
        u * u * u,
        4. - 6. * t * t + 3. * t * t * t,
        4. - 6. * u * u + 3. * u * u * u,
        t * t * t,
    ];
    std::array::from_fn(|k| (a[k] * w[0] + b[k] * w[1] + c[k] * w[2] + d[k] * w[3]) / 6.)
}

impl SpeedPlan {
    fn from_points(points: impl Iterator<Item = ([f32; 2], [f32; 2])>, grip: f32) -> Self {
        let road = fit(points);
        let mut driver = Self {
            lengths: Vec::with_capacity(road.len() * STEPS),
            profile: Vec::with_capacity(road.len() * STEPS),
            road,
        };
        driver.plan(grip);
        driver
    }
    // First and second derivatives of the same cubic as the steering target.
    fn curvature(&self, i: usize, t: f32) -> f32 {
        let n = self.road.len();
        let [a, b, c, d] = [i + n - 1, i, i + 1, i + 2].map(|j| self.road[j % n].control);
        let u = 1. - t;
        let component = |k: usize| {
            let (p, q, r) = (b[k] - a[k], c[k] - b[k], d[k] - c[k]);
            (
                0.5 * (u * u * p + (1. + 2. * t * u) * q + t * t * r),
                u * (q - p) + t * (r - q),
            )
        };
        let (dx, ddx) = component(0);
        let (dy, ddy) = component(1);
        let norm = dx * dx + dy * dy;
        (dx * ddy - dy * ddx) / (norm * norm.sqrt())
    }

    fn position_at(&self, k: usize) -> [f32; 2] {
        sample(&self.road, k / STEPS, (k % STEPS) as f32 / STEPS as f32)
    }

    fn plan(&mut self, grip: f32) {
        // Sample about every 6 cm. Work in squared speeds so the braking
        // constraint v² <= v_next² + 2 a ds is linear in path distance.
        let count = self.road.len() * STEPS;
        let mut bends = Vec::with_capacity(count);
        for k in 0..count {
            let curvature = self.curvature(k / STEPS, (k % STEPS) as f32 / STEPS as f32);
            bends.push(curvature.abs());
            // A straight has no curvature constraint. The backward pass
            // propagates a finite entry speed from the next bend.
            self.profile.push(CORNER_SHARE * grip / curvature.abs());
            let [x, y] = self.position_at(k);
            let [u, v] = self.position_at((k + 1) % count);
            self.lengths.push((x - u).hypot(y - v));
        }
        // Two passes propagate braking constraints across the finish.
        for k in (0..2 * count).rev() {
            let i = k % count;
            let j = (i + 1) % count;
            let ds = self.lengths[i];
            let next = self.profile[j];
            // Reserve braking authority for actuator delay and tracking error.
            let braking = BRAKE_SHARE * remaining(FORCE_SHARE * grip, next * bends[i]);
            self.profile[i] = self.profile[i].min(next + 2. * braking * ds);
        }
        for k in 0..2 * count {
            let i = k % count;
            let j = (i + 1) % count;
            let v2 = self.profile[i];
            let traction = remaining(FORCE_SHARE * grip, v2 * bends[i]).min(drive_limit(v2.sqrt()));
            self.profile[j] =
                self.profile[j].min(v2 + 2. * (traction - drag(v2)) * self.lengths[i]);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn flying_time_matches_constant_radius_and_wraps() {
        let mut circle: Vec<_> = (0..64)
            .map(|i| {
                let a = i as f32 * std::f32::consts::TAU / 64.;
                [3. * a.cos(), 3. * a.sin()]
            })
            .collect();
        let time = flying_lap_seconds(&circle);
        let expected = std::f64::consts::TAU * (3. / f64::from(CORNER_SHARE * GRIP)).sqrt();
        assert!((time - expected).abs() < 0.01);
        circle.rotate_left(17);
        assert!((time - flying_lap_seconds(&circle)).abs() < 0.001);
    }
}
