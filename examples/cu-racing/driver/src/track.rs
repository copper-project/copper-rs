//! Fixed survey in local ENU meters, sampled at approximately half-meter intervals.
//! Grid at (35° N, 120° W, 50 m ellipsoid), heading east. Half-width 1 m.
mod control;
use super::*;
use crate::predictor::{GRIP, drag, drive_limit, remaining};
use cu_gnss_imu::Navigation;
use cu29::units::si::velocity::meter_per_second;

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
    center: [f32; 2],
}

#[derive(Reflect)]
pub struct MapDriver {
    road: Vec<Station>,
    mode: Mode,
    profile: Vec<f32>,
    lengths: Vec<f32>,
    controller: Option<control::Controller>,
}

#[derive(Clone, Copy, Reflect, Encode, Decode, PartialEq)]
enum Mode {
    Waiting,
    Driving,
    Stopped,
}

impl Freezable for MapDriver {
    fn freeze<E: bincode::enc::Encoder>(
        &self,
        e: &mut E,
    ) -> Result<(), bincode::error::EncodeError> {
        Encode::encode(&self.mode, e)?;
        Encode::encode(&self.controller, e)
    }

    fn thaw<D: bincode::de::Decoder>(
        &mut self,
        d: &mut D,
    ) -> Result<(), bincode::error::DecodeError> {
        self.mode = Decode::decode(d)?;
        self.controller = Decode::decode(d)?;
        Ok(())
    }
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
    let plan = MapDriver::from_points(points.iter().map(|&p| (p, p)), GRIP);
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
        .map(|(center, [east, north])| Station {
            center,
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

impl MapDriver {
    fn load(racing_line: bool) -> Self {
        Self::from_points(stations(racing_line), GRIP)
    }

    fn from_points(points: impl Iterator<Item = ([f32; 2], [f32; 2])>, grip: f32) -> Self {
        let road = fit(points);
        let mut driver = Self {
            controller: None,
            lengths: Vec::with_capacity(road.len() * STEPS),
            profile: Vec::with_capacity(road.len() * STEPS),
            road,
            mode: Mode::Waiting,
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

    fn target_speed(&self, start: usize, t: f32, speed: f32) -> f32 {
        let count = self.profile.len();
        let x = t * STEPS as f32;
        let mut i = (start * STEPS + x as usize) % count;
        let blend = x.fract();
        let mut reference =
            self.profile[i] + blend * (self.profile[(i + 1) % count] - self.profile[i]);
        // Anticipate the queued command and motor response. Only advance
        // braking, so a fast exit cannot cause early acceleration.
        // 120 ms includes transport and the provisional closed-loop response
        // budget. At 8 m/s the preview spans less than one meter.
        let mut distance = speed.max(0.) * 0.12;
        let mut ds = self.lengths[i] * (1. - blend);
        for _ in 0..32 {
            if distance <= 0. {
                break;
            }
            let j = (i + 1) % count;

            if distance < ds {
                reference = reference.min(
                    self.profile[j]
                        + (self.profile[i] - self.profile[j]) * (ds - distance) / self.lengths[i],
                );
                break;
            }
            reference = reference.min(self.profile[j]);
            distance -= ds;
            i = j;
            ds = self.lengths[i];
        }
        reference.sqrt()
    }

    fn clearance(
        &self,
        nearest: usize,
        [east, north, yaw]: [f32; 3],
        sigma: f32,
        yaw_sigma: f32,
    ) -> Option<()> {
        let at = |ahead| &self.road[(nearest + ahead) % self.road.len()];
        let (sin, cos) = yaw.sin_cos();
        // Contact clearance includes paint, and only extends over surveyed
        // drivable curbs on the corresponding side. Test both axle centers.
        for along in [-0.30, -0.17145, 0., 0.15875, 0.30] {
            let x = east + along * cos;
            let y = north + along * sin;
            let mut distance = f32::INFINITY;
            let mut segment = 0;
            let mut fraction = 0.;
            for k in self.road.len() - 2..self.road.len() + 2 {
                let [a, b] = at(k).center;
                let [c, d] = at(k + 1).center;
                let (u, v) = (c - a, d - b);
                let t = (((x - a) * u + (y - b) * v) / (u * u + v * v)).clamp(0., 1.);
                let ds = (x - a - t * u).powi(2) + (y - b - t * v).powi(2);
                if ds < distance {
                    distance = ds;
                    segment = k;
                    fraction = t;
                }
            }
            // The shell narrows past the axles to 132 mm at the bumpers.
            let half_width = if along.abs() > 0.2 { 0.132 } else { 0.155 };
            let edge = distance.sqrt() + half_width + 3. * (sigma + along.abs() * yaw_sigma);
            if edge < 1.04 {
                continue;
            }
            let [a, b] = at(segment).center;
            let [c, d] = at(segment + 1).center;
            let s = ((nearest + segment) % self.road.len()) as f32 + fraction;
            let side = ((c - a) * (y - b) - (d - b) * (x - a)).signum();
            // Stay a quarter station back from either end of the strip.
            if edge >= 1.20
                || !crate::curbs::INSIDE
                    .iter()
                    .any(|&(l, r, dir)| dir as f32 == side && s >= l + 0.25 && s <= r - 0.25)
            {
                return None;
            }
        }
        Some(())
    }

    fn command(&self, n: &Navigation) -> Option<Drive> {
        let east = n.east.get::<meter>();
        let north = n.north.get::<meter>();
        let yaw = n.yaw.get::<radian>();
        let speed = n.forward.get::<meter_per_second>();
        let sigma = n.horizontal_sigma.get::<meter>();
        if n.fix_age > CuDuration::from_millis(180)
            || !(0.0..0.12).contains(&n.yaw_sigma.get::<radian>())
            || !(0.0..0.1).contains(&sigma)
            || !yaw.is_finite()
            || !speed.is_finite()
            || speed < -0.2
        {
            return None;
        }
        let mut best = f32::INFINITY;
        let mut nearest = 0;
        for (i, p) in self.road.iter().enumerate() {
            let d = (p.center[0] - east).powi(2) + (p.center[1] - north).powi(2);
            if d < best {
                best = d;
                nearest = i;
            }
        }
        let at = |ahead| &self.road[(nearest + ahead) % self.road.len()];
        let (sin, cos) = yaw.sin_cos();
        self.clearance(
            nearest,
            [east, north, yaw],
            sigma,
            n.yaw_sigma.get::<radian>(),
        )?;
        // Position between the two perpendicular bisectors of this survey
        // cell. Adjacent cells agree at the boundary (+0.5 and -0.5).
        let gap = |p: &Station| {
            let dx = p.center[0] - at(0).center[0];
            let dy = p.center[1] - at(0).center[1];
            (1. - 2. * (dx * (east - at(0).center[0]) + dy * (north - at(0).center[1]))
                / (dx * dx + dy * dy))
                .max(0.)
        };
        let left_gap = gap(at(self.road.len() - 1));
        let right_gap = gap(at(1));
        let fraction = 0.5 * (left_gap - right_gap) / (left_gap + right_gap).max(1e-6);
        let (start, t) = if fraction < 0. {
            (nearest + self.road.len() - 1, 1. + fraction)
        } else {
            (nearest, fraction)
        };
        let (lookahead, preview) = if self.controller.is_none() {
            (1.7, 0.50)
        } else {
            (2., 0.40)
        };
        let ahead = t + lookahead + preview * (speed - 4.8).max(0.);
        let [x, y] = sample(&self.road, start + ahead as usize, ahead.fract());
        let (x, y) = (x - east, y - north);
        let forward = x * cos + y * sin;
        let left = y * cos - x * sin;
        if forward < 0.35 {
            return None;
        }
        // Pursue the chassis center along its velocity direction. Project
        // the chord in that frame with a bounded small-angle correction.
        let beta = n.sideslip.get::<radian>();
        if n.sideslip_valid && !beta.is_finite() {
            return None;
        }
        let left = if n.sideslip_valid {
            left - forward * beta.clamp(-0.12, 0.12)
        } else {
            left
        };
        let angle = (2. * 0.3302 * left).atan2(x * x + y * y);
        // Linear bicycle understeer gradient in rad/(m/s²). Provisional
        // for grip driving, pending steady-circle calibration on the car.
        let lateral = (speed * speed * self.curvature(start, t)).clamp(-8., 8.);
        let angle = angle + 0.003 * lateral;
        let reference = self.target_speed(start, t, speed);
        Some(Drive {
            angle: Angle::new::<radian>(angle.clamp(-0.4189, 0.4189)),
            pedal: (0.04 + 0.60 * (reference - speed)).clamp(-1., 1.),
        })
    }
}

impl CuTask for MapDriver {
    type Resources<'r> = ();
    type Input<'m> = input_msg!(Navigation);
    type Output<'m> = output_msg!(Drive);
    fn new(config: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        let path = config
            .map(|c| c.get::<String>("path"))
            .transpose()?
            .flatten();
        let racing_line = match path.as_deref() {
            Some("racing") => true,
            Some("center") | None => false,
            _ => return Err(CuError::from("Expected path racing or center")),
        };
        let controller = config
            .map(|c| c.get::<String>("controller"))
            .transpose()?
            .flatten();
        // Without predictive corrections, pursuit needs more grip in
        // reserve to track changes in curvature through the actuator delay.
        if matches!(controller.as_deref(), None | Some("pursuit")) {
            return Ok(Self::from_points(stations(racing_line), 0.45 * GRIP));
        }
        let mut driver = Self::load(racing_line);
        match controller.as_deref() {
            Some("mpc") => driver.controller = Some(Default::default()),
            Some("mpcc") => driver.controller = Some(control::Controller::contouring()),
            _ => return Err(CuError::from("Expected controller pursuit, mpc or mpcc")),
        }
        Ok(driver)
    }
    fn process(
        &mut self,
        ctx: &CuContext,
        input: &Self::Input<'_>,
        out: &mut Self::Output<'_>,
    ) -> CuResult<()> {
        out.clear_payload();
        out.tov = input.tov;
        let now = ctx.now();
        if self.mode != Mode::Stopped
            && let (Tov::Time(t), Some(n)) = (input.tov, input.payload())
            && t <= now
            && now - t <= CuDuration::from_millis(12)
            && let Some(command) = self.control(n, t)
        {
            self.mode = Mode::Driving;
            out.set_payload(command);
        } else if self.mode != Mode::Waiting {
            // Do not resume on reacquisition. Restart the task on the grid.
            self.mode = Mode::Stopped;
            out.tov = Tov::Time(now);
            out.set_payload(Drive {
                angle: Angle::default(),
                pedal: -1.,
            });
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn spline_interpolates_every_knot_and_steering_crosses_cells_smoothly() {
        let driver = MapDriver::load(true);
        for (i, a) in driver.road.iter().enumerate() {
            let b = &driver.road[(i + 1) % driver.road.len()];
            for axis in 0..2 {
                assert!((sample(&driver.road, i, 0.)[axis] - a.point[axis]).abs() < 0.00003);
                assert!((sample(&driver.road, i, 1.)[axis] - b.point[axis]).abs() < 0.00003);
            }
            let dx = b.center[0] - a.center[0];
            let dy = b.center[1] - a.center[1];
            let drive = |t: f32| {
                driver
                    .command(&Navigation {
                        east: Length::new::<meter>(a.center[0] + dx * t),
                        north: Length::new::<meter>(a.center[1] + dy * t),
                        yaw: Angle::new::<radian>(dy.atan2(dx)),
                        ..Default::default()
                    })
                    .unwrap()
            };
            let before = drive(0.4999);
            let after = drive(0.5001);
            assert!((before.angle - after.angle).get::<radian>().abs() < 0.001);
            assert!((before.pedal - after.pedal).abs() < 0.001);
        }
    }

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

    #[test]
    fn survey_wraps_and_brakes_before_turns() {
        let driver = MapDriver::load(true);
        assert_eq!(driver.road.len(), 720);
        let mut anticipated = false;
        for (i, &v2) in driver.profile.iter().enumerate() {
            let t = (i % STEPS) as f32 / STEPS as f32;
            let request = driver.target_speed(i / STEPS, t, v2.sqrt());
            assert!(request <= v2.sqrt() + 1e-5);
            anticipated |= request < v2.sqrt() - 0.1;
            let j = (i + 1) % driver.profile.len();
            let ds = driver.lengths[i];
            let bend = driver.curvature(i / STEPS, t).abs();
            assert!((0.025..0.11).contains(&ds));
            assert!(v2.is_finite() && v2 * bend <= (CORNER_SHARE * GRIP) + 1e-4);
            let next = driver.profile[j];
            assert!(
                v2 <= next
                    + 2. * ds * BRAKE_SHARE * remaining(FORCE_SHARE * GRIP, next * bend)
                    + 1e-4
            );
            let traction = remaining(FORCE_SHARE * GRIP, v2 * bend).min(drive_limit(v2.sqrt()));
            assert!(next <= v2 + 2. * ds * (traction - drag(v2)) + 1e-4);
        }
        assert!(anticipated);
    }

    #[test]
    fn clearance_uses_the_survey_even_when_the_target_is_near_the_edge() {
        let driver = MapDriver::load(true);
        let (i, p) = driver
            .road
            .iter()
            .enumerate()
            .find(|(_, p)| (p.point[0] - p.center[0]).hypot(p.point[1] - p.center[1]) > 0.65)
            .unwrap();
        let next = &driver.road[(i + 1) % driver.road.len()];
        let dx = p.point[0] - p.center[0];
        let dy = p.point[1] - p.center[1];
        let offset = dx.hypot(dy);
        let at = |distance: f32| Navigation {
            east: Length::new::<meter>(p.center[0] + distance * dx / offset),
            north: Length::new::<meter>(p.center[1] + distance * dy / offset),
            yaw: Angle::new::<radian>(
                (next.point[1] - p.point[1]).atan2(next.point[0] - p.point[0]),
            ),
            ..Default::default()
        };
        // Even on a curb, a 155 mm half-width shell at 1.10 m extends
        // beyond the 1.20 m limit. The target itself must be drivable.
        assert!(driver.command(&at(offset)).is_some());
        assert!(driver.command(&at(1.10)).is_none());
    }

    #[test]
    fn refuse_uncertain_stale_and_wrong_way_estimates() {
        let driver = MapDriver::load(true);
        let mut n = Navigation::default();
        assert!(driver.command(&n).unwrap().pedal > 0.);
        n.yaw = Angle::new::<radian>(std::f32::consts::PI);
        assert!(driver.command(&n).is_none());
        n.yaw = Angle::default();
        n.horizontal_sigma = Length::new::<meter>(0.2);
        assert!(driver.command(&n).is_none());
        n.horizontal_sigma = Length::default();
        n.fix_age = CuDuration::from_millis(181);
        assert!(driver.command(&n).is_none());
    }

    #[test]
    fn lost_navigation_latches_braking_until_restart() -> CuResult<()> {
        let (ctx, clock) = CuContext::new_mock_clock();
        let mut driver = MapDriver::load(true);
        let mut out = CuMsg::new(None);
        let mut n = CuMsg::new(Some(Navigation::default()));
        driver.process(&ctx, &n, &mut out)?;
        assert!(out.payload().is_none());
        n.tov = Tov::Time(ctx.now());
        driver.process(&ctx, &n, &mut out)?;
        assert!(out.payload().unwrap().pedal > 0.);
        clock.increment(CuDuration::from_millis(13));
        driver.process(&ctx, &n, &mut out)?;
        assert!(out.payload().unwrap().pedal < 0.);
        n.tov = Tov::Time(ctx.now());
        driver.process(&ctx, &n, &mut out)?;
        assert!(out.payload().unwrap().pedal < 0.);
        Ok(())
    }
}
