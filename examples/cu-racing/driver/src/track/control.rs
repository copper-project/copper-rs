//! Fixed-budget shooting MPC. Replan every five navigation observations.
use super::*;
use crate::predictor::Forecast;

#[derive(Default, Reflect, Encode, Decode)]
pub(super) struct Controller {
    progress: bool,
    observer: Forecast,
    yaw: Option<f32>,
    last: Option<CuTime>,
    phase: u8,
    recovery_ticks: u8,
    correction: [f32; 2],
}

impl Controller {
    pub(super) fn contouring() -> Self {
        Self {
            progress: true,
            ..Default::default()
        }
    }
}

// Local arc length coordinate. The station wraps only for table access.
#[derive(Clone, Copy)]
struct Cursor {
    index: usize,
    offset: f32,
}

fn adjust(base: Drive, [steer, pedal]: [f32; 2]) -> Drive {
    Drive {
        angle: Angle::new::<radian>((base.angle.get::<radian>() + steer).clamp(-0.4189, 0.4189)),
        pedal: (base.pedal + pedal).clamp(-1., 1.),
    }
}

// Two 120 ms blocks per candidate. Keep the 15-rollout budget by
// replacing four held moves with turn-in and brake-release sequences.
// MPC uses the original constant-input grid for comparison.
fn candidates(
    contouring: bool,
    base_pedal: f32,
    speed: f32,
) -> impl Iterator<Item = [[f32; 2]; 2]> {
    [0_f32, -0.006, 0.006, -0.022, 0.022]
        .into_iter()
        .flat_map(move |steer| {
            [0., -0.20, 0.12].into_iter().map(move |pedal| {
                // Keep both small steering trims at partial power. Once pursuit
                // requests drive, also try powering through the bend and
                // halving the steering correction in the second block.
                if contouring && base_pedal > 0. && pedal > 0. && steer.abs() != 0.006 {
                    // Full power above 7 m/s induced yaw reversals on exit.
                    let power = if speed < 7. { 1. - base_pedal } else { 0.25 };
                    return [[steer, power], [steer * 0.5, power]];
                }
                if contouring && steer.abs() == 0.022 {
                    if pedal == 0. {
                        return [[0.006 * steer.signum(), 0.], [steer, 0.12]];
                    }
                    if pedal < 0. {
                        return [[steer, pedal], [steer * 0.5, 0.]];
                    }
                }
                [[steer, pedal]; 2]
            })
        })
}

// Provisional trigger inside the skidpad hold band. At 8 degrees
// ordinary cornering forecasts triggered release on the first bend.
const SLIDE: f32 = 12_f32.to_radians();

fn settled(slip: f32, rate: f32) -> bool {
    slip.abs() < 1_f32.to_radians() && rate.abs() < 0.12
}

fn countersteer(slip: f32) -> Drive {
    Drive {
        angle: Angle::new::<radian>(0.4189 * (1.4 * slip).clamp(-0.5, 0.5)),
        pedal: 0.2,
    }
}

impl MapDriver {
    pub(super) fn control(&mut self, n: &Navigation, t: CuTime) -> Option<Drive> {
        let mut base = self.command(n)?;
        let Some(controller) = self.controller.as_mut() else {
            return Some(base);
        };
        if !n.left.get::<meter_per_second>().is_finite()
            || controller
                .last
                .is_some_and(|last| t <= last || t - last != CuDuration::from_millis(4))
        {
            return None;
        }
        controller.last = Some(t);
        controller.observer.state.observe(n, controller.yaw);
        controller.yaw = Some(controller.observer.state.yaw);
        if controller.progress {
            let s = &controller.observer.state;
            let slip = s.slip();
            if controller.recovery_ticks == 0 && slip.abs() >= SLIDE {
                controller.recovery_ticks = 25;
                controller.phase = 0;
            } else if controller.recovery_ticks > 0 {
                if settled(slip, s.rate) {
                    // Return to pursuit only on a fresh solve.
                    if controller.recovery_ticks > 1 || controller.phase == 0 {
                        controller.recovery_ticks -= 1;
                    }
                } else {
                    controller.recovery_ticks = 25;
                }
            }
            if controller.recovery_ticks > 0 {
                base = countersteer(slip);
            }
        }
        if controller.phase == 0 {
            let best = self.solve(base, n)?;
            self.controller.as_mut()?.correction = best;
        }
        let controller = self.controller.as_mut()?;
        controller.phase = (controller.phase + 1) % 5;
        let output = adjust(base, controller.correction);
        controller.observer.issue(output);
        Some(output)
    }

    fn project(&self, observer: &Forecast) -> Cursor {
        let s = &observer.state;
        let distance = |[x, y]: [f32; 2]| (x - s.east).powi(2) + (y - s.north).powi(2);
        let n = self.profile.len();
        let nearest = self
            .road
            .iter()
            .enumerate()
            .min_by(|a, b| distance(a.1.point).total_cmp(&distance(b.1.point)))
            .unwrap()
            .0;
        let origin = nearest * STEPS + n;
        let i = (origin - STEPS..=origin + STEPS)
            .min_by(|a, b| {
                distance(self.position_at(*a)).total_cmp(&distance(self.position_at(*b)))
            })
            .unwrap()
            % n;
        let [x, y] = self.position_at(i);
        let [a, b] = self.position_at((i + 1) % n);
        let ds = ((s.east - x) * (a - x) + (s.north - y) * (b - y)) / self.lengths[i];
        Cursor {
            index: i,
            offset: ds,
        }
    }

    fn advance(&self, cursor: &mut Cursor, distance: f32) -> ([f32; 2], [f32; 2], f32) {
        cursor.offset += distance;
        let n = self.profile.len();
        for _ in 0..10 {
            let i = cursor.index % n;
            if cursor.offset < self.lengths[i] {
                break;
            }
            cursor.offset -= self.lengths[i];
            cursor.index += 1;
        }
        let i = cursor.index % n;
        let [x, y] = self.position_at(i);
        let [a, b] = self.position_at((i + 1) % n);
        let dx = (a - x) / self.lengths[i];
        let dy = (b - y) / self.lengths[i];
        (
            [x + cursor.offset * dx, y + cursor.offset * dy],
            [dx, dy],
            self.profile[i].sqrt(),
        )
    }

    // Continue the same forecast, including the two committed commands.
    // Charge each 20 ms block to the original 15 x 12 knot budget.
    fn recover(
        &self,
        rollout: &mut Forecast,
        mut cursor: Cursor,
        uncertainty: [f32; 2],
        budget: &mut usize,
    ) -> Option<f32> {
        let [sigma, yaw_sigma] = uncertainty;
        let (_, mut tangent, _) = self.advance(&mut cursor, 0.);
        let mut distance = 0.;
        let mut stable = 0;
        let mut gate = None;
        for _ in 0..100 {
            *budget = budget.checked_sub(1)?;
            let before = [rollout.state.east, rollout.state.north];
            let mut sweep = 0_f32;
            let mut midpoint = [0.; 3];
            for tick in 1..=5 {
                rollout.issue(countersteer(rollout.state.slip()));
                let s = &rollout.state;
                let speed = s.forward.hypot(s.left);
                if s.forward <= 0. || speed < 2. {
                    return None;
                }
                distance += speed * crate::predictor::DT;
                // Bound translation and rotation of each shell section
                // within three ticks of the middle pose.
                sweep = sweep.max(speed + 0.30 * s.rate.abs());
                if tick == 3 {
                    midpoint = [s.east, s.north, s.yaw];
                }
                if settled(s.slip(), s.rate) {
                    stable += 1;
                } else {
                    stable = 0;
                    gate = None;
                }
            }
            let s = &rollout.state;
            let ds = (s.east - before[0]) * tangent[0] + (s.north - before[1]) * tangent[1];
            if ds <= 0. {
                return None;
            }
            let (_, direction, speed) = self.advance(&mut cursor, ds);
            tangent = direction;
            self.clearance(
                (cursor.index + STEPS / 2) / STEPS,
                midpoint,
                sigma + sweep * crate::predictor::DT,
                yaw_sigma,
            )?;
            if stable >= 25 {
                let exit = *gate.get_or_insert(cursor.index / STEPS + 1);
                let [x, y] = self.position_at(exit * STEPS);
                let [a, b] = self.position_at(exit * STEPS + 1);
                let (dx, dy) = (a - x, b - y);
                if (s.east - x) * dx + (s.north - y) * dy >= 0. {
                    let (sin, cos) = s.yaw.sin_cos();
                    let heading = (sin * dx - cos * dy).atan2(cos * dx + sin * dy);
                    if heading.abs() + 3. * yaw_sigma > 10_f32.to_radians()
                        || s.forward > speed + 0.65
                    {
                        return None;
                    }
                    return Some(0.02 * distance + heading * heading);
                }
            }
        }
        None
    }

    fn solve(&self, base: Drive, n: &Navigation) -> Option<[f32; 2]> {
        let ctrl = self.controller.as_ref()?;
        let mut start = self.project(&ctrl.observer);
        let (_, initial_tangent, _) = self.advance(&mut start, 0.);
        let fixed_step = ctrl.observer.state.forward.max(0.) * 0.020;
        let sigma = n.horizontal_sigma.get::<meter>();
        let yaw_sigma = n.yaw_sigma.get::<radian>();
        let mut best = f32::INFINITY;
        let mut solution = None;
        let sliding = ctrl.recovery_ticks > 0;
        let knots = if sliding { 1 } else { 12 };
        let mut budget = 15 * 12;
        for [[steer, pedal], tail] in candidates(
            ctrl.progress && !sliding,
            base.pedal,
            ctrl.observer.state.forward,
        ) {
            if budget < knots {
                break;
            }
            budget -= knots;
            let mut check_exit = sliding;
            let mut drive = adjust(base, [steer, pedal]);
            let mut rollout = ctrl.observer.clone();
            let mut cost = 0.6 * steer * steer
                + 0.01 * pedal * pedal
                + 0.2 * (steer - ctrl.correction[0]).powi(2)
                + 0.005 * (pedal - ctrl.correction[1]).powi(2);
            let mut cursor = start;
            let mut tangent = initial_tangent;
            for knot in 0..knots {
                let before = [rollout.state.east, rollout.state.north];
                if knot == 6 && tail != [steer, pedal] {
                    drive = adjust(base, tail);
                    cost += 0.2 * (tail[0] - steer).powi(2) + 0.005 * (tail[1] - pedal).powi(2);
                }
                for _ in 0..5 {
                    rollout.issue(drive);
                }
                let s = &rollout.state;
                // Eliminate free progress rate by tying it to each
                // candidate's actual tangential motion. No progress at rest.
                let ds = if ctrl.progress {
                    (s.east - before[0]) * tangent[0] + (s.north - before[1]) * tangent[1]
                } else {
                    fixed_step
                };
                let ([x, y], [dx, dy], speed) = self.advance(&mut cursor, ds.max(0.));
                tangent = [dx, dy];
                let contour = (s.north - y) * dx - (s.east - x) * dy;
                let error = s.forward - speed;
                if ctrl.progress {
                    let beta = s.slip();
                    check_exit |= beta.abs() >= SLIDE;
                    let station = (cursor.index + STEPS / 2) / STEPS;
                    if self
                        .clearance(station, [s.east, s.north, s.yaw], sigma, yaw_sigma)
                        .is_none()
                        || (knot == 11 && error > 0.65)
                    {
                        cost = f32::INFINITY;
                        break;
                    }
                    let lag = (s.east - x) * dx + (s.north - y) * dy;
                    cost += 1.5 * contour * contour + 2. * lag * lag - 0.16 * ds
                        + 0.004 * error.max(0.).powi(2)
                        + 0.01 * beta.powi(2);
                } else {
                    cost += contour * contour + 0.002 * error * error + 0.01 * s.slip().powi(2);
                }
            }
            if check_exit && cost < best {
                cost += self
                    .recover(&mut rollout, cursor, [sigma, yaw_sigma], &mut budget)
                    .unwrap_or(f32::INFINITY);
            }
            if cost < best {
                best = cost;
                solution = Some([steer, pedal]);
            }
        }
        solution
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cu29::units::si::f32::Velocity;

    #[test]
    fn contouring_compares_different_continuations_from_the_same_move() {
        assert_eq!(candidates(true, 0.3, 6.).count(), 15);
        assert!(candidates(false, 0.3, 6.).all(|[first, last]| first == last));
        for sign in [-1., 1.] {
            let entry = [sign * 0.006, 0.];
            assert!(candidates(true, 0.3, 6.).any(|plan| plan == [entry, entry]));
            assert!(candidates(true, 0.3, 6.).any(|[first, last]| first == entry && last[1] > 0.));
            assert!(
                candidates(true, 0.3, 6.)
                    .any(|[first, last]| first[0] * sign > 0. && first[1] < 0. && last[1] == 0.)
            );
        }
    }

    #[test]
    fn power_exit_preserves_partial_throttle_and_braking_options() {
        for steer in [-0.022, 0., 0.022] {
            assert!(
                candidates(true, 0.25, 6.).any(|plan| plan == [[steer, 0.75], [steer * 0.5, 0.75]])
            );
        }
        assert!(candidates(true, 0.25, 6.).any(|plan| plan == [[0.006, 0.12]; 2]));
        for mut plans in [candidates(false, 0.25, 6.), candidates(true, -0.1, 6.)] {
            assert!(plans.all(|[first, _]| first[1] <= 0.12));
        }
        assert!(candidates(true, 0.25, 7.).all(|[first, _]| first[1] <= 0.25));
    }

    #[test]
    fn recovery_requires_space_and_an_aligned_exit() {
        let mut driver = MapDriver::load(false);
        driver.controller = Some(Controller::contouring());
        for side in [-1., 1.] {
            let mut forecast = Forecast::default();
            forecast.state.forward = 6.5;
            forecast.state.left = side * 1.5;
            forecast.state.yaw = -side * 0.16;
            let check = |mut f: Forecast, mut budget| {
                let start = driver.project(&f);
                driver.recover(&mut f, start, [0.; 2], &mut budget)
            };
            assert!(check(forecast.clone(), 100).is_some());
            assert!(check(forecast.clone(), 4).is_none());
            let mut edge = forecast.clone();
            edge.state.north = side * 0.80;
            assert!(check(edge.clone(), 100).is_none());
            let mut skew = Forecast::default();
            skew.state.forward = 6.5;
            skew.state.yaw = side * 0.25;
            assert!(check(skew, 100).is_none());

            let release = countersteer(forecast.state.slip());
            driver.controller.as_mut().unwrap().recovery_ticks = 25;
            driver.controller.as_mut().unwrap().observer = edge;
            assert!(driver.solve(release, &Navigation::default()).is_none());
            driver.controller.as_mut().unwrap().observer = forecast;
            let correction = driver.solve(release, &Navigation::default()).unwrap();
            assert!(adjust(release, correction).angle.get::<radian>() * side > 0.);
        }
    }

    #[test]
    fn replan_through_a_slide_on_the_start_straight() {
        for side in [-1., 1.] {
            let mut driver = MapDriver::load(false);
            driver.controller = Some(Controller::contouring());
            let mut car = Forecast::default();
            car.state.forward = 6.5;
            car.state.left = side * 1.5;
            car.state.yaw = -side * 0.16;
            for tick in 0..250 {
                let s = &car.state;
                let nav = Navigation {
                    forward: Velocity::new::<meter_per_second>(s.forward),
                    left: Velocity::new::<meter_per_second>(s.left),
                    east: Length::new::<meter>(s.east),
                    north: Length::new::<meter>(s.north),
                    yaw: Angle::new::<radian>(s.yaw),
                    sideslip: Angle::new::<radian>(s.slip()),
                    sideslip_valid: true,
                    ..Default::default()
                };
                let drive = driver.control(&nav, CuTime(tick * 4_000_000)).unwrap();
                if tick == 0 {
                    assert!(drive.angle.get::<radian>() * side > 0.);
                }
                if tick == 7 {
                    let config = bincode::config::standard();
                    let bytes = bincode::encode_to_vec(&driver.controller, config).unwrap();
                    driver.controller = bincode::decode_from_slice(&bytes, config).unwrap().0;
                    assert!(driver.controller.as_ref().unwrap().recovery_ticks > 0);
                }
                car.issue(drive);
                if driver.controller.as_ref().unwrap().recovery_ticks == 0 {
                    break;
                }
            }
            assert_eq!(
                driver.controller.as_ref().unwrap().recovery_ticks,
                0,
                "{:?}",
                car.state
            );
            assert!(car.state.east > 1.);
            assert!(
                car.state.slip().abs() < 1_f32.to_radians(),
                "{:?}",
                car.state
            );
        }
    }

    #[test]
    fn resume_mid_plan_and_reject_a_missing_tick() {
        let mut driver = MapDriver::load(true);
        driver.controller = Some(Controller::contouring());
        let nav = Navigation {
            forward: Velocity::new::<meter_per_second>(6.),
            ..Default::default()
        };
        let time = |k: u64| CuTime(k * 4_000_000u64);
        for k in 0..7u64 {
            driver.control(&nav, time(k)).unwrap();
        }
        let mut replay = MapDriver::load(true);
        let config = bincode::config::standard();
        let bytes = bincode::encode_to_vec(&driver.controller, config).unwrap();
        replay.controller = bincode::decode_from_slice(&bytes, config).unwrap().0;
        let mut timings = Vec::new();
        for k in 7..507u64 {
            let start = std::time::Instant::now();
            let output = driver.control(&nav, time(k)).unwrap();
            if k % 5 == 0 {
                timings.push(start.elapsed());
            }
            let other = replay.control(&nav, time(k)).unwrap();
            assert_eq!(output.angle, other.angle);
            assert_eq!(output.pedal, other.pedal);
        }
        timings.sort();
        eprintln!(
            "control with solve median {:?}, p95 {:?}, max {:?}",
            timings[50], timings[95], timings[99]
        );
        assert!(driver.control(&nav, time(508u64)).is_none());
    }
}
