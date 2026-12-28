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

fn adjust(range: f32, base: Drive, [steer, pedal]: [f32; 2]) -> Drive {
    Drive {
        angle: Angle::new::<radian>((base.angle.get::<radian>() + steer).clamp(-0.4189, 0.4189)),
        pedal: (base.pedal + pedal).clamp(-range, range),
    }
}

impl MapDriver {
    pub(super) fn control(&mut self, n: &Navigation, t: CuTime) -> Option<Drive> {
        let base = self.command(n)?;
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
        if controller.phase == 0 {
            let best = self.solve(base, n)?;
            self.controller.as_mut()?.correction = best;
        }
        let controller = self.controller.as_mut()?;
        controller.phase = (controller.phase + 1) % 5;
        let mut output = adjust(self.envelope.pedal, base, controller.correction);
        if controller.progress && self.cap.is_finite() {
            // Keep motor lag headroom even between replans.
            let ceiling = (self.cap - controller.observer.state.forward - 0.10).max(-0.5);
            output.pedal = output.pedal.min(ceiling);
        }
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

    fn solve(&self, base: Drive, n: &Navigation) -> Option<[f32; 2]> {
        let ctrl = self.controller.as_ref()?;
        let start = self.project(&ctrl.observer);
        let fixed_step = ctrl.observer.state.forward.max(0.) * 0.020;
        let sigma = n.horizontal_sigma.get::<meter>();
        let yaw_sigma = n.yaw_sigma.get::<radian>();
        let mut best = f32::INFINITY;
        let mut solution = None;
        // Move blocking over 240 ms. Evaluate joint steering/pedal
        // requests including both committed inputs before actuation.
        for steer in [0., -0.006, 0.006, -0.022, 0.022] {
            for pedal in [0., -0.20, 0.12] {
                let drive = adjust(self.envelope.pedal, base, [steer, pedal]);
                let mut rollout = ctrl.observer.clone();
                let mut cost = 0.6 * steer * steer
                    + 0.01 * pedal * pedal
                    + 0.2 * (steer - ctrl.correction[0]).powi(2)
                    + 0.005 * (pedal - ctrl.correction[1]).powi(2);
                let mut cursor = start;
                let (_, mut tangent, _) = self.advance(&mut cursor, 0.);
                for knot in 0..12 {
                    let before = [rollout.state.east, rollout.state.north];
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
                            + 0.05 * (s.forward - self.cap + 0.19).max(0.).powi(2)
                            + 0.004 * error.max(0.).powi(2)
                            + 0.01 * s.slip().powi(2);
                    } else {
                        cost += contour * contour + 0.002 * error * error + 0.01 * s.slip().powi(2);
                    }
                }
                if cost < best {
                    best = cost;
                    solution = Some([steer, pedal]);
                }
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
    fn resume_mid_plan_and_reject_a_missing_tick() {
        let mut driver = MapDriver::load(true, 7.);
        driver.controller = Some(Controller::contouring());
        let nav = Navigation {
            forward: Velocity::new::<meter_per_second>(6.),
            ..Default::default()
        };
        let time = |k: u64| CuTime(k * 4_000_000u64);
        for k in 0..7u64 {
            driver.control(&nav, time(k)).unwrap();
        }
        let mut replay = MapDriver::load(true, 7.);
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
