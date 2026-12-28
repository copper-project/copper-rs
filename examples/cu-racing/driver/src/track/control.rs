//! Fixed-budget shooting MPC. Replan every five navigation observations.
use super::*;
use crate::predictor::Forecast;

#[derive(Default, Reflect, Encode, Decode)]
pub(super) struct Controller {
    observer: Forecast,
    yaw: Option<f32>,
    last: Option<CuTime>,
    phase: u8,
    correction: [f32; 2],
}

fn adjust(base: Drive, [steer, pedal]: [f32; 2]) -> Drive {
    Drive {
        angle: Angle::new::<radian>((base.angle.get::<radian>() + steer).clamp(-0.4189, 0.4189)),
        pedal: (base.pedal + pedal).clamp(-0.5, 0.5),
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
            let best = self.solve(base)?;
            self.controller.as_mut()?.correction = best;
        }
        let controller = self.controller.as_mut()?;
        controller.phase = (controller.phase + 1) % 5;
        let output = adjust(base, controller.correction);
        controller.observer.issue(output);
        Some(output)
    }

    // Time-indexed tracking references along the periodic spline. Seed
    // near the closest target knot, then walk by predicted distance.
    fn horizon(&self, observer: &Forecast) -> [([f32; 2], [f32; 2], f32); 12] {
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
        let mut i = (origin - STEPS..=origin + STEPS)
            .min_by(|a, b| {
                distance(self.position_at(*a)).total_cmp(&distance(self.position_at(*b)))
            })
            .unwrap()
            % n;
        let [x, y] = self.position_at(i);
        let [a, b] = self.position_at((i + 1) % n);
        let mut ds = ((s.east - x) * (a - x) + (s.north - y) * (b - y)) / self.lengths[i];
        std::array::from_fn(|_| {
            ds += s.forward.max(0.) * 0.020;
            for _ in 0..10 {
                if ds < self.lengths[i] {
                    break;
                }
                ds -= self.lengths[i];
                i = (i + 1) % n;
            }
            let [x, y] = self.position_at(i);
            let [a, b] = self.position_at((i + 1) % n);
            let dx = (a - x) / self.lengths[i];
            let dy = (b - y) / self.lengths[i];
            ([x + ds * dx, y + ds * dy], [dx, dy], self.profile[i].sqrt())
        })
    }

    fn solve(&self, base: Drive) -> Option<[f32; 2]> {
        let ctrl = self.controller.as_ref()?;
        let refs = self.horizon(&ctrl.observer);
        let mut best = f32::INFINITY;
        let mut solution = None;
        // Move blocking over 240 ms. Evaluate joint steering/pedal
        // requests including both committed inputs before actuation.
        for steer in [0., -0.008, 0.008, -0.020, 0.020] {
            for pedal in [0., -0.08, 0.08] {
                let drive = adjust(base, [steer, pedal]);
                let mut rollout = ctrl.observer.clone();
                let mut cost = 0.6 * steer * steer
                    + 0.01 * pedal * pedal
                    + 0.2 * (steer - ctrl.correction[0]).powi(2)
                    + 0.005 * (pedal - ctrl.correction[1]).powi(2);
                for ([x, y], [dx, dy], speed) in refs {
                    for _ in 0..5 {
                        rollout.issue(drive);
                    }
                    let s = &rollout.state;
                    let contour = (s.north - y) * dx - (s.east - x) * dy;
                    let error = s.forward - speed;
                    cost += contour * contour + 0.002 * error * error + 0.01 * s.slip().powi(2);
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
        driver.controller = Some(Default::default());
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
