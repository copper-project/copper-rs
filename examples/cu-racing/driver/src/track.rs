//! Fixed survey in local ENU meters, sampled at approximately half-meter intervals.
//! Grid at (35° N, 120° W, 50 m ellipsoid), heading east. Half-width 1 m.
use super::*;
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
    speed: f32,
}

#[derive(Reflect)]
pub struct MapDriver {
    road: Vec<Station>,
    mode: Mode,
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
        Encode::encode(&self.mode, e)
    }

    fn thaw<D: bincode::de::Decoder>(
        &mut self,
        d: &mut D,
    ) -> Result<(), bincode::error::DecodeError> {
        self.mode = Decode::decode(d)?;
        Ok(())
    }
}

/// Survey and matched target coordinates in local ENU meters.
pub fn stations(racing_line: bool) -> impl Iterator<Item = ([f32; 2], [f32; 2])> {
    fn points(csv: &str) -> impl Iterator<Item = [f32; 2]> + '_ {
        csv.lines().skip(1).map(|row| {
            let (e, n) = row.split_once(',').expect("survey columns");
            [e.parse().expect("east"), n.parse().expect("north")]
        })
    }
    let survey = include_str!("../laguna-v1.csv");
    let targets = if racing_line {
        include_str!("../laguna-line-v1.csv")
    } else {
        survey
    };
    points(survey).zip(points(targets))
}

/// Sample the same periodic steering curve for display at fractional survey stations.
pub fn racing_curve(subdivisions: usize) -> impl Iterator<Item = [f32; 2]> {
    let driver = MapDriver::load(true);
    (0..driver.road.len() * subdivisions).map(move |i| {
        driver.sample(
            i / subdivisions,
            (i % subdivisions) as f32 / subdivisions as f32,
        )
    })
}

impl MapDriver {
    fn load(racing_line: bool) -> Self {
        let mut road: Vec<_> = stations(racing_line)
            .map(|(center, [east, north])| Station {
                center,
                point: [east, north],
                control: [east, north],
                speed: 5.,
            })
            .collect();
        let count = road.len();
        // Circumcircle through three stations. Budget 3 m/s² lateral acceleration.
        for i in 0..count {
            let a = &road[(i + count - 1) % count];
            let b = &road[i];
            let c = &road[(i + 1) % count];
            let (x, y) = (b.point[0] - a.point[0], b.point[1] - a.point[1]);
            let (u, v) = (c.point[0] - b.point[0], c.point[1] - b.point[1]);
            let curvature =
                2. * (x * v - y * u).abs() / (x.hypot(y) * u.hypot(v) * (x + u).hypot(y + v));
            road[i].speed = (3. / curvature.max(0.01)).sqrt().min(5.);
        }
        // Backward braking pass at 2 m/s². Repeat across the lap seam.
        for i in (0..2 * count).rev() {
            let j = i % count;
            let b = &road[(j + 1) % count];
            let a = &road[j];
            let ds = (a.point[0] - b.point[0]).hypot(a.point[1] - b.point[1]);
            road[j].speed = a.speed.min((b.speed * b.speed + 4. * ds).sqrt());
        }
        let mut driver = Self {
            road,
            mode: Mode::Waiting,
        };
        driver.fit();
        driver
    }
    // Periodic interpolating cubic B-spline. Solve the cyclic system
    // C[i-1] + 4 C[i] + C[i+1] = 6 P[i] at startup. Diagonal dominance
    // contracts the maximum error by at least half on each sweep.
    fn fit(&mut self) {
        let n = self.road.len();
        for _ in 0..24 {
            for i in 0..n {
                let a = &self.road[(i + n - 1) % n];
                let b = &self.road[i];
                let c = &self.road[(i + 1) % n];
                let control = std::array::from_fn(|axis| {
                    (6. * b.point[axis] - a.control[axis] - c.control[axis]) * 0.25
                });
                self.road[i].control = control;
            }
        }
    }

    fn sample(&self, i: usize, t: f32) -> [f32; 2] {
        let n = self.road.len();
        let [a, b, c, d] = [i + n - 1, i, i + 1, i + 2].map(|j| self.road[j % n].control);
        let u = 1. - t;
        let w = [
            u * u * u,
            4. - 6. * t * t + 3. * t * t * t,
            4. - 6. * u * u + 3. * u * u * u,
            t * t * t,
        ];
        std::array::from_fn(|k| (a[k] * w[0] + b[k] * w[1] + c[k] * w[2] + d[k] * w[3]) / 6.)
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
            || !(-0.2..6.).contains(&speed)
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
        // Check the oriented footprint against the actual survey segments.
        let margin = 0.155 + 3. * sigma + 0.30 * 3. * n.yaw_sigma.get::<radian>();
        for along in [-0.30, 0., 0.30] {
            let x = east + along * cos;
            let y = north + along * sin;
            let mut distance = f32::INFINITY;
            for k in self.road.len() - 2..self.road.len() + 2 {
                let [a, b] = at(k).center;
                let [c, d] = at(k + 1).center;
                let (u, v) = (c - a, d - b);
                let t = (((x - a) * u + (y - b) * v) / (u * u + v * v)).clamp(0., 1.);
                distance = distance.min((x - a - t * u).powi(2) + (y - b - t * v).powi(2));
            }
            if distance.sqrt() + margin >= 1. {
                return None;
            }
        }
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
        let [x, y] = self.sample(start + 2, t);
        let (x, y) = (x - east, y - north);
        let forward = x * cos + y * sin;
        let left = y * cos - x * sin;
        if forward < 0.35 {
            return None;
        }
        let angle = (2. * 0.3302 * left).atan2(x * x + y * y);
        let speed_at = |i: usize| self.road[(start + i) % self.road.len()].speed;
        let a = speed_at(0).min(speed_at(1));
        let b = speed_at(1).min(speed_at(2));
        let reference = a + t * (b - a);
        Some(Drive {
            angle: Angle::new::<radian>(angle.clamp(-0.4189, 0.4189)),
            pedal: (0.06 + 0.45 * (reference - speed)).clamp(-0.5, 0.5),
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
        Ok(Self::load(racing_line))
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
            && let Some(command) = self.command(n)
        {
            self.mode = Mode::Driving;
            out.set_payload(command);
        } else if self.mode != Mode::Waiting {
            // Do not resume on reacquisition. Restart the task on the grid.
            self.mode = Mode::Stopped;
            out.tov = Tov::Time(now);
            out.set_payload(Drive {
                angle: Angle::default(),
                pedal: -0.5,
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
                assert!((driver.sample(i, 0.)[axis] - a.point[axis]).abs() < 0.00003);
                assert!((driver.sample(i, 1.)[axis] - b.point[axis]).abs() < 0.00003);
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
    fn survey_wraps_and_brakes_before_turns() {
        let driver = MapDriver::load(true);
        assert_eq!(driver.road.len(), 720);
        assert!(driver.road.iter().any(|p| p.speed < 4.));
        for (i, a) in driver.road.iter().enumerate() {
            let b = &driver.road[(i + 1) % driver.road.len()];
            let ds = (a.point[0] - b.point[0]).hypot(a.point[1] - b.point[1]);
            assert!((0.30..0.75).contains(&ds));
            assert!(a.speed * a.speed <= b.speed * b.speed + 4. * ds + 1e-4);
        }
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
        let next = &driver.road[i + 1];
        let n = Navigation {
            east: Length::new::<meter>(p.center[0] + 1.36 * (p.point[0] - p.center[0])),
            north: Length::new::<meter>(p.center[1] + 1.36 * (p.point[1] - p.center[1])),
            yaw: Angle::new::<radian>(
                (next.point[1] - p.point[1]).atan2(next.point[0] - p.point[0]),
            ),
            ..Default::default()
        };
        assert!(driver.command(&n).is_none());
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
