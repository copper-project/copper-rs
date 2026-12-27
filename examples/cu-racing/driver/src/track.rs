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
    east: f32,
    north: f32,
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

impl MapDriver {
    fn load(racing_line: bool) -> Self {
        let mut road: Vec<_> = stations(racing_line)
            .map(|(center, [east, north])| Station {
                center,
                east,
                north,
                speed: 5.,
            })
            .collect();
        let count = road.len();
        // Circumcircle through three stations. Budget 3 m/s² lateral acceleration.
        for i in 0..count {
            let a = &road[(i + count - 1) % count];
            let b = &road[i];
            let c = &road[(i + 1) % count];
            let (x, y) = (b.east - a.east, b.north - a.north);
            let (u, v) = (c.east - b.east, c.north - b.north);
            let curvature =
                2. * (x * v - y * u).abs() / (x.hypot(y) * u.hypot(v) * (x + u).hypot(y + v));
            road[i].speed = (3. / curvature.max(0.01)).sqrt().min(5.);
        }
        // Backward braking pass at 2 m/s². Repeat across the lap seam.
        for i in (0..2 * count).rev() {
            let j = i % count;
            let b = &road[(j + 1) % count];
            let a = &road[j];
            let ds = (a.east - b.east).hypot(a.north - b.north);
            road[j].speed = a.speed.min((b.speed * b.speed + 4. * ds).sqrt());
        }
        Self {
            road,
            mode: Mode::Waiting,
        }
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
        // Reserve a 35 cm footprint radius and three sigma of position error.
        if best.sqrt() + 3. * sigma + 0.35 >= 1. {
            return None;
        }
        let at = |ahead| &self.road[(nearest + ahead) % self.road.len()];
        let (sin, cos) = yaw.sin_cos();
        let target = at(3);
        let (x, y) = (target.east - east, target.north - north);
        let forward = x * cos + y * sin;
        let left = y * cos - x * sin;
        if forward < 0.8 {
            return None;
        }
        let angle = (2. * 0.3302 * left).atan2(x * x + y * y);
        let reference = at(0).speed.min(at(1).speed);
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
    fn survey_wraps_and_brakes_before_turns() {
        let driver = MapDriver::load(true);
        assert_eq!(driver.road.len(), 720);
        assert!(driver.road.iter().any(|p| p.speed < 4.));
        for (i, a) in driver.road.iter().enumerate() {
            let b = &driver.road[(i + 1) % driver.road.len()];
            let ds = (a.east - b.east).hypot(a.north - b.north);
            assert!((0.4..0.75).contains(&ds));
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
            .find(|(_, p)| (p.east - p.center[0]).hypot(p.north - p.center[1]) > 0.299)
            .unwrap();
        let next = &driver.road[i + 1];
        let n = Navigation {
            east: Length::new::<meter>(p.center[0] + 2.3 * (p.east - p.center[0])),
            north: Length::new::<meter>(p.center[1] + 2.3 * (p.north - p.center[1])),
            yaw: Angle::new::<radian>((next.north - p.north).atan2(next.east - p.east)),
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
