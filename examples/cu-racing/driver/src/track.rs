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
    speed: f32,
}

#[derive(Reflect)]
pub struct MapDriver {
    road: Vec<Station>,
}

impl Freezable for MapDriver {}

impl MapDriver {
    fn load() -> Self {
        let mut road: Vec<_> = include_str!("../laguna-v1.csv")
            .lines()
            .skip(1)
            .map(|row| {
                let (e, n) = row.split_once(',').expect("survey columns");
                Station {
                    east: e.parse().expect("east"),
                    north: n.parse().expect("north"),
                    speed: 5.,
                }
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
        Self { road }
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
            let d = (p.east - east).powi(2) + (p.north - north).powi(2);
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
    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self::load())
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
        if let (Tov::Time(t), Some(n)) = (input.tov, input.payload())
            && t <= now
            && now - t <= CuDuration::from_millis(12)
            && let Some(command) = self.command(n)
        {
            out.set_payload(command);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn survey_wraps_and_brakes_before_turns() {
        let driver = MapDriver::load();
        assert!(driver.road.iter().any(|p| p.speed < 4.));
        for (i, a) in driver.road.iter().enumerate() {
            let b = &driver.road[(i + 1) % driver.road.len()];
            let ds = (a.east - b.east).hypot(a.north - b.north);
            assert!((0.4..0.75).contains(&ds));
            assert!(a.speed * a.speed <= b.speed * b.speed + 4. * ds + 1e-4);
        }
    }

    #[test]
    fn refuse_uncertain_stale_and_wrong_way_estimates() {
        let driver = MapDriver::load();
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
}
