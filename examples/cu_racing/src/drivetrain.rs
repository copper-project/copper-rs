//! V3200 and three differentials, integrated in equivalent tread-speed coordinates.
//! A single shaft sees the mean of the four wheel speeds. The three remaining
//! degrees of freedom are the center, front and rear differential speeds.
use super::car::Wheel;
use bevy::prelude::*;
use std::f32::consts::TAU;

pub(crate) const MOTOR_STEPS: usize = 16;
pub const RADIUS: f32 = 0.1092 / 2.;
pub(crate) const GEAR: f32 = (54. / 18.) * (37. / 13.);
const KV: f32 = 3200.;
const VOLTS: f32 = 11.1; // nominal 3S
const KT: f32 = 60. / (TAU * KV);
const FORCE_PER_AMP: f32 = KT * GEAR / RADIUS;
const NO_LOAD_SPEED: f32 = VOLTS * KV * TAU * RADIUS / (60. * GEAR);

// Estimates pending a coast-down, current log and differential bench test.
const WHEEL_MASS: f32 = 0.075; // Iwheel / r²
const ROTOR_INERTIA: f32 = 0.000009;
const SHAFT_MASS: f32 = 4. * WHEEL_MASS + ROTOR_INERTIA * GEAR * GEAR / (RADIUS * RADIUS);
pub(crate) const CURRENT_LIMIT: f32 = 3.74 * 9.51 / FORCE_PER_AMP;
// Simulation envelope fitted to dry stops and turn-in stability. The power
// cap acts at the shaft, before electrical losses. No battery model here.
pub(crate) const BRAKE_AMPS: f32 = 64.;
const BRAKE_WATTS: f32 = 550.;
const RESPONSE: f32 = 0.018;
// Effective viscous resistance in tread coordinates (N s/m).
const FRONT_DAMPING: f32 = 2.4;
const REAR_DAMPING: f32 = 0.8;

// Effective N s/m in the axle speed difference mode, including gearing.
// Estimated from skidpad sweeps. Bench-test the center drive under load.
#[derive(Default, Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum CenterDiff {
    #[default]
    Soft,
    Stiff,
}

impl CenterDiff {
    fn damping(self) -> f32 {
        match self {
            Self::Soft => 4.,
            Self::Stiff => 32.,
        }
    }
}

#[derive(Default, Clone, serde::Serialize, serde::Deserialize)]
pub struct Drivetrain {
    pub setting: CenterDiff,
    pub current: f32,
    // Fraction of available combined force across contacts and substeps.
    #[cfg(test)]
    pub utilization: f32,
    pub speed: f32,
    center: f32,
    front: f32,
    rear: f32,
}

#[derive(Clone, Copy, Default)]
pub struct Contact {
    pub velocity: Vec2,
    pub mu: f32,
    pub grip_seed: Option<u32>,
    pub normal: Vec3,
    pub forward: Vec3,
    pub point: Vec3,
}

// Backward Euler for viscous diff drag. Resistance acts only on the relative
// mode, conserving mean speed even when the differential oil is very stiff.
fn differential(speed: f32, force: f32, damping: f32, dt: f32) -> f32 {
    (WHEEL_MASS * speed + force * dt) / (WHEEL_MASS + damping * dt)
}

// Normalize the Pacejka cornering stiffness shape sin(2 atan(Fz / peak))
// at each axle's static load. The force calculation already multiplies by
// Fz, so cancel that factor here. Both axles use the same estimated tire.
pub(crate) fn cornering_gain(front: bool, load: f32) -> f32 {
    const PEAK_LOAD: f32 = 9.; // N, provisional until measured
    let (gain, reference) = if front { (4.718, 9.52) } else { (5.4562, 8.82) };
    let peak_squared = PEAK_LOAD * PEAK_LOAD;
    gain * ((peak_squared + reference * reference) / (peak_squared + load * load))
}

// Combined-slip force in units of mu * normal load. Preserve the small-slip
// stiffness (unit slope), reach the peak at 1.5, then ease into sliding.
pub(crate) fn traction(demand: f32) -> f32 {
    if demand <= 1.5 {
        demand * (1. - (4. / 27.) * demand * demand)
    } else {
        let slide = (demand - 1.5).min(1.);
        1. - 0.12 * slide * slide * (3. - 2. * slide)
    }
}

// Near rolling contact, longitudinal and cornering stiffness set the
// direction. In a full slide, friction must oppose tread velocity relative
// to the road, including when the wheel is locked or moving sideways.
fn traction_vector(demand: Vec2, tread_velocity: Vec2, road_speed: f32) -> Vec2 {
    combined_force(demand, tread_velocity, road_speed, traction)
}

pub(crate) fn combined_force(
    demand: Vec2,
    tread_velocity: Vec2,
    road_speed: f32,
    curve: impl FnOnce(f32) -> f32,
) -> Vec2 {
    let magnitude = demand.length();
    let slip = tread_velocity.length() / road_speed.max(1.);
    let direction = if slip <= 0.35 {
        demand.normalize_or_zero()
    } else if slip >= 1. {
        -tread_velocity.normalize_or_zero()
    } else {
        let t = (slip - 0.35) / 0.65;
        let fraction = t * t * (3. - 2. * t);
        (demand / magnitude)
            .lerp(-tread_velocity.normalize_or_zero(), fraction)
            .normalize_or_zero()
    };
    direction * curve(magnitude)
}

impl Drivetrain {
    pub fn rpm(&self) -> f32 {
        self.speed * GEAR * 60. / (RADIUS * TAU)
    }

    pub(crate) fn wheel_speeds(&self) -> [f32; 4] {
        let f = self.speed + self.center;
        let r = self.speed - self.center;
        [f - self.front, f + self.front, r - self.rear, r + self.rear]
    }

    pub(crate) fn step(&mut self, forces: [f32; 4], command: f32, dt: f32) {
        let [fl, fr, rl, rr] = forces;
        // Reaction of all four contact patches on the motor, with rolling loss.
        let free = self.speed - (fl + fr + rl + rr) * dt / SHAFT_MASS;
        let target = if command < 0. {
            let limit = BRAKE_AMPS.min(BRAKE_WATTS / (FORCE_PER_AMP * free.abs().max(0.1)));
            command * free.signum() * limit / CURRENT_LIMIT
        } else {
            // Constant-power region and back EMF at the motor no-load speed.
            command
                * (7.319 / self.speed.max(7.319))
                * ((NO_LOAD_SPEED - self.speed) / 3.).clamp(0., 1.)
        };
        self.current += (CURRENT_LIMIT * target - self.current) * dt / (RESPONSE + dt);
        let mut impulse = self.current * FORCE_PER_AMP * dt;
        // A braking request can stop the rotor but cannot power it in reverse.
        if command < 0. {
            impulse =
                -free.signum() * (-impulse * free.signum()).clamp(0., free.abs() * SHAFT_MASS);
            self.current = impulse / (dt * FORCE_PER_AMP);
        }
        self.speed = free + impulse / SHAFT_MASS;
        let rolling = 0.48 * dt / SHAFT_MASS;
        self.speed -= self.speed.clamp(-rolling, rolling);
        let reaction = (rl + rr - fl - fr) * 0.25;
        self.center = differential(self.center, reaction, self.setting.damping(), dt);
        self.front = differential(self.front, (fl - fr) * 0.5, FRONT_DAMPING, dt);
        self.rear = differential(self.rear, (rl - rr) * 0.5, REAR_DAMPING, dt);
    }

    pub fn integrate(
        &mut self,
        wheels: &mut [Wheel; 4],
        contacts: &[Contact; 4],
        command: f32,
        dt: f32,
    ) -> [Vec2; 4] {
        const STEPS: usize = MOTOR_STEPS;
        let h = dt / STEPS as f32;
        let mut sum = [Vec2::ZERO; 4];
        #[cfg(test)]
        let mut totals = [0_f32; 2];
        for _ in 0..STEPS {
            let speeds = self.wheel_speeds();
            let longitudinal = std::array::from_fn(|i| {
                let wheel = &mut wheels[i];
                wheel.spin = (wheel.spin + speeds[i] * h / RADIUS).rem_euclid(TAU);
                let c = contacts[i];
                if wheel.load <= 0. {
                    wheel.angle = 0.;
                    wheel.slip = 0.;
                    return 0.;
                }
                let scale = c.velocity.x.abs().max(1.);
                wheel.slip = (speeds[i] - c.velocity.x) / scale;
                wheel.angle = (c.velocity.y / scale).atan();
                let demand = Vec2::new(
                    10. * wheel.slip,
                    -cornering_gain(i < 2, wheel.load) * wheel.angle,
                );
                let tread_velocity = c.velocity - Vec2::X * speeds[i];
                let loss = c.grip_seed.map_or(0., |seed| {
                    wheel.adhesion.advance(seed, i, speeds[i].abs() * h)
                });
                wheel.grip_loss = wheel.grip_loss.max(loss);
                let force = traction_vector(demand, tread_velocity, c.velocity.length())
                    * wheel.load
                    * c.mu
                    * (1. - loss);
                #[cfg(test)]
                {
                    totals[0] += force.length();
                    totals[1] += wheel.load * c.mu * (1. - loss);
                }
                sum[i] += force;
                force.x
            });
            self.step(longitudinal, command, h);
        }
        #[cfg(test)]
        {
            self.utilization = totals[0] / totals[1].max(f32::EPSILON);
        }
        sum.map(|force| force / STEPS as f32)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn motor_pulls_past_twenty_until_back_emf_wins() {
        let mut motor = Drivetrain {
            speed: 20.,
            ..Default::default()
        };
        for _ in 0..4000 {
            motor.step([0.; 4], 1., 0.00025);
        }
        assert!(motor.speed > 20. && motor.speed <= NO_LOAD_SPEED);
    }

    #[test]
    fn tire_loss_increases_slip_under_power() {
        let mut motor = Drivetrain {
            speed: 7.,
            ..Default::default()
        };
        let mut wheels = [Wheel {
            load: 9.,
            ..Default::default()
        }; 4];
        let mut contacts = [Contact {
            velocity: Vec2::X * 7.,
            mu: 1.,
            ..Default::default()
        }; 4];
        contacts[0].grip_seed = Some(42);
        // Equal front loads and road speeds isolate the differential response.
        for _ in 0..200 {
            motor.integrate(&mut wheels, &contacts, 0.8, 0.004);
            if wheels[0].grip_loss > 0.04 {
                assert!(wheels[0].slip > wheels[1].slip);
                assert_eq!(wheels[1].grip_loss, 0.);
                return;
            }
        }
        panic!("no loaded tire transient");
    }

    #[test]
    fn tire_curve_reaches_friction_limit_before_sliding() {
        assert_eq!(traction(0.), 0.);
        assert!((traction(0.001) / 0.001 - 1.).abs() < 1e-5);
        assert!((traction(1.5) - 1.).abs() < f32::EPSILON);
        assert_eq!(traction(3.), 0.88);
        for i in 0..=300 {
            assert!((0.0..=1.0).contains(&traction(i as f32 / 100.)));
        }
    }

    #[test]
    fn sliding_force_opposes_tread_motion_even_with_wheelspin() {
        for velocity in [Vec2::new(-8., 4.), Vec2::new(3., -4.), Vec2::new(0., 6.)] {
            let demand = -velocity * Vec2::new(10., 4.718);
            let force = traction_vector(demand, velocity, velocity.length());
            assert!(force.abs_diff_eq(-0.88 * velocity.normalize(), 1e-6));
        }
    }

    #[test]
    fn open_differentials_allow_relative_speed_and_dissipate_it() {
        let mut drive = Drivetrain {
            speed: 8.,
            ..default()
        };
        let dt = 0.00025;
        // Unequal ground forces excite all three modes.
        drive.step([5., 2., 1., 0.], 0., dt);
        let [fl, fr, rl, rr] = drive.wheel_speeds();
        assert!(fl < fr && rl < rr && fl + fr < rl + rr);
        assert!(((fl + fr + rl + rr) * 0.25 - drive.speed).abs() < 1e-5);
        let before = [drive.center, drive.front, drive.rear];
        drive.step([0.; 4], 0., dt);
        for (old, new) in before
            .into_iter()
            .zip([drive.center, drive.front, drive.rear])
        {
            assert!(new.abs() < old.abs());
        }
    }

    #[test]
    fn braking_only_changes_common_speed_under_equal_tire_forces() {
        let mut drive = Drivetrain {
            speed: 8.,
            ..default()
        };
        for _ in 0..100 {
            drive.step([-1.; 4], -1., 0.00025);
            assert_eq!(drive.wheel_speeds(), [drive.speed; 4]);
        }
        assert!(drive.speed < 8.);
    }

    #[test]
    fn motor_braking_cannot_reverse_the_shaft() {
        let mut drive = Drivetrain {
            speed: 1.,
            ..default()
        };
        for _ in 0..1000 {
            drive.step([0.; 4], -1., 0.00025);
            assert!(drive.speed >= 0.);
        }
        assert_eq!(drive.speed, 0.);
    }
}
