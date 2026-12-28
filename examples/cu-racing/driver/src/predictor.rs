//! Reduced planar model at 250 Hz. All scalar state uses SI units in ENU.
//! Inputs are navigation estimates and previously issued commands only.
use crate::track::Drive;
use cu_gnss_imu::Navigation;
use cu29::bincode::{Decode, Encode};
use cu29::prelude::Reflect;
use cu29::units::si::{angle::radian, length::meter, velocity::meter_per_second};

pub const DT: f32 = 0.004;
const FRONT: f32 = 0.15875;
const REAR: f32 = 0.17145;

// Tire forces divided by vehicle mass, in m/s².
pub(crate) const GRIP: f32 = 10.2;

pub(crate) fn drag(speed_squared: f32) -> f32 {
    0.15 + 0.0044 * speed_squared
}

pub(crate) fn drive_limit(speed: f32) -> f32 {
    8.35 * (7.32 / speed.max(7.32))
}

pub(crate) fn remaining(limit: f32, used: f32) -> f32 {
    (limit * limit - used * used).max(0.).sqrt()
}

// Saturate shaft demand first, then use the remaining force for cornering.
fn axle(load: f32, demand: f32, cornering: f32) -> (f32, f32) {
    let limit = GRIP * load;
    let x = demand.clamp(-limit, limit);
    let capacity = remaining(limit, x);
    let y = capacity * (cornering / load).tanh();
    (x, y)
}

/// Body velocities positive forward and left. Yaw is unwrapped during prediction.
#[derive(Default, Debug, Clone, Reflect, Encode, Decode)]
pub struct State {
    pub east: f32,
    pub north: f32,
    pub yaw: f32,
    pub forward: f32,
    pub left: f32,
    pub rate: f32,
    steer: f32,
    motor: f32,
}

impl State {
    pub fn observe(&mut self, n: &Navigation, previous_yaw: Option<f32>) {
        self.east = n.east.get::<meter>();
        self.north = n.north.get::<meter>();
        self.forward = n.forward.get::<meter_per_second>();
        self.left = n.left.get::<meter_per_second>();
        self.yaw = n.yaw.get::<radian>();
        if let Some(last) = previous_yaw {
            let delta = self.yaw - last;
            let rate = delta.sin().atan2(delta.cos()) / DT;
            self.rate += 0.3 * (rate.clamp(-12., 12.) - self.rate);
        }
    }

    pub fn slip(&self) -> f32 {
        self.left.atan2(self.forward.max(0.5))
    }

    /// One tick of applied input. Motor force per effective mass includes
    /// reflected rotor and wheel inertia. Provisional parameters for dry asphalt.
    pub fn step(&mut self, input: &Drive) {
        let u = self.forward;
        let v = self.left;
        let r = self.rate;
        let delta = input.angle.get::<radian>().clamp(-0.4189, 0.4189);
        self.steer += ((delta - self.steer) / 0.028).clamp(-3.2, 3.2) * DT;
        let pedal = input.pedal.clamp(-1., 1.);
        let gain = if pedal >= 0. { drive_limit(u) } else { 7. };
        self.motor += 0.2 * (gain * pedal - self.motor);
        if pedal < 0. {
            self.motor = self.motor.min(0.);
        }
        let resistance = drag(u * u);
        let ax = self.motor - resistance;
        // Static axle loads corrected for longitudinal weight transfer.
        // Bound lateral acceleration by the remaining friction circle.
        let front = (REAR - 0.074 * ax / 9.81) / (FRONT + REAR);
        let speed = u.max(1.);
        let af = self.steer - ((v + FRONT * r) / speed).atan();
        let ar = -((v - REAR * r) / speed).atan();
        // Static front and rear fractions are LR/wheelbase and LF/wheelbase.
        // Approximate constant small-slip cornering stiffness near static
        // load. Transfer changes peak force and the slip at saturation.
        // Approximate differential coupling between equal torque and
        // load-proportional traction. Do not redirect saturated demand.
        let split = 0.75 * front + 0.25 * 0.5;
        let (fx, fy) = axle(front, split * self.motor, 4.72 * af * 0.5192);
        let (rx, ry) = axle(1. - front, (1. - split) * self.motor, 5.46 * ar * 0.4808);
        let (sin, cos) = self.steer.sin_cos();
        let lateral = fy * cos + fx * sin;
        let longitudinal = rx + fx * cos - fy * sin - resistance;
        let dynamic_v = v + DT * (lateral + ry - u * r);
        let dynamic_r = r + DT * (FRONT * lateral - REAR * ry) * 3.74 / 0.04712;
        let blend = (u - 1.).clamp(0., 1.);
        let kinematic = u * self.steer.tan() / (FRONT + REAR);
        self.rate = kinematic + blend * (dynamic_r - kinematic);
        self.left = REAR * kinematic + blend * (dynamic_v - REAR * kinematic);
        self.forward = (u + DT * (longitudinal + blend * r * v)).max(0.);
        let (s, c) = (self.yaw + 0.5 * DT * self.rate).sin_cos();
        self.east += DT * (c * self.forward - s * self.left);
        self.north += DT * (s * self.forward + c * self.left);
        self.yaw += DT * self.rate;
    }
}

/// Three ticks from observation to the end of the first actuated tick.
/// The two intervening inputs are already committed.
#[derive(Default, Clone, Reflect, Encode, Decode)]
pub struct Forecast {
    pub state: State,
    pending: [Drive; 2],
}

impl Forecast {
    pub fn issue(&mut self, input: Drive) {
        self.state.step(&self.pending[0]);
        self.pending[0] = self.pending[1];
        self.pending[1] = input;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cu29::units::si::f32::Angle;
    #[test]
    fn braking_and_drive_share_grip_with_cornering() {
        for load in [0.3, 0.5, 0.7] {
            let limit = GRIP * load;
            let (_, coast) = axle(load, 0., 0.4);
            for sign in [-1., 1.] {
                let (x, y) = axle(load, sign * limit * 0.8, 0.4);
                assert!(x * sign > 0. && y > 0. && y < coast);
                assert!(x.hypot(y) <= limit);
                assert_eq!(axle(load, sign * 20., 0.4), (sign * limit, 0.));
            }
        }
    }

    #[test]
    fn delay_and_mirrored_turns() {
        let mut a = Forecast::default();
        let mut b = Forecast::default();
        for i in 0..150 {
            for (model, sign) in [(&mut a, 1.), (&mut b, -1.)] {
                model.issue(Drive {
                    angle: Angle::new::<radian>(sign * 0.18),
                    pedal: 0.8,
                });
                assert_eq!(model.state.forward == 0., i < 2);
                assert!(model.state.steer.abs() <= (i + 1) as f32 * DT * 3.2);
            }
        }
        assert!(a.state.rate > 0. && a.state.north > 0.);
        assert_eq!(a.state.north, -b.state.north);
        assert_eq!(a.state.east, b.state.east);
    }
}
