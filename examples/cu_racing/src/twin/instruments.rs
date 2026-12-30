//! Reconstructed commands and estimates from the Twin's own sensor stream.
use crate::{
    car::{self, Controls},
    control::actuation::ERPM_PER_MPS,
    drivetrain::Drivetrain,
};
use bevy::prelude::*;
#[derive(Default)]
pub(super) struct Instruments {
    pending: [Controls; 3],
    motor: Drivetrain,
    aero: car::Aerodynamics,
    steering: f32,
    feedback: Option<cu_vesc::Feedback>,
}

impl Instruments {
    pub(super) fn sample(
        &mut self,
        command: Option<Controls>,
        feedback: Option<cu_vesc::Feedback>,
    ) {
        // Two queued ticks plus one actuation tick before the IMU observes the response.
        self.feedback = feedback.filter(|f| f.fault == 0);
        let [applied, next, last] = self.pending;
        self.pending = [next, last, command.unwrap_or_default()];
        let dt = 1. / car::HZ as f32;
        self.steering = car::servo(self.steering, applied.steer, dt);
        if let Some(f) = self.feedback {
            // Anchor the motor model to the encoder each tick. External wheel
            // torques are already reflected in the measured shaft speed.
            self.motor.speed = f.erpm as f32 / ERPM_PER_MPS;
            self.motor.step([0.; 4], applied.pedal.clamp(-1., 1.), dt);
        }
    }
}

// Quasi-static force and moment balance in body axes. The Twin has no
// suspension travel or body selector, so it uses the nominal shell model.
fn loads(aero: &car::Aerodynamics, velocity: Vec3, accel_g: [f32; 3]) -> (f32, [f32; 4]) {
    use car::{HALF_TRACK, HEIGHT, LF, LR, MASS};
    let (drag, lift) = aero.forces(velocity, Vec3::NEG_Z, Vec3::Y);
    let [forward, left, up] = accel_g.map(|g| g * 9.80665 * MASS);
    let total = (up - drag.y - lift.y).max(0.);
    let thrust = forward + drag.z + lift.z;
    let front =
        ((LR * total - HEIGHT * thrust + aero.center_z * lift.y) / (LF + LR)).clamp(0., total);
    let rear = total - front;
    // Equal front/rear roll stiffness. A lifted tire cannot carry tension.
    let transfer = (left + drag.x + lift.x) * HEIGHT / (4. * HALF_TRACK);
    let split = |axle: f32| {
        let l = (axle * 0.5 - transfer).clamp(0., axle);
        [l, axle - l]
    };
    let [fl, fr] = split(front);
    let [rl, rr] = split(rear);
    (lift.y.abs(), [fl, fr, rl, rr])
}

struct Tires {
    lateral: [f32; 4],
    overspin: f32,
}

fn tire_estimates(velocity: Vec3, omega: Vec3, steering: f32, shaft: f32) -> Tires {
    let mut rolling = 0.;
    let lateral = std::array::from_fn(|i| {
        let mount = car::mount(i);
        let angle = car::wheel_angle(i < 2, mount, steering, &car::Alignment::default());
        let local =
            Quat::from_rotation_y(-angle) * (velocity + omega.cross(mount - Vec3::Y * car::HEIGHT));
        rolling -= local.z * 0.25;
        (local.x / local.z.abs().max(1.)).atan().to_degrees()
    });
    // A single motor encoder observes only the mean of the four tread speeds.
    Tires {
        lateral,
        overspin: (shaft - rolling) / rolling.abs().max(1.),
    }
}

impl super::Receiver {
    pub(crate) fn details(&self) -> Option<crate::console::Diagnostics> {
        let m = self.mission()?;
        let feedback = self.instruments.feedback?;
        let velocity = m.rotation.inverse() * m.velocity;
        let [x, y, z] = feedback.gyro_dps.map(f32::to_radians);
        let steering = self.instruments.steering;
        let tires = tire_estimates(
            velocity,
            Vec3::new(-y, z, -x),
            steering,
            feedback.erpm as f32 / ERPM_PER_MPS,
        );
        let (downforce, wheel_load) = loads(&self.instruments.aero, velocity, feedback.accel_g);
        Some(crate::console::Diagnostics {
            velocity,
            rotation: m.rotation,
            steering,
            downforce,
            wheel_load,
            lateral: tires.lateral,
            overspin: tires.overspin,
            rpm: feedback.erpm as f32 / 2.,
            current: self.instruments.motor.current,
            events: self
                .events
                .iter()
                .rev()
                .take(3)
                .rev()
                .map(|(event, ms)| format!("{}  {event}", crate::console::clock(Some(*ms))))
                .collect::<Vec<_>>()
                .join("\n"),
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn slip_uses_body_motion_and_mean_encoder_speed() {
        let straight = tire_estimates(Vec3::NEG_Z * 10., Vec3::ZERO, 0., 11.);
        assert_eq!(straight.lateral[0], 0.);
        assert!(straight.lateral[2] < 0. && straight.lateral[3] > 0.);
        assert!((straight.overspin - 0.1).abs() < 0.001);
        let sliding = tire_estimates(Vec3::new(1., 0., -10.), Vec3::ZERO, 0., 8.);
        assert!((sliding.lateral[0] - 5.71).abs() < 0.01);
        assert!((sliding.overspin + 0.2).abs() < 0.001);
        let stopped = tire_estimates(Vec3::ZERO, Vec3::ZERO, 0., 0.);
        assert_eq!(stopped.overspin, 0.);
        assert_eq!(stopped.lateral, [0.; 4]);
    }

    #[test]
    fn load_balance_transfers_weight_and_conserves_total() {
        let aero = car::Aerodynamics::default();
        let (df, [fl, fr, rl, rr]) = loads(&aero, Vec3::ZERO, [0., 0., 1.]);
        assert_eq!(df, 0.);
        assert_eq!(fl, fr);
        assert_eq!(rl, rr);
        let (df, [a, b, c, d]) = loads(&aero, Vec3::NEG_Z * 10., [0.4, 0.25, 1.]);
        assert!(df > 0. && a + b < fl + fr && b > a && d > c);
        assert!((a + b + c + d - df - car::MASS * 9.80665).abs() < 0.001);
        assert_eq!(loads(&aero, Vec3::ZERO, [0.; 3]).1, [0.; 4]);
    }

    #[test]
    fn rack_estimate_waits_for_actuation() {
        let mut panel = Instruments::default();
        for _ in 0..3 {
            panel.sample(
                Some(Controls {
                    steer: 1.,
                    pedal: 0.5,
                }),
                Some(default()),
            );
            assert_eq!(panel.steering, 0.);
        }
        assert_eq!(panel.motor.current, 0.);
        panel.sample(Some(default()), Some(default()));
        assert!(panel.motor.current > 0.);
        panel.sample(None, None);
        assert!(panel.steering > 0.);
        assert!(panel.feedback.is_none());
    }
}
