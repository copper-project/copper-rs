//! Open-loop rigid body on a horizontal plane. No ECS, ray casts or track data.
use super::*;
use car::{Aerodynamics, Alignment, DAMPING, INERTIA, MASS, MU, SPRING};
use tires::Tires;

#[derive(Clone, serde::Serialize, serde::Deserialize)]
pub(super) struct State {
    pub position: Vec3,
    pub rotation: Quat,
    pub velocity: Vec3,
    pub omega: Vec3,
    pub motor: drivetrain::Drivetrain,
    pub steering: f32,
}

#[derive(Default, Clone, Copy)]
struct Patch {
    arm: Vec3,
    forward: Vec3,
    velocity: Vec2,
    load: f32,
    lateral: f32,
}

impl State {
    pub fn tick<const STEPS: usize>(
        &mut self,
        input: Controls,
        tires: &Tires,
        alignment: &Alignment,
        aero: &Aerodynamics,
    ) -> Result<(), &'static str> {
        self.advance::<STEPS>(
            input,
            tires,
            alignment,
            aero,
            1. / HZ as f32,
            Vec3::NEG_Y * 9.81,
        )
    }

    pub fn advance<const STEPS: usize>(
        &mut self,
        input: Controls,
        tires: &Tires,
        alignment: &Alignment,
        aero: &Aerodynamics,
        dt: f32,
        gravity: Vec3,
    ) -> Result<(), &'static str> {
        let q = self.rotation;
        let up = q * Vec3::Y;
        let nose = q * Vec3::NEG_Z;
        if up.y <= 0. {
            return Err("Inverted chassis");
        }
        self.steering = car::servo(self.steering, input.steer, dt);
        let mut patches = [Patch::default(); 4];
        for (i, p) in patches.iter_mut().enumerate() {
            let offset = car::mount(i);
            let arm = q * offset;
            let length = (self.position.y + arm.y) / up.y;
            let rest = car::rest_length(i < 2);
            if length > rest {
                continue;
            }
            p.arm = arm - up * length;
            let v = self.velocity + self.omega.cross(p.arm);
            p.load = (SPRING * (rest - length) - DAMPING * v.y).max(0.);
            let mut gain = [0.; 2];
            if !tires.gain.sample(&[p.load], &mut gain) {
                return Err("Wheel load outside calibration");
            }
            let angle = car::wheel_angle(i < 2, offset, self.steering, alignment);
            p.forward = (q * Quat::from_rotation_y(angle) * Vec3::NEG_Z)
                .with_y(0.)
                .normalize();
            p.velocity = Vec2::new(v.dot(p.forward), v.dot(p.forward.cross(Vec3::Y)));
            p.lateral = -gain[i / 2] * (p.velocity.y / p.velocity.x.abs().max(1.)).atan();
        }

        // Hold road velocities fixed while advancing electrical and differential modes.
        const {
            assert!(STEPS > 0);
        }
        let mut sum = [Vec2::ZERO; 4];
        for _ in 0..STEPS {
            let speeds = self.motor.wheel_speeds();
            let forces = std::array::from_fn(|i| {
                let p = &patches[i];
                if p.load == 0. {
                    return 0.;
                }
                let tread = p.velocity - Vec2::X * speeds[i];
                let demand = Vec2::new(-10. * tread.x / p.velocity.x.abs().max(1.), p.lateral);
                let f = drivetrain::combined_force(demand, tread, p.velocity.length(), |x| {
                    // Full sliding friction is constant beyond the last knot.
                    let mut value = [0.];
                    assert!(
                        tires
                            .traction
                            .sample(&[x.min(tires.traction.axes()[0].max)], &mut value)
                    );
                    value[0]
                }) * (MU * p.load);
                sum[i] += f;
                f.x
            });
            self.motor.step(forces, input.pedal, dt / STEPS as f32);
        }
        let (drag, lift) = aero.forces(self.velocity, nose, up);
        let mut force = drag + lift + gravity * MASS;
        let mut torque = (-nose * aero.center_z).cross(lift);
        for (p, f) in patches.iter().zip(sum) {
            let tire = Vec3::Y * p.load
                + (p.forward * f.x + p.forward.cross(Vec3::Y) * f.y) / STEPS as f32;
            force += tire;
            torque += p.arm.cross(tire);
        }
        let alpha = q * ((q.inverse() * torque) / INERTIA);
        for _ in 0..2 {
            let h = dt * 0.5;
            self.velocity += force * (h / MASS);
            self.position += self.velocity * h;
            self.omega += alpha * h;
            // Account for yaw coupling into roll and pitch. Conserve the
            // magnitude of angular momentum during torque-free rotation.
            let w = self.rotation.inverse() * self.omega;
            let momentum = INERTIA * w;
            let next = momentum - h * w.cross(momentum);
            if next.length_squared() > 0. {
                self.omega = self.rotation * ((next.normalize() * momentum.length()) / INERTIA);
            }
            self.rotation = (Quat::from_scaled_axis(self.omega * h) * self.rotation).normalize();
        }
        Ok(())
    }
}
