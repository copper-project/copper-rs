//! SI units, Y up, nose along local -Z. Avian integrates the sprung body.
use crate::drivetrain::{Contact, Drivetrain};
use avian3d::prelude::*;
use bevy::prelude::*;
use cu29::units::si::f32::Angle;

/// Full steering lock in radians.
pub(crate) const STEERING_LOCK: Angle = Angle { value: 0.4189 };

// F1TENTH Gym reference in doc/design/f1tenth-gym.json.
pub(crate) const MASS: f32 = 3.74;
pub(crate) const LF: f32 = 0.15875;
pub(crate) const LR: f32 = 0.17145;
pub(crate) const HEIGHT: f32 = 0.074;
pub(crate) const MU: f32 = 1.0489;

pub(crate) const SPRING: f32 = 640.0; // N/m per corner
pub(crate) const DAMPING: f32 = 24.0; // N s/m
pub(crate) const HALF_TRACK: f32 = 0.127;
// Provisional Slash 4x4 alignment, per side. Positive yaw points left.
#[derive(Resource)]
pub struct Alignment {
    pub rear_toe: f32,
}
impl Default for Alignment {
    fn default() -> Self {
        Self {
            rear_toe: 2.5_f32.to_radians(),
        }
    }
}
pub const START: Vec3 = Vec3::new(0., HEIGHT, 0.);

#[derive(
    Resource,
    PartialEq,
    Default,
    Clone,
    Copy,
    Debug,
    serde::Serialize,
    serde::Deserialize,
    bincode::Encode,
    bincode::Decode,
    cu29::prelude::Reflect,
)]
pub struct Controls {
    pub steer: f32,
    /// Normalized motor request. Positive drives, negative brakes.
    pub pedal: f32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum BodyStyle {
    #[default]
    Shell,
    Deck,
    Bare,
}

#[derive(Resource)]
pub struct Aerodynamics {
    pub style: BodyStyle,
    shell_area: f32,
    pub(crate) center_z: f32,
}

impl Default for Aerodynamics {
    fn default() -> Self {
        let (shell_area, center_z) = crate::shell::planform();
        Self {
            style: BodyStyle::Shell,
            shell_area,
            center_z,
        }
    }
}

impl Aerodynamics {
    // Still air. The CdA values and net pressure coefficient are estimates.
    pub(crate) fn forces(&self, velocity: Vec3, forward: Vec3, up: Vec3) -> (Vec3, Vec3) {
        const HALF_DENSITY: f32 = 0.5 * 1.225;
        const PRESSURE_COEFFICIENT: f32 = 0.05;
        let drag_area = match self.style {
            BodyStyle::Shell => 0.030,
            BodyStyle::Deck => 0.034,
            BodyStyle::Bare => 0.026,
        };
        let speed = velocity.length();
        let drag = -HALF_DENSITY * drag_area * speed * velocity;
        let axial = velocity.dot(forward);
        if self.style != BodyStyle::Shell || axial <= 0. || speed < 1e-6 {
            return (drag, Vec3::ZERO);
        }
        // Reject the flow-parallel component so lift cannot do work on
        // the translating car. Forward speed fades out in a sideways slide.
        let direction = (-up).reject_from_normalized(velocity / speed);
        let load = HALF_DENSITY * axial * axial * self.shell_area * PRESSURE_COEFFICIENT;
        (drag, direction * load)
    }
}

#[derive(Component)]
pub struct Grass;

#[derive(Component, Default)]
pub struct Car {
    pub motor: Drivetrain,
    pub downforce: f32,
    pub steering: f32,
    pub wheels: [Wheel; 4],
}

#[derive(Default, Clone, Copy)]
pub struct Wheel {
    pub load: f32,
    pub grip_loss: f32,
    pub longitudinal: f32,
    pub travel: f32,
    pub slip: f32,
    pub angle: f32,
    pub spin: f32,
    pub steer: f32,
}

pub fn mount(i: usize) -> Vec3 {
    let x = if i.is_multiple_of(2) {
        -HALF_TRACK
    } else {
        HALF_TRACK
    };
    Vec3::new(x, 0., if i < 2 { -LF } else { LR })
}

pub(crate) const INERTIA: Vec3 = Vec3::new(0.041, 0.04712, 0.019);

pub(crate) fn servo(angle: f32, command: f32, dt: f32) -> f32 {
    let error = command * STEERING_LOCK.raw() - angle;
    angle + (error * dt / (0.024 + dt)).clamp(-3.2 * dt, 3.2 * dt)
}

pub(crate) fn wheel_angle(front: bool, offset: Vec3, steering: f32, alignment: &Alignment) -> f32 {
    // Ackermann steering, positive to the left.
    if front {
        steering
            .tan()
            .atan2(1. + offset.x * steering.tan() / (LF + LR))
    } else {
        offset.x.signum() * alignment.rear_toe
    }
}

pub(crate) fn rest_length(front: bool) -> f32 {
    let share = if front { LR } else { LF } / (LF + LR);
    HEIGHT + MASS * 9.81 * share / (2. * SPRING)
}

pub fn chassis() -> impl Bundle {
    (
        Car::default(),
        Transform::from_translation(START),
        RigidBody::Dynamic,
        SleepingDisabled,
        Mass(MASS),
        AngularInertia::new(INERTIA),
        Collider::cuboid(0.22, 0.076, 0.48),
        ColliderDensity(0.),
    )
}

pub fn drive(
    time: Res<Time<Fixed>>,
    input: Res<Controls>,
    alignment: Res<Alignment>,
    aero: Res<Aerodynamics>,
    spatial: SpatialQuery,
    surfaces: Query<(Has<Grass>, Option<&crate::grip::Patches>)>,
    mut cars: Query<(Entity, &mut Car, Forces)>,
) {
    let dt = time.delta_secs();
    for (entity, mut car, mut body) in &mut cars {
        let q = body.rotation();
        let up = q * Vec3::Y;

        let steering = servo(car.steering, input.steer, dt);
        car.steering = steering;
        let mut contacts = [Contact::default(); 4];
        let command = input.pedal.clamp(-1., 1.);
        // Sample surface materials, excluding the welded chassis mesh.
        let filter = SpatialQueryFilter::from_mask(LayerMask::DEFAULT);
        for (i, wheel) in car.wheels.iter_mut().enumerate() {
            wheel.grip_loss = 0.;
            let front = i < 2;
            let offset = mount(i);
            wheel.steer = wheel_angle(front, offset, steering, &alignment);
            let origin = body.position() + q * offset;
            let rest = rest_length(front);

            let Some(hit) = spatial.cast_ray_predicate(
                origin,
                Dir3::new_unchecked(-up),
                rest,
                true,
                &filter,
                &|id| id != entity,
            ) else {
                wheel.load = 0.;
                wheel.travel = rest;

                wheel.slip = 0.;
                continue;
            };
            let point = origin - up * hit.distance;
            let normal = hit.normal;
            let forward = (q * Quat::from_rotation_y(wheel.steer) * Vec3::NEG_Z)
                .reject_from_normalized(normal)
                .normalize_or_zero();
            let right = forward.cross(normal);
            let velocity = body.velocity_at_point(point);
            wheel.travel = hit.distance;
            wheel.load = (SPRING * (rest - hit.distance) - DAMPING * velocity.dot(normal)).max(0.);
            let (on_grass, patches) = surfaces.get(hit.entity).unwrap_or_default();
            if wheel.load > 0.
                && let Some(spots) = patches
            {
                wheel.grip_loss = spots.loss(point.xz());
            }
            contacts[i] = Contact {
                velocity: Vec2::new(velocity.dot(forward), velocity.dot(right)),
                mu: if on_grass {
                    0.48
                } else {
                    MU * (1. - wheel.grip_loss)
                },
                normal,
                forward,
                point,
            };
        }
        let Car { motor, wheels, .. } = &mut *car;
        let forces = motor.integrate(wheels, &contacts, command, dt);
        for ((c, wheel), tire) in contacts.iter().zip(wheels).zip(forces) {
            wheel.longitudinal = tire.x;
            if wheel.load > 0. {
                let right = c.forward.cross(c.normal);
                body.apply_force_at_point(
                    c.normal * wheel.load + c.forward * tire.x + right * tire.y,
                    c.point,
                );
            }
        }
        let forward = q * Vec3::NEG_Z;
        let (drag, lift) = aero.forces(body.linear_velocity(), forward, up);
        body.apply_force(drag);
        car.downforce = lift.dot(up).abs();
        if car.downforce > 0. {
            // Applying the resultant off-center produces pitch and lets the
            // suspension distribute the load between the axles.
            let point = body.position() - forward * aero.center_z;
            body.apply_force_at_point(lift, point);
        }
    }
}

/// Shared fixed-rate plant for the simulator and offline measurements.
pub const HZ: f64 = 250.;

pub fn simulation(app: &mut App) {
    app.add_plugins(PhysicsPlugins::default())
        .insert_resource(Time::<Fixed>::from_hz(HZ))
        .insert_resource(SubstepCount(2))
        .init_resource::<crate::grip::Grip>()
        .init_resource::<Controls>()
        .init_resource::<Alignment>()
        .init_resource::<Aerodynamics>()
        .add_systems(FixedUpdate, drive);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn downforce_scales_with_forward_speed_and_stays_normal_to_flow() {
        let aero = Aerodynamics::default();
        let forces = |v| aero.forces(v, Vec3::NEG_Z, Vec3::Y);
        for v in [Vec3::ZERO, Vec3::Z * 12., Vec3::X * 18., Vec3::NEG_Y * 4.] {
            assert_eq!(forces(v).1, Vec3::ZERO);
        }
        let slow = forces(Vec3::NEG_Z * 10.).1;
        let fast = forces(Vec3::NEG_Z * 20.).1;
        assert!(fast.abs_diff_eq(4. * slow, 1e-5));
        assert!((fast.y + 1.714).abs() < 0.01);
        let velocity = Vec3::new(2., -3., -14.);
        let (drag, lift) = forces(velocity);
        assert!(drag.dot(velocity) < 0.);
        assert!(lift.y < 0. && lift.dot(velocity).abs() < 1e-5);
    }
}
