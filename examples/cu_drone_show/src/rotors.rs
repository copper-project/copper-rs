//! Integrate blade angles from simulated motor speeds.
use super::{Drone, Fleet};
use bevy::prelude::*;
use rand::RngExt;
use std::f32::consts::TAU;

pub const HUBS: [Vec3; 4] = [
    Vec3::new(-0.115, 0., -0.115),
    Vec3::new(-0.115, 0., 0.115),
    Vec3::new(0.115, 0., -0.115),
    Vec3::new(0.115, 0., 0.115),
];

#[derive(Component)]
pub struct Motors {
    pub rpm: [f32; 4],
    angle: [f32; 4],
}

impl Motors {
    pub fn parked(rng: &mut rand::rngs::SmallRng) -> Self {
        Self {
            rpm: [0.; 4],
            angle: HUBS.map(|_| rng.random_range(0.0..TAU)),
        }
    }
}

#[derive(Component)]
pub struct Blur(pub Entity, pub usize);

#[derive(Component)]
pub struct Blade(pub Entity, pub usize);

pub fn spin(
    fleet: NonSend<Fleet>,
    time: Res<Time<Fixed>>,
    mut drones: Query<(&Drone, &mut Motors), Without<super::scene::Falling>>,
) {
    for (drone, mut motors) in &mut drones {
        motors.rpm = fleet.bodies[drone.0].rpm;
        for (i, rpm) in motors.rpm.into_iter().enumerate() {
            let direction = [1., -1., -1., 1.][i];
            motors.angle[i] =
                (motors.angle[i] + direction * rpm * time.delta_secs() * TAU / 60.) % TAU;
        }
    }
}

// A two-bladed prop sweeps a full disc in 1/60 s at 1800 RPM.
const BLUR_RPM: f32 = 1800.;

pub fn animate(
    drones: Query<&Motors>,
    mut blades: Query<(&Blade, &mut Transform, &mut Visibility)>,
    mut discs: Query<(&Blur, &mut Visibility), Without<Blade>>,
) {
    for (blade, mut pose, mut visibility) in &mut blades {
        if let Ok(motors) = drones.get(blade.0) {
            if motors.rpm[blade.1] >= BLUR_RPM {
                visibility.set_if_neq(Visibility::Hidden);
            } else {
                visibility.set_if_neq(Visibility::Inherited);
                pose.rotation = Quat::from_rotation_y(motors.angle[blade.1]);
            }
        }
    }
    for (disc, mut visibility) in &mut discs {
        if let Ok(motors) = drones.get(disc.0) {
            visibility.set_if_neq(if motors.rpm[disc.1] >= BLUR_RPM {
                Visibility::Inherited
            } else {
                Visibility::Hidden
            });
        }
    }
}
