//! Restore the Copper driver and the simulated vehicle at the same tick.
use crate::{
    car::{Car, Controls},
    control::actuation::CommandDelay,
    lidar::SimLaser,
    missions::SensorStart,
    navigation::Pilot,
};
use avian3d::prelude::{AngularVelocity, LinearVelocity, Position, Rotation};
use bevy::prelude::*;
use bincode::{Decode, Encode};
use cu29::prelude::KeyFrame;

#[derive(Encode, Decode)]
pub(crate) struct Snapshot {
    pub keyframe: KeyFrame,
    /// Avian world position in meters.
    #[bincode(with_serde)]
    pub position: Vec3,
    #[bincode(with_serde)]
    pub rotation: Quat,
    /// World velocity in meters per second.
    #[bincode(with_serde)]
    pub velocity: Vec3,
    /// World angular velocity in radians per second.
    #[bincode(with_serde)]
    pub angular_velocity: Vec3,
    #[bincode(with_serde)]
    pub car: Car,
    pub controls: Controls,
    #[bincode(with_serde)]
    pub queue: CommandDelay,
    pub ticks: usize,
    #[bincode(with_serde)]
    pub laser: SimLaser,
    /// Velocity at the previous IMU sample, in meters per second.
    #[bincode(with_serde)]
    pub previous: Vec3,
}

impl Snapshot {
    pub(crate) fn decode(bytes: &[u8]) -> Result<Self, bincode::error::DecodeError> {
        let (snapshot, used) = bincode::decode_from_slice(bytes, bincode::config::standard())?;
        if used != bytes.len() {
            return Err(bincode::error::DecodeError::Other("trailing survey data"));
        }
        Ok(snapshot)
    }
}

pub(crate) fn snapshot() -> Snapshot {
    #[cfg(test)]
    let bytes = std::fs::read("web/assets/survey.bin").expect("read survey keyframe");
    #[cfg(not(test))]
    let bytes = include_bytes!("../web/assets/survey.bin");
    Snapshot::decode(bytes.as_slice()).expect("decode survey keyframe")
}

pub(crate) fn restart(world: &mut World) {
    let frame = snapshot();
    let entity = world
        .query_filtered::<Entity, With<Car>>()
        .single(world)
        .expect("racing car");
    world.insert_non_send(Pilot {
        queue: frame.queue,
        ticks: frame.ticks,
        initial: Some(Box::new(SensorStart {
            frame: frame.keyframe,
            laser: frame.laser,
            previous: frame.previous,
        })),
        ..default()
    });
    world.insert_resource(frame.controls);
    world.entity_mut(entity).insert((
        frame.car,
        Transform::from_translation(frame.position).with_rotation(frame.rotation),
        Position(frame.position),
        Rotation(frame.rotation),
        LinearVelocity(frame.velocity),
        AngularVelocity(frame.angular_velocity),
    ));
}
