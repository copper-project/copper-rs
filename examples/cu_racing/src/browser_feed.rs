//! Borrow live mission state for the same instruments as native Twin.
use crate::{
    car::{Car, Controls},
    console::{self, Timing},
    missions::MissionView,
    navigation::Pilot,
};
use bevy::{ecs::system::SystemParam, prelude::*};

#[derive(Default, Resource)]
pub(crate) struct History {
    points: Vec<Vec3>,
    timing: Timing,
}

#[derive(SystemParam)]
pub(crate) struct Feed<'w, 's> {
    pilot: NonSend<'w, Pilot>,
    car: Single<'w, 's, &'static Car>,
    history: Res<'w, History>,
}

impl Feed<'_, '_> {
    pub fn mission(&self) -> Option<MissionView<'_>> {
        Some(self.pilot.sensors.as_ref()?.mission())
    }
    pub fn points(&self) -> &[Vec3] {
        &self.history.points
    }
    pub fn completed(&self) -> u64 {
        self.pilot.sensors.as_ref().map_or(0, |s| s.completed)
    }
    pub fn command(&self) -> Controls {
        self.pilot.queue.command(self.pilot.ticks)
    }
    pub fn speed(&self) -> f32 {
        self.mission().map_or(0., |m| m.velocity.length())
    }
    pub fn timing(&self) -> &Timing {
        &self.history.timing
    }
    pub fn status(&self) -> &'static str {
        match &self.pilot.sensors {
            Some(s) if s.mission().stopped => "STOPPED",
            Some(s) if s.has_track() => "RACE",
            _ => "SURVEY",
        }
    }

    pub fn details(&self) -> Option<console::Diagnostics> {
        let state = self.mission()?;
        let car = *self.car;
        let velocity = state.rotation.inverse() * state.velocity;
        let shaft = car.motor.speed;
        Some(console::Diagnostics {
            velocity,
            rotation: state.rotation,
            steering: car.steering,
            downforce: car.downforce,
            wheel_load: car.wheels.map(|w| w.load),
            lateral: car.wheels.map(|w| w.angle.to_degrees()),
            overspin: (shaft + velocity.z) / velocity.z.abs().max(1.),
            rpm: shaft * crate::control::actuation::ERPM_PER_MPS / 2.,
            current: car.motor.current,
            events: format!(
                "LOCAL SIMULATION\n{}   {} ICP pairs",
                self.status(),
                state.matches.len()
            ),
        })
    }
}

pub(crate) fn sample(pilot: NonSend<Pilot>, mut history: ResMut<History>) {
    let Some(sensors) = &pilot.sensors else {
        return;
    };
    history.timing.sample(sensors.time_ms(), &sensors.mission());
    if let Some((scan, p, q)) = sensors.scan() {
        console::project_scan(&mut history.points, scan, p, q);
    }
}
