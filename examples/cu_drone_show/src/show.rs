//! Shared flight state, scene controls and airframe placement.
use crate::{COUNT, Cue, Drone, Fleet, flight, hologram, scene, viewer, wind};
use bevy::prelude::*;

#[derive(Resource)]
pub(crate) struct Show {
    pub(crate) live: usize,
    pub(crate) matching: usize,
    pub(crate) conflict: bool,
    pub(crate) epoch: u64,
    pub(crate) cue: Cue,
    pub(crate) settled: u32,
    pub(crate) muted: bool,
    pub(crate) wind: wind::Wind,
}

impl Default for Show {
    fn default() -> Self {
        Self {
            live: COUNT,
            matching: COUNT,
            conflict: false,
            epoch: 0,
            cue: Cue::default(),
            settled: 0,
            muted: false,
            wind: default(),
        }
    }
}

impl Show {
    pub(crate) fn healed(&self) -> bool {
        self.matching == self.live && self.settled == flight::HZ / 2
    }

    pub(crate) fn fly(&mut self, fleet: &mut Fleet) {
        let gust = self.wind.advance(fleet);
        let error = fleet.step(gust).expect("flight iteration");
        if let Some(t) = fleet.tracks.iter().flatten().max_by_key(|t| t.epoch)
            && t.epoch > self.epoch
        {
            self.epoch = t.epoch;
            self.cue = t.cue;
            self.settled = 0;
            self.matching = self.live;
        }
        self.settled = if self.cue != Cue::Parked && self.live > 0 && error <= 0.25 {
            (self.settled + 1).min(flight::HZ / 2)
        } else {
            0
        };
        if self.cue == Cue::Landing && fleet.tracks.iter().flatten().all(|t| t.cue == Cue::Parked) {
            self.cue = Cue::Parked;
            self.settled = 0;
        }
    }
}

pub(crate) fn controls(
    keys: Res<ButtonInput<KeyCode>>,
    mut show: ResMut<Show>,
    mut orbit: ResMut<viewer::Orbit>,
    mut mode: ResMut<hologram::Mode>,
) {
    if keys.just_pressed(KeyCode::KeyH) {
        *mode = mode.next();
    }
    if keys.just_pressed(KeyCode::KeyG) {
        show.wind.cycle();
    }
    #[cfg(not(target_arch = "wasm32"))]
    if keys.just_pressed(KeyCode::KeyM) {
        show.muted = !show.muted;
    }
    if keys.just_pressed(KeyCode::KeyR) {
        *orbit = default();
    }
}

pub(crate) fn place(
    fleet: NonSend<Fleet>,
    mut drones: Query<(&Drone, &mut Transform, Option<&scene::Falling>)>,
) {
    for (drone, mut pose, falling) in &mut drones {
        let body = fleet.bodies[drone.0];
        if let Some(drop) = falling {
            *pose = drop.pose(&body, drone.0);
            continue;
        }
        pose.translation = body.position;
        pose.rotation = body.rotation;
    }
}
