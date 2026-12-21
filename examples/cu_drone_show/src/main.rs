//! Interactive light show preview.
mod assignment;
pub mod board;
mod buzz;
mod consensus;
mod console;
mod epoch;
mod flight;
mod formation;
mod hologram;
mod legend;
mod link;
mod peer;
mod planning;
mod radio;
mod rotors;
mod scene;
mod sim;
mod traffic;
mod valley;
mod viewer;
mod wind;

use assignment::DroneId;
use bevy::prelude::*;
use formation::{COUNT, Cue};
use sim::{Body, Fleet};

#[derive(Resource)]
struct Show {
    live: usize,
    matching: usize,
    conflict: bool,
    epoch: u64,
    cue: Cue,
    settled: u32,
    muted: bool,
    wind: wind::Wind,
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

#[derive(Component)]
struct Drone(DroneId);

fn main() -> std::io::Result<()> {
    use std::io::IsTerminal;
    let mut args = std::env::args().skip(1);
    let recording = match args.next().as_deref() {
        Some("--console") => return console::run(|| Ok(true)),
        None if std::io::stdin().is_terminal() && std::io::stdout().is_terminal() => {
            return console::run_with_preview(None);
        }
        #[cfg(feature = "record")]
        Some("--record-system") if args.len() == 1 => {
            let dir = std::path::PathBuf::from(args.next().unwrap());
            std::fs::create_dir(&dir)?;
            let (mut fleet, mut network) =
                epoch::Network::preview(42, Some(&dir)).map_err(std::io::Error::other)?;
            let mut show = Show::default();
            // Exercise the same launch request, telemetry and flight loop as the preview.
            for tick in 0..2 * flight::HZ {
                if tick.is_multiple_of(flight::HZ / 10) && show.epoch == 0 {
                    network.request(Some((Cue::Cube, 0)));
                }
                network
                    .receive_status()
                    .ok_or_else(|| std::io::Error::other("Ground station unavailable"))?;
                show.fly(&mut fleet);
            }
            return Ok(());
        }
        #[cfg(feature = "resim")]
        Some("--resim") if args.len() == 3 => {
            let dir = std::path::PathBuf::from(args.next().unwrap());
            if args.next().as_deref() != Some("--debug-base") {
                return Err(std::io::Error::other("expected --debug-base BASE"));
            }
            let base = args.next().unwrap();
            // Decoding fixed-capacity radio batches needs a larger stack.
            return std::thread::Builder::new()
                .stack_size(32 * 1024 * 1024)
                .spawn(move || sim::resim::serve(&dir, &base))?
                .join()
                .expect("debug server panicked")
                .map_err(std::io::Error::other);
        }
        None | Some("--sim") => None,
        Some(mode @ ("--record" | "--record-show"))
            if cfg!(feature = "record") && args.len() == 1 =>
        {
            let dir = args.next().unwrap();
            let path = std::path::PathBuf::from(&dir);
            std::fs::create_dir_all(&path)?;
            for entry in std::fs::read_dir(&path)? {
                if entry?.path().extension().is_some_and(|ext| ext == "copper") {
                    return Err(std::io::Error::other(format!(
                        "Move existing .copper files out of {dir} before recording another show"
                    )));
                }
            }
            if mode == "--record-show" {
                return console::run_with_preview(Some(dir));
            }
            Some(path)
        }
        _ => {
            return Err(std::io::Error::other(
                "usage: cu-drone-show [--console | --sim | --record DIR | --record-show DIR | --record-system NEW_DIR | --resim DIR --debug-base BASE]",
            ));
        }
    };
    let (fleet, network) =
        epoch::Network::preview(42, recording.as_deref()).map_err(std::io::Error::other)?;
    App::new()
        .insert_resource(radio::Radio::open()?)
        .add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                title: "Copper  /  Autonomous Drone Swarm".into(),
                resolution: (1280, 800).into(),
                ..default()
            }),
            ..default()
        }))
        .add_plugins(buzz::plugin)
        .insert_resource(Time::<Fixed>::from_hz(flight::HZ.into()))
        .insert_non_send(fleet)
        .init_resource::<Show>()
        .insert_non_send(network)
        .init_resource::<viewer::Orbit>()
        .init_resource::<hologram::Mode>()
        .add_systems(Startup, (scene::setup, legend::setup, hologram::setup))
        .add_systems(
            FixedUpdate,
            (
                radio::exchange,
                scene::fall,
                advance,
                radio::publish,
                rotors::spin,
            )
                .chain(),
        )
        .add_systems(
            Update,
            (
                controls,
                legend::update,
                place,
                scene::recolor,
                viewer::navigate,
                viewer::frame,
                scene::detail,
                hologram::project,
                rotors::animate,
            )
                .chain(),
        )
        .run();
    Ok(())
}

fn advance(mut show: ResMut<Show>, mut fleet: NonSendMut<Fleet>) {
    show.fly(&mut fleet);
}

impl Show {
    fn healed(&self) -> bool {
        self.matching == self.live && self.settled == flight::HZ / 2
    }

    fn fly(&mut self, fleet: &mut Fleet) {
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

fn controls(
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
    if keys.just_pressed(KeyCode::KeyM) {
        show.muted = !show.muted;
    }
    if keys.just_pressed(KeyCode::KeyR) {
        *orbit = default();
    }
}

fn place(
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

#[cfg(test)]
mod tests;
