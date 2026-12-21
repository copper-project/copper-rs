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

#[derive(clap::Parser)]
struct Options {
    /// Reconnect the terminal to a running show.
    #[arg(long)]
    console: bool,
    /// Serve the last recorded show to TimeTraveler.
    #[cfg(feature = "resim")]
    #[arg(long, conflicts_with = "console")]
    debug: bool,
}

fn main() -> std::io::Result<()> {
    use clap::Parser;
    use std::io::IsTerminal;
    let options = Options::parse();
    if options.console {
        return console::run(|| true);
    }
    #[cfg(feature = "resim")]
    if options.debug {
        // Decoding fixed-capacity radio batches needs a larger stack.
        return std::thread::Builder::new()
            .stack_size(32 * 1024 * 1024)
            .spawn(sim::resim::serve)?
            .join()
            .expect("debug server panicked")
            .map_err(std::io::Error::other);
    }

    let recording = if cfg!(feature = "record") {
        let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("logs");
        std::fs::create_dir_all(&dir)?;
        Some(dir)
    } else {
        None
    };
    let (fleet, network) =
        epoch::Network::preview(42, recording.as_deref()).map_err(std::io::Error::other)?;
    let interactive = std::io::stdin().is_terminal() && std::io::stdout().is_terminal();
    let mut plugins = DefaultPlugins.build();
    if interactive {
        plugins = plugins.disable::<bevy::log::LogPlugin>();
    }
    let mut app = App::new();
    app.insert_resource(radio::Radio::open()?)
        .add_plugins(plugins.set(WindowPlugin {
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
        );
    if !interactive {
        app.run();
        return Ok(());
    }
    // Bevy owns the main thread. Dropping the sender also stops the console on unwind.
    std::thread::scope(|scope| {
        let (done, closed) = std::sync::mpsc::channel::<()>();
        let console = scope.spawn(move || {
            console::run(|| matches!(closed.try_recv(), Err(std::sync::mpsc::TryRecvError::Empty)))
        });
        app.run();
        drop(done);
        console.join().expect("console panicked")
    })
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
