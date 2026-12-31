//! Autonomous and manual driving sandbox for the Copper Racing reference car.
use cu_racing::calibration;
use cu_racing::{car, drivetrain, grip, shell};
mod camera;
#[cfg(feature = "twin")]
mod console;
#[cfg(all(feature = "debug", not(any(test, feature = "pursuit"))))]
mod debug;
mod font;
use font::HudFont;
mod control;
mod input;
mod laguna;
mod lidar;
mod lines;
mod mapping;
mod missions;
mod model;
mod navigation;
mod neighborhood;
#[cfg(not(feature = "pursuit"))]
mod optimizer;
mod perception;
mod racing_line;
#[cfg(feature = "survey-keyframe")]
mod resume;
mod sensors;
mod skidpad;
mod state;
#[cfg(test)]
mod tests;
mod toolbar;
mod track;
#[cfg(feature = "twin")]
mod twin;
mod view;

use bevy::prelude::*;
use car::{drive, simulation};
use clap::Parser;
use input::{manual_input, reset};

#[derive(Parser)]
struct Options {
    #[cfg(all(feature = "debug", not(any(test, feature = "pursuit"))))]
    #[command(flatten)]
    replay: cu29::replay::ReplayArgs,
    #[cfg(all(feature = "debug", not(any(test, feature = "pursuit"))))]
    #[arg(long)]
    record_debug: bool,
    /// Uniform dry asphalt or a reproducible slippery patch layout.
    #[arg(long, default_value = "dry")]
    grip_seed: grip::Grip,
    /// Extract a skidpad recording as CSV.
    #[arg(long)]
    skidpad_report: Option<std::path::PathBuf>,
    /// Run the car alone and stream to a Twin UDP address.
    #[cfg(feature = "twin")]
    #[arg(long, conflicts_with = "listen")]
    send_to: Option<std::net::SocketAddr>,
    /// Run the ground station alone on this UDP bind address.
    #[cfg(feature = "twin")]
    #[arg(long)]
    listen: Option<std::net::SocketAddr>,
}

cu_lut::embed!(Responses: calibration::Skidpad<'static> = "assets/skidpad.lut");

fn driving(app: &mut App) {
    app.insert_non_send(navigation::Pilot::default())
        .add_systems(
            FixedUpdate,
            (manual_input, navigation::automatic_input)
                .chain()
                .before(drive),
        );
}

fn main() {
    let options = Options::parse();
    #[cfg(all(feature = "debug", not(any(test, feature = "pursuit"))))]
    if options.record_debug || options.replay.debug_base.is_some() {
        debug::run(options.replay, options.record_debug).expect("racing debug session");
        return;
    }
    if let Some(path) = options.skidpad_report {
        if let Err(error) = skidpad::report(&path, std::io::stdout().lock()) {
            eprintln!("{error}");
            std::process::exit(1);
        }
        return;
    }
    let mut app = App::new();
    #[cfg(feature = "twin")]
    if let Some(addr) = options.listen {
        app.add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                resolution: (660, 780).into(),
                ..default()
            }),
            ..default()
        }))
        .add_systems(PreStartup, font::load_hud_font)
        .add_systems(Startup, |mut commands: Commands| {
            commands.spawn((Camera2d, IsDefaultUiCamera));
        })
        .insert_non_send(twin::Receiver::bind(addr))
        .add_plugins(twin::viewer);
        app.run();
        return;
    }
    #[cfg(not(test))]
    {
        std::fs::create_dir_all("logs").expect("create racing log directory");
        let logger =
            cu29::supervisor::open_log(std::path::Path::new("logs/racer.copper"), Some(16 << 20))
                .expect("open logs/racer.copper");
        app.insert_resource(navigation::RaceRecording([logger.clone(), logger]));
    }
    app.add_plugins(DefaultPlugins.set(WindowPlugin {
        primary_window: Some(Window {
            title: "Copper Racing  /  1:10".into(),
            resolution: (1440, 850).into(),
            ..default()
        }),
        ..default()
    }))
    .add_plugins(simulation)
    .insert_resource(options.grip_seed)
    .add_systems(Startup, lines::setup)
    .add_systems(PreUpdate, reset.after(toolbar::Controls))
    .add_systems(PreUpdate, track::update_patches.after(reset))
    .add_systems(Update, track::draw_patches)
    .add_plugins((driving, skidpad::experiment, view::simulator_view))
    .add_systems(Update, lines::display);
    #[cfg(feature = "twin")]
    if let Some(peer) = options.send_to {
        app.insert_resource(twin::Destination(peer));
    } else {
        let rx = twin::Receiver::bind("127.0.0.1:0".parse().unwrap());
        app.insert_resource(rx.destination())
            .insert_non_send(rx)
            .add_plugins(twin::viewer);
    }
    #[cfg(feature = "survey-keyframe")]
    app.add_systems(PostStartup, resume::restart);
    app.run();
}
