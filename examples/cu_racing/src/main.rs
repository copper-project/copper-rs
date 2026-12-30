//! Autonomous and manual driving sandbox for the Copper Racing reference car.
mod calibration;
mod car;
mod drivetrain;
mod grip;
mod input;
mod laguna;
mod lidar;
mod lines;
mod mapping;
mod model;
mod navigation;
mod neighborhood;
#[cfg(not(feature = "pursuit"))]
mod optimizer;
#[cfg(not(feature = "pursuit"))]
mod predictor;
mod shell;
mod skidpad;
#[cfg(test)]
mod tests;
#[cfg(not(feature = "pursuit"))]
mod tires;
mod track;
#[cfg(feature = "twin")]
mod twin;
mod view;

use bevy::prelude::*;
use car::{drive, simulation};
use clap::Parser;
use input::{fast_forward, manual_input, reset};

#[derive(Parser)]
struct Options {
    /// Course to load in the simulator.
    #[arg(long, value_enum, default_value = "laguna")]
    track: track::Track,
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
            primary_window: None,
            ..default()
        }))
        .add_systems(PreStartup, load_hud_font)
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
        app.insert_resource(navigation::RaceRecording(logger));
    }
    app.add_plugins(DefaultPlugins.set(WindowPlugin {
        primary_window: Some(Window {
            title: "Copper Racing  /  1:10".into(),
            ..default()
        }),
        ..default()
    }))
    .add_plugins(simulation)
    .insert_resource(options.track)
    .insert_resource(options.grip_seed)
    .insert_resource(GlobalAmbientLight {
        brightness: 650.,
        ..default()
    })
    .insert_resource(ClearColor(Color::srgb_u8(149, 198, 226)))
    .add_systems(PreStartup, load_hud_font)
    .add_systems(Startup, (track::spawn, model::spawn, lines::setup))
    .add_systems(
        PreUpdate,
        (reset, model::select_body, fast_forward).after(bevy::input::InputSystems),
    )
    .add_systems(PreUpdate, track::update_patches.after(reset))
    .add_systems(Update, track::draw_patches)
    .add_plugins((driving, skidpad::experiment, view::simulator_view))
    .add_systems(Update, (model::animate, lines::display));
    #[cfg(feature = "twin")]
    if let Some(peer) = options.send_to {
        app.insert_resource(twin::Destination(peer));
    } else {
        let rx = twin::Receiver::bind("127.0.0.1:0".parse().unwrap());
        app.insert_resource(rx.destination())
            .insert_non_send(rx)
            .add_plugins(twin::viewer);
    }
    app.run();
}

#[derive(Resource)]
struct HudFont(Handle<Font>);

fn load_hud_font(mut commands: Commands, mut fonts: ResMut<Assets<Font>>) {
    let font = fonts.add(Font::from_bytes(
        include_bytes!(
            "../../../components/libs/cu_bevy_terminal/assets/fonts/CopperMono-SemiBold.ttf"
        )
        .to_vec(),
    ));
    commands.insert_resource(HudFont(font));
}
