//! Manual driving sandbox for the Copper Racing reference car.
use cu_racing::{car, drivetrain, grip, shell};
#[cfg(test)]
mod control;
mod input;
mod laguna;
#[cfg(test)]
mod lidar;
mod lines;
mod model;
mod neighborhood;
#[cfg(test)]
mod perception;
#[cfg(test)]
mod sensors;
#[cfg(test)]
mod state;
#[cfg(test)]
mod tests;
mod track;
mod view;

use bevy::prelude::*;
use car::{drive, simulation};
use clap::Parser;
use input::{fast_forward, manual_input, reset};

#[derive(Parser)]
struct Options {
    /// Uniform dry asphalt or a reproducible slippery patch layout.
    #[arg(long, default_value = "dry")]
    grip_seed: grip::Grip,
}

fn main() {
    let options = Options::parse();
    let mut app = App::new();
    app.add_plugins(DefaultPlugins.set(WindowPlugin {
        primary_window: Some(Window {
            title: "Copper Racing  /  1:10".into(),
            ..default()
        }),
        ..default()
    }))
    .add_plugins(simulation)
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
    .add_systems(FixedUpdate, manual_input.before(drive))
    .add_plugins(view::simulator_view)
    .add_systems(Update, (model::animate, lines::display));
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
