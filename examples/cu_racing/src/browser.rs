//! WebGPU host for the native vehicle, sensors, and Copper missions.
use bevy::prelude::*;
use cu_racing::{calibration, car, drivetrain, grip, shell};
mod browser_feed;
mod console;
mod font;

mod camera;
// Skidpad training and wet surface controls are desktop-only.
#[allow(dead_code)]
mod control;
mod laguna;
mod lidar;
mod mapping;
mod missions;
mod model;
mod navigation;
mod neighborhood;
mod optimizer;
mod perception;
mod racing_line;
#[cfg(feature = "survey-keyframe")]
mod resume;
mod sensors;
mod state;
mod toolbar;
#[allow(dead_code)]
mod track;

cu_lut::embed!(Responses: calibration::Skidpad<'static> = "../assets/skidpad.lut");

fn restart(world: &mut World) {
    world.insert_resource(browser_feed::History::default());
    #[cfg(feature = "survey-keyframe")]
    resume::restart(world);
    #[cfg(not(feature = "survey-keyframe"))]
    {
        use avian3d::prelude::{AngularVelocity, LinearVelocity, Position, Rotation};
        world.insert_non_send(navigation::Pilot::default());
        world.insert_resource(car::Controls::default());
        let id = world
            .query_filtered::<Entity, With<car::Car>>()
            .single(world)
            .unwrap();
        world.entity_mut(id).insert((
            car::Car::default(),
            Transform::from_translation(car::START),
            Position(car::START),
            Rotation::default(),
            LinearVelocity::default(),
            AngularVelocity::default(),
        ));
    }
}

fn inputs(keys: Res<ButtonInput<KeyCode>>, mut commands: Commands) {
    if keys.just_pressed(KeyCode::KeyR) {
        commands.queue(restart);
    }
}

fn main() {
    let mut app = App::new();
    app.add_plugins(DefaultPlugins.set(WindowPlugin {
        primary_window: Some(Window {
            canvas: Some("#bevy".into()),
            fit_canvas_to_parent: true,
            ..default()
        }),
        ..default()
    }))
    .add_plugins((car::simulation, camera::driving_view, console::viewer))
    .add_systems(PreStartup, font::load_hud_font)
    .insert_resource(GlobalAmbientLight {
        brightness: 650.,
        ..default()
    })
    .insert_resource(ClearColor(Color::srgb_u8(149, 198, 226)))
    .add_systems(Startup, (track::spawn, model::spawn))
    .add_systems(PostStartup, restart)
    .add_systems(PreUpdate, inputs.after(toolbar::Controls))
    .add_systems(FixedUpdate, navigation::automatic_input.before(car::drive))
    .add_systems(
        Update,
        (
            model::animate,
            model::select_body,
            browser_feed::sample.before(console::DisplaySet),
        ),
    );
    app.run();
}
