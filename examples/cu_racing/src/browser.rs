//! WebGPU host for the native vehicle, sensors, and Copper missions.
use bevy::prelude::*;
use cu_racing::{calibration, car, drivetrain, grip, shell};
use std::cell::Cell;
use wasm_bindgen::prelude::*;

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
#[allow(dead_code)]
mod track;

cu_lut::embed!(Responses: calibration::Skidpad<'static> = "../assets/skidpad.lut");

#[wasm_bindgen]
extern "C" {
    #[wasm_bindgen(js_name = racingMap, js_namespace = window)]
    fn draw_map(road: &[f32], line: &[f32]);
    #[wasm_bindgen(js_name = racingTick, js_namespace = window)]
    fn instruments(
        x: f32,
        z: f32,
        yaw: f32,
        speed: f32,
        steering: f32,
        pedal: f32,
        seconds: f32,
        distance: f32,
        stopped: bool,
    );
    #[wasm_bindgen(js_name = racingPaused, js_namespace = window)]
    fn show_pause(paused: bool);
}

thread_local! {
    static BUTTON: Cell<Option<KeyCode>> = const { Cell::new(None) };
}

#[wasm_bindgen(js_name = racingControl)]
pub fn control_button(action: &str) {
    BUTTON.set(match action {
        "reset" => Some(KeyCode::KeyR),
        "camera" => Some(KeyCode::KeyC),
        "pause" => Some(KeyCode::Space),
        _ => None,
    });
}

fn restart(world: &mut World) {
    world.insert_resource(Dashboard::default());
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

fn inputs(
    mut keys: ResMut<ButtonInput<KeyCode>>,
    mut time: ResMut<Time<Virtual>>,
    mut commands: Commands,
) {
    if let Some(key) = BUTTON.take() {
        keys.press(key);
        keys.release(key);
    }
    if keys.just_pressed(KeyCode::KeyR) {
        commands.queue(restart);
        time.unpause();
    } else if keys.just_pressed(KeyCode::Space) {
        if time.is_paused() {
            time.unpause();
        } else {
            time.pause();
        }
    } else {
        return;
    }
    show_pause(time.is_paused());
}

#[derive(Resource, Default)]
struct Dashboard {
    phase: Option<bool>,
    start_tick: usize,
    line: usize,
    samples: usize,
}

fn coordinates(points: impl Iterator<Item = Vec3>) -> Vec<f32> {
    points.flat_map(|p| [p.x, p.z]).collect()
}

// Read once per rendered frame, outside Copper's fixed-rate loop.
fn telemetry(
    pilot: NonSend<navigation::Pilot>,
    car: Single<&car::Car>,
    command: Res<car::Controls>,
    mut panel: ResMut<Dashboard>,
) {
    let Some(sensors) = &pilot.sensors else {
        return;
    };
    let state = sensors.mission();
    let racing = sensors.has_track();
    let changed = panel.phase != Some(racing);
    if changed {
        panel.phase = Some(racing);
        panel.start_tick = pilot.ticks;
    }
    let line = state.racing_line.as_ptr() as usize;
    if racing && (changed || line != panel.line) {
        draw_map(
            &coordinates(state.road.iter().map(|s| s.center)),
            &coordinates(state.racing_line.iter().copied()),
        );
        panel.line = line;
    } else if !racing && (changed || state.trace.len() >= panel.samples + 10) {
        draw_map(&coordinates(state.trace.iter().map(|p| p.center)), &[]);
        panel.samples = state.trace.len();
    }
    let nose = state.rotation * Vec3::NEG_Z;
    instruments(
        state.position.x,
        state.position.z,
        (-nose.x).atan2(-nose.z),
        state.velocity.length(),
        car.steering.to_degrees(),
        command.pedal,
        (pilot.ticks - panel.start_tick) as f32 / car::HZ as f32,
        state.distance,
        state.stopped,
    );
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
    .add_plugins((car::simulation, camera::driving_view))
    .insert_resource(GlobalAmbientLight {
        brightness: 650.,
        ..default()
    })
    .insert_resource(ClearColor(Color::srgb_u8(149, 198, 226)))
    .add_systems(Startup, (track::spawn, model::spawn))
    .add_systems(PostStartup, restart)
    .add_systems(PreUpdate, inputs.after(bevy::input::InputSystems))
    .add_systems(FixedUpdate, navigation::automatic_input.before(car::drive))
    .add_systems(Update, (model::animate, model::select_body, telemetry));
    app.run();
}
