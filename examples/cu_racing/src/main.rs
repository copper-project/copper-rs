//! Autonomous and manual driving sandbox for the Copper Racing reference car.
mod car;
mod drivetrain;
mod grip;
mod laguna;
#[cfg(feature = "lidar")]
mod lidar;
mod lines;
#[cfg(feature = "mapping")]
mod mapping;
mod model;
mod navigation;
mod neighborhood;
mod optimizer;
#[path = "build_lut/predictor.rs"]
mod predictor;
mod shell;
#[cfg(test)]
mod tests;
mod tires;
mod track;
#[cfg(feature = "twin")]
mod twin;

use avian3d::prelude::*;
use bevy::prelude::*;
use car::*;
use clap::Parser;
use drivetrain::CenterDiff;

#[derive(Parser)]
struct Options {
    /// Uniform dry asphalt or a reproducible tire grip seed.
    #[arg(long, default_value = "dry")]
    grip_seed: grip::Grip,
    /// Autonomous driver to use at startup and after resets.
    #[arg(long, value_enum, default_value_t = Controller::startup())]
    controller: Controller,
}

#[derive(Resource, Clone, Copy, PartialEq, clap::ValueEnum)]
enum Controller {
    Survey,
    Map,
    #[cfg(feature = "mapping")]
    Mapping,
}

impl Controller {
    fn startup() -> Self {
        #[cfg(feature = "mapping")]
        {
            Self::Mapping
        }
        #[cfg(not(feature = "mapping"))]
        {
            Self::Survey
        }
    }
    fn pilot(self) -> navigation::Pilot {
        #[cfg(feature = "mapping")]
        if self == Self::Mapping {
            let mut p = navigation::Pilot::new(false);
            p.mapping = true;
            return p;
        }
        navigation::Pilot::new(self == Self::Survey)
    }
}

/// The image carries both the flash-backed table and its calibration record.
/// No asset server or file access is needed when the simulator starts.
#[derive(Resource)]
pub struct SkidpadResponses {
    pub table: cu_lut::Lut<'static, 5, 13>,
    pub tires: tires::Tires<'static>,
    pub calibration: &'static str,
}

impl SkidpadResponses {
    fn embedded() -> Self {
        Self {
            tires: tires::Tires::new(
                include_bytes!("../assets/gain.lut"),
                include_bytes!("../assets/traction.lut"),
            )
            .expect("invalid tire tables"),
            table: cu_lut::Lut::from_bytes(include_bytes!("../assets/skidpad.lut"))
                .expect("invalid embedded skidpad table"),
            calibration: include_str!("../assets/skidpad.json"),
        }
    }
}

fn driving(app: &mut App) {
    let controller = *app.world().resource::<Controller>();
    app.insert_non_send(controller.pilot()).add_systems(
        FixedUpdate,
        (
            manual_input.run_if(|pilot: Option<NonSend<navigation::Pilot>>| pilot.is_none()),
            navigation::automatic_input
                .run_if(|pilot: Option<NonSend<navigation::Pilot>>| pilot.is_some()),
        )
            .before(drive),
    );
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
    .insert_resource(SkidpadResponses::embedded())
    .insert_resource(options.controller)
    .insert_resource(options.grip_seed)
    .insert_resource(GlobalAmbientLight {
        brightness: 650.,
        ..default()
    })
    .insert_resource(ClearColor(Color::srgb_u8(149, 198, 226)))
    .add_systems(Startup, (track::spawn, setup, model::spawn))
    .add_systems(
        PreUpdate,
        (reset, model::select_body).after(bevy::input::InputSystems),
    )
    .add_plugins(driving)
    .add_systems(Update, (camera, telemetry, model::animate, lines::display));
    #[cfg(feature = "twin")]
    if options.controller == Controller::Mapping {
        app.add_plugins(twin::viewer);
    }
    app.run();
}

// Full-scale travel times for keyboard input only. The motor and servo
// dynamics remain identical for direct commands in headless simulations.
const INPUT_RISE: f32 = 0.6;
const INPUT_RELEASE: f32 = 1.;
const INPUT_CUT: f32 = 0.08;

fn ramp_axis(current: f32, target: f32, dt: f32) -> f32 {
    if target == 0. {
        let step = dt / INPUT_RELEASE;
        return current - current.clamp(-step, step);
    }
    if current * target < 0. {
        // Spend the remaining tick on the opposite direction after crossing zero.
        let remaining = dt - current.abs() * INPUT_CUT;
        if remaining < 0. {
            return current + target * dt / INPUT_CUT;
        }
        return target * (remaining / INPUT_RISE).min(1.);
    }
    (current + target * dt / INPUT_RISE).clamp(-1., 1.)
}

// If the driver presses the opposing key before releasing the first,
// remember the newer direction until one of the keys is released.
fn key_axis(
    keys: &ButtonInput<KeyCode>,
    positive: KeyCode,
    negative: KeyCode,
    previous: f32,
) -> f32 {
    match (keys.pressed(positive), keys.pressed(negative)) {
        (false, false) => 0.,
        (true, false) => 1.,
        (false, true) => -1.,
        (true, true) if keys.just_pressed(negative) => -1.,
        (true, true) if keys.just_pressed(positive) => 1.,
        (true, true) => previous,
    }
}

// Bevy stores raw stick positions on Gamepad. Rescale each driving axis
// independently so moving the unused axis cannot change the command.
fn stick_axis(value: f32) -> f32 {
    const DEAD_ZONE: f32 = 0.07;
    value.signum() * (value.abs() - DEAD_ZONE).max(0.) / (1. - DEAD_ZONE)
}

fn manual_input(
    pads: Query<&Gamepad>,
    windows: Query<&Window, With<bevy::window::PrimaryWindow>>,
    mut using_pad: Local<bool>,
    keys: Res<ButtonInput<KeyCode>>,
    time: Res<Time<Fixed>>,
    mut input: ResMut<Controls>,
    mut target: Local<Controls>,
) {
    if std::mem::take(&mut *using_pad) {
        // Never feed a previous stick position into the keyboard release ramp.
        *input = default();
    }
    if windows.iter().any(|window| !window.focused) {
        *input = default();
        *target = default();
        return;
    }
    for pad in &pads {
        // 80% cubic expo for fine corrections near center and full lock at the stops.
        let x = -stick_axis(pad.left_stick().x);
        let steer = x * (0.2 + 0.8 * x * x);
        let pedal = stick_axis(pad.right_stick().y);
        if steer != 0. || pedal != 0. {
            *using_pad = true;
            *input = Controls { steer, pedal };
            *target = default();
            return;
        }
    }
    target.steer = key_axis(&keys, KeyCode::Comma, KeyCode::Period, target.steer);
    target.pedal = key_axis(&keys, KeyCode::KeyA, KeyCode::KeyZ, target.pedal);
    input.steer = ramp_axis(input.steer, target.steer, time.delta_secs());
    input.pedal = ramp_axis(input.pedal, target.pedal, time.delta_secs());
}

type DrivingWindow<'w, 's> = Single<'w, 's, &'static Window, With<bevy::window::PrimaryWindow>>;

fn reset(
    (window, mut commands, pilot, controller): (
        DrivingWindow,
        Commands,
        Option<NonSend<navigation::Pilot>>,
        Res<Controller>,
    ),
    mut on_pad: Local<bool>,
    mut grip: ResMut<grip::Grip>,
    course: Option<Res<laguna::Course>>,
    keys: Res<ButtonInput<KeyCode>>,
    mut input: ResMut<Controls>,
    mut cars: Query<(
        &mut Car,
        &mut Transform,
        &mut Position,
        &mut Rotation,
        &mut LinearVelocity,
        &mut AngularVelocity,
    )>,
) {
    if !window.focused {
        *input = default();
    }
    let new_seed = keys.just_pressed(KeyCode::KeyG);
    if new_seed {
        grip.0 = Some(grip.0.map_or(0, |seed| seed.wrapping_add(1)));
    }
    let toggle = keys.just_pressed(KeyCode::Tab);
    let automatic = toggle && pilot.is_none();
    if automatic {
        *on_pad = false;
    }
    if toggle || keys.just_pressed(KeyCode::KeyP) || keys.just_pressed(KeyCode::Backspace) {
        *input = default();
        if pilot.is_some() {
            commands.queue(|world: &mut World| {
                world.remove_non_send::<navigation::Pilot>();
            });
        }
    }
    let switch = keys.just_pressed(KeyCode::KeyP);
    if switch {
        *on_pad = !*on_pad;
    }
    let start = if *on_pad { START + track::PAD } else { START };
    for (mut car, mut pose, mut position, mut rotation, mut v, mut omega) in &mut cars {
        if keys.just_pressed(KeyCode::KeyD) {
            car.motor.setting = match car.motor.setting {
                CenterDiff::Soft => CenterDiff::Stiff,
                CenterDiff::Stiff => CenterDiff::Soft,
            };
        }
        let restart = new_seed || automatic || switch || keys.just_pressed(KeyCode::KeyR);
        if restart || keys.just_pressed(KeyCode::Backspace) || position.y < -2.5 {
            *input = default();
            if automatic
                || (pilot.is_some() && !toggle && !switch && !keys.just_pressed(KeyCode::Backspace))
            {
                let selected = *controller;
                commands.queue(move |world: &mut World| {
                    world.insert_non_send(selected.pilot());
                });
            }
            let setting = car.motor.setting;
            *car = default();
            car.motor.setting = setting;
            *pose = match &course {
                Some(track) if !restart && !*on_pad => track.recovery(position.0),
                _ => Transform::from_translation(start),
            };
            position.0 = pose.translation;
            rotation.0 = pose.rotation;
            v.0 = Vec3::ZERO;
            omega.0 = Vec3::ZERO;
        }
    }
}

fn setup(mut commands: Commands, mut fonts: ResMut<Assets<Font>>) {
    commands.spawn((
        DirectionalLight {
            illuminance: 16000.,
            shadow_maps_enabled: true,
            ..default()
        },
        Transform::default().looking_at(Vec3::new(-0.4, -1., 0.45), Vec3::Y),
    ));
    commands.spawn((
        Camera3d::default(),
        IsDefaultUiCamera,
        Projection::Perspective(hood_lens()),
        bevy::core_pipeline::tonemapping::Tonemapping::ReinhardLuminance,
        Transform::from_xyz(0., 0.8, 1.5).looking_at(START, Vec3::Y),
    ));
    let font = fonts.add(Font::from_bytes(
        include_bytes!(
            "../../../components/libs/cu_bevy_terminal/assets/fonts/CopperMono-SemiBold.ttf"
        )
        .to_vec(),
    ));
    commands.spawn((
        Text::new(""),
        TextFont {
            font: font.into(),
            font_size: FontSize::Px(17.),
            ..default()
        },
        Node {
            position_type: PositionType::Absolute,
            left: px(18),
            top: px(18),
            padding: UiRect::all(px(12)),
            ..default()
        },
        BackgroundColor(Color::srgba(0.02, 0.035, 0.055, 0.86)),
    ));
}

fn hood_lens() -> PerspectiveProjection {
    PerspectiveProjection {
        fov: 60_f32.to_radians(),
        near: 0.04,
        ..default()
    }
}

type DrivingView = (Without<Car>, With<Camera3d>);

fn camera(
    car: Single<(&Transform, &LinearVelocity), With<Car>>,
    view: Single<(&mut Transform, &mut Projection), DrivingView>,
    keys: Res<ButtonInput<KeyCode>>,
    controller: Res<Controller>,
    mut mode: Local<Option<u8>>,
    mut orbit: Local<f32>,
    time: Res<Time>,
) {
    let (pose, v) = *car;
    let (mut view, mut projection) = view.into_inner();
    let initial = mode.is_none();
    let mode = mode.get_or_insert_with(|| u8::from(*controller != Controller::Map));
    if keys.just_pressed(KeyCode::KeyC) {
        *mode = (*mode + 1) % 4;
    }
    if (initial || keys.just_pressed(KeyCode::KeyC))
        && let Projection::Perspective(lens) = &mut *projection
    {
        let settings = if *mode == 0 { hood_lens() } else { default() };
        lens.fov = settings.fov;
        lens.near = settings.near;
    }
    if keys.pressed(KeyCode::KeyM) {
        let center = Vec3::new(-43., 0., -8.);
        if let Projection::Perspective(lens) = &*projection {
            let height = 54. / ((lens.fov * 0.5).tan() * lens.aspect_ratio.min(1.));
            *view = Transform::from_translation(center + Vec3::Y * height)
                .looking_at(center, Vec3::NEG_X);
        }
        return;
    }
    if *mode == 0 {
        // Rigid mount. Keep the hood fixed and let the road reveal roll, pitch and yaw.
        *view = pose.mul_transform(
            Transform::from_xyz(0., 0.122, -0.056)
                .with_rotation(Quat::from_rotation_x(-6_f32.to_radians())),
        );
        return;
    }
    let forward = (pose.rotation * Vec3::NEG_Z)
        .with_y(0.)
        .normalize_or(Vec3::NEG_Z);
    let p = pose.translation;
    *view = if *mode == 3 {
        *orbit += time.delta_secs()
            * (keys.pressed(KeyCode::ArrowRight) as i8 - keys.pressed(KeyCode::ArrowLeft) as i8)
                as f32
            * 2.;
        let offset = Quat::from_rotation_y(*orbit) * Vec3::new(0.54, 0.28, 0.40);
        let target = p + Vec3::Y * 0.024;
        Transform::from_translation(target + pose.rotation * offset).looking_at(target, Vec3::Y)
    } else if *mode == 2 {
        Transform::from_translation(p + Vec3::Y * 9.).looking_at(p, Vec3::NEG_Z)
    } else {
        let direction = (forward + v.0.with_y(0.) * 0.055).normalize_or(forward);
        Transform::from_translation(p - direction * 1.65 + Vec3::Y * 0.86)
            .looking_at(p + forward * 0.92, Vec3::Y)
    };
}

fn telemetry(
    pilot: Option<NonSend<navigation::Pilot>>,
    (aero, grip): (Res<Aerodynamics>, Res<grip::Grip>),
    keys: Res<ButtonInput<KeyCode>>,
    pads: Query<&Gamepad>,
    input: Res<Controls>,
    car: Single<(&Car, &Transform, &LinearVelocity)>,
    mut text: Single<&mut Text, Without<UiTargetCamera>>,
) {
    if keys.pressed(KeyCode::KeyM) {
        text.0.clear();
        return;
    }
    let (car, pose, v) = *car;
    let (_, pitch, roll) = pose.rotation.to_euler(EulerRot::YXZ);
    let local = pose.rotation.inverse() * v.0;
    let beta = if local.x.hypot(local.z) > 0.1 {
        local.x.atan2(-local.z)
    } else {
        0.
    };
    let [fl, fr, rl, rr] = car.wheels;
    let direction = input.pedal.signum();
    let [lf, rf, lr, rear_right] = car.wheels.map(|w| (direction * w.longitudinal).max(0.));
    let total = lf + rf + lr + rear_right;
    let share = if input.pedal != 0. && total > 1. && (input.pedal > 0. || -local.z > 0.5) {
        format!("{:.0}%", 100. * (lf + rf) / total)
    } else {
        String::from("--")
    };
    let source = if let Some(pilot) = pilot {
        pilot.status
    } else if pads.is_empty() {
        "Keyboard"
    } else {
        "Pad connected"
    };
    let surface = match grip.0 {
        Some(seed) => {
            let loss = car
                .wheels
                .iter()
                .filter(|w| w.load > 0.)
                .map(|w| w.grip_loss)
                .fold(0_f32, f32::max);
            format!("Seed {seed}    Tire loss {:.1}%", 100. * loss)
        }
        None => "Dry asphalt".to_owned(),
    };
    text.0 = format!(
        "COPPER   /   1:10      {:.1} m/s    {:.0} km/h\nRoll {:+.1}°    Pitch {:+.1}°    Sideslip {:+.1}°\nMotor {:5.0} rpm    {:+5.1} A\nPower {:3.0}%   Brake {:3.0}%   Front Fx {share}\nSteer {:+5.1}°   Load L / R     Slip L / R\nFront       {:4.1} / {:4.1} N    {:+4.0} / {:+4.0} %\nRear        {:4.1} / {:4.1} N    {:+4.0} / {:+4.0} %\n{source}    Steer request {:+4.0}%\n{:?}    Downforce {:.2} N\nD  Center diff  {:?}    M Map   Backspace Rejoin\nA  Power     Z  Brake     P  Pad / track\n, .  Steer   C  View   V  Body   R  Reset\nTab  Auto / manual   L  Lines   G  New grip\n{surface}\nGreen  Racing   Yellow  Driven",
        v.length(),
        v.length() * 3.6,
        roll.to_degrees(),
        pitch.to_degrees(),
        beta.to_degrees(),
        car.motor.rpm(),
        car.motor.current,
        input.pedal.max(0.) * 100.,
        (-input.pedal).max(0.) * 100.,
        car.steering.to_degrees(),
        fl.load,
        fr.load,
        100. * fl.slip,
        100. * fr.slip,
        rl.load,
        rr.load,
        100. * rl.slip,
        100. * rr.slip,
        input.steer * 100.,
        aero.style,
        car.downforce,
        car.motor.setting
    );
}
