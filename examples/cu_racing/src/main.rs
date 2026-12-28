//! Autonomous and manual driving sandbox for the Copper Racing reference car.
mod car;
mod drivetrain;
mod grip;
mod gymkhana;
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
#[path = "build_lut/predictor.rs"]
mod predictor;
mod shell;
mod skidpad;
#[cfg(test)]
mod tests;
mod tires;
mod track;
#[cfg(feature = "twin")]
mod twin;

use avian3d::prelude::*;
use bevy::input::mouse::{
    AccumulatedMouseMotion, AccumulatedMouseScroll, MouseScrollPixelsPerLine,
};
use bevy::prelude::*;
use car::*;
use clap::Parser;
use drivetrain::CenterDiff;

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
    app.add_plugins(
        DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                title: match options.track {
                    track::Track::Laguna => "Copper Racing  /  1:10",
                    track::Track::Gymkhana => "Copper Racing  /  Gymkhana",
                }
                .into(),
                ..default()
            }),
            ..default()
        }),
    )
    .add_plugins(simulation)
    .insert_resource(SkidpadResponses::embedded())
    .insert_resource(options.track)
    .insert_resource(options.grip_seed)
    .insert_resource(GlobalAmbientLight {
        brightness: 650.,
        ..default()
    })
    .insert_resource(ClearColor(Color::srgb_u8(149, 198, 226)))
    .add_systems(PreStartup, load_hud_font)
    .add_systems(Startup, (track::spawn, setup, model::spawn, lines::setup))
    .add_systems(
        PreUpdate,
        (reset, model::select_body, fast_forward).after(bevy::input::InputSystems),
    )
    .add_systems(PreUpdate, track::update_patches.after(reset))
    .add_systems(Update, track::draw_patches)
    .add_plugins((driving, skidpad::experiment))
    .add_systems(Update, (camera, telemetry, model::animate, lines::display));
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

// Scale elapsed simulation time while keeping physics and sensors on 4 ms ticks.
fn fast_forward(keys: Res<ButtonInput<KeyCode>>, mut clock: ResMut<Time<Virtual>>) {
    let speed = if keys.pressed(KeyCode::KeyF) { 8. } else { 1. };
    if clock.relative_speed() != speed {
        clock.set_relative_speed(speed);
    }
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
    pilot: Option<NonSend<navigation::Pilot>>,
    pads: Query<&Gamepad>,
    windows: Query<&Window, With<bevy::window::PrimaryWindow>>,
    keys: Res<ButtonInput<KeyCode>>,
    time: Res<Time<Fixed>>,
    mut input: ResMut<Controls>,
    (mut using_pad, mut target): (Local<bool>, Local<Controls>),
) {
    if pilot.is_some_and(|p| !p.manual) {
        return;
    }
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
    (window, mut commands, mut pilot): (
        DrivingWindow,
        Commands,
        Option<NonSendMut<navigation::Pilot>>,
    ),
    mut on_pad: Local<bool>,
    mut grip: ResMut<grip::Grip>,
    course: Option<Res<track::Course>>,
    track: Option<Res<track::Track>>,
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
    let switch = keys.just_pressed(KeyCode::KeyP);
    let rejoin = keys.just_pressed(KeyCode::Backspace);
    let toggle = keys.just_pressed(KeyCode::Tab) && !switch && !rejoin;
    let start_auto = toggle && pilot.is_none();
    if start_auto {
        *on_pad = false;
    } else if switch {
        *on_pad = !*on_pad;
    }
    let mut automatic = start_auto || pilot.as_ref().is_some_and(|p| !p.manual);
    if switch || rejoin {
        automatic = false;
    } else if toggle && let Some(pilot) = pilot.as_mut() {
        *input = default();
        if pilot.sensors.as_ref().is_some_and(|s| s.has_track()) {
            pilot.manual = !pilot.manual;
            automatic = !pilot.manual;
        } else {
            automatic = false;
            commands.queue(|world: &mut World| {
                world.remove_non_send::<navigation::Pilot>();
            });
        }
    }
    let start = if *on_pad {
        START + track::PAD
    } else {
        track.as_deref().copied().unwrap_or_default().start()
    };
    for (mut car, mut pose, mut position, mut rotation, mut v, mut omega) in &mut cars {
        if new_seed {
            for wheel in &mut car.wheels {
                wheel.grip_loss = 0.;
            }
        }
        if keys.just_pressed(KeyCode::KeyD) {
            car.motor.setting = match car.motor.setting {
                CenterDiff::Soft => CenterDiff::Stiff,
                CenterDiff::Stiff => CenterDiff::Soft,
            };
        }
        let restart = start_auto || switch || keys.just_pressed(KeyCode::KeyR);
        if restart || rejoin || position.y < -2.5 {
            *input = default();
            if *on_pad {
                commands.queue(skidpad::start);
            } else {
                commands.queue(|world: &mut World| {
                    world.remove_non_send::<skidpad::Run>();
                });
            }
            if automatic {
                commands.queue(|world: &mut World| {
                    world.insert_non_send(navigation::Pilot::default());
                });
            } else if pilot.is_some() {
                commands.queue(|world: &mut World| {
                    world.remove_non_send::<navigation::Pilot>();
                });
            }
            let setting = car.motor.setting;
            *car = default();
            car.motor.setting = setting;
            *pose = match &course {
                Some(course) if !restart && !*on_pad => course.recovery(position.0),
                _ => Transform::from_translation(start),
            };
            position.0 = pose.translation;
            rotation.0 = pose.rotation;
            v.0 = Vec3::ZERO;
            omega.0 = Vec3::ZERO;
        }
    }
}

#[derive(Component)]
struct SimPanel;
#[derive(Component)]
struct SimValues;
#[derive(Component)]
struct ManualHelp;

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

fn setup(mut commands: Commands, hud_font: Res<HudFont>, track: Res<track::Track>) {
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
        Transform::from_translation(track.start() + Vec3::new(0., 0.8, 1.5))
            .looking_at(track.start(), Vec3::Y),
    ));
    // Match the flight controller demo's two-column simulator cartouche.
    commands.spawn((
        SimPanel,
        Node {
            position_type: PositionType::Absolute,
            width: px(264),
            bottom: px(5),
            right: px(5),
            padding: UiRect::axes(px(15), px(10)),
            flex_direction: FlexDirection::Column,
            border: UiRect::all(px(2)),
            border_radius: BorderRadius::all(px(10)),
            ..default()
        },
        BackgroundColor(Color::srgba(0.03, 0.05, 0.09, 0.94)),
        BorderColor::all(Color::srgba(0.58, 0.74, 0.96, 0.95)),
    )).with_children(|panel| {
        let row = Node {column_gap:px(14),..default()};
        let cell = |width, text: &str, color| (
            Node {width:px(width),flex_shrink:0.,..default()},
            TextLayout::default().with_no_wrap(),
            Text::new(text.to_owned()),
            TextFont {font:hud_font.0.clone().into(),font_size:FontSize::Px(12.),..default()},
            TextColor(color),
        );
        let muted = Color::srgb(0.78,0.86,0.96);
        panel.spawn(row.clone()).with_children(|status| {
            status.spawn(cell(110,"SIM      Tab\nFast forward\nView     C / M\nOrbit / zoom\nRecenter\nBody     V\nDiff     D\nSurface  G\nGrip loss\n\nTrail / pad\nReset / rejoin",muted));
            status.spawn((SimValues,cell(106,"",Color::WHITE)));
        });
        panel.spawn((ManualHelp,row)).with_children(|help| {
            help.spawn(cell(110,"Power / brake\nSteer",muted));
            help.spawn(cell(106,"A / Z\n, / .",Color::WHITE));
        });
    });
}

fn hood_lens() -> PerspectiveProjection {
    PerspectiveProjection {
        fov: 60_f32.to_radians(),
        near: 0.04,
        ..default()
    }
}

type DrivingView = (Without<Car>, With<Camera3d>);

#[derive(Default, Clone, Copy)]
struct Orbit {
    yaw: f32,
    elevation: f32,
    zoom: f32,
}

impl Orbit {
    fn offset(&mut self, base: Vec3) -> Vec3 {
        // Clamp the control itself so reversing a drag or scroll responds immediately.
        let pitch = base.y.atan2(base.xz().length());
        self.elevation = self
            .elevation
            .clamp(0.02 - pitch, std::f32::consts::FRAC_PI_2 - pitch);
        self.zoom = self
            .zoom
            .clamp((0.5 / base.length()).ln(), (45. / base.length()).ln());

        let yaw = base.x.atan2(base.z) + self.yaw;
        let elevation = pitch + self.elevation;
        let radius = base.length() * self.zoom.exp();
        Quat::from_euler(EulerRot::YXZ, yaw, -elevation, 0.) * Vec3::Z * radius
    }
}

fn camera(
    car: Single<(&Transform, &LinearVelocity), With<Car>>,
    view: Single<(&mut Transform, &mut Projection), DrivingView>,
    keys: Res<ButtonInput<KeyCode>>,
    (window, buttons, motion): (
        DrivingWindow,
        Res<ButtonInput<MouseButton>>,
        Res<AccumulatedMouseMotion>,
    ),
    (scroll, conversion): (Res<AccumulatedMouseScroll>, Res<MouseScrollPixelsPerLine>),
    (mut mode, mut orbits): (Local<Option<usize>>, Local<[Orbit; 4]>),
    time: Res<Time<Real>>,
    track: Res<track::Track>,
) {
    let (pose, v) = *car;
    let (mut view, mut projection) = view.into_inner();
    let mode = mode.get_or_insert(if *track == track::Track::Gymkhana {
        4
    } else {
        1
    });
    if keys.just_pressed(KeyCode::KeyC) {
        *mode = (*mode + 1) % 4;
    }
    let Projection::Perspective(lens) = &mut *projection else {
        return;
    };
    if *track == track::Track::Gymkhana && keys.pressed(KeyCode::KeyH) {
        let can = gymkhana::ORIGIN + gymkhana::CAN;
        lens.fov = PerspectiveProjection::default().fov;
        lens.near = PerspectiveProjection::default().near;
        *view = Transform::from_translation(can + Vec3::new(2.6, 0.85, -1.85))
            .looking_at(can + Vec3::Y * 0.12, Vec3::Y);
        return;
    }
    if *track == track::Track::Gymkhana && keys.pressed(KeyCode::KeyJ) {
        let exit = gymkhana::CARTON_EXIT;
        let target = gymkhana::ORIGIN + Vec3::new(exit.x - 0.55, 0.28, exit.y);
        lens.fov = PerspectiveProjection::default().fov;
        lens.near = PerspectiveProjection::default().near;
        *view = Transform::from_translation(target + Vec3::new(3.1, 1.4, 2.2))
            .looking_at(target, Vec3::Y);
        return;
    }
    if *mode == 4 || keys.pressed(KeyCode::KeyM) {
        let (center, span) = match *track {
            track::Track::Laguna => (Vec3::new(-43., 0., -8.), 54.),
            track::Track::Gymkhana => (gymkhana::ORIGIN + Vec3::new(3., 0., -9.1), 10.8),
        };
        lens.fov = PerspectiveProjection::default().fov;
        let height = span / ((lens.fov * 0.5).tan() * lens.aspect_ratio.min(1.));
        *view =
            Transform::from_translation(center + Vec3::Y * height).looking_at(center, Vec3::NEG_X);
        return;
    }
    let orbit = &mut orbits[*mode];
    if window.focused && window.cursor_position().is_some() {
        if buttons.pressed(MouseButton::Left) {
            orbit.yaw -= motion.delta.x * 0.005;
            orbit.elevation += motion.delta.y * 0.005;
        }
        orbit.zoom -= scroll.to_lines(&conversion).delta.y * 0.12;
        if buttons.just_pressed(MouseButton::Right) {
            *orbit = default();
        }
    }
    let settings = if *mode == 0 { hood_lens() } else { default() };
    lens.fov = settings.fov;
    lens.near = settings.near;
    if *mode == 0 {
        // Keep the driver on board. Pan the head and zoom the lens.
        orbit.elevation = orbit.elevation.clamp(-1.54, 1.44);
        orbit.zoom = orbit
            .zoom
            .clamp((0.32 / lens.fov).ln(), (1.85 / lens.fov).ln());
        lens.fov *= orbit.zoom.exp();
        *view = pose.mul_transform(Transform::from_xyz(0., 0.122, -0.056).with_rotation(
            Quat::from_euler(
                EulerRot::YXZ,
                orbit.yaw,
                -6_f32.to_radians() - orbit.elevation,
                0.,
            ),
        ));
        return;
    }
    let p = pose.translation;
    let (target, base) = match *mode {
        3 => {
            orbit.yaw += time.delta_secs()
                * (keys.pressed(KeyCode::ArrowRight) as i8 - keys.pressed(KeyCode::ArrowLeft) as i8)
                    as f32
                * 2.;
            (
                p + Vec3::Y * 0.024,
                pose.rotation * Vec3::new(0.54, 0.28, 0.40),
            )
        }
        2 => (p, Vec3::Y * 9.),
        _ => {
            let forward = (pose.rotation * Vec3::NEG_Z)
                .with_y(0.)
                .normalize_or(Vec3::NEG_Z);
            let direction = (forward + v.0.with_y(0.) * 0.055).normalize_or(forward);
            // Drop the look-ahead when orbiting so the car stays in frame.
            let lead = forward
                * 0.92
                * orbit.zoom.exp().min(1.)
                * orbit.yaw.cos().max(0.).powi(4)
                * (1. - orbit.elevation.abs() * 2.).max(0.);
            (
                p + lead,
                -direction * 1.65 + Vec3::Y * 0.86 - forward * 0.92,
            )
        }
    };
    let offset = orbit.offset(base);
    let up = if offset.xz().length_squared() < 1e-6 {
        Quat::from_rotation_y(orbit.yaw) * Vec3::NEG_Z
    } else {
        Vec3::Y
    };
    *view = Transform::from_translation(target + offset).looking_at(target, up);
}

type HudPanel<'w, 's> = (
    Single<'w, 's, &'static mut Visibility, With<SimPanel>>,
    Single<'w, 's, &'static mut Node, With<ManualHelp>>,
);

fn telemetry(
    pilot: Option<NonSend<navigation::Pilot>>,
    (aero, grip, clock): (Res<Aerodynamics>, Res<grip::Grip>, Res<Time<Virtual>>),
    keys: Res<ButtonInput<KeyCode>>,
    pads: Query<&Gamepad>,
    car: Single<(&Car, &Position)>,
    (mut panel, mut help): HudPanel,
    mut text: Single<&mut Text, With<SimValues>>,
) {
    if keys.pressed(KeyCode::KeyM) {
        panel.set_if_neq(Visibility::Hidden);
        return;
    }
    panel.set_if_neq(Visibility::Inherited);
    let automatic = pilot.is_some_and(|p| !p.manual);
    let display = if automatic {
        Display::None
    } else {
        Display::Flex
    };
    if help.display != display {
        help.display = display;
    }
    let mode = if automatic {
        "Auto"
    } else if pads.is_empty() {
        "Keyboard"
    } else {
        "Gamepad"
    };
    let (car, position) = *car;
    let surface = grip
        .0
        .filter(|_| (position.0 - track::PAD).xz().abs().max_element() > 25.)
        .map_or_else(|| "Dry asphalt".to_owned(), |seed| format!("#{seed}"));
    let loss = car
        .wheels
        .iter()
        .filter(|w| w.load > 0.)
        .map(|w| w.grip_loss)
        .fold(0_f32, f32::max);
    text.0 = format!(
        "{mode}\n{}\nCycle / map\nDrag / wheel\nRight click\n{:?}\n{:?}\n{surface}\n{:4.1}%\n\nL / P\nR / Backspace",
        if clock.relative_speed() > 1. {
            "▶▶"
        } else {
            "Hold F"
        },
        aero.style,
        car.motor.setting,
        loss * 100.,
    );
}
