//! Simulator camera, lighting and driving display.
use crate::car::{Aerodynamics, Car};
use crate::input::DrivingWindow;
use crate::{HudFont, grip, navigation, track};
use avian3d::prelude::{LinearVelocity, Position};
use bevy::input::mouse::{
    AccumulatedMouseMotion, AccumulatedMouseScroll, MouseScrollPixelsPerLine,
};
use bevy::prelude::*;

pub(crate) fn simulator_view(app: &mut App) {
    app.add_systems(Startup, setup)
        .add_systems(Update, (camera, telemetry));
}

#[derive(Component)]
struct SimPanel;
#[derive(Component)]
struct SimValues;
#[derive(Component)]
struct ManualHelp;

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
    let mut panel = commands.spawn((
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
    ));
    panel.with_children(|panel| {
        let row = Node {
            column_gap: px(14),
            ..default()
        };
        let cell = |width, text: &str, color| {
            (
                Node {
                    width: px(width),
                    flex_shrink: 0.,
                    ..default()
                },
                TextLayout::default().with_no_wrap(),
                Text::new(text.to_owned()),
                TextFont {
                    font: hud_font.0.clone().into(),
                    font_size: FontSize::Px(12.),
                    ..default()
                },
                TextColor(color),
            )
        };
        let muted = Color::srgb(0.78, 0.86, 0.96);
        panel.spawn(row.clone()).with_children(|status| {
            let labels = concat!(
                "SIM      Tab\nFast forward\nView     C / M\nOrbit / zoom\nRecenter\n",
                "Body     V\nDiff     D\nSurface  G\nGrip loss\n\nTrail / pad\nReset / rejoin"
            );
            status.spawn(cell(110, labels, muted));
            status.spawn((SimValues, cell(106, "", Color::WHITE)));
        });
        panel.spawn((ManualHelp, row)).with_children(|help| {
            help.spawn(cell(110, "Power / brake\nSteer", muted));
            help.spawn(cell(106, "A / Z\n, / .", Color::WHITE));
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

type CameraMouse<'w, 's> = (
    DrivingWindow<'w, 's>,
    Res<'w, ButtonInput<MouseButton>>,
    Res<'w, AccumulatedMouseMotion>,
    Res<'w, AccumulatedMouseScroll>,
    Res<'w, MouseScrollPixelsPerLine>,
);

fn camera(
    car: Single<(&Transform, &LinearVelocity), With<Car>>,
    view: Single<(&mut Transform, &mut Projection), DrivingView>,
    keys: Res<ButtonInput<KeyCode>>,
    (window, buttons, motion, scroll, conversion): CameraMouse,
    (mut mode, mut orbits): (Local<Option<usize>>, Local<[Orbit; 4]>),
    time: Res<Time<Real>>,
    track: Res<track::Track>,
) {
    let (pose, v) = *car;
    let (mut view, mut projection) = view.into_inner();
    let mode = mode.get_or_insert(1);
    if keys.just_pressed(KeyCode::KeyC) {
        *mode = (*mode + 1) % 4;
    }
    let Projection::Perspective(lens) = &mut *projection else {
        return;
    };
    if keys.pressed(KeyCode::KeyM) {
        let (center, span) = match *track {
            track::Track::Laguna => (Vec3::new(-43., 0., -8.), 54.),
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

#[test]
fn orbit_respects_view_distance_and_height() {
    let chase = Vec3::new(0., 0.86, 2.57);
    let mut orbit = Orbit::default();
    assert!(orbit.offset(chase).distance(chase) < 1e-5);
    assert!(orbit.offset(Vec3::Y * 9.).distance(Vec3::Y * 9.) < 1e-5);
    orbit.yaw = std::f32::consts::FRAC_PI_2;
    orbit.zoom = -1.;
    let side = orbit.offset(chase);
    assert!(side.x > 0. && side.z.abs() < 1e-5 && side.length() < chase.length());
    orbit.zoom = 2.;
    orbit.elevation = -1.5;
    let far = orbit.offset(chase);
    assert!(far.y > 0. && far.length() > chase.length());
}
