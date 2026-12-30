//! The detailed panel is shared by the simulated car and the replay receiver.
mod diagram;
use super::{Feed, LAVENDER, REFERENCE};
use crate::{car, drivetrain::NO_LOAD_SPEED};
use bevy::prelude::*;
use diagram::MovingPart;

pub(super) const WIDTH: f32 = 300.;
const BAR: f32 = WIDTH - 48.;
const RED: Color = Color::srgb_u8(243, 100, 119);
const MUTED: Color = Color::srgb_u8(166, 173, 200);
const TRACK: Color = Color::srgb_u8(49, 50, 68);

pub(crate) struct Diagnostics {
    /// Body velocity in m/s and attitude in world coordinates.
    pub velocity: Vec3,
    pub rotation: Quat,
    /// Rack angle in radians.
    pub steering: f32,
    /// Downforce and wheel loads in N.
    pub downforce: f32,
    pub wheel_load: [f32; 4],
    /// Slip angles in degrees, overspin as a fraction.
    pub lateral: [f32; 4],
    pub overspin: f32,
    pub rpm: f32,
    /// Motor current in A.
    pub current: f32,
    pub events: String,
}

#[derive(Component)]
pub(super) enum Reading {
    Speed,
    Events,
    Road,
    Slip(usize),
    Load(usize),
    Spin,
    Downforce,
    Motor,
    Attitude,
}
#[derive(Component)]
pub(super) struct SpeedBar;

fn rect(x: f32, y: f32, w: f32, h: f32) -> Node {
    Node {
        position_type: PositionType::Absolute,
        left: px(x),
        top: px(y),
        width: px(w),
        height: px(h),
        ..default()
    }
}

#[derive(Component)]
pub(super) struct Details;

pub(super) fn setup(
    mut commands: Commands,
    camera: Single<Entity, With<IsDefaultUiCamera>>,
    font: Res<crate::font::HudFont>,
) {
    let font = &font.0;
    commands
        .spawn((
            Details,
            Visibility::Hidden,
            UiTargetCamera(*camera),
            Node {
                position_type: PositionType::Absolute,
                left: px(0),
                top: px(0),
                bottom: px(0),
                width: px(WIDTH),
                border: UiRect::left(px(1)),
                ..default()
            },
            BackgroundColor(Color::BLACK),
            BorderColor::all(TRACK),
        ))
        .with_children(|panel| {
            let label = |x, y, size, text: &str, color| {
                (
                    Text::new(text.to_owned()),
                    TextFont {
                        font: font.clone().into(),
                        font_size: FontSize::Px(size),
                        ..default()
                    },
                    TextColor(color),
                    Node {
                        position_type: PositionType::Absolute,
                        left: px(x),
                        top: px(y),
                        ..default()
                    },
                )
            };
            panel.spawn(label(24., 12., 13., "SPEED", MUTED));
            panel.spawn((Reading::Road, label(182., 44., 15., "--", MUTED)));
            panel.spawn((Reading::Speed, label(24., 33., 26., "--", REFERENCE)));
            panel.spawn((rect(24., 74., BAR, 10.), BackgroundColor(TRACK)));
            panel.spawn((
                SpeedBar,
                rect(24., 74., 0., 10.),
                BackgroundColor(REFERENCE),
            ));
            for i in 0..=24 {
                let x = 24. + BAR * i as f32 / 24.;
                let major = i % 4 == 0;
                panel.spawn((
                    rect(x, 87., 1., if major { 9. } else { 4. }),
                    BackgroundColor(MUTED),
                ));
                if major {
                    let mark = format!("{:.0}", NO_LOAD_SPEED * i as f32 / 24.);
                    panel.spawn(label(x - mark.len() as f32 * 3.5, 99., 12., &mark, MUTED));
                }
            }

            panel.spawn((Reading::Events, label(24., 130., 13., "", LAVENDER)));
            diagram::plan(panel);
            panel.spawn(label(24., 202., 13., "WHEEL LOAD", REFERENCE));
            panel.spawn(label(191., 202., 13., "SLIP ANGLE", LAVENDER));
            for i in 0..4 {
                let x = if i % 2 == 0 { 17. } else { 218. };
                let y = if i < 2 { 268. } else { 384. };
                panel.spawn((Reading::Load(i), label(x, y - 20., 14., "--", REFERENCE)));
                panel.spawn((Reading::Slip(i), label(x, y + 2., 14., "--", LAVENDER)));
            }
            panel.spawn(label(24., 437., 13., "OVERSPIN", MUTED));
            panel.spawn((Reading::Spin, label(207., 435., 16., "--", Color::WHITE)));
            diagram::profile(panel);
            panel.spawn(label(24., 482., 13., "DOWNFORCE", REFERENCE));
            panel.spawn((Reading::Downforce, label(24., 502., 16., "--", REFERENCE)));
            panel.spawn(label(200., 482., 13., "SHELL", MUTED));
            panel.spawn(label(
                200.,
                502.,
                13.,
                if cfg!(target_arch = "wasm32") {
                    "SIM"
                } else {
                    "ESTIMATE"
                },
                MUTED,
            ));
            panel.spawn(label(24., 613., 12., "PITCH     ROLL      SIDESLIP", MUTED));
            panel.spawn((Reading::Attitude, label(24., 630., 14., "--", Color::WHITE)));
            panel.spawn((Reading::Motor, label(24., 660., 14., "--", REFERENCE)));
            for y in [118., 190., 466.] {
                panel.spawn((rect(24., y, BAR, 1.), BackgroundColor(TRACK)));
            }
        });
}

pub(super) fn update(
    receiver: Feed,
    keys: Res<ButtonInput<KeyCode>>,
    mode: super::InstrumentMode,
    mut details: Single<&mut Visibility, With<Details>>,
    mut labels: Query<(&Reading, &mut Text)>,
    mut bar: Single<&mut Node, With<SpeedBar>>,
    mut parts: Query<(&MovingPart, &mut UiTransform, Option<&mut BackgroundColor>)>,
) {
    if !mode.cars.is_empty() && !(mode.can_open() && keys.pressed(KeyCode::KeyI)) {
        **details = Visibility::Hidden;
        return;
    }
    **details = Visibility::Inherited;
    let speed = receiver.speed();
    bar.width = px(BAR * (speed / NO_LOAD_SPEED).min(1.));
    let Some(data) = receiver.details() else {
        for (part, mut transform, color) in &mut parts {
            *transform = UiTransform::IDENTITY;
            if let MovingPart::Wheel(_) = part
                && let Some(mut color) = color
            {
                color.0 = TRACK;
            }
        }
        for (_, mut label) in &mut labels {
            label.0 = "--".into();
        }
        return;
    };
    let Diagnostics {
        velocity,
        rotation,
        steering,
        downforce,
        wheel_load,
        lateral,
        overspin,
        rpm,
        current,
        events,
    } = data;
    let (_, pitch, roll) = rotation.to_euler(EulerRot::YXZ);
    let beta = if velocity.xz().length() > 0.1 {
        velocity.x.atan2(-velocity.z).to_degrees()
    } else {
        0.
    };
    for (part, mut transform, color) in &mut parts {
        match *part {
            MovingPart::Wheel(i) => {
                let angle =
                    car::wheel_angle(i < 2, car::mount(i), steering, &car::Alignment::default());
                transform.rotation = Rot2::radians(-angle);
                if let Some(mut color) = color {
                    color.0 = TRACK.mix(&REFERENCE, (wheel_load[i] / 18.).clamp(0., 1.));
                }
            }
            MovingPart::Profile => transform.rotation = Rot2::radians(pitch.clamp(-0.12, 0.12)),
            MovingPart::Arrow => {
                let length = 0.48 + 0.52 * (downforce / 1.5).clamp(0., 1.);
                transform.scale.y = length;
                transform.translation = Val2::px(0., 20. * (1. - length));
            }
        }
    }
    for (reading, mut label) in &mut labels {
        label.0 = match *reading {
            Reading::Speed => format!("{speed:.1} m/s"),
            Reading::Road => format!("{:3.0} km/h", speed * 3.6),
            Reading::Events => events.clone(),
            Reading::Load(i) => format!("{:4.1} N", wheel_load[i]),
            Reading::Slip(i) => format!("{:+5.1}°", lateral[i]),
            Reading::Spin => format!("{:+6.1}%", overspin * 100.),
            Reading::Downforce => format!("{downforce:.2} N"),
            Reading::Motor => format!("MOTOR  {rpm:5.0} rpm   {current:+6.1} A"),
            Reading::Attitude => format!(
                "{:+5.1}°   {:+5.1}°   {beta:+5.1}°",
                pitch.to_degrees(),
                roll.to_degrees()
            ),
        };
    }
}
