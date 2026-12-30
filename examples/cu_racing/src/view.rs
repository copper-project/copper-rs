//! Simulator camera, lighting and driving display.
use crate::car::{Aerodynamics, Car};
use crate::{HudFont, grip, navigation, track};
use avian3d::prelude::Position;
use bevy::prelude::*;

pub(crate) fn simulator_view(app: &mut App) {
    app.add_plugins(crate::camera::driving_view)
        .add_systems(Startup, setup)
        .add_systems(Update, telemetry);
}

#[derive(Component)]
struct SimPanel;
#[derive(Component)]
struct SimValues;
#[derive(Component)]
struct ManualHelp;

fn setup(mut commands: Commands, hud_font: Res<HudFont>) {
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
