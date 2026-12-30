//! Simulator camera, lighting and driving display.
use crate::car::{Aerodynamics, Car};
use crate::{font::HudFont, grip, model, navigation, toolbar, track};
use avian3d::prelude::Position;
use bevy::prelude::*;

pub(crate) fn simulator_view(app: &mut App) {
    app.add_plugins(crate::camera::driving_view)
        .insert_resource(GlobalAmbientLight {
            brightness: 650.,
            ..default()
        })
        .insert_resource(ClearColor(Color::srgb_u8(149, 198, 226)))
        .add_systems(PreStartup, crate::font::load_hud_font)
        .add_systems(Startup, (track::spawn, model::spawn, setup))
        .add_systems(PreUpdate, model::select_body.after(toolbar::Controls))
        .add_systems(Update, (model::animate, telemetry));
}

#[derive(Component)]
struct SimPanel;

fn setup(mut commands: Commands, hud_font: Res<HudFont>) {
    commands.spawn((
        SimPanel,
        Visibility::Hidden,
        Text::default(),
        TextFont {
            font: hud_font.0.clone().into(),
            font_size: FontSize::Px(14.),
            ..default()
        },
        TextLayout::default().with_no_wrap(),
        Node {
            position_type: PositionType::Absolute,
            top: px(62.),
            right: px(16.),
            padding: UiRect::all(px(16.)),
            border_radius: BorderRadius::all(px(6.)),
            ..default()
        },
        BackgroundColor(crate::toolbar::IDLE),
    ));
}

fn telemetry(
    pilot: Option<NonSend<navigation::Pilot>>,
    (aero, grip): (Res<Aerodynamics>, Res<grip::Grip>),
    keys: Res<ButtonInput<KeyCode>>,
    pads: Query<&Gamepad>,
    car: Single<(&Car, &Position)>,
    panel: Single<(&mut Visibility, &mut Text), With<SimPanel>>,
    mut open: Local<bool>,
) {
    let (mut visibility, mut text) = panel.into_inner();
    if keys.just_pressed(KeyCode::KeyH) {
        *open = !*open;
    }
    if !*open || keys.pressed(KeyCode::KeyM) {
        visibility.set_if_neq(Visibility::Hidden);
        return;
    }
    visibility.set_if_neq(Visibility::Inherited);
    let automatic = pilot.is_some_and(|p| !p.manual);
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
    let (driving, differential, surface_label, manual) = if cfg!(target_arch = "wasm32") {
        ("Driving", "Differential", "Surface", "")
    } else {
        (
            "Driving (Tab)",
            "Differential (D)",
            "Surface (G)",
            concat!(
                "\n\nTrail (L)       Skidpad (P)\nRejoin (Backspace)\n",
                "Throttle (A)    Brake (Z)\nLeft (,)        Right (.)"
            ),
        )
    };
    text.0 = format!(
        "{driving:<20}{mode}\n\
         Body (V)            {:?}\n\
         {differential:<20}{:?}\n\
         {surface_label:<20}{surface}\n\
         Grip loss           {:.1}%\n\n\
         Map (hold M)\n\
         Orbit (drag)    Zoom (wheel)\n\
         Recenter (right click){manual}",
        aero.style,
        car.motor.setting,
        loss * 100.,
    );
}
