//! Mouse and keyboard controls share the simulator's input bindings.
use crate::font::HudFont;
use bevy::{prelude::*, ui::RelativeCursorPosition};

#[derive(Component)]
pub(crate) struct Shortcut(pub KeyCode);

#[derive(SystemSet, Debug, Hash, PartialEq, Eq, Clone)]
pub(crate) struct Controls;

pub(crate) fn plugin(app: &mut App) {
    app.add_systems(Startup, setup).add_systems(
        PreUpdate,
        buttons.after(bevy::ui::UiSystems::Focus).in_set(Controls),
    );
}

fn setup(mut commands: Commands, font: Res<HudFont>) {
    commands
        .spawn(Node {
            position_type: PositionType::Absolute,
            top: px(14.),
            right: px(16.),
            column_gap: px(6.),
            ..default()
        })
        .with_children(|row| {
            for (key, label) in [
                (KeyCode::KeyF, "Fast forward (hold F)"),
                (KeyCode::KeyC, "Camera (C)"),
                (KeyCode::KeyR, "Reset (R)"),
                #[cfg(not(target_arch = "wasm32"))]
                (KeyCode::KeyH, "Controls (H)"),
            ] {
                row.spawn((
                    RelativeCursorPosition::default(),
                    Shortcut(key),
                    Node {
                        padding: UiRect::axes(px(9.), px(9.)),
                        border_radius: BorderRadius::all(px(6.)),
                        ..default()
                    },
                    BackgroundColor(IDLE),
                ))
                .with_children(|button| {
                    button.spawn((
                        Text::new(label),
                        TextFont {
                            font: font.0.clone().into(),
                            font_size: FontSize::Px(14.),
                            ..default()
                        },
                        TextColor(Color::WHITE),
                    ));
                });
            }
        });
}
pub(crate) const IDLE: Color = Color::srgba(0.04, 0.05, 0.09, 0.94);
pub(crate) fn buttons(
    mut keys: ResMut<ButtonInput<KeyCode>>,
    mouse: Res<ButtonInput<MouseButton>>,
    touches: Res<Touches>,
    mut clock: ResMut<Time<Virtual>>,
    mut buttons: Query<(&RelativeCursorPosition, &Shortcut, &mut BackgroundColor)>,
) {
    let mut fast = keys.pressed(KeyCode::KeyF);
    let pressed = mouse.just_pressed(MouseButton::Left) || touches.any_just_pressed();
    let held = mouse.pressed(MouseButton::Left) || touches.iter().next().is_some();
    for (cursor, key, mut color) in &mut buttons {
        let over = cursor.cursor_over();
        if key.0 == KeyCode::KeyF {
            fast |= over && held;
        } else if over && pressed {
            keys.press(key.0);
            keys.release(key.0);
        }
        color.0 = if key.0 == KeyCode::KeyF && fast {
            Color::srgb_u8(86, 56, 130)
        } else if over {
            Color::srgb_u8(59, 56, 84)
        } else {
            IDLE
        };
    }
    // Scale elapsed simulation time while preserving the 4 ms physics and sensor tick.
    let speed = if fast { 8. } else { 1. };
    if clock.relative_speed() != speed {
        clock.set_relative_speed(speed);
    }
}
