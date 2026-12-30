//! Mouse and keyboard controls share the simulator's input bindings.
use crate::font::HudFont;
use bevy::{prelude::*, ui::RelativeCursorPosition};

#[derive(Component)]
struct Shortcut(KeyCode);
#[derive(Component)]
struct PauseLabel;

#[derive(SystemSet, Debug, Hash, PartialEq, Eq, Clone)]
pub(crate) struct Controls;

pub(crate) fn plugin(app: &mut App) {
    app.add_systems(Startup, setup).add_systems(
        PreUpdate,
        (buttons, pause)
            .chain()
            .after(bevy::ui::UiSystems::Focus)
            .in_set(Controls),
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
                (KeyCode::Space, "Pause (Space)"),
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
                    let mut text = button.spawn((
                        Text::new(label),
                        TextFont {
                            font: font.0.clone().into(),
                            font_size: FontSize::Px(14.),
                            ..default()
                        },
                        TextColor(Color::WHITE),
                    ));
                    if key == KeyCode::Space {
                        text.insert(PauseLabel);
                    }
                });
            }
        });
}
pub(crate) const IDLE: Color = Color::srgba(0.04, 0.05, 0.09, 0.94);
fn buttons(
    mut keys: ResMut<ButtonInput<KeyCode>>,
    mouse: Res<ButtonInput<MouseButton>>,
    touches: Res<Touches>,
    mut buttons: Query<(&RelativeCursorPosition, &Shortcut, &mut BackgroundColor)>,
) {
    for (cursor, key, mut color) in &mut buttons {
        if !cursor.cursor_over() {
            color.0 = IDLE;
            continue;
        }
        color.0 = Color::srgb_u8(59, 56, 84);
        if mouse.just_pressed(MouseButton::Left) || touches.any_just_pressed() {
            keys.press(key.0);
            keys.release(key.0);
        }
    }
}
fn pause(
    keys: Res<ButtonInput<KeyCode>>,
    mut time: ResMut<Time<Virtual>>,
    mut label: Single<&mut Text, With<PauseLabel>>,
) {
    if keys.just_pressed(KeyCode::KeyR) || keys.just_pressed(KeyCode::Space) && time.is_paused() {
        time.unpause();
        label.0 = "Pause (Space)".into();
    } else if keys.just_pressed(KeyCode::Space) {
        time.pause();
        label.0 = "Resume (Space)".into();
    }
}
