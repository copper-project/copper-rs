//! Live formation status and Bevy controls.
use super::{COUNT, Cue, Show, hologram::Mode, wind::Level};
use bevy::prelude::*;

#[derive(Component)]
pub struct HelpValues;

#[cfg(not(target_arch = "wasm32"))]
pub fn setup(mut commands: Commands) {
    commands.spawn(panel());
}

pub fn panel() -> impl Bundle {
    let font = TextFont {
        font_size: FontSize::Px(12.),
        ..default()
    };
    (
        Name::new("sim-help"),
        Node {
            position_type: PositionType::Absolute,
            min_width: px(260),
            bottom: px(5),
            right: px(5),
            padding: UiRect::axes(px(15), px(10)),
            column_gap: px(10),
            border: UiRect::all(px(2)),
            border_radius: BorderRadius::all(px(10)),
            ..default()
        },
        BackgroundColor(Color::srgba(0.03, 0.05, 0.09, 0.94)),
        BorderColor::all(Color::srgba(0.58, 0.74, 0.96, 0.95)),
        children![
            (
                Node {
                    width: px(76),
                    ..default()
                },
                Text::new(
                    "Cue\nFlight\nLeader\nVotes\nSound\nGusts\nHologram\nOrbit\nZoom\nFollow\nReset view"
                ),
                font.clone(),
                TextLayout::no_wrap(),
                TextColor(Color::srgb(0.78, 0.86, 0.96)),
            ),
            (
                HelpValues,
                Text::default(),
                TextLayout::no_wrap(),
                font,
                TextColor(Color::WHITE)
            ),
        ],
    )
}

type DisplayState = (Cue, bool, bool, Level, usize, usize, bool, Mode);

pub fn update(
    show: Res<Show>,
    mode: Res<Mode>,
    mut previous: Local<Option<DisplayState>>,
    mut values: Single<&mut Text, With<HelpValues>>,
) {
    // The show clock advances every tick. Only rebuild text on a control change.
    let state = Some((
        show.cue,
        show.muted,
        show.healed(),
        show.wind.level,
        show.live,
        show.matching,
        show.conflict,
        *mode,
    ));
    if *previous == state {
        return;
    }
    *previous = state;
    let cue = match show.cue {
        Cue::Parked => "Parked",
        Cue::Cube => "Cube",
        Cue::Landing => "Landing",
        Cue::Cheetah => "Cheetah",
        Cue::Helix => "Helix",
        Cue::Sphere => "Sphere",
    };

    let flight = if show.live == 0 {
        "Blackout"
    } else if show.conflict {
        "Conflict"
    } else if show.matching < show.live {
        "Assigning"
    } else if show.cue == Cue::Parked {
        "Disarmed"
    } else if show.healed() {
        "Formed"
    } else {
        "Moving"
    };
    let (leader, votes) = match show.cue {
        Cue::Parked | Cue::Cube => ("Yellow", "Blue / Pink"),
        _ => ("-", "-"),
    };
    let sound = if cfg!(target_arch = "wasm32") {
        "Unavailable"
    } else if show.muted {
        "Muted (M)"
    } else {
        "On (M)"
    };
    values.0 = format!(
        "{cue}\n{flight} {}/{COUNT}\n{leader}\n{votes}\n{sound}\n{:?} (G)\n{} (H)\nLeft drag\nScroll\nRight-click\nR",
        show.live,
        show.wind.level,
        mode.label()
    );
}
