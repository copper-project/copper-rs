//! Race instruments drawn around the map on the same camera.
use super::{Feed, Monitor, Plot, WIDTH};
use bevy::prelude::*;
use std::collections::VecDeque;

const MUTED: Color = Color::srgb_u8(166, 173, 200);
const RULE: Color = Color::srgb_u8(49, 50, 68);
const LAVENDER: Color = Color::srgb_u8(203, 166, 247);
const GREEN: Color = Color::srgb_u8(166, 227, 161);
const RED: Color = Color::srgb_u8(243, 139, 168);

pub(super) const HEADER: f32 = 106.;
pub(super) const HEIGHT: f32 = 310.;
const MARGIN: f32 = 22.;
const RACK: f32 = 162.;
const NEUTRAL: f32 = 251.;
const TRAVEL: f32 = 39.;
const GRAPH_LEFT: f32 = 170.;
const GRAPH_BOTTOM: f32 = 176.;

#[derive(Component)]
pub(super) enum Reading {
    Status,
    InstrumentHint,
    Lap,
    Elapsed,
    Last,
    Best,
    Speed,
    Rack,
    Pedal,
}

#[derive(Component)]
pub(super) enum Gauge {
    Rack,
    Power,
    Brake,
}

fn rect(x: f32, y: f32, width: f32, height: f32) -> Node {
    Node {
        position_type: PositionType::Absolute,
        left: px(x),
        top: px(y),
        width: px(width),
        height: px(height),
        ..default()
    }
}

pub(super) fn setup(commands: &mut Commands, camera: Entity, font: Handle<Font>) {
    let label = |x: f32, y, size, text: &str, color| {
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
                left: if x >= 0. { px(x) } else { Val::Auto },
                right: if x < 0. { px(-x) } else { Val::Auto },
                top: px(y),
                ..default()
            },
        )
    };
    let rule = |y| {
        (
            rect(MARGIN, y, WIDTH - 2. * MARGIN, 1.),
            BackgroundColor(RULE),
        )
    };
    commands
        .spawn((UiTargetCamera(camera), rect(0., 0., WIDTH, HEADER)))
        .with_children(|header| {
            header.spawn(label(MARGIN, 12., 19., "Copper Racing", Color::WHITE));
            header.spawn((RateLabel, label(-MARGIN, 15., 16., "— CL/s", LAVENDER)));
            header.spawn(label(MARGIN, 44., 14., "Laguna Seca · 1:10 scale", MUTED));
            header.spawn((Reading::Status, label(-MARGIN, 44., 14., "", GREEN)));
            header.spawn((Reading::InstrumentHint, label(MARGIN, 73., 13., "", MUTED)));
            header.spawn(label(-MARGIN, 73., 13., "Overview (hold X)", MUTED));
            header.spawn(rule(HEADER - 1.));
        });

    // Leave the camera background visible for the speed trace.
    commands
        .spawn((
            UiTargetCamera(camera),
            Node {
                position_type: PositionType::Absolute,
                left: px(0),
                bottom: px(0),
                width: px(WIDTH),
                height: px(HEIGHT),
                ..default()
            },
        ))
        .with_children(|panel| {
            for y in [0., 106., 194.] {
                panel.spawn(rule(y));
            }
            panel.spawn((Reading::Lap, label(MARGIN, 17., 15., "LAP", MUTED)));
            panel.spawn((Reading::Elapsed, label(-MARGIN, 10., 25., "", LAVENDER)));
            for (reading, title, y, color) in [
                (Reading::Last, "LAST", 48., Color::WHITE),
                (Reading::Best, "BEST", 75., GREEN),
            ] {
                panel.spawn(label(MARGIN, y, 13., title, MUTED));
                panel.spawn((reading, label(-MARGIN, y - 2., 16., "", color)));
            }

            panel.spawn(label(MARGIN, 121., 13., "SPEED", MUTED));
            panel.spawn((Reading::Speed, label(MARGIN, 137., 34., "", Color::WHITE)));
            panel.spawn(label(113., 155., 15., "m/s", MUTED));
            panel.spawn((
                rect(GRAPH_LEFT, GRAPH_BOTTOM, WIDTH - MARGIN - GRAPH_LEFT, 1.),
                BackgroundColor(RULE),
            ));

            panel.spawn(label(MARGIN, 211., 13., "STEERING", MUTED));
            panel.spawn((Reading::Rack, label(MARGIN, 231., 17., "", LAVENDER)));
            panel.spawn((rect(MARGIN, 260., RACK, 6.), BackgroundColor(RULE)));
            panel.spawn((
                Gauge::Rack,
                rect(MARGIN, 260., 0., 6.),
                BackgroundColor(LAVENDER),
            ));
            for (offset, name) in [(0., "L"), (RACK / 2., "0"), (RACK, "R")] {
                let x = MARGIN + offset;
                panel.spawn((rect(x, 256., 1., 14.), BackgroundColor(MUTED)));
                panel.spawn(label(x - 4., 274., 12., name, MUTED));
            }

            let x = 224.;
            panel.spawn((
                rect(x, NEUTRAL - TRAVEL, 16., TRAVEL * 2.),
                BackgroundColor(RULE),
            ));
            for (gauge, color) in [(Gauge::Power, GREEN), (Gauge::Brake, RED)] {
                panel.spawn((gauge, rect(x, NEUTRAL, 16., 0.), BackgroundColor(color)));
            }
            panel.spawn((
                rect(x - 5., NEUTRAL - 1., 26., 2.),
                BackgroundColor(Color::WHITE),
            ));
            panel.spawn(label(258., 228., 13., "PEDAL", MUTED));
            panel.spawn((Reading::Pedal, label(258., 249., 17., "", Color::WHITE)));
        });
}

pub(crate) fn clock(ms: Option<u64>) -> String {
    match ms {
        Some(t) => format!("{:02}:{:02}.{:03}", t / 60000, t / 1000 % 60, t % 1000),
        None => "--:--.---".into(),
    }
}

pub(super) fn update(
    feed: Feed,
    window: Single<&Window, With<Monitor>>,
    mut plot: Gizmos<Plot>,
    mut history: Local<VecDeque<(u64, f32)>>,
    (time, mode): (Res<Time<Virtual>>, super::InstrumentMode),
    mut labels: Query<(&Reading, &mut Text, &mut TextColor)>,
    mut bars: Query<(&Gauge, &mut Node)>,
) {
    let speed = feed.speed();
    let command = feed.command();
    let steer = command.steer.clamp(-1., 1.);
    let pedal = command.pedal.clamp(-1., 1.);
    let timing = feed.timing();
    for (reading, mut text, mut color) in &mut labels {
        text.0 = match reading {
            Reading::InstrumentHint if mode.can_open() => "Instruments (hold I)".into(),
            Reading::InstrumentHint => String::new(),
            Reading::Status if time.relative_speed() > 1. => format!("{} 8×", feed.status()),
            Reading::Status => feed.status().into(),
            Reading::Lap if timing.lap == 0 => "SURVEY".into(),
            Reading::Lap => format!("LAP {:02}", timing.lap),
            Reading::Elapsed => clock(Some(timing.elapsed())),
            Reading::Last => clock(timing.last),
            Reading::Best => clock(timing.best),
            Reading::Speed => format!("{speed:.1}"),
            Reading::Rack => format!(
                "{:+.1}° {:+.0}%",
                (steer * crate::car::STEERING_LOCK.raw()).to_degrees(),
                steer * 100.
            ),
            Reading::Pedal => {
                color.0 = if pedal > 0. {
                    GREEN
                } else if pedal < 0. {
                    RED
                } else {
                    Color::WHITE
                };
                format!("{:+.0}%", pedal * 100.)
            }
        };
    }
    for (gauge, mut bar) in &mut bars {
        gauge.set(&mut bar, steer, pedal);
    }

    // Sample in simulation time so pausing holds the trace and resetting clears it.
    let now = timing.timestamp;
    if history.back().is_some_and(|&(t, _)| now < t) {
        history.clear();
    }
    if history.back().is_none_or(|&(t, _)| now - t >= 100) {
        history.push_back((now, speed));
    }
    const SPAN_MS: u64 = 10_000;
    while history.front().is_some_and(|&(t, _)| now - t > SPAN_MS) {
        history.pop_front();
    }
    let peak = history.iter().map(|&(_, v)| v).fold(1., f32::max);
    let right = WIDTH / 2. - MARGIN;
    let base = -window.height() / 2. + HEIGHT - GRAPH_BOTTOM;
    plot.linestrip_2d(
        history.iter().map(|&(t, v)| {
            let age = (now - t) as f32 / SPAN_MS as f32;
            Vec2::new(
                right - age * (WIDTH - MARGIN - GRAPH_LEFT),
                base + v / peak * 54.,
            )
        }),
        GREEN,
    );
}

impl Gauge {
    fn set(&self, bar: &mut Node, steer: f32, pedal: f32) {
        match self {
            Gauge::Rack => {
                bar.left = px(MARGIN + (1. - steer.max(0.)) * RACK / 2.);
                bar.width = px(steer.abs() * RACK / 2.);
            }
            Gauge::Power => {
                let height = pedal.max(0.) * TRAVEL;
                bar.top = px(NEUTRAL - height);
                bar.height = px(height);
            }
            Gauge::Brake => bar.height = px((-pedal).max(0.) * TRAVEL),
        }
    }
}
#[test]
fn pedal_bars_grow_from_neutral_and_clear_on_reversal() {
    let mut power = rect(24., NEUTRAL, 24., 0.);
    let mut brake = power.clone();
    for (pedal, up, down) in [(1., TRAVEL, 0.), (-1., 0., TRAVEL), (0., 0., 0.)] {
        Gauge::Power.set(&mut power, 0., pedal);
        Gauge::Brake.set(&mut brake, 0., pedal);
        assert_eq!((power.top, power.height), (px(NEUTRAL - up), px(up)));
        assert_eq!((brake.top, brake.height), (px(NEUTRAL), px(down)));
    }
}

#[derive(Component)]
pub(super) struct RateLabel;

#[derive(Default)]
pub(super) struct Rate {
    baseline: Option<(f64, u64)>,
}

impl Rate {
    // Use real elapsed seconds. The virtual clock can run at 8x.
    fn sample(&mut self, now: f64, completed: u64) -> Option<f64> {
        let (start, first) = *self.baseline.get_or_insert((now, completed));
        if completed < first {
            self.baseline = Some((now, completed));
            return Some(0.);
        }
        if now - start < 1. {
            return None;
        }
        self.baseline = Some((now, completed));
        Some((completed - first) as f64 / (now - start))
    }
}

pub(super) fn rate(
    feed: Feed,
    clock: Res<Time<Real>>,
    mut rate: Local<Rate>,
    mut label: Single<&mut Text, With<RateLabel>>,
) {
    if let Some(value) = rate.sample(clock.elapsed_secs_f64(), feed.completed()) {
        label.0 = format!("{value:.0} CL/s");
    }
}

#[test]
fn rate_measures_completed_lists_across_idle_and_reset() {
    let mut rate = Rate::default();
    assert_eq!(rate.sample(0., 100), None);
    assert_eq!(rate.sample(0.5, 220), None);
    assert_eq!(rate.sample(1.2, 400), Some(250.));
    assert_eq!(rate.sample(2.2, 400), Some(0.));
    assert_eq!(rate.sample(2.3, 1), Some(0.));
    assert_eq!(rate.sample(3.3, 501), Some(500.));
}
