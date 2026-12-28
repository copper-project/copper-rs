//! Session and lap timing from replayed VESC timestamps and estimated pose.
use super::{LAVENDER, Mission, REFERENCE, Receiver, instruments};
use bevy::prelude::*;

pub(super) const HEIGHT: f32 = 60.;

#[derive(Default)]
pub(crate) struct Timing {
    start: Option<u64>,
    elapsed: u64,
    lap: u32,
    lap_start: u64,
    pub(crate) last: Option<u64>,
    best: Option<u64>,
    previous_z: f32,
    crossing_distance: f32,
}

impl Timing {
    pub(super) fn sample(&mut self, now: u64, m: &Mission) {
        if m.stopped {
            return;
        }
        let previous = self.elapsed;
        self.elapsed = now - *self.start.get_or_insert(now);
        if m.road.is_empty() {
            return;
        }
        if self.lap == 0 {
            self.lap = 1;
            self.lap_start = self.elapsed;
        } else if self.previous_z > 0.
            && m.position.z <= 0.
            && m.position.x.abs() < 1.2
            && (m.rotation * Vec3::NEG_Z).z < -0.9
            // Require most of a surveyed lap before accepting another crossing.
            && m.distance - self.crossing_distance > 0.8 * m.road.len() as f32 * crate::mapping::STATION_SPACING
        {
            let fraction = self.previous_z / (self.previous_z - m.position.z);
            let crossing = previous + ((self.elapsed - previous) as f32 * fraction).round() as u64;
            let duration = crossing - self.lap_start;
            self.last = Some(duration);
            self.best = Some(self.best.unwrap_or(duration).min(duration));
            self.lap_start = crossing;
            self.crossing_distance = m.distance;
            self.lap += 1;
        }
        self.previous_z = m.position.z;
    }
}

fn time(ms: Option<u64>) -> String {
    match ms {
        Some(t) => format!("{:02}:{:02}.{:03}", t / 60000, t / 1000 % 60, t % 1000),
        None => "--:--.---".into(),
    }
}

#[derive(Component)]
pub(super) enum Clock {
    Session,
    Lap,
    Last,
    Best,
}

pub(super) fn setup(commands: &mut Commands, camera: Entity, font: Handle<Font>) {
    commands
        .spawn((
            UiTargetCamera(camera),
            Node {
                position_type: PositionType::Absolute,
                left: px(0),
                right: px(instruments::WIDTH),
                top: px(0),
                height: px(HEIGHT),
                align_items: AlignItems::Center,
                justify_content: JustifyContent::SpaceAround,
                border: UiRect::bottom(px(1)),
                ..default()
            },
            BackgroundColor(Color::BLACK),
            BorderColor::all(Color::srgb_u8(49, 50, 68)),
        ))
        .with_children(|row| {
            for (clock, color) in [
                (Clock::Session, REFERENCE),
                (Clock::Lap, Color::WHITE),
                (Clock::Last, Color::srgb_u8(186, 194, 222)),
                (Clock::Best, LAVENDER),
            ] {
                row.spawn((
                    clock,
                    Text::default(),
                    TextColor(color),
                    TextFont {
                        font: font.clone().into(),
                        font_size: FontSize::Px(17.),
                        ..default()
                    },
                ));
            }
        });
}

pub(super) fn update(receiver: NonSend<Receiver>, mut clocks: Query<(&Clock, &mut Text)>) {
    let t = &receiver.timing;
    for (clock, mut label) in &mut clocks {
        label.0 = match clock {
            Clock::Session => format!("SESSION\n{}", time(t.start.map(|_| t.elapsed))),
            Clock::Lap if t.lap == 0 => "SURVEY\n--:--.---".into(),
            Clock::Lap => format!("LAP {:02}\n{}", t.lap, time(Some(t.elapsed - t.lap_start))),
            Clock::Last => format!("LAST\n{}", time(t.last)),
            Clock::Best => format!("BEST\n{}", time(t.best)),
        };
    }
}

#[test]
fn survey_is_excluded_and_grid_jitter_does_not_count() {
    let mut t = Timing::default();
    let mut m = Mission::default();
    t.sample(4000, &m);
    m.road = vec![
        crate::track::Section {
            center: Vec3::ZERO,
            right: Vec3::X
        };
        100
    ];
    t.sample(64000, &m);
    assert_eq!(t.lap, 1);
    assert_eq!(t.last, None);
    for (now, distance) in [(70000, 10.), (70012, 10.1), (76300, 20.)] {
        m.position.z = 0.01;
        m.distance = distance;
        t.sample(now - 2, &m);
        m.position.z = -0.01;
        t.sample(now + 2, &m);
    }
    assert_eq!(t.lap, 3);
    assert_eq!(t.best, Some(6000));
    assert_eq!(t.last, Some(6300));
    assert_eq!(time(Some(t.elapsed)), "01:12.302");
}
