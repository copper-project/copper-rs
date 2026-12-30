//! Lap timing from replayed VESC timestamps and estimated pose.
use super::MissionView;
use bevy::prelude::*;

#[derive(Default)]
pub(crate) struct Timing {
    pub(crate) timestamp: u64,
    start: Option<u64>,
    pub(super) lap: u32,
    lap_start: u64,
    pub(crate) last: Option<u64>,
    pub(super) best: Option<u64>,
    previous_z: f32,
    crossing_distance: f32,
}

impl Timing {
    pub(super) fn elapsed(&self) -> u64 {
        self.timestamp.saturating_sub(if self.lap == 0 {
            self.start.unwrap_or_default()
        } else {
            self.lap_start
        })
    }

    pub(crate) fn sample(&mut self, now: u64, m: &MissionView) {
        self.start.get_or_insert(now);
        if m.stopped {
            return;
        }
        if m.road.is_empty() {
            self.timestamp = now;
            return;
        }
        if now < self.timestamp {
            return;
        }
        let previous = self.timestamp;
        self.timestamp = now;
        if self.lap == 0 {
            self.lap = 1;
            self.lap_start = now;
        } else if self.previous_z > 0.
            && m.position.z <= 0.
            && m.position.x.abs() < 1.2
            && (m.rotation * Vec3::NEG_Z).z < -0.9
            // Require most of a surveyed lap before accepting another crossing.
            && m.distance - self.crossing_distance > 0.8 * m.road.len() as f32 * crate::mapping::track_builder::STATION_SPACING
        {
            let fraction = self.previous_z / (self.previous_z - m.position.z);
            let crossing = previous + ((now - previous) as f32 * fraction).round() as u64;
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

#[test]
fn survey_is_excluded_and_grid_jitter_does_not_count() {
    let mut t = Timing::default();
    let mut m = MissionView::default();
    t.sample(4000, &m);
    let road = [crate::track::Section::new(Vec3::ZERO, Vec3::X); 100];
    m.road = &road;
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
    assert_eq!(t.elapsed(), 2);
}
