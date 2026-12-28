//! Display only. Pose history never enters the navigation graph.
use crate::{car::Car, laguna::Course};
use bevy::prelude::*;
use std::collections::VecDeque;

#[derive(Default)]
pub struct Lines {
    racing: Vec<Vec3>,
    actual: VecDeque<Vec3>,
    hidden: bool,
}

impl Lines {
    fn project(&mut self, course: &Course) {
        // Each survey station is five road sections apart except for
        // the seven-section closing interval. Interpolate height at the seam.
        let samples = cu_racing_driver::track::racing_curve(5);
        let count = samples.len();
        self.racing.reserve(count);
        for (i, [east, north]) in samples.enumerate() {
            let start = i - i % 5;
            let y0 = course.road[start].center.y;
            let y1 = course.road[(start + 5) % count].center.y;
            let y = y0 + (y1 - y0) * (i % 5) as f32 / 5. + 0.012;
            self.racing.push(Vec3::new(-north, y, -east));
        }
    }

    fn record(&mut self, p: Vec3) {
        // Keep roughly a lap of history. Break the strip on a teleport.
        if let Some(last) = self.actual.back() {
            let distance = last.distance_squared(p);
            if distance < 0.08 * 0.08 {
                return;
            }
            if distance > 1. {
                self.actual.clear();
            }
        }
        if self.actual.len() >= 4600 {
            self.actual.pop_front();
        }
        self.actual.push_back(p);
    }
}

pub fn display(
    mut lines: Local<Lines>,
    course: Res<Course>,
    car: Single<&Transform, With<Car>>,
    keys: Res<ButtonInput<KeyCode>>,
    mut gizmos: Gizmos,
) {
    if keys.just_pressed(KeyCode::KeyL) {
        lines.hidden = !lines.hidden;
    }
    if [
        KeyCode::KeyR,
        KeyCode::Backspace,
        KeyCode::KeyP,
        KeyCode::KeyG,
    ]
    .into_iter()
    .any(|k| keys.just_pressed(k))
    {
        lines.actual.clear();
    }
    lines.record(car.translation);
    if !lines.hidden {
        if lines.racing.is_empty() {
            lines.project(&course);
        }
        gizmos.lineloop(lines.racing.iter().copied(), Color::srgb(0.05, 1., 0.2));
        gizmos.linestrip(lines.actual.iter().copied(), Color::srgb(1., 0.82, 0.));
    }
}

#[test]
fn overlay_matches_grid_and_breaks_at_recovery() {
    let mut lines = Lines::default();
    let course = crate::laguna::course();
    lines.project(&course);
    assert_eq!(lines.racing.len(), 3600);
    for (i, p) in lines.racing.iter().enumerate().step_by(5) {
        let road = course.road[i].center;
        assert!((p.y - road.y - 0.012).abs() < 1e-5);
        assert!(p.xz().distance(road.xz()) < 0.941);
    }
    let seam = lines.racing[3595].y.lerp(lines.racing[0].y, 0.8);
    assert!((lines.racing[3599].y - seam).abs() < 1e-5);
    lines.record(Vec3::ZERO);
    lines.record(Vec3::Z * 0.1);
    assert_eq!(lines.actual.len(), 2);
    lines.record(Vec3::X * 5.);
    assert_eq!(lines.actual.len(), 1);
}
