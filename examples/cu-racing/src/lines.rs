//! Display only. Pose history never enters the navigation graph.
use crate::{car::Car, laguna::Course};
use bevy::prelude::*;
use std::collections::VecDeque;

#[derive(Default)]
pub struct Lines {
    center: Vec<Vec3>,
    racing: Vec<Vec3>,
    actual: VecDeque<Vec3>,
    hidden: bool,
}

impl Lines {
    fn project(&mut self, course: &Course) {
        for (i, (center, _)) in cu_racing_driver::track::stations(true).enumerate() {
            // Each survey point corresponds to every fifth road section.
            // Sections have no bank. Lift the lines clear of the asphalt.
            let y = course.road[i * 5].center.y + 0.012;
            let world = |[east, north]: [f32; 2]| Vec3::new(-north, y, -east);
            self.center.push(world(center));
        }
        // Five samples per interval. The final interval spans seven road sections.
        for (i, [east, north]) in cu_racing_driver::track::racing_curve(5).enumerate() {
            let j = i / 5;
            let y0 = self.center[j].y;
            let y1 = self.center[(j + 1) % self.center.len()].y;
            let y = y0 + (y1 - y0) * (i % 5) as f32 / 5.;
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
    if lines.center.is_empty() {
        lines.project(&course);
    }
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
        gizmos.lineloop(lines.center.iter().copied(), Color::WHITE);
        gizmos.lineloop(lines.racing.iter().copied(), Color::srgb(0.05, 1., 0.2));
        gizmos.linestrip(lines.actual.iter().copied(), Color::srgb(1., 0.82, 0.));
    }
}

#[test]
fn overlay_matches_grid_and_breaks_at_recovery() {
    let mut lines = Lines::default();
    lines.project(&crate::laguna::course());
    assert_eq!(lines.racing.len(), 3600);
    assert!(lines.center[0].xz().length() < 1e-5);
    assert!(
        lines
            .center
            .iter()
            .zip(lines.racing.iter().step_by(5))
            .all(|(c, r)| c.distance(*r) < 0.941)
    );
    lines.record(Vec3::ZERO);
    lines.record(Vec3::Z * 0.1);
    assert_eq!(lines.actual.len(), 2);
    lines.record(Vec3::X * 5.);
    assert_eq!(lines.actual.len(), 1);
}
