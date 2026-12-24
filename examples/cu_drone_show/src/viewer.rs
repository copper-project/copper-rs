//! Orbit the swarm or follow one airframe across formation changes.
use super::{Drone, formation::Cue};
use bevy::{
    input::mouse::{AccumulatedMouseMotion, AccumulatedMouseScroll, MouseScrollPixelsPerLine},
    prelude::*,
};

type LiveDrone = (With<Drone>, Without<super::scene::Falling>);

pub const FOV: f32 = 0.75;

#[derive(Resource, Default)]
pub struct Orbit {
    yaw: f32,
    pitch: f32,
    focus: Option<Entity>,
    zoom: f32,
    current: f32,
}

pub fn navigate(
    buttons: Res<ButtonInput<MouseButton>>,
    motion: Res<AccumulatedMouseMotion>,
    (scroll, conversion): (Res<AccumulatedMouseScroll>, Res<MouseScrollPixelsPerLine>),
    #[cfg(not(target_arch = "wasm32"))] window: Single<&Window>,
    #[cfg(target_arch = "wasm32")] panel: Res<crate::Panel>,
    camera: Single<(&Camera, &GlobalTransform), With<Camera3d>>,
    drones: Query<(Entity, &GlobalTransform), LiveDrone>,
    mut orbit: ResMut<Orbit>,
) {
    #[cfg(target_arch = "wasm32")]
    if panel.cursor.is_none() {
        return;
    }
    if buttons.pressed(MouseButton::Left) {
        orbit.yaw -= motion.delta.x * 0.005;
        orbit.pitch = (orbit.pitch - motion.delta.y * 0.005).clamp(-1.54, 1.54);
    }
    let wheel = scroll.to_lines(&conversion).delta.y;
    let inspect = buttons.just_pressed(MouseButton::Right);
    #[cfg(not(target_arch = "wasm32"))]
    let cursor = window.cursor_position();
    #[cfg(target_arch = "wasm32")]
    let cursor = panel.cursor;
    if (inspect || (wheel > 0. && orbit.zoom == 0.))
        && let Some(cursor) = cursor
    {
        let (camera, pose) = *camera;
        orbit.focus = drones
            .iter()
            .filter_map(|(entity, drone)| {
                let pixel = camera.world_to_viewport(pose, drone.translation()).ok()?;
                Some((entity, pixel.distance_squared(cursor)))
            })
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .map(|(entity, _)| entity);
    }
    orbit.zoom = if inspect {
        0.88
    } else {
        (orbit.zoom + wheel * 0.045).clamp(0., 1.)
    };
}

pub fn frame(
    time: Res<Time>,
    #[cfg(not(target_arch = "wasm32"))] window: Single<&Window>,
    #[cfg(target_arch = "wasm32")] panel: Res<crate::Panel>,
    mut orbit: ResMut<Orbit>,
    drones: Query<&Transform, LiveDrone>,
    mut camera: Single<&mut Transform, (With<Camera3d>, Without<Drone>)>,
) {
    if orbit.focus.is_some_and(|id| !drones.contains(id)) {
        orbit.focus = None;
        orbit.zoom = 0.;
    }
    #[cfg(target_arch = "wasm32")]
    let aspect = panel.aspect;
    #[cfg(not(target_arch = "wasm32"))]
    let aspect = (window.width() / window.height().max(1.)).max(0.1);
    orbit.current += (orbit.zoom - orbit.current) * (1. - (-12. * time.delta_secs()).exp());
    // Look down at the pads and ease back to the audience view during ascent.
    let low = drones.iter().map(|d| d.translation.y).fold(0_f32, f32::min);
    let ground = ((-low - 13.) / (-crate::formation::PAD_Y - 13.)).clamp(0., 1.);
    let pitch = (orbit.pitch + (0.025 - 0.45 * ground) * (1. - orbit.current)
        - 0.4 * orbit.current)
        .clamp(-1.54, 1.54);
    camera.rotation = Quat::from_euler(EulerRot::YXZ, orbit.yaw, pitch, 0.);
    let mut overview = fit(camera.rotation, aspect);
    let center = Vec3::Y * (-8. * ground);
    overview += center.length() * 0.6;
    let distance = overview * (0.48 / overview).powf(orbit.current);
    // Finish centering before reaching the fleet, then follow the drone exactly.
    let weight = (orbit.current / 0.48).clamp(0., 1.);
    let target = orbit
        .focus
        .and_then(|e| drones.get(e).ok())
        .map_or(center, |d| center.lerp(d.translation, weight));
    camera.translation = target + camera.rotation * Vec3::Z * distance;
}

// Frame all cues together so neither a cue switch nor moving lights shift the view.
fn fit(rotation: Quat, aspect: f32) -> f32 {
    let slope = (FOV * 0.5).tan() * 0.85;
    let mut distance = 0_f32;
    for axis in [Vec3::X / (aspect * slope), Vec3::Y / slope] {
        for normal in [Vec3::Z + axis, Vec3::Z - axis] {
            for cue in [Cue::Cheetah, Cue::Helix, Cue::Sphere, Cue::Cube] {
                distance = distance.max(cue.extent(rotation * normal));
            }
        }
    }
    distance
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn one_overview_keeps_all_formations_in_frame() {
        for aspect in [0.55, 1., 1.6, 2.4] {
            for rotation in [Quat::IDENTITY, Quat::from_euler(EulerRot::YXZ, 1., 0.6, 0.)] {
                let distance = fit(rotation, aspect);
                for cue in [Cue::Cheetah, Cue::Helix, Cue::Sphere, Cue::Cube] {
                    for id in 0..crate::formation::COUNT {
                        for tick in
                            (0..crate::formation::PERIOD).step_by(crate::flight::HZ as usize)
                        {
                            let p = rotation.inverse() * cue.position(id, tick);
                            let height = (distance - p.z) * (FOV * 0.5).tan();
                            assert!(p.y.abs() < height && p.x.abs() < height * aspect);
                        }
                    }
                }
            }
        }
    }
}
