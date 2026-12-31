//! One instrument panel and track plot for the local simulator and Copper Twin.
mod instruments;
pub(crate) use instruments::Diagnostics;
mod panel;
mod timing;
#[cfg(target_arch = "wasm32")]
use crate::browser_feed::Feed;
use crate::missions::MissionView;
#[cfg(not(target_arch = "wasm32"))]
type Feed<'w> = NonSend<'w, crate::twin::Receiver>;
use bevy::{
    camera::{Viewport, visibility::RenderLayers},
    prelude::*,
};
#[cfg(feature = "twin")]
pub(crate) use panel::clock;
pub(crate) use timing::Timing;

const WIDTH: f32 = 360.;

#[derive(bevy::ecs::system::SystemParam)]
struct InstrumentMode<'w, 's> {
    cars: Query<'w, 's, (), With<crate::car::Car>>,
    #[cfg(feature = "twin")]
    skidpad: Option<NonSend<'w, crate::skidpad::Run>>,
}

impl InstrumentMode<'_, '_> {
    fn can_open(&self) -> bool {
        #[cfg(feature = "twin")]
        if self.skidpad.is_some() {
            return false;
        }
        !self.cars.is_empty()
    }
}

#[derive(SystemSet, Debug, Hash, PartialEq, Eq, Clone)]
pub(crate) struct DisplaySet;
#[derive(Component)]
struct Monitor;
#[derive(Component)]
struct MapCamera;
#[derive(Component)]
struct PanelCamera;
#[derive(Default, Reflect, GizmoConfigGroup)]
struct Plot;
#[derive(Default, Reflect, GizmoConfigGroup)]
struct Map;

pub(crate) fn viewer(app: &mut App) {
    app.init_gizmo_group::<Plot>()
        .init_gizmo_group::<Map>()
        .add_systems(Startup, setup)
        .add_systems(PostStartup, instruments::setup)
        .add_systems(
            Update,
            (
                resize,
                draw,
                panel::update,
                panel::rate,
                instruments::update,
            )
                .in_set(DisplaySet),
        );
}

fn setup(
    mut commands: Commands,
    window: Single<Entity, With<Window>>,
    font: Res<crate::font::HudFont>,
    mut configs: ResMut<GizmoConfigStore>,
) {
    commands.entity(*window).insert(Monitor);
    let panel_layer = RenderLayers::layer(4);
    let map_layer = RenderLayers::layer(5);
    configs.config_mut::<Plot>().0.render_layers = panel_layer.clone();
    configs.config_mut::<Map>().0.render_layers = map_layer.clone();
    let overlay = |order| Camera {
        order,
        clear_color: ClearColorConfig::None,
        ..default()
    };
    let camera = commands
        .spawn((Camera2d, overlay(1), PanelCamera, panel_layer.clone()))
        .id();
    commands.spawn((
        Sprite::from_color(Color::BLACK, Vec2::splat(8192.)),
        Transform::from_xyz(0., 0., -1.),
        panel_layer,
    ));
    commands.spawn((Camera2d, overlay(2), MapCamera, map_layer));
    panel::setup(&mut commands, camera, font.0.clone());
}

type Cameras<'w, 's> = Query<
    'w,
    's,
    (
        &'static mut Camera,
        Has<PanelCamera>,
        Has<MapCamera>,
        Has<IsDefaultUiCamera>,
    ),
>;

// Separate viewports clip zoomed LiDAR and track geometry at the map edges.
fn resize(window: Single<&Window, With<Monitor>>, mut cameras: Cameras) {
    let size = window.physical_size();
    if size.min_element() < 2 {
        return;
    }
    let px = |value: f32| (value * window.scale_factor()).round() as u32;
    let width = px(WIDTH).min(size.x - 1);
    let left = size.x - width;
    let top = px(panel::HEADER).min(size.y - 1);
    let height = size.y.saturating_sub(top + px(panel::HEIGHT)).max(1);
    for (mut camera, panel, map, scene) in &mut cameras {
        let (physical_position, physical_size) = if panel {
            (UVec2::new(left, 0), UVec2::new(width, size.y))
        } else if map {
            (UVec2::new(left, top), UVec2::new(width, height))
        } else if scene {
            (UVec2::ZERO, UVec2::new(left, size.y))
        } else {
            continue;
        };
        if camera.viewport.as_ref().is_none_or(|v| {
            v.physical_position != physical_position || v.physical_size != physical_size
        }) {
            camera.viewport = Some(Viewport {
                physical_position,
                physical_size,
                ..default()
            });
        }
    }
}

pub(crate) fn project_scan(
    points: &mut Vec<Vec3>,
    scan: &cu_hokuyo::Scan,
    position: Vec3,
    rotation: Quat,
) {
    points.clear();
    for (i, d) in scan.ranges_mm.iter().copied().enumerate() {
        if d < 60 {
            continue;
        }
        let ray = Quat::from_rotation_y(cu_hokuyo::bearing(i)) * Vec3::NEG_Z;
        points.push(position + rotation * (crate::lidar::LASER_OFFSET + ray * d as f32 * 0.001));
    }
}
const LIDAR: Color = Color::srgb_u8(255, 56, 56);
const LAVENDER: Color = Color::srgb_u8(203, 166, 247);
pub(crate) const REFERENCE: Color = Color::srgb_u8(137, 180, 250);
const SURVEY_TRACE: Color = Color::srgb_u8(140, 151, 165);
const PAIRS: Color = Color::srgb_u8(111, 144, 188);
const RACING_LINE: Color = Color::srgb_u8(245, 194, 231);
#[cfg(not(feature = "pursuit"))]
const PLAN: Color = Color::srgb_u8(166, 227, 161);

fn prediction_view(car: Vec3, path: impl IntoIterator<Item = Vec3>, size: Vec2) -> (Vec3, f32) {
    let mut min = car.xz();
    let mut max = min;
    for point in path {
        min = min.min(point.xz());
        max = max.max(point.xz());
    }
    // Leave two meters around the path and keep a stable local view at low speed.
    let span = (max - min + Vec2::splat(4.)).max(Vec2::splat(12.));
    let available = (size - Vec2::new(32., 96.)).max(Vec2::ONE);
    let center = (min + max) * 0.5;
    (
        Vec3::new(center.x, 0., center.y),
        (available / span).min_element(),
    )
}

const CURRENT: Color = Color::WHITE;
const ARROW_LENGTH: f32 = 32.;

fn map_heading(rotation: Quat) -> Vec2 {
    // The nose can point away from the path tangent during sideslip.
    let nose = rotation * Vec3::NEG_Z;
    Vec2::new(nose.x, -nose.z).normalize_or_zero()
}

fn heading_arrow(g: &mut Gizmos<Map>, position: Vec2, rotation: Quat, color: Color) {
    let forward = map_heading(rotation);
    let tip = position + forward * ARROW_LENGTH;
    let base = tip - forward * 5.;
    let wing = forward.perp() * 2.5;
    // Keep the same outline and foreground order for both heading layers.
    let mut stroke = |offset: Vec2, ink| {
        g.linestrip_2d([position + offset, tip + offset], ink);
        g.linestrip_2d(
            [base + wing + offset, tip + offset, base - wing + offset],
            ink,
        );
    };
    for offset in [Vec2::X, Vec2::NEG_X, Vec2::Y, Vec2::NEG_Y] {
        stroke(offset * 1.5, Color::BLACK);
    }
    stroke(Vec2::ZERO, color);
}

fn draw(
    mut g: Gizmos<Map>,
    #[cfg(not(feature = "pursuit"))] mut prediction: Local<crate::optimizer::Prediction>,
    keys: Res<ButtonInput<KeyCode>>,
    camera: Single<&Camera, With<MapCamera>>,
    feed: Feed,
) {
    let mission = feed.mission();
    let (Some(m), Some(size)) = (mission, camera.logical_viewport_size()) else {
        return;
    };
    let zoom = !keys.pressed(KeyCode::KeyX);
    #[cfg(not(feature = "pursuit"))]
    let path = {
        m.predict_into(&mut prediction);
        &prediction.poses
    };
    let (focus, scale) = if zoom {
        #[cfg(not(feature = "pursuit"))]
        let positions = path.iter().map(|pose| pose.position);
        #[cfg(feature = "pursuit")]
        let positions = [];
        prediction_view(m.position, positions, size)
    } else {
        (Vec3::new(-43., 0., -6.), (size.x / 105.).min(size.y / 115.))
    };
    let map = |p: Vec3| Vec2::new(p.x - focus.x, focus.z - p.z) * scale;
    let muted = Color::srgb_u8(42, 42, 58);
    let grid = (size / 40.).as_ivec2();
    for i in -grid.x..=grid.x {
        for j in -grid.y..=grid.y {
            let dot = Vec2::new(i as f32, j as f32) * 20.;
            g.line_2d(dot, dot + Vec2::Y, muted);
        }
    }
    g.circle_2d(map(Vec3::ZERO), 6., REFERENCE);
    g.linestrip_2d(
        m.trace.iter().map(|sample| map(sample.center)),
        SURVEY_TRACE,
    );
    g.lineloop_2d(m.road.iter().map(|s| map(s.center)), REFERENCE);
    for side in 0..2 {
        g.lineloop_2d(
            m.road.iter().map(|s| map(s.wall(side))),
            Color::srgb_u8(88, 91, 112),
        );
    }
    g.lineloop_2d(m.racing_line.iter().copied().map(map), RACING_LINE);
    for &(p, q) in m.matches {
        g.line_2d(map(p), map(q), PAIRS);
    }
    for &p in feed.points().iter().step_by(if zoom { 1 } else { 3 }) {
        g.line_2d(map(p), map(p) + Vec2::Y * 2., LIDAR);
    }
    #[cfg(not(feature = "pursuit"))]
    if let Some(end) = path.last() {
        g.linestrip_2d(path.iter().map(|pose| map(pose.position)), PLAN);
        g.circle_2d(map(end.position), 3., PLAN);
        if zoom {
            // Sample every tenth control interval (about 200 ms). Keep
            // the glyphs a fixed size even as the forecast changes scale.
            let mut previous = map(m.position);
            for pose in path.iter().skip(10).step_by(10) {
                let center = map(pose.position);
                if center.distance_squared(previous) < (ARROW_LENGTH + 6.).powi(2) {
                    continue;
                }
                heading_arrow(&mut g, center, pose.rotation, PLAN);
                previous = center;
            }
        }
    }
    let car = map(m.position);
    for radius in [3.5, 6.5] {
        g.circle_2d(car, radius, Color::BLACK);
    }
    g.circle_2d(car, 5., CURRENT);
    heading_arrow(&mut g, car, m.rotation, CURRENT);
}

#[test]
fn zoom_frames_the_whole_bend_and_car() {
    let car = Vec3::new(3., 0., 8.);
    let path = [Vec3::new(-17., 0., -4.), Vec3::new(2., 0., -16.)];
    for size in [Vec2::new(900., 500.), Vec2::new(500., 900.)] {
        let (focus, scale) = prediction_view(car, path, size);
        assert_eq!(focus.xz(), Vec2::new(-7., -4.));
        for p in [car, path[0], path[1]] {
            let margin = size * 0.5 - (p - focus).xz().abs() * scale;
            assert!(margin.x >= 16. && margin.y >= 48.);
        }
        let (local, local_scale) = prediction_view(car, [], size);
        assert_eq!(local.xz(), car.xz());
        assert!(local_scale.is_finite() && local_scale > scale);
    }
}

#[test]
fn heading_uses_the_predicted_nose_and_ignores_pitch() {
    assert_eq!(map_heading(Quat::IDENTITY), Vec2::Y);
    let turn = Quat::from_rotation_y(std::f32::consts::FRAC_PI_2);
    let slope = Quat::from_rotation_x(0.3);
    assert!(map_heading(turn * slope).distance(Vec2::NEG_X) < 1e-5);
}

#[test]
fn lidar_uses_the_sensor_offset_and_discards_invalid_returns() {
    let mut scan = cu_hokuyo::Scan {
        ranges_mm: vec![59; cu_hokuyo::BEAMS],
    };
    scan.ranges_mm[540] = 1000;
    let mut points = vec![Vec3::ZERO];
    let pose = Vec3::new(4., 0., 2.);
    let rotation = Quat::from_rotation_y(std::f32::consts::FRAC_PI_2);
    project_scan(&mut points, &scan, pose, rotation);
    assert_eq!(points.len(), 1);
    assert!(
        points[0].distance(pose + rotation * (crate::lidar::LASER_OFFSET + Vec3::NEG_Z)) < 1e-5
    );
}
