//! Local Copper Twin. Only encoded sensor CopperLists cross the channel.
//! Each reset starts a fresh session at list zero, with no late joins.
mod instruments;
mod timing;
use crate::{
    lidar::{Data, Replay, driver_state},
    mapping::Mission,
};
use bevy::{
    camera::{RenderTarget, visibility::RenderLayers},
    prelude::*,
    window::WindowRef,
};
use cu29::clock::RobotClockMock;
use cu29::logstream::{
    capture::decode_capture,
    decode_record,
    telemetry::{TelemetryPublisher, TelemetryReader, telemetry_channel},
    twin::LiveReplay,
};

pub type Publisher = TelemetryPublisher<Vec<u8>, ()>;
#[derive(Default)]
pub struct Receiver {
    stream: Option<TelemetryReader<Vec<u8>, ()>>,
    replay: Option<(Replay, RobotClockMock)>,

    points: Vec<Vec3>,
    status: &'static str,
    count: u64,
    instruments: instruments::Instruments,
    pub(crate) timing: timing::Timing,
    pub command: Option<crate::car::Controls>,
}

impl Drop for Receiver {
    fn drop(&mut self) {
        if let Some((mut app, _)) = self.replay.take() {
            let _ = app.stop_twin();
        }
    }
}

impl Receiver {
    pub fn mission(&self) -> Option<&Mission> {
        self.replay.as_ref().map(|(app, _)| driver_state(app).0)
    }
    #[cfg(not(feature = "pursuit"))]
    pub fn prediction(&self) -> Option<&[crate::optimizer::PredictedPose]> {
        self.stream.as_ref()?;
        let driver = &self.replay.as_ref()?.0.tasks().1;
        driver
            .prediction
            .as_deref()
            .filter(|p| !driver.mission.stopped && !p.is_empty())
    }

    pub fn connect(&mut self) -> Publisher {
        let (tx, rx) = telemetry_channel(256.try_into().unwrap(), ());
        *self = Self::default();
        self.stream = Some(rx);
        self.replay = Some(Replay::build_twin().expect("build Copper Twin"));
        #[cfg(not(feature = "pursuit"))]
        {
            let (app, _) = self.replay.as_mut().unwrap();
            app.copper_runtime_mut().tasks.1.prediction = Some(Vec::new());
        }
        tx
    }

    pub fn update(&mut self) {
        let (Some(rx), Some((app, clock))) = (&mut self.stream, &mut self.replay) else {
            return;
        };
        while let Some(entry) = rx.try_read() {
            if entry.missed != 0 {
                self.status = "Telemetry gap — reset to restart";
                self.stream = None;
                return;
            }
            let record = decode_record(entry.frame).expect("local capture record");
            let (capture, _) = decode_capture::<Data>(record.payload).expect("sensor capture");
            let mut list = capture.copperlist;
            #[cfg(test)]
            assert!(list.msgs.get_driver_output().payload().is_none());
            let replayed = app.replay_capture(clock, &mut list, None);
            if list.id != self.count || replayed.is_err() {
                eprintln!(
                    "Twin list {} expected {}: {replayed:?}",
                    list.id, self.count
                );
                self.status = "Twin diverged — reset to restart";
                self.stream = None;
                return;
            }
            self.command = list
                .msgs
                .get_driver_output()
                .payload()
                .copied()
                .map(Into::into);
            self.instruments.sample(
                self.command,
                list.msgs.get_vesc_rx_feedback().payload().copied(),
            );
            self.count += 1;
            let (state, status) = driver_state(app);
            self.status = status;
            if let cu29::prelude::Tov::Time(time) = list.msgs.get_vesc_rx_feedback().tov {
                self.timing.sample(time.as_millis(), state);
            }
            if let Some(scan) = list.msgs.get_laser_output().payload() {
                self.points.clear();
                for (i, d) in scan.ranges_mm.iter().copied().enumerate() {
                    if d < 60 {
                        continue;
                    }
                    let ray = Quat::from_rotation_y(cu_hokuyo::bearing(i)) * Vec3::NEG_Z;
                    self.points.push(
                        state.position
                            + state.rotation
                                * (Vec3::new(0., 0.13, -0.12) + ray * d as f32 * 0.001),
                    );
                }
            }
        }
    }
}

#[derive(Default, Reflect, GizmoConfigGroup)]
struct Plot;
#[derive(Component)]
struct Monitor;

pub fn viewer(app: &mut App) {
    app.init_gizmo_group::<Plot>()
        .insert_non_send(Receiver::default())
        .add_systems(Startup, setup)
        .add_systems(
            Update,
            (draw, (instruments::update, timing::update)).chain(),
        );
}

fn setup(
    mut commands: Commands,
    mut configs: ResMut<GizmoConfigStore>,
    hud_font: Res<crate::HudFont>,
) {
    let window = commands
        .spawn((
            Window {
                title: "Copper Twin • Waiting for sensors".into(),
                resolution: (1200, 780).into(),
                resize_constraints: bevy::window::WindowResizeConstraints {
                    min_width: 850.,
                    min_height: 724.,
                    ..default()
                },
                focused: false,
                ..default()
            },
            Monitor,
        ))
        .id();
    let layer = RenderLayers::layer(4);
    configs.config_mut::<Plot>().0.render_layers = layer.clone();
    let camera = commands
        .spawn((
            Camera2d,
            Camera {
                clear_color: ClearColorConfig::Custom(Color::BLACK),
                ..default()
            },
            RenderTarget::Window(WindowRef::Entity(window)),
            layer,
        ))
        .id();
    let font = hud_font.0.clone();
    timing::setup(&mut commands, camera, font.clone());
    instruments::setup(&mut commands, camera, font);
    commands
        .spawn((
            UiTargetCamera(camera),
            Node {
                position_type: PositionType::Absolute,
                left: px(18),
                bottom: px(12),
                right: px(instruments::WIDTH + 12.),
                column_gap: px(20),
                flex_wrap: FlexWrap::Wrap,
                ..default()
            },
        ))
        .with_children(|row| {
            for (label, color) in [
                ("LiDAR", LIDAR),
                ("Survey", SURVEY),
                ("Reference", REFERENCE),
                ("ICP pairs", PAIRS),
                #[cfg(not(feature = "pursuit"))]
                ("MPCC  2 s", PLAN),
                #[cfg(feature = "pursuit")]
                ("Pursuit line", PLAN),
                ("Hold X to zoom", Color::WHITE),
            ] {
                row.spawn((
                    Text::new(label),
                    TextColor(color),
                    TextFont {
                        font_size: FontSize::Px(15.),
                        ..default()
                    },
                ));
            }
        });
}

const LIDAR: Color = Color::srgb_u8(255, 56, 56);
const LAVENDER: Color = Color::srgb_u8(203, 166, 247);
const REFERENCE: Color = Color::srgb_u8(137, 180, 250);
const SURVEY: Color = Color::srgb_u8(140, 151, 165);
const PAIRS: Color = Color::srgb_u8(111, 144, 188);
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

fn heading_arrow(g: &mut Gizmos<Plot>, position: Vec2, rotation: Quat, color: Color) {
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
    mut receiver: NonSendMut<Receiver>,
    mut g: Gizmos<Plot>,
    keys: Res<ButtonInput<KeyCode>>,
    mut window: Single<&mut Window, With<Monitor>>,
) {
    if receiver
        .stream
        .as_ref()
        .is_some_and(TelemetryReader::is_closed)
    {
        *receiver = Receiver::default();
        window.title = "Copper Twin • Waiting for sensors".into();
        return;
    }
    receiver.update();
    let Some(m) = receiver.mission() else { return };
    window.title = format!(
        "Copper Twin   /   {}   /   {} lists   /   {} ICP pairs",
        receiver.status,
        receiver.count,
        m.matches.len()
    );
    let zoom = keys.pressed(KeyCode::KeyX);
    #[cfg(not(feature = "pursuit"))]
    let path = receiver.prediction().unwrap_or_default();

    let size = window.size() - Vec2::new(instruments::WIDTH, timing::HEIGHT);
    let origin = Vec2::new(-instruments::WIDTH, -timing::HEIGHT) * 0.5;
    let (focus, scale) = if zoom {
        #[cfg(not(feature = "pursuit"))]
        let positions = path.iter().map(|pose| pose.position);
        #[cfg(feature = "pursuit")]
        let positions = [];
        prediction_view(m.position, positions, size)
    } else {
        (Vec3::new(-43., 0., -6.), (size.x / 105.).min(size.y / 115.))
    };
    let map = |p: Vec3| origin + Vec2::new(p.x - focus.x, focus.z - p.z) * scale;
    let muted = Color::srgb_u8(30, 30, 46);
    let spacing = if zoom { 1. } else { 10. };
    let extent = (size.max_element() / (2. * scale * spacing)).ceil() as i32;
    let extent = extent.min(50);
    for i in -extent..=extent {
        let x = i as f32 * spacing;
        g.line_2d(
            origin + Vec2::new(x, -50.) * scale,
            origin + Vec2::new(x, 50.) * scale,
            muted,
        );
        g.line_2d(
            origin + Vec2::new(-50., x) * scale,
            origin + Vec2::new(50., x) * scale,
            muted,
        );
    }
    g.circle_2d(map(Vec3::ZERO), 6., REFERENCE);
    g.linestrip_2d(m.trace.iter().copied().map(map), SURVEY);
    g.lineloop_2d(m.road.iter().map(|s| map(s.center)), REFERENCE);
    for sign in [-1., 1.] {
        g.lineloop_2d(
            m.road.iter().step_by(4).map(|s| map(s.point(sign * 1.2))),
            Color::srgb_u8(88, 91, 112),
        );
    }
    #[cfg(feature = "pursuit")]
    g.lineloop_2d(m.racing_line.iter().copied().map(map), PLAN);
    for &(p, q) in &m.matches {
        g.line_2d(map(p), map(q), PAIRS);
    }
    for &p in receiver.points.iter().step_by(if zoom { 1 } else { 3 }) {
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
