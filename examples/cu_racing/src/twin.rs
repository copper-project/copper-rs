//! Local Copper Twin. Only encoded sensor CopperLists cross the channel.
//! Each reset starts a fresh session at list zero, with no late joins.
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
    #[cfg(test)]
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
    pub fn prediction(&self) -> Option<&[Vec3]> {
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
            #[cfg(test)]
            {
                self.command = list
                    .msgs
                    .get_driver_output()
                    .payload()
                    .copied()
                    .map(Into::into);
            }
            self.count += 1;
            let (state, status) = driver_state(app);
            self.status = status;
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
        .add_systems(Update, draw);
}

fn setup(mut commands: Commands, mut configs: ResMut<GizmoConfigStore>) {
    let window = commands
        .spawn((
            Window {
                title: "Copper Twin • Waiting for sensors".into(),
                resolution: (900, 780).into(),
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
    commands
        .spawn((
            UiTargetCamera(camera),
            Node {
                position_type: PositionType::Absolute,
                left: px(18),
                bottom: px(12),
                column_gap: px(20),
                flex_wrap: FlexWrap::Wrap,
                ..default()
            },
        ))
        .with_children(|row| {
            for (label, color) in [
                ("Scan + survey", SCAN),
                ("Reference", REFERENCE),
                ("ICP pairs", PAIRS),
                #[cfg(not(feature = "pursuit"))]
                ("MPCC · 2 s", PLAN),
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

const SCAN: Color = Color::srgb_u8(203, 166, 247);
const REFERENCE: Color = Color::srgb_u8(137, 180, 250);
const PAIRS: Color = Color::srgb_u8(243, 139, 168);
#[cfg(not(feature = "pursuit"))]
const PLAN: Color = Color::srgb_u8(166, 227, 161);

fn draw(
    mut receiver: NonSendMut<Receiver>,
    pilot: Option<NonSend<crate::navigation::Pilot>>,
    mut g: Gizmos<Plot>,
    keys: Res<ButtonInput<KeyCode>>,
    mut window: Single<&mut Window, With<Monitor>>,
) {
    // A reset replaces the pilot before the next sensor stream starts.
    if pilot.as_ref().is_none_or(|pilot| pilot.sensors.is_none()) {
        if receiver.replay.is_some() {
            *receiver = Receiver::default();
            window.title = "Copper Twin • Waiting for sensors".into();
        }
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
    let scale = (window.width() / 105.).min(window.height() / 115.) * if zoom { 14. } else { 1. };
    let focus = if zoom {
        m.position
    } else {
        Vec3::new(-43., 0., -6.)
    };
    let map = |p: Vec3| Vec2::new(p.x - focus.x, focus.z - p.z) * scale;
    let white = Color::WHITE;
    let muted = Color::srgb_u8(30, 30, 46);
    for i in -5..=5 {
        let x = i as f32 * if zoom { 1. } else { 10. };
        g.line_2d(Vec2::new(x, -50.) * scale, Vec2::new(x, 50.) * scale, muted);
        g.line_2d(Vec2::new(-50., x) * scale, Vec2::new(50., x) * scale, muted);
    }
    g.circle_2d(map(Vec3::ZERO), 6., REFERENCE);
    g.linestrip_2d(m.trace.iter().copied().map(map), SCAN);
    g.lineloop_2d(m.road.iter().map(|s| map(s.center)), REFERENCE);
    for sign in [-1., 1.] {
        g.lineloop_2d(
            m.road.iter().step_by(4).map(|s| map(s.point(sign * 1.2))),
            Color::srgb_u8(88, 91, 112),
        );
    }
    #[cfg(not(feature = "pursuit"))]
    if let Some(path) = receiver.prediction() {
        g.linestrip_2d(path.iter().copied().map(map), PLAN);
        g.circle_2d(map(*path.last().unwrap()), 3., PLAN);
    }
    let car = map(m.position);
    g.circle_2d(car, 5., white);
    g.line_2d(car, map(m.position + m.rotation * Vec3::NEG_Z * 2.), white);
    for &p in receiver.points.iter().step_by(if zoom { 1 } else { 3 }) {
        g.line_2d(map(p), map(p) + Vec2::Y * 2., SCAN);
    }
    for &(p, q) in &m.matches {
        g.line_2d(map(p), map(q), PAIRS);
    }
}
