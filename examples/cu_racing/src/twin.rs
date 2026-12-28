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
    pub fn connect(&mut self) -> Publisher {
        let (tx, rx) = telemetry_channel(256.try_into().unwrap(), ());
        *self = Self::default();
        self.stream = Some(rx);
        self.replay = Some(Replay::build_twin().expect("build Copper Twin"));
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
                clear_color: ClearColorConfig::Custom(Color::srgb_u8(9, 18, 30)),
                ..default()
            },
            RenderTarget::Window(WindowRef::Entity(window)),
            layer,
        ))
        .id();
    commands.spawn((
        UiTargetCamera(camera),
        Text::new("GOLD   Scan and survey      /      CYAN   Reference      /      PINK   ICP pairs      /      Hold Z to zoom"),
        TextFont{font_size:FontSize::Px(15.),..default()},
        Node{position_type:PositionType::Absolute,left:px(18),bottom:px(12),..default()},
        Monitor,
    ));
}

fn draw(
    mut receiver: NonSendMut<Receiver>,
    mut g: Gizmos<Plot>,
    keys: Res<ButtonInput<KeyCode>>,
    mut window: Single<&mut Window, With<Monitor>>,
) {
    receiver.update();
    let Some(m) = receiver.mission() else { return };
    window.title = format!(
        "Copper Twin   /   {}   /   {} lists   /   {} ICP pairs",
        receiver.status,
        receiver.count,
        m.matches.len()
    );
    let zoom = keys.pressed(KeyCode::KeyZ);
    let scale = (window.width() / 105.).min(window.height() / 115.) * if zoom { 14. } else { 1. };
    let focus = if zoom {
        m.position
    } else {
        Vec3::new(-43., 0., -6.)
    };
    let map = |p: Vec3| Vec2::new(p.x - focus.x, focus.z - p.z) * scale;
    let cyan = Color::srgb_u8(45, 215, 246);
    let gold = Color::srgb_u8(255, 189, 77);
    let white = Color::WHITE;
    let muted = Color::srgb_u8(30, 49, 65);
    for i in -5..=5 {
        let x = i as f32 * if zoom { 1. } else { 10. };
        g.line_2d(Vec2::new(x, -50.) * scale, Vec2::new(x, 50.) * scale, muted);
        g.line_2d(Vec2::new(-50., x) * scale, Vec2::new(50., x) * scale, muted);
    }
    g.circle_2d(map(Vec3::ZERO), 6., cyan);
    g.linestrip_2d(m.trace.iter().copied().map(map), gold);
    g.lineloop_2d(m.road.iter().map(|s| map(s.center)), cyan);
    for sign in [-1., 1.] {
        g.lineloop_2d(
            m.road.iter().step_by(4).map(|s| map(s.point(sign * 1.2))),
            Color::srgb_u8(68, 104, 128),
        );
    }
    let car = map(m.position);
    g.circle_2d(car, 5., white);
    g.line_2d(car, map(m.position + m.rotation * Vec3::NEG_Z * 2.), white);
    for &p in receiver.points.iter().step_by(if zoom { 1 } else { 3 }) {
        g.line_2d(map(p), map(p) + Vec2::Y * 2., gold);
    }
    for &(p, q) in &m.matches {
        g.line_2d(map(p), map(q), Color::srgb(1., 0.2, 0.4));
    }
}
