//! Copper Twin reconstructs the driver from UDP telemetry.
//! Each reset starts a fresh session at list zero, with no late joins.
mod instruments;
mod link;
mod timing;
use crate::missions::{MissionView, RACE, RaceData, Replay, SURVEY, Session, SurveyData};
use bevy::{
    camera::{RenderTarget, visibility::RenderLayers},
    prelude::*,
    window::WindowRef,
};
use cu29::clock::RobotClockMock;
use cu29::curuntime::{RuntimeLifecycleEvent, RuntimeLifecycleRecord};
use cu29::logstream::{
    RecordKind, SessionEvent, SessionEventRef, StreamIdentity,
    capture::{CaptureDataSet, decode_capture},
    twin::LiveReplay,
};
pub use link::{Destination, Publisher};
use std::net::SocketAddr;

#[derive(Default)]
pub struct Receiver {
    link: Option<link::Link>,
    replay: Option<(Replay, RobotClockMock)>,
    identity: Option<StreamIdentity>,
    run: Option<u64>,
    mission_id: Option<u32>,
    started: Option<u64>,
    stopped: Option<u64>,
    events: Vec<(&'static str, u64)>,
    interrupted: bool,
    last_packet: Option<std::time::Instant>,
    next_list: u64,
    points: Vec<Vec3>,
    status: &'static str,
    count: u64,
    instruments: instruments::Instruments,
    pub(crate) timing: timing::Timing,
    pub command: Option<crate::car::Controls>,
}

impl Receiver {
    pub fn bind(addr: SocketAddr) -> Self {
        Self {
            link: Some(link::Link::bind(addr).expect("bind Twin UDP socket")),
            ..Self::default()
        }
    }
    pub fn destination(&self) -> Destination {
        Destination(self.link.as_ref().unwrap().address())
    }
    pub fn mission(&self) -> Option<MissionView<'_>> {
        self.replay.as_ref().map(|(app, _)| app.view().0)
    }
    #[cfg(not(feature = "pursuit"))]
    pub fn prediction(&self) -> Option<&[crate::optimizer::PredictedPose]> {
        crate::missions::prediction(&self.replay.as_ref()?.0)
    }
    pub fn update(&mut self) {
        let Some(mut link) = self.link.take() else {
            return;
        };
        if let Err(error) = link.drain(self) {
            eprintln!("Twin replay interrupted: {error}");
            self.status = "Telemetry gap — reset to restart";
            self.interrupted = true;
        }
        self.link = Some(link);
    }

    fn mission_name(&self) -> &'static str {
        if self.interrupted {
            return "GAP";
        }
        if self.stopped.is_some() {
            return "STOPPED";
        }
        if self.last_packet.is_some_and(|t| t.elapsed().as_secs() >= 2) {
            return "OFFLINE";
        }
        match (self.mission_id, self.started) {
            (Some(SURVEY), Some(_)) => "SURVEY",
            (Some(RACE), Some(_)) => "RACE",
            _ => "WAITING",
        }
    }

    #[cfg(test)]
    pub fn race_lists(&self) -> u64 {
        assert_eq!(self.mission_id, Some(RACE));
        self.next_list
    }

    #[cfg(test)]
    pub fn assert_transition(&self) {
        assert_eq!(self.mission_id, Some(RACE));
        assert_eq!(self.events.len(), 3);
        assert_eq!(self.events[0], ("Survey started", 0));
        assert_eq!(self.events[1].0, "Survey stopped");
        assert_eq!(self.events[2].0, "Race started");
        assert_eq!(self.events[1].1, self.events[2].1);
        assert_eq!(self.next_list, 1);
    }

    fn receive(&mut self, event: SessionEventRef<'_>) -> Result<(), String> {
        if self.interrupted && !matches!(event, SessionEvent::Manifest(_)) {
            return Ok(());
        }
        match event {
            SessionEvent::Manifest(received) => {
                let manifest = received.manifest();
                let index = manifest.context.mission_index;
                let schema = match index {
                    SURVEY => SurveyData::stream_schema(),
                    RACE => RaceData::stream_schema(),
                    _ => return Err("Unknown mission".into()),
                };
                if manifest.application_schema != schema {
                    return Err("Controller schema mismatch".into());
                }
                if index == SURVEY {
                    *self = Self::default();
                    self.run = Some(manifest.context.run_id);
                } else if self.run != Some(manifest.context.run_id) || self.stopped.is_none() {
                    return Err("Missing survey boundary".into());
                }
                self.identity = Some(manifest.identity);
                self.stopped = None;
                self.mission_id = Some(index);
                self.started = None;
                self.next_list = 0;
            }
            SessionEvent::Object { identity, record }
                if Some(identity) == self.identity
                    && record.decoded().kind == RecordKind::Lifecycle =>
            {
                let (record, _): (RuntimeLifecycleRecord, _) = bincode::decode_from_slice(
                    record.decoded().payload,
                    bincode::config::standard(),
                )
                .map_err(|e| e.to_string())?;
                let time = record.timestamp.as_millis();
                match record.event {
                    RuntimeLifecycleEvent::MissionStarted if self.started.is_none() => {
                        let session = if self.mission_id == Some(SURVEY) {
                            Replay::new(record.timestamp).map_err(|e| e.to_string())?
                        } else {
                            let (survey, clock) =
                                self.replay.take().ok_or("Missing survey replay")?;
                            (survey.into_race().map_err(|e| e.to_string())?, clock)
                        };
                        self.replay = Some(session);
                        self.started = Some(time);
                        self.events.push((
                            if self.mission_id == Some(SURVEY) {
                                "Survey started"
                            } else {
                                "Race started"
                            },
                            time,
                        ));
                    }
                    RuntimeLifecycleEvent::MissionStopped { .. } if self.stopped.is_none() => {
                        self.stopped = Some(time);
                        self.events.push((
                            if self.mission_id == Some(SURVEY) {
                                "Survey stopped"
                            } else {
                                "Race stopped"
                            },
                            time,
                        ));
                    }
                    _ => {}
                }
            }
            SessionEvent::ContinuousRecord { identity, record }
                if Some(identity) == self.identity =>
            {
                if self.started.is_none() {
                    return Err("Missing mission start".into());
                }
                let (app, clock) = self.replay.as_mut().ok_or("No replay")?;
                macro_rules! replay {
                    ($driver:ident,$data:ty) => {{
                        let (capture, _) = decode_capture::<$data>(record.decoded().payload)
                            .map_err(|e| e.to_string())?;
                        let mut list = capture.copperlist;
                        if list.id != self.next_list {
                            return Err(format!(
                                "expected list {}, got {}",
                                self.next_list, list.id
                            ));
                        }
                        #[cfg(test)]
                        assert!(list.msgs.get_drive_output().payload().is_none());
                        $driver
                            .replay_capture(clock, &mut list, None)
                            .map_err(|e| e.to_string())?;
                        self.command = list
                            .msgs
                            .get_drive_output()
                            .payload()
                            .copied()
                            .map(crate::control::actuation::controls);
                        self.instruments.sample(
                            self.command,
                            list.msgs.get_vesc_rx_feedback().payload().copied(),
                        );
                        let (state, status) = app.view();
                        self.status = status;
                        if let cu29::prelude::Tov::Time(time) = list.msgs.get_vesc_rx_feedback().tov
                        {
                            self.timing.sample(time.as_millis(), &state);
                        }
                        if let Some(scan) = list.msgs.get_laser_output().payload() {
                            self.points.clear();
                            for (i, d) in scan.ranges_mm.iter().copied().enumerate() {
                                if d < 60 {
                                    continue;
                                }
                                let ray =
                                    Quat::from_rotation_y(cu_hokuyo::bearing(i)) * Vec3::NEG_Z;
                                self.points.push(
                                    state.position
                                        + state.rotation
                                            * (Vec3::new(0., 0.13, -0.12) + ray * d as f32 * 0.001),
                                );
                            }
                        }
                    }};
                }
                match app {
                    Session::Survey(driver, _) => replay!(driver, SurveyData),
                    Session::Race(driver) => replay!(driver, RaceData),
                }
                self.last_packet = Some(std::time::Instant::now());
                self.count += 1;
                self.next_list += 1;
            }
            SessionEvent::Gap { gap, .. } => {
                return Err(format!("Lost lists {}..{}", gap.first_id, gap.last_id));
            }
            _ => {}
        }
        Ok(())
    }
}
#[derive(Default, Reflect, GizmoConfigGroup)]
struct Plot;
#[derive(Component)]
struct Monitor;

pub fn viewer(app: &mut App) {
    app.init_gizmo_group::<Plot>()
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
                ("Survey", SURVEY_TRACE),
                ("Centerline", REFERENCE),
                ("ICP pairs", PAIRS),
                ("Racing line", RACING_LINE),
                #[cfg(not(feature = "pursuit"))]
                ("MPCC prediction", PLAN),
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
const SURVEY_TRACE: Color = Color::srgb_u8(140, 151, 165);
const PAIRS: Color = Color::srgb_u8(111, 144, 188);
const RACING_LINE: Color = Color::srgb_u8(245, 194, 231);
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
    receiver.update();
    let Some(m) = receiver.mission() else {
        window.title = format!("Copper Twin   /   {}", receiver.mission_name());
        return;
    };
    window.title = format!(
        "Copper Twin   /   {}   /   {}   /   {} lists   /   {} ICP pairs",
        receiver.mission_name(),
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
