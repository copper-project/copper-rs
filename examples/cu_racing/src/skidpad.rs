//! Simulate the skidpad mission and extract its Copper recording.
use crate::car::{Car, Controls};
use crate::lidar::{SimLaser, SkidpadApp, SkidpadData, SkidpadStep};
use crate::mapping::skidpad::{
    BRAKE, CENTER, DT, Estimate, G, Operator, PANELS, Phase, Pose, body_imu,
};
use crate::navigation::{sensor_axes, specific_force};
use crate::track::PAD;
use avian3d::prelude::*;
use bevy::prelude::*;
use cu_hokuyo::Scan;
use cu29::prelude::*;
use std::collections::VecDeque;
use std::io::Write;
use std::path::Path;

const PANEL_LAYER: u32 = 0b100;
const IMU_COLOR: Color = Color::srgb_u8(203, 166, 247);
const FUSED_COLOR: Color = Color::srgb_u8(166, 227, 161);
const REFERENCE_COLOR: Color = Color::srgb_u8(205, 214, 244);

type Recording = app::CuStdSimAppLifecycle<SkidpadApp, app::Running>;

pub(crate) struct Run {
    app: Option<Recording>,
    clock: RobotClock,
    mock: cu29::clock::RobotClockMock,
    laser: SimLaser,
    previous_velocity: Vec3,
    operator_toggle: bool,
    estimate: Estimate,
    imu: Pose,
    lateral_g: f32,
    ticks: usize,
    samples: VecDeque<[Vec3; 3]>,
}

fn run_task(step: SkidpadStep<'_>) -> SimOverride {
    match step {
        SkidpadStep::Laser(_)
        | SkidpadStep::VescRxFeedback { .. }
        | SkidpadStep::VescTxDrive { .. } => SimOverride::ExecutedBySim,
        _ => SimOverride::ExecuteByRuntime,
    }
}

impl Drop for Run {
    fn drop(&mut self) {
        if let Some(app) = self.app.take() {
            let _ = app.stop(&mut run_task);
        }
    }
}

impl Run {
    fn new(path: &Path) -> CuResult<Self> {
        let (clock, mock) = RobotClock::mock();
        let app = SkidpadApp::builder()
            .with_clock(clock.clone())
            .with_log_path(path, Some(16 * 1024 * 1024))?
            .with_sim_callback(&mut run_task)
            .build()?
            .start(&mut run_task)?;
        Ok(Self {
            app: Some(app),
            clock,
            mock,
            laser: SimLaser::default(),
            previous_velocity: Vec3::ZERO,
            operator_toggle: false,
            estimate: Estimate::default(),
            imu: Pose::default(),
            lateral_g: 0.,
            ticks: 0,
            samples: VecDeque::with_capacity(400),
        })
    }

    fn tick(
        &mut self,
        mut scan: Option<Scan>,
        feedback: cu_vesc::Feedback,
        operator: Operator,
    ) -> CuResult<Controls> {
        self.mock.increment(CuDuration::from_millis(4));
        let now = self.clock.now();
        let mut command = None;
        let mut estimate = None;
        self.app
            .as_mut()
            .ok_or("Skidpad mission is stopped")?
            .run_one_iteration(&mut |step| {
                match step {
                    SkidpadStep::Laser(CuTaskCallbackState::Process(_, out)) => {
                        out.clear_payload();
                        out.tov = Tov::None;
                        if let Some(scan) = scan.take() {
                            let end = CuTime::from_micros(now.as_micros() / 25_000 * 25_000);
                            out.tov = Tov::Range(CuTimeRange {
                                start: end - CuDuration::from_micros(18_750),
                                end,
                            });
                            out.set_payload(scan);
                        }
                    }
                    SkidpadStep::Operator(CuTaskCallbackState::Process(_, out)) => {
                        out.tov = Tov::Time(now);
                        out.set_payload(operator);
                    }
                    SkidpadStep::VescRxFeedback { msg, .. } => {
                        msg.tov = Tov::Time(now);
                        msg.set_payload(feedback);
                    }
                    SkidpadStep::VescTxDrive { msg, .. } => command = msg.payload().copied(),
                    SkidpadStep::CopperListCompleted(list) => {
                        estimate = list.msgs.get_pad_output_1().payload().copied()
                    }
                    _ => return SimOverride::ExecuteByRuntime,
                }
                SimOverride::ExecutedBySim
            })?;
        self.estimate = estimate.unwrap_or_default();
        command
            .map(Controls::from)
            .ok_or_else(|| "Missing skidpad command".into())
    }
}

pub(crate) fn start(world: &mut World) {
    if !world.contains_resource::<SkidpadEnabled>() {
        return;
    }
    world.remove_non_send::<Run>();
    let path = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|time| format!("logs/skidpad-{}.copper", time.as_millis()));
    let run = (|| -> CuResult<Run> {
        std::fs::create_dir_all("logs")
            .map_err(|e| CuError::new_with_cause("Create skidpad log directory", e))?;
        let path = path.map_err(|e| CuError::new_with_cause("Read recording time", e))?;
        Run::new(Path::new(&path))
    })();
    match run {
        Ok(run) => world.insert_non_send(run),
        Err(error) => bevy::log::error!("{error}"),
    }
}

#[derive(Resource, Default)]
struct SkidpadEnabled;

#[derive(Component)]
struct Readout;

pub(crate) fn experiment(app: &mut App) {
    app.init_resource::<SkidpadEnabled>()
        .add_systems(Startup, setup)
        .add_systems(PreUpdate, toggle.after(crate::reset))
        .add_systems(
            FixedUpdate,
            sample.after(crate::manual_input).before(crate::car::drive),
        )
        .add_systems(Update, display);
}

fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    font: Res<crate::HudFont>,
) {
    let material = materials.add(Color::srgb_u8(116, 104, 143));
    for (a, b) in PANELS {
        let span = b - a;
        let middle = (a + b) * 0.5;
        let length = span.length();
        commands.spawn((
            RigidBody::Static,
            CollisionLayers::new(PANEL_LAYER, LayerMask::ALL),
            Collider::cuboid(length, 0.45, 0.04),
            Mesh3d(meshes.add(Cuboid::new(length, 0.45, 0.04))),
            MeshMaterial3d(material.clone()),
            Transform::from_translation(PAD + Vec3::new(middle.x, 0.225, middle.y))
                .with_rotation(Quat::from_rotation_y((-span.y).atan2(span.x))),
        ));
    }

    commands.spawn((
        Readout,
        Text::default(),
        TextFont {
            font: font.0.clone().into(),
            font_size: FontSize::Px(13.),
            ..default()
        },
        TextColor(REFERENCE_COLOR),
        BackgroundColor(Color::BLACK),
        BorderColor::all(FUSED_COLOR),
        Visibility::Hidden,
        bevy::prelude::Node {
            position_type: PositionType::Absolute,
            left: px(12),
            top: px(12),
            padding: UiRect::all(px(12)),
            border: UiRect::all(px(1)),
            border_radius: BorderRadius::all(px(6)),
            ..default()
        },
    ));
}

fn toggle(keys: Res<ButtonInput<KeyCode>>, run: Option<NonSendMut<Run>>) {
    if keys.just_pressed(KeyCode::KeyI)
        && let Some(mut run) = run
    {
        run.operator_toggle = true;
    }
}

fn sample(
    run: Option<NonSendMut<Run>>,
    car: Single<(
        &Position,
        &Rotation,
        &LinearVelocity,
        &AngularVelocity,
        &Car,
    )>,
    spatial: SpatialQuery,
    mut input: ResMut<Controls>,
) {
    let Some(mut run) = run else { return };
    let (p, q, v, omega, vehicle) = *car;
    let force = specific_force(q.0, v.0, run.previous_velocity);
    run.previous_velocity = v.0;
    let gyro = q.0.inverse() * omega.0;
    let feedback = cu_vesc::Feedback {
        erpm: (vehicle.motor.speed * crate::mapping::ERPM_PER_MPS).round() as i32,
        decivolts: 111,
        fault: 0,
        accel_g: sensor_axes(force).map(|a| a / G.y),
        gyro_dps: sensor_axes(gyro).map(f32::to_degrees),
    };
    let scan = run.laser.sample(&spatial, p.0, q.0, LayerMask::ALL);
    let operator = Operator {
        manual: *input,
        toggle: std::mem::take(&mut run.operator_toggle),
    };
    match run.tick(scan, feedback, operator) {
        Ok(command) => *input = command,
        Err(error) => {
            *input = BRAKE;
            run.estimate.phase = Phase::Lost;
            bevy::log::error!("{error}");
            return;
        }
    }

    // The pure IMU comparison and simulator reference are display-only.
    let body_axes = |sample| {
        let [forward, left, up] = sensor_axes(sample);
        Vec3::new(-left, up, -forward)
    };
    run.imu.predict(body_axes(force), body_axes(gyro), DT);
    run.lateral_g = run.estimate.pose.lateral_g(body_axes(force));
    run.ticks += 1;
    if run.ticks.is_multiple_of(10) {
        if run.samples.len() == 400 {
            run.samples.pop_front();
        }
        let trace = [run.imu.p, run.estimate.pose.p, p.0 - PAD];
        run.samples.push_back(trace);
    }
}

fn display(
    run: Option<NonSend<Run>>,
    keys: Res<ButtonInput<KeyCode>>,
    readout: Single<(&mut Text, &mut Visibility), With<Readout>>,
    mut gizmos: Gizmos,
) {
    let (mut text, mut visibility) = readout.into_inner();
    let Some(run) = run.filter(|_| !keys.pressed(KeyCode::KeyM)) else {
        visibility.set_if_neq(Visibility::Hidden);
        return;
    };
    visibility.set_if_neq(Visibility::Inherited);
    for (i, color) in [IMU_COLOR, FUSED_COLOR, REFERENCE_COLOR]
        .into_iter()
        .enumerate()
    {
        gizmos.linestrip(
            run.samples
                .iter()
                .map(|sample| PAD + sample[i].with_y(0.025 + i as f32 * 0.006)),
            color,
        );
    }
    let s = &run.estimate;
    let velocity = s.pose.body_velocity();
    let speed = velocity.xz().length();
    let slip = if speed > 0.35 {
        format!("{:+5.1}°", (-velocity.x).atan2(-velocity.z).to_degrees())
    } else {
        "    —".to_owned()
    };
    let mode = match s.phase {
        Phase::Manual => "I   Run circle",
        Phase::Circle | Phase::Braking => "I   Manual",
        Phase::Finished => "Finished   I repeat",
        Phase::Lost => "Scan lost   R reset",
    };
    let [imu, fused, reference] = run.samples.back().copied().unwrap_or_default();
    let lock = if s.tracking { "Tracking" } else { "Searching" };
    text.0 = format!(
        "SKIDPAD  /  {lock}\n{mode}\nC   Cycle to overhead\n\nSpeed       {speed:5.2} m/s\nSideslip     {slip}\nLateral     {:+5.2} g\n\nPosition error vs sim\nLavender  IMU        {:5.2} m\nGreen     IMU+LiDAR  {:5.2} m\nWhite     Sim reference",
        run.lateral_g,
        (imu - reference).xz().length(),
        (fused - reference).xz().length(),
    );
}

pub(crate) fn report(
    path: &Path,
    mut output: impl Write,
) -> Result<(), Box<dyn std::error::Error>> {
    cu29_export::assert_unified_log_mission(path, "skidpad")?;
    let UnifiedLogger::Read(reader) = UnifiedLoggerBuilder::new().file_base_name(path).build()?
    else {
        return Err("Could not open skidpad recording".into());
    };
    let io = UnifiedLoggerIOReader::new(reader, UnifiedLogType::CopperList);
    writeln!(
        output,
        "time_s,phase,tracking,x_m,z_m,radius_m,speed_m_s,sideslip_deg,yaw_rate_rad_s,lateral_g,steer,pedal"
    )?;
    let mut count = 0;
    for list in cu29_export::copperlists_reader::<SkidpadData>(io) {
        let estimate = list.msgs.get_pad_output_1();
        let (Some(e), Tov::Time(time), Some(f), Some(command)) = (
            estimate.payload(),
            estimate.tov,
            list.msgs.get_measurements_output().payload(),
            list.msgs.get_brake_output().payload(),
        ) else {
            continue;
        };
        let v = e.pose.body_velocity();
        let speed = v.xz().length();
        let slip = if speed >= 0.35 {
            format!("{:.3}", (-v.x).atan2(-v.z).to_degrees())
        } else {
            String::new()
        };
        let (force, gyro) = body_imu(f);
        writeln!(
            output,
            "{:.6},{:?},{},{:.4},{:.4},{:.4},{speed:.4},{slip},{:.4},{:.4},{:.4},{:.4}",
            time.as_micros() as f64 * 1e-6,
            e.phase,
            e.tracking,
            e.pose.p.x,
            e.pose.p.z,
            (e.pose.p.xz() - CENTER).length(),
            gyro.y,
            e.pose.lateral_g(force),
            command.steer,
            command.pedal,
        )?;
        count += 1;
    }
    if count == 0 {
        return Err("Skidpad recording contains no valid samples".into());
    }
    Ok(())
}

#[test]
fn fused_circle_returns_to_the_start() {
    use bevy::mesh::MeshPlugin;
    use bevy::time::TimeUpdateStrategy;
    use std::time::Duration;

    let directory = tempfile::tempdir().unwrap();
    let log = directory.path().join("circle.copper");
    let mut app = App::new();
    app.add_plugins((
        MinimalPlugins,
        TransformPlugin,
        AssetPlugin::default(),
        MeshPlugin,
        crate::car::simulation,
    ))
    .init_asset::<StandardMaterial>()
    .insert_resource(crate::HudFont(Handle::default()))
    .insert_non_send(Run::new(&log).unwrap())
    .insert_resource(TimeUpdateStrategy::ManualDuration(Duration::from_secs_f32(
        DT,
    )))
    .add_systems(Startup, setup)
    .add_systems(FixedUpdate, sample.before(crate::car::drive));
    app.world_mut().spawn((
        RigidBody::Static,
        Collider::cuboid(50., 0.2, 50.),
        Transform::from_translation(PAD - Vec3::Y * 0.1),
    ));
    app.finish();
    app.cleanup();
    let id = app
        .world_mut()
        .spawn(crate::car::chassis())
        .insert(Transform::from_translation(PAD + crate::car::START))
        .id();

    for _ in 0..250 {
        app.update();
    }
    app.world_mut().non_send_mut::<Run>().operator_toggle = true;
    app.update();
    assert_eq!(app.world().non_send::<Run>().estimate.phase, Phase::Circle);

    for _ in 0..4500 {
        app.update();
        let run = app.world().non_send::<Run>();
        assert!(run.estimate.tracking, "lidar lost on the circle");
        if run.estimate.phase == Phase::Finished {
            let actual = app.world().get::<Position>(id).unwrap().0 - PAD;
            assert!(actual.xz().length() < 0.30, "return position {actual:?}");
            let error = (run.estimate.pose.p - actual).xz().length();
            assert!(error < 0.10, "fused position error {error}");
            app.world_mut().remove_non_send::<Run>();
            let mut csv = Vec::new();
            report(&log, &mut csv).unwrap();
            let csv = String::from_utf8(csv).unwrap();
            assert!(csv.contains(",Circle,") && csv.contains(",Finished,"));
            return;
        }
    }
    panic!("skidpad circle failed to complete");
}
