//! Quantized receiver and IMU adapters outside the navigation graph.
use crate::car::{Car, Controls};
use avian3d::prelude::{AngularVelocity, LinearVelocity, Position, Rotation};
use bevy::prelude::{NonSendMut, Quat, ResMut, Single, Vec3, With};
use cu_gnss_payloads::*;
use cu_sensor_payloads::ImuPayload;
use cu29::prelude::*;
use cu29::units::si::{
    angle::radian,
    f32::{Length, Velocity},
    length::meter,
    velocity::meter_per_second,
};

#[expect(
    dead_code,
    reason = "Types checked by generated Copper endpoint bindings"
)]
type Imu = cu29::simulation::CuSimSrcTask<ImuPayload>;
#[expect(
    dead_code,
    reason = "Types checked by generated Copper endpoint bindings"
)]
type Gnss = cu29::simulation::CuSimSrcTaskPack<
    output_msg!(
        GnssEpochTime,
        GnssFixSolution,
        GnssAccuracy,
        GnssSatsInView,
        GnssSatelliteState,
        GnssSignalState,
        GnssRfStatus,
        GnssInfoText,
        GnssCommandAck,
        GnssRawUbxFrame
    ),
>;
#[expect(
    dead_code,
    reason = "Types checked by generated Copper endpoint bindings"
)]
type EstimateSink = cu29::simulation::CuSimSinkTask<(cu_gnss_imu::Navigation,)>;

#[expect(dead_code, reason = "Generated actuator binding")]
type Actuators = cu29::simulation::CuSimSinkTask<(cu_racing_driver::track::Drive,)>;

#[copper_runtime(config = "navigation.ron", sim_mode = true)]
struct NavigationApp {}

pub(crate) fn sensor_axes(v: Vec3) -> [f32; 3] {
    [-v.z, -v.x, v.y].map(|x| (x * 1000.).round() / 1000.)
}

fn receiver(p: Vec3, v: Vec3) -> GnssFixSolution {
    let quantize = |x: f64| (x * 1e7).round() / 1e7;
    let [east, north, up] = sensor_axes(v);
    GnssFixSolution {
        fix_type: GnssFixType::Fix3D,
        gnss_fix_ok: true,
        differential_solution: true,
        carrier_solution: 2,
        invalid_llh: false,
        position: GeodeticPosition::from_degrees(
            quantize(35. - p.x as f64 / 110940.),
            quantize(-120. - p.z as f64 / 91289.),
        ),
        height_ellipsoid: Length::new::<meter>(50. + (p.y * 1000.).round() / 1000.),
        velocity_east: Velocity::new::<meter_per_second>(east),
        velocity_north: Velocity::new::<meter_per_second>(north),
        velocity_down: Velocity::new::<meter_per_second>(-up),
        ..Default::default()
    }
}

pub struct Sample {
    pub p: Vec3,
    pub q: Quat,
    pub v: Vec3,
    pub omega: Vec3,
    pub dropout: bool,
}

pub struct Response {
    pub command: Option<cu_racing_driver::track::Drive>,
    pub observed: Option<cu_gnss_imu::Navigation>,
}

type Step = dyn FnMut(Option<Sample>) -> CuResult<Option<Response>>;
pub struct Rig(Box<Step>);
impl Drop for Rig {
    fn drop(&mut self) {
        if let Err(error) = (self.0)(None) {
            bevy::log::error!("Could not stop navigation graph {error}");
        }
    }
}

impl Rig {
    pub fn step(&mut self, sample: Sample) -> CuResult<Response> {
        (self.0)(Some(sample)).map(|result| result.expect("running navigation graph"))
    }

    pub fn new(previous: Vec3) -> CuResult<Self> {
        Self::build(previous, None)
    }

    pub(super) fn build(mut previous: Vec3, config: Option<CuConfig>) -> CuResult<Self> {
        let (clock, mock) = RobotClock::mock();
        let mut lifecycle = |_: default::SimStep| SimOverride::ExecuteByRuntime;
        let builder = NavigationApp::builder()
            .with_clock(clock.clone())
            .with_sim_callback(&mut lifecycle);
        let app = match config {
            Some(config) => builder.with_config(config).build()?,
            None => builder.build()?,
        };
        let mut app = Some(app.start(&mut lifecycle)?);

        let mut pending = None;
        let mut steps = 0usize;
        Ok(Self(Box::new(move |sample| {
            let Some(Sample {
                p,
                q,
                v,
                omega,
                dropout,
            }) = sample
            else {
                app.take().expect("running graph").stop(&mut lifecycle)?;
                return Ok(None);
            };
            let running = app.as_mut().expect("running graph");
            let step = steps;
            steps += 1;
            mock.increment(CuDuration::from_millis(4));
            let specific = q.inverse() * ((v - previous) * 250. + Vec3::Y * 9.80665);
            previous = v;
            let imu =
                ImuPayload::from_raw(sensor_axes(specific), sensor_axes(q.inverse() * omega), 20.);
            if step.is_multiple_of(25) {
                let arm = q * Vec3::Y * 0.12;
                pending = Some((clock.now(), receiver(p + arm, v + omega.cross(arm))));
            }
            let mut command = None;
            let mut observed = None;
            running.run_one_iteration(&mut |event| match event {
                default::SimStep::Imu(CuTaskCallbackState::Process(_, out)) => {
                    out.tov = Tov::Time(clock.now());
                    out.set_payload(imu);
                    SimOverride::ExecutedBySim
                }
                default::SimStep::Gnss(CuTaskCallbackState::Process(_, out)) => {
                    if step % 25 == 10 && !dropout {
                        let (stamp, fix) = pending.take().unwrap();
                        out.1.tov = Tov::Time(stamp);
                        out.1.set_payload(fix);
                        out.2.tov = Tov::Time(stamp);
                        out.2.set_payload(GnssAccuracy {
                            horizontal: Length::new::<meter>(0.02),
                            vertical: Length::new::<meter>(0.04),
                            speed: Velocity::new::<meter_per_second>(0.05),
                            ..Default::default()
                        });
                    }
                    SimOverride::ExecutedBySim
                }
                default::SimStep::Actuators(CuTaskCallbackState::Process(input, _)) => {
                    command = input.payload().copied();
                    SimOverride::ExecutedBySim
                }
                default::SimStep::Navigation(CuTaskCallbackState::Process(input, _)) => {
                    observed = input.payload().cloned();
                    SimOverride::ExecutedBySim
                }
                _ => SimOverride::ExecuteByRuntime,
            })?;

            Ok(Some(Response { command, observed }))
        })))
    }
}

pub struct Pilot {
    #[cfg(feature = "mapping")]
    pub(crate) mapping: bool,
    #[cfg(feature = "mapping")]
    pub(crate) mission: crate::mapping::Mission,
    #[cfg(feature = "lidar")]
    sensors: Option<crate::lidar::Sensors>,
    #[cfg(feature = "lidar")]
    pub(crate) scan: Option<cu_hokuyo::Scan>,
    rig: Option<Rig>,
    survey: Option<crate::optimizer::Optimizer>,
    stopped: bool,
    // FixedUpdate samples before drive. Two committed inputs plus the
    // first actuated tick give the predictor's 12 ms response time.
    queue: [Controls; 2],
    ticks: usize,
    pub status: &'static str,
}

impl Pilot {
    pub(crate) fn new(survey: bool) -> Self {
        Self {
            #[cfg(feature = "lidar")]
            sensors: None,
            #[cfg(feature = "lidar")]
            scan: None,
            #[cfg(feature = "mapping")]
            mapping: false,
            #[cfg(feature = "mapping")]
            mission: Default::default(),
            survey: survey.then(crate::optimizer::Optimizer::new),
            stopped: false,
            rig: None,
            queue: Default::default(),
            ticks: 0,
            status: "AUTO   Settling",
        }
    }
}

pub fn automatic_input(
    car: Single<(&Position, &Rotation, &LinearVelocity, &AngularVelocity), With<Car>>,
    #[cfg(feature = "lidar")] spatial: avian3d::prelude::SpatialQuery,
    #[cfg(feature = "lidar")] vehicle: Single<&Car>,
    #[cfg(feature = "twin")] mut viewer: Option<NonSendMut<crate::twin::Receiver>>,
    mut pilot: NonSendMut<Pilot>,
    mut input: ResMut<Controls>,
) {
    let (p, q, v, omega) = *car;
    pilot.ticks += 1;
    // Let the suspension settle before the stationary IMU calibration.
    if pilot.ticks <= 250 {
        *input = Controls::default();
        return;
    }
    #[cfg(feature = "lidar")]
    {
        let sensors = pilot.sensors.get_or_insert_with(|| {
            crate::lidar::Sensors::new(
                v.0,
                #[cfg(feature = "twin")]
                viewer.as_mut().map(|r| r.connect()),
            )
            .expect("sensor graph")
        });
        let reading = sensors
            .sample(&spatial, p.0, q.0, v.0, omega.0, vehicle.motor.speed)
            .expect("sensor sample");
        #[cfg(feature = "mapping")]
        if pilot.mapping {
            let slot = pilot.ticks % 2;
            *input = pilot.queue[slot];
            let (command, status) = pilot.mission.step(&reading);
            pilot.status = status;
            pilot.queue[slot] = command;
            pilot.scan = reading.scan;
            return;
        }
        pilot.scan = reading.scan;
    }
    if pilot.rig.is_none() {
        pilot.rig = Some(Rig::new(v.0).expect("start Copper navigation"));
    }
    let sample = Sample {
        p: p.0,
        q: q.0,
        v: v.0,
        omega: omega.0,
        dropout: false,
    };
    let response = pilot
        .rig
        .as_mut()
        .unwrap()
        .step(sample)
        .expect("Copper navigation tick");
    let slot = pilot.ticks % pilot.queue.len();
    *input = pilot.queue[slot];
    let stopped = pilot.stopped;
    if let Some(survey) = pilot.survey.as_mut() {
        // Leave the graph's map driver in shadow. Never switch controllers
        // mid-lap when navigation or the calibrated prediction is unavailable.
        let command = if stopped {
            None
        } else if let Some(packet) = response.observed.as_ref() {
            survey.drive(packet)
        } else if !survey.started() {
            pilot.status = "SURVEY   Calibrating";
            pilot.queue[slot] = Controls::default();
            return;
        } else {
            None
        };
        pilot.queue[slot] = if let Some(c) = command {
            pilot.status = "SURVEY   2 s MPCC";
            Controls {
                steer: c.angle.get::<radian>() / 0.4189,
                pedal: c.pedal,
            }
        } else {
            pilot.stopped = true;
            pilot.status = "SURVEY   Stopped   R to reset";
            Controls {
                steer: 0.,
                pedal: -1.,
            }
        };
        return;
    }
    pilot.queue[slot] = match response.command {
        Some(c) => {
            pilot.status = if response.observed.is_none() {
                "AUTO   GNSS lost"
            } else {
                "AUTO   RTK + IMU"
            };
            Controls {
                steer: c.angle.get::<radian>() / 0.4189,
                pedal: c.pedal,
            }
        }
        None => {
            pilot.status = if pilot.ticks < 800 {
                "AUTO   Calibrating"
            } else {
                "AUTO   Waiting for fix"
            };
            Controls::default()
        }
    };
}
