//! Copper racing graph with simulation overrides at the physical endpoints.
use crate::car::Controls;
#[cfg(any(test, feature = "twin"))]
use crate::mapping::localization::VehicleState;
use crate::navigation::sensor_axes;
#[cfg(any(test, feature = "twin"))]
use crate::track::Section;
use avian3d::prelude::{SpatialQuery, SpatialQueryFilter};
use bevy::prelude::{Dir3, Quat, Vec3};
use cu_hokuyo::{BEAMS, Scan, bearing};
use cu29::prelude::*;

#[copper_runtime(config = "copperconfig.ron", sim_mode = true, ignore_resources = true)]
struct RacingApp {}

#[cfg(feature = "twin")]
pub type Replay = default::RacingApp;
#[cfg(feature = "twin")]
pub type Data = default::CuStampedDataSet;

type Running =
    app::CuSimAppLifecycle<NoopSectionStorage, NoopLogger, default::RacingApp, app::Running>;

// Only the viewer and tests need a combined view. The graph owns all buffers.
#[cfg(any(test, feature = "twin"))]
#[derive(Default)]
pub struct MissionView<'a> {
    pub position: Vec3,
    pub rotation: Quat,
    pub velocity: Vec3,
    pub distance: f32,
    pub road: &'a [Section],
    pub trace: &'a [Vec3],
    pub matches: &'a [(Vec3, Vec3)],
    #[cfg(feature = "pursuit")]
    pub racing_line: &'a [Vec3],
    pub stopped: bool,
}

#[cfg(any(test, feature = "twin"))]
pub fn driver_state(app: &default::RacingApp) -> (MissionView<'_>, &'static str) {
    // RON declaration order, followed by the sensor and selected controller includes.
    let (_, _, odometry, builder, localize, _, supervisor, ..) = app.tasks();
    let stopped = supervisor.stopped;
    let road = localize.road.as_deref().map_or(&[][..], Vec::as_slice);
    let state: &VehicleState = if road.is_empty() {
        &odometry.state
    } else {
        &localize.state
    };
    #[cfg(feature = "pursuit")]
    let (label, line) = (
        "LIDAR   Pure pursuit",
        app.tasks()
            .10
            .line
            .as_deref()
            .map_or(&[][..], Vec::as_slice),
    );
    #[cfg(not(feature = "pursuit"))]
    let label = "LIDAR   2 s MPCC";
    (
        MissionView {
            position: state.position,
            rotation: state.rotation,
            velocity: state.velocity,
            distance: state.distance.value,
            road,
            trace: &builder.trace,
            matches: &localize.matches,
            stopped,
            #[cfg(feature = "pursuit")]
            racing_line: line,
        },
        if stopped {
            "LIDAR   Stopped"
        } else if road.is_empty() {
            "SURVEY"
        } else {
            label
        },
    )
}

#[cfg(all(feature = "twin", not(feature = "pursuit")))]
pub fn prediction(app: &Replay) -> Option<&[crate::optimizer::PredictedPose]> {
    app.tasks()
        .9
        .prediction
        .as_deref()
        .filter(|p| !app.tasks().6.stopped && !p.is_empty())
}
#[cfg(all(feature = "twin", not(feature = "pursuit")))]
pub fn enable_prediction(app: &mut Replay) {
    app.copper_runtime_mut().tasks.9.prediction = Some(Vec::new());
}

pub struct Sensors {
    app: Option<Running>,
    clock: RobotClock,
    mock: cu29::clock::RobotClockMock,
    #[cfg(feature = "twin")]
    publisher: Option<crate::twin::Publisher>,
    #[cfg(test)]
    pub scan: Option<Scan>,
    previous: Vec3,
    poses: [(Vec3, Quat); 7],
    elapsed: u64,
}

impl Drop for Sensors {
    fn drop(&mut self) {
        if let Some(app) = self.app.take() {
            let _ = app.stop(&mut |_| SimOverride::ExecuteByRuntime);
        }
    }
}

impl Sensors {
    #[cfg(test)]
    pub fn status(&self) -> &'static str {
        driver_state(self.app.as_ref().unwrap().inner()).1
    }
    pub fn has_track(&self) -> bool {
        self.app.as_ref().unwrap().inner().tasks().4.road.is_some()
    }
    #[cfg(test)]
    pub fn mission(&self) -> MissionView<'_> {
        driver_state(self.app.as_ref().unwrap().inner()).0
    }
    pub fn new(
        v: Vec3,
        #[cfg(feature = "twin")] publisher: Option<crate::twin::Publisher>,
    ) -> CuResult<Self> {
        let (clock, mock) = RobotClock::mock();
        let mut lifecycle = |_: default::SimStep| SimOverride::ExecuteByRuntime;
        let app = RacingApp::builder()
            .with_clock(clock.clone())
            .with_sim_callback(&mut lifecycle)
            .build()?;
        Ok(Self {
            app: Some(app.start(&mut lifecycle)?),
            clock,
            mock,
            #[cfg(feature = "twin")]
            publisher,
            #[cfg(test)]
            scan: None,
            previous: v,
            poses: [(Vec3::ZERO, Quat::IDENTITY); 7],
            elapsed: 0,
        })
    }

    pub fn sample(
        &mut self,
        spatial: &SpatialQuery,
        p: Vec3,
        q: Quat,
        v: Vec3,
        omega: Vec3,
        shaft: f32,
    ) -> CuResult<Controls> {
        let specific = q.inverse() * ((v - self.previous) * 250. + Vec3::Y * 9.80665);
        self.previous = v;
        self.poses.rotate_right(1);
        self.poses[0] = (p, q);
        self.elapsed += 4000;
        let lag = self.elapsed % 25000;
        let scan = (lag < 4000).then(|| {
            let filter = SpatialQueryFilter::from_mask(0b10);
            let ranges_mm = (0..BEAMS)
                .map(|i| {
                    // 270 degrees of a 2400 rpm revolution. Interpolate the
                    // chassis at emission, including roll, pitch and suspension.
                    let age = (lag as f32 + (1080 - i) as f32 * (18750. / 1080.)) / 4000.;
                    let k = age as usize;
                    let (a, b) = (self.poses[k], self.poses[k + 1]);
                    let rot = a.1.slerp(b.1, age.fract());
                    let origin = a.0.lerp(b.0, age.fract()) + rot * Vec3::new(0., 0.13, -0.12);
                    let dir = rot * Quat::from_rotation_y(bearing(i)) * Vec3::NEG_Z;
                    spatial
                        .cast_ray(origin, Dir3::new_unchecked(dir), 10., true, &filter)
                        .filter(|hit| hit.distance >= 0.06)
                        .map_or(0, |hit| (hit.distance * 1000.).round() as u16)
                })
                .collect();
            Scan { ranges_mm }
        });
        #[cfg(test)]
        {
            self.scan = scan.clone();
        }
        let feedback = cu_vesc::Feedback {
            erpm: (shaft * crate::mapping::ERPM_PER_MPS).round() as i32,
            decivolts: 111,
            fault: 0,
            accel_g: sensor_axes(specific).map(|a| a / 9.80665),
            gyro_dps: sensor_axes(q.inverse() * omega).map(f32::to_degrees),
        };
        self.tick(scan, feedback).map(Controls::from)
    }

    fn tick(
        &mut self,
        mut scan: Option<Scan>,
        feedback: cu_vesc::Feedback,
    ) -> CuResult<cu_vesc::Drive> {
        let clock = &self.clock;
        self.mock.increment(CuDuration::from_millis(4));
        let mut result = None;
        self.app
            .as_mut()
            .unwrap()
            .run_one_iteration(&mut |event| match event {
                default::SimStep::Laser(CuTaskCallbackState::Process(_, out)) => {
                    out.metadata.process_time.start = clock.now().into();
                    out.metadata.process_time.end = clock.now().into();
                    out.clear_payload();
                    out.tov = Tov::None;
                    if let Some(scan) = scan.take() {
                        let end = CuTime::from_micros(clock.now().as_micros() / 25000 * 25000);
                        out.tov = Tov::Range(CuTimeRange {
                            start: end - CuDuration::from_micros(18750),
                            end,
                        });
                        out.set_payload(scan);
                    }
                    SimOverride::ExecutedBySim
                }
                default::SimStep::VescRxFeedback { msg: out, .. } => {
                    out.metadata.process_time.start = clock.now().into();
                    out.metadata.process_time.end = clock.now().into();
                    out.tov = Tov::Time(clock.now());
                    out.set_payload(feedback);
                    SimOverride::ExecutedBySim
                }
                default::SimStep::VescTxDrive { msg, .. } => {
                    result = msg.payload().copied();
                    SimOverride::ExecutedBySim
                }
                #[cfg(feature = "twin")]
                default::SimStep::CopperListCompleted(list) => {
                    if let Some(tx) = &mut self.publisher {
                        let mut bytes = [0; 8192];
                        let n =
                            cu29::logstream::capture::encode_capture_record_into(list, &mut bytes)
                                .expect("capture sensors");
                        tx.publish(bytes[..n].to_vec());
                    }
                    SimOverride::ExecutedBySim
                }
                _ => SimOverride::ExecuteByRuntime,
            })?;
        result.ok_or_else(|| "Missing VESC actuation".into())
    }
}

#[test]
fn fixed_sensor_sequence_holds_then_latches_the_brake() {
    let mut sensors = Sensors::new(
        Vec3::ZERO,
        #[cfg(feature = "twin")]
        None,
    )
    .unwrap();
    let feedback = cu_vesc::Feedback {
        accel_g: [0., 0., 1.],
        ..Default::default()
    };
    let walls = || {
        let mut scan = Scan {
            ranges_mm: vec![0; BEAMS],
        };
        scan.ranges_mm[896..=904].fill(1000);
        scan.ranges_mm[176..=184].fill(1400);
        scan
    };
    // First scan after 25 ms. Drop 51 feedback periods of scans, then recover.
    for tick in 1..=59 {
        let scan = matches!(tick, 7 | 59).then(walls);
        let drive = sensors.tick(scan, feedback).unwrap();
        let expected = match tick {
            1..=6 => (500, 0),
            7..=57 => (600, 26675),
            _ => (500, -64000),
        };
        assert_eq!((drive.servo, drive.milliamps), expected, "tick {tick}");
    }
}
