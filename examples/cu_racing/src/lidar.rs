//! Copper racing graph with simulation overrides at the physical endpoints.
use crate::car::Controls;
use crate::navigation::sensor_axes;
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
#[cfg(any(test, feature = "twin"))]
pub fn driver_state(app: &default::RacingApp) -> (&crate::mapping::Mission, &'static str) {
    let driver = &app.tasks().1;
    (&driver.mission, driver.status())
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
    pub fn mission(&self) -> &crate::mapping::Mission {
        &self.app.as_ref().unwrap().inner().tasks().1.mission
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
        let mut scan = (lag < 4000).then(|| {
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
        result
            .map(Controls::from)
            .ok_or_else(|| "Missing VESC actuation".into())
    }
}
