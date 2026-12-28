//! Sensor simulation. Only Copper sink messages cross into navigation.
use crate::navigation::sensor_axes;
use avian3d::prelude::{SpatialQuery, SpatialQueryFilter};
use bevy::prelude::{Dir3, Quat, Vec3};
use cu_hokuyo::{BEAMS, Scan, bearing};
use cu_racing_driver::ShaftSpeed;
use cu_sensor_payloads::ImuPayload;
use cu29::prelude::*;
use cu29::units::si::{f32::Velocity, velocity::meter_per_second};

#[allow(dead_code)]
type Imu = cu29::simulation::CuSimSrcTask<ImuPayload>;
#[allow(dead_code)]
type Shaft = cu29::simulation::CuSimSrcTask<ShaftSpeed>;
#[allow(dead_code)]
type Measurements = cu29::simulation::CuSimSinkTask<(Scan, ImuPayload, ShaftSpeed)>;

#[copper_runtime(config = "lidar.ron", sim_mode = true)]
struct SensorApp {}

#[cfg(feature = "twin")]
pub type Replay = default::SensorApp;
#[cfg(feature = "twin")]
pub type Data = default::CuStampedDataSet;

pub struct Reading {
    pub scan: Option<Scan>,
    pub imu: ImuPayload,
    pub shaft: ShaftSpeed,
}

type Tick = dyn FnMut(Option<Reading>) -> CuResult<Option<Reading>>;
pub struct Sensors {
    tick: Box<Tick>,
    previous: Vec3,
    poses: [(Vec3, Quat); 7],
    elapsed: u64,
}

impl Drop for Sensors {
    fn drop(&mut self) {
        let _ = (self.tick)(None);
    }
}

impl Sensors {
    pub fn new(
        v: Vec3,
        #[cfg(feature = "twin")] mut publisher: Option<crate::twin::Publisher>,
    ) -> CuResult<Self> {
        let (clock, mock) = RobotClock::mock();
        let mut lifecycle = |_: default::SimStep| SimOverride::ExecuteByRuntime;
        let app = SensorApp::builder()
            .with_clock(clock.clone())
            .with_sim_callback(&mut lifecycle)
            .build()?;
        let mut app = Some(app.start(&mut lifecycle)?);
        let tick = Box::new(move |reading: Option<Reading>| {
            let Some(mut r) = reading else {
                app.take().unwrap().stop(&mut lifecycle)?;
                return Ok(None);
            };
            mock.increment(CuDuration::from_millis(4));
            let mut result = None;
            app.as_mut()
                .unwrap()
                .run_one_iteration(&mut |event| match event {
                    default::SimStep::Laser(CuTaskCallbackState::Process(_, out)) => {
                        out.metadata.process_time.start = clock.now().into();
                        out.metadata.process_time.end = clock.now().into();
                        out.clear_payload();
                        out.tov = Tov::None;
                        if let Some(scan) = r.scan.take() {
                            let end = CuTime::from_micros(clock.now().as_micros() / 25000 * 25000);
                            out.tov = Tov::Range(CuTimeRange {
                                start: end - CuDuration::from_micros(18750),
                                end,
                            });
                            out.set_payload(scan);
                        }
                        SimOverride::ExecutedBySim
                    }
                    default::SimStep::Shaft(CuTaskCallbackState::Process(_, out)) => {
                        out.metadata.process_time.start = clock.now().into();
                        out.metadata.process_time.end = clock.now().into();
                        out.tov = Tov::Time(clock.now());
                        out.set_payload(r.shaft);
                        SimOverride::ExecutedBySim
                    }
                    default::SimStep::Imu(CuTaskCallbackState::Process(_, out)) => {
                        out.metadata.process_time.start = clock.now().into();
                        out.metadata.process_time.end = clock.now().into();
                        out.tov = Tov::Time(clock.now());
                        out.set_payload(r.imu);
                        SimOverride::ExecutedBySim
                    }
                    default::SimStep::Measurements(CuTaskCallbackState::Process(input, _)) => {
                        result = Some(Reading {
                            scan: input.0.payload().cloned(),
                            imu: *input.1.payload().unwrap(),
                            shaft: *input.2.payload().unwrap(),
                        });
                        SimOverride::ExecutedBySim
                    }
                    #[cfg(feature = "twin")]
                    default::SimStep::CopperListCompleted(list) => {
                        if let Some(tx) = &mut publisher {
                            let mut bytes = [0; 8192];
                            let n = cu29::logstream::capture::encode_capture_record_into(
                                list, &mut bytes,
                            )
                            .expect("capture sensors");
                            tx.publish(bytes[..n].to_vec());
                        }
                        SimOverride::ExecutedBySim
                    }
                    _ => SimOverride::ExecuteByRuntime,
                })?;
            Ok(result)
        });
        Ok(Self {
            tick,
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
    ) -> CuResult<Reading> {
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
        (self.tick)(Some(Reading {
            scan,
            imu: ImuPayload::from_raw(sensor_axes(specific), sensor_axes(q.inverse() * omega), 20.),
            shaft: ShaftSpeed(Velocity::new::<meter_per_second>(
                (shaft * 100.).round() / 100.,
            )),
        }))?
        .ok_or_else(|| "Missing sensor packet".into())
    }
}
