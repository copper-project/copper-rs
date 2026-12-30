//! Copper racing graph with simulation overrides at the physical endpoints.
use crate::car::Controls;
use crate::lidar::{SimLaser, scan_time};
use crate::sensors::{TICK_US, feedback, specific_force};
use avian3d::prelude::{LayerMask, SpatialQuery};
use bevy::prelude::{Quat, Vec3};
#[cfg(test)]
use cu_hokuyo::BEAMS;
use cu_hokuyo::Scan;
use cu29::prelude::*;
use std::sync::{Arc, Mutex};

#[copper_runtime(config = "copperconfig.ron", sim_mode = true, ignore_resources = true)]
struct RacingApp {}

#[cfg(not(test))]
type DriverStorage = memmap::MmapSectionStorage;
#[cfg(test)]
type DriverStorage = NoopSectionStorage;
#[cfg(not(test))]
type DriverLogger = UnifiedLoggerWrite;
#[cfg(test)]
type DriverLogger = NoopLogger;

type Driver<S, L> = app::CuSimAppLifecycle<S, L, survey::RacingApp, app::Running>;

pub struct Sensors<S = DriverStorage, L = DriverLogger>
where
    S: SectionStorage + 'static,
    L: UnifiedLogWrite<S> + 'static,
{
    app: Option<Driver<S, L>>,
    clock: RobotClock,
    mock: cu29::clock::RobotClockMock,
    previous: Vec3,
    laser: SimLaser,
}

impl<S: SectionStorage + 'static, L: UnifiedLogWrite<S> + 'static> Drop for Sensors<S, L> {
    fn drop(&mut self) {
        if let Some(app) = self.app.take() {
            let _ = app.stop(&mut |_| SimOverride::ExecuteByRuntime);
        }
    }
}

impl<S: SectionStorage + 'static, L: UnifiedLogWrite<S> + 'static> Sensors<S, L> {
    #[cfg(test)]
    pub fn distance(&self) -> f32 {
        self.app.as_ref().unwrap().tasks().2.state.distance.value
    }

    #[cfg(test)]
    pub fn completed(&self) -> bool {
        self.app.as_ref().unwrap().tasks().3.ready()
    }

    pub fn new(v: Vec3, logger: Arc<Mutex<L>>) -> CuResult<Self> {
        let (clock, mock) = RobotClock::mock();
        let app = survey::RacingApp::builder()
            .with_clock(clock.clone())
            .with_logger::<S, L>(logger)
            .with_sim_callback(&mut |_| SimOverride::ExecuteByRuntime)
            .build()?
            .start(&mut |_| SimOverride::ExecuteByRuntime)?;
        Ok(Self {
            app: Some(app),
            clock,
            mock,
            previous: v,
            laser: SimLaser::default(),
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
        let specific = specific_force(q, v, self.previous);
        self.previous = v;
        let scan = self.laser.sample(spatial, p, q, LayerMask(0b10));
        let feedback = feedback(shaft, specific, q.inverse() * omega);
        self.tick(scan, feedback)
            .map(crate::control::actuation::controls)
    }

    pub(crate) fn tick(
        &mut self,
        mut scan: Option<Scan>,
        feedback: cu_vesc::Feedback,
    ) -> CuResult<cu_vesc::Drive> {
        let clock = &self.clock;
        self.mock.increment(CuDuration::from_micros(TICK_US));
        let mut result = None;
        self.app
            .as_mut()
            .ok_or("Driver is idle")?
            .run_one_iteration(&mut |event| match event {
                survey::SimStep::Laser(CuTaskCallbackState::Process(_, out)) => {
                    out.metadata.process_time.start = clock.now().into();
                    out.metadata.process_time.end = clock.now().into();
                    out.clear_payload();
                    out.tov = Tov::None;
                    if let Some(scan) = scan.take() {
                        out.tov = scan_time(clock.now());
                        out.set_payload(scan);
                    }
                    SimOverride::ExecutedBySim
                }
                survey::SimStep::VescRxFeedback { msg: out, .. } => {
                    out.metadata.process_time.start = clock.now().into();
                    out.metadata.process_time.end = clock.now().into();
                    out.tov = Tov::Time(clock.now());
                    out.set_payload(feedback);
                    SimOverride::ExecutedBySim
                }
                survey::SimStep::VescTxDrive { msg, .. } => {
                    result = msg.payload().copied();
                    SimOverride::ExecutedBySim
                }
                _ => SimOverride::ExecuteByRuntime,
            })?;
        result.ok_or_else(|| "Missing VESC actuation".into())
    }
}

#[test]
fn fixed_sensor_sequence_holds_then_latches_the_brake() {
    let directory = tempfile::tempdir().unwrap();
    let log = directory.path().join("racer.copper");
    let old_tail = directory.path().join("racer_1.copper");
    std::fs::write(&old_tail, b"previous recording").unwrap();
    let mut sensors = Sensors::new(
        Vec3::ZERO,
        cu29::supervisor::open_log(&log, Some(16 << 20)).unwrap(),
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
    drop(sensors);

    assert!(!old_tail.exists());
    let UnifiedLogger::Read(mut reader) = UnifiedLoggerBuilder::new()
        .file_base_name(&log)
        .build()
        .unwrap()
    else {
        panic!("expected log reader");
    };
    assert!(reader.raw_main_header().clean_close);
    assert!(
        std::iter::from_fn(|| reader.raw_skip_section().ok())
            .take_while(|header| header.entry_type != UnifiedLogType::LastEntry)
            .any(|header| header.entry_type == UnifiedLogType::CopperList)
    );
}
