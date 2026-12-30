//! Copper racing graph with simulation overrides at the physical endpoints.
use crate::car::Controls;
use crate::lidar::{SimLaser, scan_time};
#[cfg(test)]
use crate::mapping::localization::VehicleState;
use crate::sensors::{TICK_US, feedback, specific_force};
#[cfg(test)]
use crate::track::Section;
use avian3d::prelude::{LayerMask, SpatialQuery};
use bevy::prelude::{Quat, Vec3};
#[cfg(test)]
use cu_hokuyo::BEAMS;
use cu_hokuyo::Scan;
use cu29::prelude::*;
use std::sync::{Arc, Mutex};

#[copper_runtime(config = "copperconfig.ron", sim_mode = true, ignore_resources = true)]
struct RacingApp {}

pub(crate) use skidpad::{
    CuStampedDataSet as SkidpadData, RacingApp as SkidpadApp, SimStep as SkidpadStep,
};

#[cfg(not(test))]
type DriverStorage = memmap::MmapSectionStorage;
#[cfg(test)]
type DriverStorage = NoopSectionStorage;
#[cfg(not(test))]
type DriverLogger = UnifiedLoggerWrite;
#[cfg(test)]
type DriverLogger = NoopLogger;

type Running<A, S, L> = app::CuSimAppLifecycle<S, L, A, app::Running>;
type Ready<S, L> = app::CuSimAppLifecycle<S, L, race::RacingApp, app::Initialized>;

pub enum Session<Survey, Race, Next> {
    Survey(Survey, Next),
    Race(Race),
}
type Driver<S, L> =
    Session<Running<survey::RacingApp, S, L>, Running<race::RacingApp, S, L>, Ready<S, L>>;
fn prepare<S: SectionStorage + 'static, L: UnifiedLogWrite<S> + 'static>(
    clock: RobotClock,
    logger: Arc<Mutex<L>>,
) -> CuResult<Driver<S, L>> {
    let next = race::RacingApp::builder()
        .with_clock(clock.clone())
        .with_logger::<S, L>(logger.clone())
        .with_sim_callback(&mut |_| SimOverride::ExecuteByRuntime)
        .build()?;
    let survey = survey::RacingApp::builder()
        .with_clock(clock)
        .with_logger::<S, L>(logger)
        .with_sim_callback(&mut |_| SimOverride::ExecuteByRuntime)
        .build()?;
    Ok(Session::Survey(
        survey.start(&mut |_| SimOverride::ExecuteByRuntime)?,
        next,
    ))
}

fn start_race<S: SectionStorage + 'static, L: UnifiedLogWrite<S> + 'static>(
    mut old: Box<survey::RacingApp>,
    mut next: Ready<S, L>,
) -> CuResult<Running<race::RacingApp, S, L>> {
    next.inner_mut()
        .migrate_from_survey(&mut old, &mut |_| SimOverride::ExecuteByRuntime)?;
    drop(old);
    Ok(next.start(&mut |_| SimOverride::ExecuteByRuntime)?)
}

// The graph owns all buffers. Tests only borrow a view of the current mission.
#[cfg(test)]
#[derive(Default)]
pub struct MissionView<'a> {
    pub position: Vec3,
    pub rotation: Quat,
    pub velocity: Vec3,
    pub distance: f32,
    pub road: &'a [Section],
    pub trace: &'a [crate::mapping::track_builder::SurveySample],
    pub matches: &'a [(Vec3, Vec3)],
    pub racing_line: &'a [Vec3],
    pub stopped: bool,
}

#[cfg(test)]
impl<
    S: std::ops::Deref<Target = survey::RacingApp>,
    R: std::ops::Deref<Target = race::RacingApp>,
    N,
> Session<S, R, N>
{
    pub fn view(&self) -> (MissionView<'_>, &'static str) {
        let mut view = MissionView::default();
        let state: &VehicleState;
        let label;
        match self {
            Self::Survey(app, _) => {
                let (_, _, odom, builder, _, brake, ..) = app.tasks();
                state = &odom.state;
                view.trace = &builder.trace;
                view.stopped = brake.stopped;
                label = "SURVEY";
            }
            Self::Race(app) => {
                let (_, _, localize, brake, ..) = app.tasks();
                state = &localize.state;
                view.road = localize.road.as_deref().map_or(&[], Vec::as_slice);
                view.matches = &localize.matches;
                view.stopped = brake.stopped;
                view.racing_line = app
                    .tasks()
                    .7
                    .line
                    .as_deref()
                    .map_or(&[], |line| line.points.as_slice());
                #[cfg(feature = "pursuit")]
                {
                    label = "LIDAR   Pure pursuit";
                }
                #[cfg(not(feature = "pursuit"))]
                {
                    label = "LIDAR   2 s MPCC";
                }
            }
        }
        view.position = state.position;
        view.rotation = state.rotation;
        view.velocity = state.velocity;
        view.distance = state.distance.value;
        let status = if view.stopped {
            "LIDAR   Stopped"
        } else {
            label
        };
        (view, status)
    }
}

pub struct Sensors<S = DriverStorage, L = DriverLogger>
where
    S: SectionStorage + 'static,
    L: UnifiedLogWrite<S> + 'static,
{
    app: Option<Driver<S, L>>,
    clock: RobotClock,
    mock: cu29::clock::RobotClockMock,
    #[cfg(test)]
    pub scan: Option<Scan>,
    previous: Vec3,
    laser: SimLaser,
}

impl<S: SectionStorage + 'static, L: UnifiedLogWrite<S> + 'static> Drop for Sensors<S, L> {
    fn drop(&mut self) {
        if let Some(app) = self.app.take() {
            match app {
                Session::Survey(app, _) => {
                    let _ = app.stop(&mut |_| SimOverride::ExecuteByRuntime);
                }
                Session::Race(app) => {
                    let _ = app.stop(&mut |_| SimOverride::ExecuteByRuntime);
                }
            }
        }
    }
}

impl<S: SectionStorage + 'static, L: UnifiedLogWrite<S> + 'static> Sensors<S, L> {
    #[cfg(test)]
    pub fn use_fixed_line(&mut self) {
        let Some(Session::Survey(_, next)) = &mut self.app else {
            panic!("select the fixed line during survey");
        };
        next.inner_mut().copper_runtime_mut().tasks.1.fixed_line = true;
    }

    pub fn has_track(&self) -> bool {
        matches!(self.app, Some(Session::Race(_)))
    }
    #[cfg(test)]
    pub fn mission(&self) -> MissionView<'_> {
        self.app.as_ref().unwrap().view().0
    }
    pub fn new(v: Vec3, logger: Arc<Mutex<L>>) -> CuResult<Self> {
        let (clock, mock) = RobotClock::mock();
        let app = prepare(clock.clone(), logger)?;
        Ok(Self {
            app: Some(app),
            clock,
            mock,
            #[cfg(test)]
            scan: None,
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
        #[cfg(test)]
        {
            self.scan = scan.clone();
        }
        let feedback = feedback(shaft, specific, q.inverse() * omega);
        self.tick(scan, feedback)
            .map(crate::control::actuation::controls)
    }

    pub(crate) fn tick(
        &mut self,
        mut scan: Option<Scan>,
        feedback: cu_vesc::Feedback,
    ) -> CuResult<cu_vesc::Drive> {
        if matches!(&self.app,Some(Session::Survey(app,_)) if app.tasks().3.ready()) {
            let Some(Session::Survey(old, next)) = self.app.take() else {
                unreachable!()
            };
            let race = start_race(old.into_boxed(), next)?;
            self.app = Some(Session::Race(race));
        }
        let clock = &self.clock;
        self.mock.increment(CuDuration::from_micros(TICK_US));
        let mut result = None;
        macro_rules! run {
            ($app:ident,$mission:ident) => {
                $app.run_one_iteration(&mut |event| match event {
                    $mission::SimStep::Laser(CuTaskCallbackState::Process(_, out)) => {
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
                    $mission::SimStep::VescRxFeedback { msg: out, .. } => {
                        out.metadata.process_time.start = clock.now().into();
                        out.metadata.process_time.end = clock.now().into();
                        out.tov = Tov::Time(clock.now());
                        out.set_payload(feedback);
                        SimOverride::ExecutedBySim
                    }
                    $mission::SimStep::VescTxDrive { msg, .. } => {
                        result = msg.payload().copied();
                        SimOverride::ExecutedBySim
                    }
                    _ => SimOverride::ExecuteByRuntime,
                })
            };
        }
        match self.app.as_mut().ok_or("Driver is idle")? {
            Session::Survey(app, _) => run!(app, survey),
            Session::Race(app) => run!(app, race),
        }?;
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
