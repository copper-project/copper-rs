//! Copper racing graph with simulation overrides at the physical endpoints.
use crate::car::Controls;
use crate::lidar::{SimLaser, scan_time};
#[cfg(any(test, feature = "twin", target_arch = "wasm32"))]
use crate::mapping::localization::VehicleState;
use crate::sensors::{TICK_US, feedback, specific_force};
#[cfg(any(test, feature = "twin", target_arch = "wasm32"))]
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

#[cfg(all(feature = "debug", not(any(test, feature = "pursuit"))))]
pub(crate) use race::{
    CuStampedDataSet as RecordedRace, RacingApp as RaceApp, SimStep as RaceStep,
    recorded_debug_replay_step, recorded_replay_step,
};
#[cfg(all(feature = "debug", not(any(test, feature = "pursuit"))))]
pub(crate) use survey::{
    CuStampedDataSet as RecordedSurvey, RacingApp as SurveyApp, SimStep as SurveyStep,
    recorded_debug_replay_step as survey_step,
};

#[cfg(not(target_arch = "wasm32"))]
pub(crate) use skidpad::{
    CuStampedDataSet as SkidpadData, RacingApp as SkidpadApp, SimStep as SkidpadStep,
};

#[cfg(not(any(test, target_arch = "wasm32")))]
type DriverStorage = memmap::MmapSectionStorage;
#[cfg(any(test, target_arch = "wasm32"))]
type DriverStorage = NoopSectionStorage;
#[cfg(not(any(test, target_arch = "wasm32")))]
type DriverLogger = UnifiedLoggerWrite;
#[cfg(any(test, target_arch = "wasm32"))]
type DriverLogger = NoopLogger;

type Running<A, S, L> = app::CuSimAppLifecycle<S, L, A, app::Running>;
type Ready<S, L> = app::CuSimAppLifecycle<S, L, race::RacingApp, app::Initialized>;

pub enum Session<Survey, Race, Next> {
    Survey(Survey, Next),
    Race(Race),
}
type Driver<S, L> =
    Session<Running<survey::RacingApp, S, L>, Running<race::RacingApp, S, L>, Ready<S, L>>;
#[cfg(feature = "twin")]
pub type Replay =
    Session<Box<survey::RacingApp>, Box<race::RacingApp>, Ready<NoopSectionStorage, NoopLogger>>;

#[cfg(feature = "twin")]
pub type SurveyData = survey::CuStampedDataSet;
#[cfg(feature = "twin")]
pub type RaceData = race::CuStampedDataSet;

#[cfg(feature = "twin")]
type Publisher = Option<crate::twin::Publisher>;
#[cfg(not(feature = "twin"))]
type Publisher = ();

#[cfg(feature = "twin")]
pub const SURVEY: u32 = <survey::RacingApp as cu29::logstream::twin::LiveReplay>::MISSION_INDEX;
#[cfg(feature = "twin")]
pub const RACE: u32 = <race::RacingApp as cu29::logstream::twin::LiveReplay>::MISSION_INDEX;
macro_rules! lifecycle {
    ($mission:ident,$tx:expr) => {
        &mut |step| {
            #[cfg(feature = "twin")]
            if let $mission::SimStep::MissionLifecycle { mission, record } = step
                && let Some(tx) = $tx
            {
                tx.lifecycle(mission, &record);
            }
            #[cfg(not(feature = "twin"))]
            let _ = (step, &$tx);
            SimOverride::ExecuteByRuntime
        }
    };
}

fn prepare<S: SectionStorage + 'static, L: UnifiedLogWrite<S> + 'static>(
    clock: RobotClock,
    tx: &mut Publisher,
    frame: Option<&KeyFrame>,
    logger: Arc<Mutex<L>>,
) -> CuResult<Driver<S, L>> {
    // Construct in driving order so log indices follow survey, then race, on each reset.
    let mut survey = survey::RacingApp::builder()
        .with_clock(clock.clone())
        .with_logger::<S, L>(logger.clone())
        .with_sim_callback(lifecycle!(survey, tx))
        .build()?;
    let next = race::RacingApp::builder()
        .with_clock(clock)
        .with_logger::<S, L>(logger)
        .with_sim_callback(lifecycle!(race, tx))
        .build()?;
    if let Some(frame) = frame {
        // This is a fresh recording. Both the sender and Twin start at list zero.
        survey.restore_keyframe(frame)?;
    }
    Ok(Session::Survey(survey.start(lifecycle!(survey, tx))?, next))
}

fn start_race<S: SectionStorage + 'static, L: UnifiedLogWrite<S> + 'static>(
    mut old: Box<survey::RacingApp>,
    mut next: Ready<S, L>,
    tx: &mut Publisher,
) -> CuResult<Running<race::RacingApp, S, L>> {
    next.inner_mut()
        .migrate_from_survey(&mut old, lifecycle!(survey, tx))?;
    drop(old);
    Ok(next.start(lifecycle!(race, tx))?)
}

#[cfg(feature = "twin")]
impl Replay {
    pub fn new(start: CuTime) -> CuResult<(Self, cu29::clock::RobotClockMock)> {
        let (clock, mock) = RobotClock::mock();
        #[cfg(feature = "survey-keyframe")]
        let frame = (start != CuTime::default()).then(|| crate::resume::snapshot().keyframe);
        #[cfg(not(feature = "survey-keyframe"))]
        let frame: Option<KeyFrame> = None;
        if frame.as_ref().map_or(CuTime::default(), |f| f.timestamp) != start {
            return Err("Twin needs the same survey keyframe as the simulator".into());
        }
        mock.set_value(start.as_nanos());
        let Session::Survey(app, next) = prepare(
            clock,
            &mut None,
            frame.as_ref(),
            Arc::new(Mutex::new(NoopLogger::new())),
        )?
        else {
            unreachable!()
        };
        Ok((Self::Survey(app.into_boxed(), next), mock))
    }

    pub fn into_race(self) -> CuResult<Self> {
        let Self::Survey(old, next) = self else {
            return Err("Duplicate race start".into());
        };
        Ok(Self::Race(start_race(old, next, &mut None)?.into_boxed()))
    }
}

// Only the viewer and tests need a combined view. The graph owns all buffers.
#[cfg(any(test, feature = "twin", target_arch = "wasm32"))]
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
    #[cfg(all(
        any(feature = "twin", target_arch = "wasm32"),
        not(feature = "pursuit")
    ))]
    controller: Option<&'a crate::control::race::Mpcc>,
}

#[cfg(any(test, feature = "twin", target_arch = "wasm32"))]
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
                    #[cfg(any(feature = "twin", target_arch = "wasm32"))]
                    if !view.stopped {
                        view.controller = Some(&app.tasks().7);
                    }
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

#[cfg(all(
    any(feature = "twin", target_arch = "wasm32"),
    not(feature = "pursuit")
))]
impl MissionView<'_> {
    /// Compute the forecast only when a viewer requests a new plan.
    pub(crate) fn predict_into(&self, prediction: &mut crate::optimizer::Prediction) {
        if let Some(controller) = self.controller {
            controller.predict_into(prediction);
        } else {
            *prediction = Default::default();
        }
    }
}

#[cfg(target_arch = "wasm32")]
impl Sensors {
    pub(crate) fn scan(&self) -> Option<(&Scan, Vec3, Quat)> {
        self.latest_scan.as_ref().map(|(scan, p, q)| (scan, *p, *q))
    }

    pub(crate) fn time_ms(&self) -> u64 {
        self.clock.now().as_millis()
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
    publisher: Publisher,
    #[cfg(test)]
    pub scan: Option<Scan>,
    #[cfg(target_arch = "wasm32")]
    latest_scan: Option<(Scan, Vec3, Quat)>,
    #[cfg(target_arch = "wasm32")]
    pub(crate) completed: u64,
    previous: Vec3,
    laser: SimLaser,
}

impl<S: SectionStorage + 'static, L: UnifiedLogWrite<S> + 'static> Drop for Sensors<S, L> {
    fn drop(&mut self) {
        if let Some(app) = self.app.take() {
            match app {
                Session::Survey(app, _) => {
                    let _ = app.stop(lifecycle!(survey, &mut self.publisher));
                }
                Session::Race(app) => {
                    let _ = app.stop(lifecycle!(race, &mut self.publisher));
                }
            }
        }
    }
}

/// Sensor history at the boundary immediately before the next physics tick.
pub(crate) struct SensorStart {
    pub frame: KeyFrame,
    pub previous: Vec3,
    pub laser: SimLaser,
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
    #[cfg(any(test, target_arch = "wasm32"))]
    pub fn mission(&self) -> MissionView<'_> {
        self.app.as_ref().unwrap().view().0
    }
    pub fn new(
        v: Vec3,
        initial: Option<Box<SensorStart>>,
        logger: Arc<Mutex<L>>,
        #[cfg(feature = "twin")] mut publisher: Option<crate::twin::Publisher>,
    ) -> CuResult<Self> {
        let (clock, mock) = RobotClock::mock();
        #[cfg(not(feature = "twin"))]
        let mut publisher = ();
        let frame = initial.as_ref().map(|start| &start.frame);
        if let Some(frame) = frame {
            mock.set_value(frame.timestamp.as_nanos());
        }
        let app = prepare(clock.clone(), &mut publisher, frame, logger)?;
        let (previous, laser) = match initial {
            Some(start) => (start.previous, start.laser),
            None => (v, SimLaser::default()),
        };
        Ok(Self {
            app: Some(app),
            clock,
            mock,
            publisher,
            #[cfg(test)]
            scan: None,
            #[cfg(target_arch = "wasm32")]
            latest_scan: None,
            #[cfg(target_arch = "wasm32")]
            completed: 0,
            previous,
            laser,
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
            let race = start_race(old.into_boxed(), next, &mut self.publisher)?;
            self.app = Some(Session::Race(race));
        }
        let clock = &self.clock;
        self.mock.increment(CuDuration::from_micros(TICK_US));
        let mut result = None;
        #[cfg(target_arch = "wasm32")]
        let mut completed_scan = None;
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
                    #[cfg(any(feature = "twin", target_arch = "wasm32"))]
                    $mission::SimStep::CopperListCompleted(list) => {
                        #[cfg(feature = "twin")]
                        if let Some(tx) = &mut self.publisher {
                            tx.capture(clock.now(), list);
                        }
                        #[cfg(target_arch = "wasm32")]
                        {
                            // Both missions schedule the laser first. Move its buffer only
                            // after every task has consumed it in this unlogged graph.
                            let laser: &mut CuMsg<Scan> = &mut list.msgs.0.0;
                            completed_scan = laser.payload_mut().take();
                            self.completed += 1;
                        }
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
        #[cfg(target_arch = "wasm32")]
        if let Some(scan) = completed_scan {
            let (view, _) = self.app.as_ref().unwrap().view();
            self.latest_scan = Some((scan, view.position, view.rotation));
        }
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
        None,
        cu29::supervisor::open_log(&log, Some(32 << 20)).unwrap(),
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
    let metadata = reader.application_metadata().unwrap().unwrap();
    let mut runs = Vec::new();
    let mut lists = false;
    let mut frames = false;
    for header in std::iter::from_fn(|| reader.raw_skip_section().ok())
        .take_while(|header| header.entry_type != UnifiedLogType::LastEntry)
        .filter(|header| header.used > 0)
    {
        if header.context.run_id != 0 && !runs.contains(&header.context) {
            runs.push(header.context);
        }
        lists |= header.entry_type == UnifiedLogType::CopperList;
        frames |= header.entry_type == UnifiedLogType::FrozenTasks;
    }
    assert_eq!(metadata.missions[runs[0].mission_index as usize], "survey");
    assert_eq!(metadata.missions[runs[1].mission_index as usize], "race");
    assert!(
        lists && frames,
        "expected recorded CopperLists and keyframes"
    );
}

#[cfg(all(test, feature = "survey-keyframe"))]
impl Sensors {
    /// End the headless fixture between ticks and freeze the survey graph in
    /// its generated restore order, including the simulated endpoints.
    pub(crate) fn finish_capture(&mut self) -> (KeyFrame, SimLaser, Vec3) {
        use cu29::curuntime::KeyFramesManager;
        let (tx, rx) = std::sync::mpsc::channel();
        #[derive(Debug)]
        struct Capture(std::sync::mpsc::Sender<KeyFrame>);
        impl WriteStream<KeyFrame> for Capture {
            fn log(&mut self, frame: &KeyFrame) -> CuResult<()> {
                self.0.send(frame.clone()).unwrap();
                Ok(())
            }
        }
        let Some(Session::Survey(app, _)) = self.app.take() else {
            panic!("expected an active survey");
        };
        let mut app = app.into_boxed();
        let runtime = app.copper_runtime_mut();
        let id = runtime.copperlists_manager.next_cl_id();
        let mut capture = KeyFramesManager::new(Some(Box::new(Capture(tx))), 1).unwrap();
        let (measurements, corridor, odometry, track, survey, brake, drive, laser) = &runtime.tasks;
        macro_rules! freeze {
            ($($task:expr),+) => {{
                capture.begin_capture_preallocation();
                $(capture.include_capture_capacity($task).unwrap();)+
                capture.finish_capture_preallocation().unwrap();
                capture.try_reset(id, &self.clock).unwrap();
                $(capture.freeze_any(id, $task).unwrap();)+
            }};
        }
        freeze!(
            laser,
            corridor,
            measurements,
            odometry,
            survey,
            track,
            brake,
            drive,
            &runtime.bridges.0
        );
        capture.end_of_processing(id).unwrap();
        (rx.try_recv().unwrap(), self.laser.clone(), self.previous)
    }
}
