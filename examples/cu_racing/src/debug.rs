//! Serve both missions from the simulator recording.
use crate::missions::*;
use cu29::prelude::*;
use cu29::remote_debug::{RemoteDebugPaths, RemoteDebugZenohServer};
use cu29::replay::{ReplayArgs, ReplayDefaults, ensure_log_family_exists};
use std::sync::{Arc, Mutex};

type Recorded = CopperList<RecordedRace>;
type Callback = for<'a> fn(
    &'a Recorded,
    RobotClock,
    RobotClockMock,
) -> Box<dyn for<'z> FnMut(RaceStep<'z>) -> SimOverride + 'a>;

fn callback<'a>(
    recorded: &'a Recorded,
    _: RobotClock,
    _: RobotClockMock,
) -> Box<dyn for<'z> FnMut(RaceStep<'z>) -> SimOverride + 'a> {
    Box::new(move |step| match step {
        // The background search is asynchronous. Reuse its published line.
        RaceStep::Line(_) => recorded_replay_step(step, recorded),
        _ => recorded_debug_replay_step(step, recorded),
    })
}

fn survey_callback<'a>(
    recorded: &'a CopperList<RecordedSurvey>,
    _: RobotClock,
    _: RobotClockMock,
) -> Box<dyn for<'z> FnMut(SurveyStep<'z>) -> SimOverride + 'a> {
    Box::new(move |step| survey_step(step, recorded))
}

pub(super) fn run(args: ReplayArgs) -> CuResult<()> {
    let cli = args.resolve(&ReplayDefaults::new(
        "logs/racer.copper",
        "logs/replay.copper",
    ));
    let Some(base) = cli.debug_base else {
        return Ok(());
    };
    ensure_log_family_exists(&cli.log_base)?;
    RemoteDebugZenohServer::<RaceApp, RecordedRace, Callback, _, NoopSectionStorage, NoopLogger, _>::new(
        RemoteDebugPaths::new(&base),
        |_| {
            let (clock, mock) = RobotClock::mock();
            let app = RaceApp::builder()
                .with_clock(clock.clone())
                .with_logger::<NoopSectionStorage, NoopLogger>(Arc::new(Mutex::new(NoopLogger::new())))
                .with_sim_callback(&mut |_| SimOverride::ExecuteByRuntime)
                .build()?;
            Ok((app.into_inner(), clock, mock))
        },
        callback,
        cu29::simulation::recorded_copperlist_timestamp,
    )?
    .with_mission_replay::<SurveyApp, RecordedSurvey, _, _, NoopSectionStorage, NoopLogger, _>(
        |_| {
            let (clock, mock) = RobotClock::mock();
            let app = SurveyApp::builder()
                .with_clock(clock.clone())
                .with_logger::<NoopSectionStorage, NoopLogger>(Arc::new(Mutex::new(NoopLogger::new())))
                .with_sim_callback(&mut |_| SimOverride::ExecuteByRuntime)
                .build()?;
            Ok((app.into_inner(), clock, mock))
        },
        survey_callback,
        cu29::simulation::recorded_copperlist_timestamp,
    )?
    .serve_until_stopped()
}
