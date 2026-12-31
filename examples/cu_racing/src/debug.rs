//! Capture a bounded headless drive, then serve the race mission alone.
use crate::{car::HZ, missions::*, navigation, resume, track};
use cu29::prelude::*;
use cu29::replay::{ReplayArgs, ReplayDefaults, serve_remote_debug};
use std::path::Path;
use std::sync::{Arc, Mutex};

#[path = "fixture.rs"]
mod fixture;

fn record(log: &Path) -> CuResult<()> {
    let survey = log.with_file_name("debug-survey.copper");
    if survey == log {
        return Err("Choose a race log distinct from debug-survey.copper".into());
    }
    if let Some(dir) = log.parent() {
        std::fs::create_dir_all(dir)
            .map_err(|e| CuError::new_with_cause("create racing log directory", e))?;
    }
    let (mut app, _) = fixture::spawn_fixture(Some(track::spawn));
    app.init_resource::<bevy::prelude::ButtonInput<bevy::prelude::KeyCode>>()
        .insert_resource(navigation::RaceRecording([
            cu29::supervisor::open_log(&survey, Some(32 << 20))?,
            cu29::supervisor::open_log(log, Some(32 << 20))?,
        ]));
    crate::driving(&mut app);
    resume::restart(app.world_mut());
    for _ in 0..5 * HZ as usize {
        app.update();
        if app
            .world()
            .non_send::<navigation::Pilot>()
            .sensors
            .as_ref()
            .is_some_and(|s| s.has_track())
        {
            fixture::advance(&mut app, HZ as usize);
            return Ok(());
        }
    }
    Err("Survey did not hand off to the race mission".into())
}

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

pub(super) fn run(args: ReplayArgs, capture: bool) -> CuResult<()> {
    let cli = args.resolve(&ReplayDefaults::new(
        "logs/debug-race.copper",
        "logs/replay.copper",
    ));
    if capture {
        record(&cli.log_base)?;
    }
    let Some(base) = cli.debug_base else {
        return Ok(());
    };
    serve_remote_debug::<RaceApp, RecordedRace, Callback, _, NoopSectionStorage, NoopLogger, _>(
        &base,
        &cli.log_base,
        |_| {
            let (clock, mock) = RobotClock::mock();
            let app = RaceApp::builder()
                .with_clock(clock.clone())
                .with_logger::<NoopSectionStorage, NoopLogger>(Arc::new(Mutex::new(
                    NoopLogger::new(),
                )))
                .with_sim_callback(&mut |_| SimOverride::ExecuteByRuntime)
                .build()?;
            Ok((app.into_inner(), clock, mock))
        },
        callback,
        cu29::simulation::recorded_copperlist_timestamp,
    )
}
