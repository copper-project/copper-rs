//! Measure the local debug API against a fresh recording of the stress graph.
use cu29::prelude::*;
use std::time::Instant;

#[path = "../src/tasks.rs"]
pub mod tasks;

mod record {
    use super::tasks;
    use cu29::prelude::*;
    #[copper_runtime(config = "benchmark.ron")]
    struct Recorder {}
    pub(super) fn write(path: &std::path::Path, config: CuConfig) -> CuResult<()> {
        let (clock, mock) = RobotClock::mock();
        let app = Recorder::builder()
            .with_clock(clock)
            .with_config(config)
            .with_log_path(path, Some(1024 * 1024 * 1024))?
            .build()?;
        let mut app = app.start()?;
        for _ in 0..super::COUNT {
            mock.increment(CuDuration::from_millis(10));
            app.run_one_iteration()?;
        }
        app.stop()?;
        Ok(())
    }
}

#[copper_runtime(config = "benchmark.ron", sim_mode = true)]
struct App {}

const COUNT: usize = 2048;

fn replay(
    cl: &default::CuList,
    _: RobotClock,
    _: RobotClockMock,
) -> Box<dyn for<'a> FnMut(default::SimStep<'a>) -> SimOverride + '_> {
    Box::new(move |step| match step {
        default::SimStep::Src(CuTaskCallbackState::Process(_, output)) => {
            *output = cl.msgs.get_src_output().clone();
            SimOverride::ExecutedBySim
        }
        default::SimStep::Sink(CuTaskCallbackState::Process(..)) => SimOverride::ExecutedBySim,
        _ => SimOverride::ExecuteByRuntime,
    })
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let dir = tempfile::tempdir_in(".")?;
    let path = dir.path().join("debug.copper");
    let mut config = CuConfig::deserialize_ron(&App::original_config())?;
    let logging = config.logging.get_or_insert_with(Default::default);
    logging.section_size_mib = Some(4);
    logging.keyframe_interval = Some(64);
    let mut lifecycle = |_: default::SimStep| SimOverride::ExecuteByRuntime;
    record::write(&path, config)?;
    assert!(UnifiedLoggerRead::new(&path)?.raw_main_header().clean_close);
    for pass in 0..8 {
        let (clock, mock) = RobotClock::mock();
        let app = App::builder()
            .with_clock(clock.clone())
            .with_sim_callback(&mut lifecycle)
            .build()?
            .into_inner();
        let start = Instant::now();
        let mut session =
            CuDebugSession::<_, _, _, _, NoopSectionStorage, NoopLogger>::from_log_with_cache_cap(
                &path,
                app,
                clock,
                mock,
                replay,
                cu29::simulation::recorded_copperlist_timestamp,
                4,
            )?;
        let open = start.elapsed();
        assert_eq!(session.total_entries(), COUNT);
        let start = Instant::now();
        let outcome = session.goto_cl(0)?;
        assert_eq!(outcome.culistid, 0);
        for id in 1..COUNT {
            assert_eq!(session.step(1)?.culistid, id as u64);
        }
        let sequential = start.elapsed();
        let before = session.section_cache_stats();
        // Repeat the same access pattern for timeline reads and stateful seeks.
        let mut seed = 42u32;
        let indices: [usize; 256] = std::array::from_fn(|_| {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (seed >> 16) as usize % COUNT
        });
        let mut samples = Vec::with_capacity(indices.len());
        for index in indices {
            let start = Instant::now();
            let cl = session.cl_at(index)?.unwrap();
            samples.push(start.elapsed());
            assert_eq!(
                cl.msgs.get_src_output().payload().unwrap().marker,
                index as u64
            );
        }
        let misses = session.section_cache_stats().misses - before.misses;
        println!(
            "pass={pass} open_ms={:.3} step_ms={:.3} misses={misses}",
            open.as_secs_f64() * 1000.,
            sequential.as_secs_f64() * 1000.
        );
        report("cl_at", &mut samples);
        samples.clear();
        for index in indices {
            let start = Instant::now();
            let outcome = session.goto_cl(index as u64)?;
            samples.push(start.elapsed());
            assert_eq!(outcome.culistid, index as u64);
        }
        report("goto_cl", &mut samples);
    }
    Ok(())
}

fn report(operation: &str, samples: &mut [std::time::Duration]) {
    samples.sort_unstable();
    let percentile = |p: usize| samples[(samples.len() * p).div_ceil(100) - 1].as_micros();
    println!(
        "{operation} p50_us={} p95_us={} p99_us={}",
        percentile(50),
        percentile(95),
        percentile(99)
    );
}
