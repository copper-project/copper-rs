//! `threads: auto` sizes each pool from the background tasks of the running mission.
#![cfg(feature = "std")]

use cu29::prelude::*;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::thread::sleep;
use std::time::{Duration, Instant};

/// Pool size seen from inside each background task, indexed by its `slot`.
static POOL_SIZES: [AtomicUsize; 4] = [const { AtomicUsize::new(0) }; 4];

#[derive(Reflect)]
struct Source;

impl Freezable for Source {}

impl CuSrcTask for Source {
    type Resources<'r> = ();
    type Output<'m> = output_msg!(u32);

    fn new(_config: Option<&ComponentConfig>, _resources: Self::Resources<'_>) -> CuResult<Self> {
        Ok(Self)
    }

    fn process(&mut self, _ctx: &CuContext, output: &mut Self::Output<'_>) -> CuResult<()> {
        output.set_payload(1);
        Ok(())
    }
}

#[derive(Reflect)]
struct Probe {
    slot: usize,
}

impl Freezable for Probe {}

impl CuTask for Probe {
    type Resources<'r> = ();
    type Input<'m> = input_msg!(u32);
    type Output<'m> = output_msg!(u32);

    fn new(config: Option<&ComponentConfig>, _resources: Self::Resources<'_>) -> CuResult<Self> {
        let config = config.ok_or_else(|| CuError::from("Missing config"))?;
        let slot = config
            .get::<u32>("slot")?
            .ok_or_else(|| CuError::from("Missing slot"))?;
        Ok(Self {
            slot: slot as usize,
        })
    }

    fn process(
        &mut self,
        _ctx: &CuContext,
        _input: &Self::Input<'_>,
        _output: &mut Self::Output<'_>,
    ) -> CuResult<()> {
        POOL_SIZES[self.slot].store(cu29::rayon::current_num_threads(), Ordering::Relaxed);
        Ok(())
    }
}

#[copper_runtime(config = "tests/auto_thread_pools.ron")]
struct App {}

/// Waits for the background tasks in `slots` to run, then returns every pool size.
fn pool_sizes(slots: &[usize]) -> [usize; 4] {
    let deadline = Instant::now() + Duration::from_secs(10);
    while slots
        .iter()
        .any(|slot| POOL_SIZES[*slot].load(Ordering::Relaxed) == 0)
    {
        assert!(Instant::now() < deadline, "background tasks did not run");
        sleep(Duration::from_millis(1));
    }
    std::array::from_fn(|slot| POOL_SIZES[slot].swap(0, Ordering::Relaxed))
}

#[test]
fn auto_threads_follow_the_running_mission() -> CuResult<()> {
    let logs = tempfile::tempdir().expect("create log directory");

    let app = busy::App::builder()
        .with_log_path(logs.path().join("busy.copper"), Some(1024 * 1024))?
        .build()?;
    let mut running = app.start()?;
    running.run_one_iteration()?;
    assert_eq!(pool_sizes(&[0, 1, 2, 3]), [3, 3, 3, 1]);
    drop(running.stop()?);

    let app = quiet::App::builder()
        .with_log_path(logs.path().join("quiet.copper"), Some(1024 * 1024))?
        .build()?;
    let mut running = app.start()?;
    running.run_one_iteration()?;
    assert_eq!(pool_sizes(&[0, 3]), [1, 0, 0, 1]);
    drop(running.stop()?);
    Ok(())
}
