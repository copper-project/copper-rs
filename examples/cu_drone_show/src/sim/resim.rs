//! Serve one recorded show through the single-drone and distributed debug APIs.
use super::*;
use cu29::distributed_replay::{DistributedReplayBuilder, DistributedReplayPlan, Inventory};
use cu29::remote_debug::{RemoteDebugPaths, RemoteDebugZenohServer};
use std::path::Path;

fn callback(
    cl: &default::CuList,
    _: RobotClock,
    _: RobotClockMock,
) -> Box<dyn for<'a> FnMut(default::SimStep<'a>) -> SimOverride + '_> {
    Box::new(move |step| replay_step(step, cl))
}

pub(super) fn plan(root: &Path) -> CuResult<DistributedReplayBuilder> {
    Ok(DistributedReplayPlan::builder("multi_copper.ron")?
        .discover_logs_under(root)?
        .register_debug::<Controller>("drone")?
        .register_debug::<crate::link::GroundReplay>("ground")?
        .inventory(Inventory::Declared))
}

pub fn serve(dir: &Path, base: &str) -> CuResult<()> {
    cu29::replay::ensure_log_family_exists(&dir.join("ground-0.copper"))?;
    let root = dir
        .canonicalize()
        .map_err(|e| CuError::new_with_cause("Cannot resolve show directory", e))?;
    let mut server =
        RemoteDebugZenohServer::<Controller, _, _, _, NoopSectionStorage, NoopLogger, _>::new(
            RemoteDebugPaths::new(base),
            |params| {
                let path = Path::new(&params.log_base);
                let id = (0..COUNT)
                    .find(|id| path == root.join(format!("drone-{id}.copper")))
                    .ok_or_else(|| {
                        CuError::from("Expected an absolute drone log base in this show")
                    })?;
                let (clock, mock) = RobotClock::mock();
                let app = Controller::builder()
                    .with_clock(clock.clone())
                    .with_instance_id(id as u32)
                    .with_sim_callback(&mut lifecycle)
                    .build()?
                    .into_inner();
                Ok((app, clock, mock))
            },
            callback,
            cu29::simulation::recorded_copperlist_timestamp,
        )?
        .with_distributed_replay({
            let root = root.clone();
            move |requested| {
                if requested
                    .canonicalize()
                    .map_err(|e| CuError::new_with_cause("Cannot resolve show directory", e))?
                    != root
                {
                    return Err(CuError::from("Expected the selected show directory"));
                }
                plan(&root)
            }
        });
    server.serve_until_stopped()
}
