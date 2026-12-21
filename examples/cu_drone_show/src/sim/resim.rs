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
        .register_debug::<Controller>(Controller::subsystem().id().expect("configured subsystem"))?
        .project::<default::CuStampedDataSet, _>(
            Controller::subsystem().id().expect("configured subsystem"),
            |cl| {
                cl.msgs
                    .get_traffic_output_1()
                    .payload()
                    .map(|obs| obs.motion.metres().to_array())
            },
        )?
        .register_debug::<crate::link::GroundReplay>(
            crate::link::GroundReplay::subsystem()
                .id()
                .expect("configured subsystem"),
        )?
        .inventory(Inventory::Declared))
}

fn drone_replay(id: u32) -> CuResult<(Controller, RobotClock, RobotClockMock)> {
    let (clock, mock) = RobotClock::mock();
    let app = Controller::builder()
        .with_clock(clock.clone())
        .with_instance_id(id)
        .with_sim_callback(&mut lifecycle)
        .build()?
        .into_inner();
    Ok((app, clock, mock))
}

pub fn serve() -> CuResult<()> {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("logs");
    cu29::replay::ensure_log_family_exists(&dir.join("ground-0.copper"))
        .map_err(|err| err.add_cause("Run `just record` first"))?;
    let root = dir
        .canonicalize()
        .map_err(|e| CuError::new_with_cause("Cannot resolve show directory", e))?;
    let mut server =
        RemoteDebugZenohServer::<Controller, _, _, _, NoopSectionStorage, NoopLogger, _>::new(
            RemoteDebugPaths::new("copper/examples/cu_drone_show/system/debug/v1"),
            |params| {
                let path = Path::new(&params.log_base);
                let id = (0..COUNT)
                    .find(|id| path == root.join(format!("drone-{id}.copper")))
                    .ok_or_else(|| {
                        CuError::from("Expected an absolute drone log base in this show")
                    })?;
                drone_replay(id as u32)
            },
            callback,
            cu29::simulation::recorded_copperlist_timestamp,
        )?
        .with_distributed_log_root(&root)
        .with_local_replay::<Controller, _, _, _, NoopSectionStorage, NoopLogger, _>(
            |participant, _| drone_replay(participant.instance_id),
            callback,
            cu29::simulation::recorded_copperlist_timestamp,
        )?
        .with_local_replay::<crate::link::GroundReplay, _, _, _, NoopSectionStorage, NoopLogger, _>(
            |_, _| crate::link::ground_replay(),
            crate::link::ground_callback,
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
        })
        .with_system_view(
            cu29::remote_debug::SystemView::spatial_3d("formation", "Formation"),
            formation,
        )?;
    server.serve_until_stopped()
}

fn formation(scene: &mut cu29::remote_debug::SystemScene) -> CuResult<()> {
    use cu_rerun::rerun;
    scene.log("", &rerun::ViewCoordinates::RIGHT_HAND_Y_UP())?;
    scene.each(
        Controller::subsystem().id().expect("configured subsystem"),
        |vehicle| {
            if let Some(&xyz) = vehicle.latest::<[f32; 3]>(200_000_000) {
                vehicle.log(
                    "position",
                    &rerun::Points3D::new([xyz])
                        .with_radii([rerun::Radius::new_ui_points(4.)])
                        .with_colors([[185, 194, 245]]),
                )?;
            }
            Ok(())
        },
    )
}
