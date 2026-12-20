//! Serve one recorded show through the single-drone and distributed debug APIs.
use super::*;
use cu29::distributed_replay::{DistributedReplayBuilder, DistributedReplayPlan, Inventory};
use cu29::remote_debug::{RemoteDebugPaths, RemoteDebugShmConfig, RemoteDebugZenohServer};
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
        .project::<default::CuStampedDataSet, _>("drone", |cl| {
            cl.msgs
                .get_traffic_output_1()
                .payload()
                .map(|obs| obs.motion.metres().to_array())
        })?
        .register_debug::<crate::link::GroundReplay>("ground")?
        .inventory(Inventory::Declared))
}

pub fn serve(dir: &Path, base: &str, linked: bool) -> CuResult<()> {
    cu29::replay::ensure_log_family_exists(&dir.join("ground-0.copper"))?;
    let root = dir
        .canonicalize()
        .map_err(|e| CuError::new_with_cause("Cannot resolve show directory", e))?;
    // The viewer maps both the group and the selected replay server. Leave
    // room for Zenoh metadata within the normal two-GiB locked-memory limit.
    let mut shm = RemoteDebugShmConfig::default();
    if linked {
        shm.pool_size_bytes = shm.pool_size_bytes.min(64 * 1024 * 1024);
    }
    let mut server = RemoteDebugZenohServer::<
        Controller,
        _,
        _,
        _,
        NoopSectionStorage,
        NoopLogger,
        _,
    >::new_with_shm_config(
        RemoteDebugPaths::new(base),
        |params| {
            let path = Path::new(&params.log_base);
            let id = (0..COUNT)
                .find(|id| path == root.join(format!("drone-{id}.copper")))
                .ok_or_else(|| CuError::from("Expected an absolute drone log base in this show"))?;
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
        shm,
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
    if linked {
        server = server
            .with_subsystem_replay("drone", format!("{base}/vehicle"))
            .with_subsystem_replay("ground", format!("{base}/station"));
    }
    server.serve_until_stopped()
}

fn formation(scene: &mut cu29::remote_debug::SystemScene) -> CuResult<()> {
    use cu_rerun::rerun;
    scene.log("", &rerun::ViewCoordinates::RIGHT_HAND_Y_UP())?;
    scene.each("drone", |vehicle| {
        if let Some(&xyz) = vehicle.latest::<[f32; 3]>(200_000_000) {
            vehicle.log(
                "position",
                &rerun::Points3D::new([xyz])
                    .with_radii([rerun::Radius::new_ui_points(4.)])
                    .with_colors([[185, 194, 245]]),
            )?;
        }
        Ok(())
    })
}
