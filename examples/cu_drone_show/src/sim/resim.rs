//! Serve one recorded show through the single-drone and distributed debug APIs.
use super::*;
use crate::formation::PAD_Y;
use crate::link::Membership;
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
    let drones = Controller::subsystem().id().expect("configured subsystem");
    let ground = crate::link::GroundReplay::subsystem()
        .id()
        .expect("configured subsystem");
    Ok(DistributedReplayPlan::builder("multi_copper.ron")?
        .discover_logs_under(root)?
        .register_debug::<Controller>(drones)?
        .project_cached::<default::CuStampedDataSet, _>(drones, "drone-show/sighting/v1", |cl| {
            let obs = cl.msgs.get_traffic_output_1().payload()?;
            let election = cl.msgs.get_consensus_output_2().payload();
            Some(Sighting {
                position_m: obs.motion.metres().to_array(),
                tick: obs.tick,
                term: election.map_or(0, |vote| vote.term),
                leader: election.and_then(|vote| vote.leader),
            })
        })?
        .register_debug::<crate::link::GroundReplay>(ground)?
        .project_cached::<crate::link::GroundData, _>(ground, "drone-show/membership/v1", |cl| {
            cl.msgs.get_zenoh_rx_membership().payload().copied()
        })?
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

pub fn serve(create_index: bool) -> CuResult<()> {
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
        .with_recorded_index(create_index)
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

#[derive(Clone, Copy, cu29::bincode::Encode, cu29::bincode::Decode)]
#[bincode(crate = "cu29::bincode")]
struct Sighting {
    position_m: [f32; 3],
    tick: u64,
    term: u64,
    leader: Option<u8>,
}

struct Formation {
    roster: Option<Membership>,
    drones: [Option<Sighting>; COUNT],
    tick: u64,
    term: u64,
}

impl Formation {
    fn new() -> Self {
        Self {
            roster: None,
            drones: [None; COUNT],
            tick: 0,
            term: 0,
        }
    }

    fn observe(&mut self, id: usize, sample: Sighting) {
        self.tick = self.tick.max(sample.tick);
        self.term = self.term.max(sample.term);
        self.drones[id] = Some(sample);
    }

    fn departed(&self, id: usize) -> bool {
        // Causal navigation can leave ground at an earlier command and a
        // stopped drone at its last send. Only the show tick advances across both.
        //
        // Before the first traffic observation, discovery may still be partial.
        (self.tick > 0 && self.roster.is_some_and(|view| !view.contains(id as u32)))
            || self.drones[id].is_some_and(|s| self.tick - s.tick > u64::from(HZ / 5))
    }

    fn marker(&self, id: usize) -> Option<(Vec3, [u8; 3])> {
        if self.departed(id) {
            let slot = (0..id).filter(|&i| self.departed(i)).count();
            let x = (slot % 25) as f32 * 1.5 - 18.;
            let z = 16. + (slot / 25) as f32 * 2.;
            return Some((Vec3::new(x, 0., z), [255, 60, 60]));
        }
        let sample = self.drones[id]?;
        let color = if sample.term == self.term && sample.leader == Some(id as u8) {
            [255, 220, 0]
        } else {
            [185, 194, 245]
        };
        Some((Vec3::from_array(sample.position_m) - Vec3::Y * PAD_Y, color))
    }
}

fn formation(scene: &mut cu29::remote_debug::SystemScene) -> CuResult<()> {
    use cu_rerun::rerun;
    scene.log("", &rerun::ViewCoordinates::RIGHT_HAND_Y_UP())?;
    // The grid is the pad plane. A fixed show perimeter gives Rerun a
    // ground reference and stable horizontal bounds even during takeoff.
    let perimeter = (0..=64)
        .map(|i| {
            let (sin, cos) = (std::f32::consts::TAU * i as f32 / 64.).sin_cos();
            [30. * cos, 0., 30. * sin]
        })
        .collect::<Vec<_>>();
    scene.log(
        "perimeter",
        &rerun::LineStrips3D::new([perimeter])
            .with_colors([[70, 83, 110]])
            .with_radii([rerun::Radius::new_ui_points(0.75)]),
    )?;
    let mut frame = Formation::new();
    let ground = crate::link::GroundReplay::subsystem()
        .id()
        .expect("configured subsystem");
    let drones = Controller::subsystem().id().expect("configured subsystem");
    scene.each(ground, |station| {
        frame.roster = station.latest::<Membership>(u64::MAX).copied();
        Ok(())
    })?;
    scene.each(drones, |vehicle| {
        if let Some(&sample) = vehicle.latest::<Sighting>(u64::MAX) {
            frame.observe(vehicle.instance_id() as usize, sample);
        }
        Ok(())
    })?;
    scene.each(drones, |vehicle| {
        if let Some((position, color)) = frame.marker(vehicle.instance_id() as usize) {
            vehicle.log(
                "position",
                &rerun::Points3D::new([position.to_array()])
                    .with_radii([rerun::Radius::new_ui_points(4.)])
                    .with_colors([color]),
            )?;
        }
        Ok(())
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn departures_override_leadership_and_keep_separate_ground_slots() {
        let mut frame = Formation::new();
        let leader = Sighting {
            position_m: [0.; 3],
            tick: 12,
            term: 1,
            leader: Some(3),
        };
        frame.roster = Some(Membership::default());
        assert_eq!(frame.marker(3), None);
        frame.roster = None;
        frame.observe(3, leader);
        assert_eq!(frame.marker(3), Some((Vec3::Y * -PAD_Y, [255, 220, 0])));
        assert_eq!(frame.marker(4), None);

        let mut roster = Membership::default();
        for id in 0..COUNT as u32 {
            roster.set(id, id != 3 && id != 4);
        }
        frame.roster = Some(roster);
        let (first, color) = frame.marker(3).unwrap();
        let (second, _) = frame.marker(4).unwrap();
        assert_eq!(color, [255, 60, 60]);
        assert_eq!(first.y, 0.);
        assert_eq!(second.y, 0.);
        assert_ne!(first.x, second.x);
    }

    #[test]
    fn stopped_cursor_expires_against_the_show_and_a_new_term_supersedes_it() {
        let mut frame = Formation::new();
        let old = Sighting {
            position_m: [0.; 3],
            tick: 1,
            term: 1,
            leader: Some(3),
        };
        frame.observe(3, old);
        let new = Sighting {
            tick: 1 + u64::from(HZ / 5),
            term: 2,
            leader: Some(7),
            ..old
        };
        frame.observe(7, new);
        assert_eq!(frame.marker(3).unwrap().1, [185, 194, 245]);
        assert_eq!(frame.marker(7).unwrap().1, [255, 220, 0]);
        frame.observe(
            7,
            Sighting {
                tick: new.tick + 1,
                ..new
            },
        );
        assert_eq!(frame.marker(3).unwrap().1, [255, 60, 60]);
    }
}
