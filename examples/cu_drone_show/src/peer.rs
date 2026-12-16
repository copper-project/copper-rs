//! One local view of the swarm. Only complete, canonical snapshots reach the solver.
use crate::{
    COUNT,
    epoch::{Command, Position},
    flight::ActiveTrack,
    link::{Membership, Positions, drone_sample},
};
use cu29::{bincode, prelude::*};

// A rejoining participant must supply a fresh position or motion sample.
pub fn latch_membership<'a, T>(
    membership: &'a mut CuLatchedState<Membership>,
    samples: &mut [Option<T>; COUNT],
    update: Option<&Membership>,
) -> Option<&'a Membership> {
    if let Some(view) = update {
        if let Some(previous) = membership.get() {
            for id in view.left_since(previous) {
                if let Some(slot) = samples.get_mut(id as usize) {
                    *slot = None;
                }
            }
        }
        membership.set(*view);
    }
    membership.get()
}

#[derive(
    Default,
    Debug,
    Clone,
    Reflect,
    serde::Serialize,
    serde::Deserialize,
    bincode::Encode,
    bincode::Decode,
)]
#[bincode(crate = "cu29::bincode")]
pub struct Snapshot {
    pub command: Command,
    pub members: Vec<(usize, [i32; 3])>,
    pub current: ActiveTrack,
}

#[derive(Reflect, bincode::Encode, bincode::Decode)]
#[reflect(from_reflect = false)]
#[bincode(crate = "cu29::bincode")]
pub struct PeerManager {
    membership: CuLatchedState<Membership>,
    command: Command,
    positions: [Option<[i32; 3]>; COUNT],
    current: ActiveTrack,
    emitted: bool,
}

impl Freezable for PeerManager {
    fn freeze<E: bincode::enc::Encoder>(
        &self,
        e: &mut E,
    ) -> Result<(), bincode::error::EncodeError> {
        bincode::Encode::encode(self, e)
    }
    fn thaw<D: bincode::de::Decoder>(
        &mut self,
        d: &mut D,
    ) -> Result<(), bincode::error::DecodeError> {
        *self = bincode::Decode::decode(d)?;
        Ok(())
    }
}

impl CuTask for PeerManager {
    type Resources<'r> = ();
    type Input<'m> = input_msg!('m, Position, Command, ActiveTrack, Positions, crate::planning::Control, Membership);
    type Output<'m> = output_msg!(Snapshot);
    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self {
            membership: CuLatchedState::new(),
            command: Command::default(),
            positions: [None; COUNT],
            current: None,
            emitted: true,
        })
    }
    fn process(
        &mut self,
        ctx: &CuContext,
        (local_position, command, active_track, peer_positions, control, membership): &Self::Input<
            '_,
        >,
        out: &mut Self::Output<'_>,
    ) -> CuResult<()> {
        out.clear_payload();
        let Some(view) = latch_membership(
            &mut self.membership,
            &mut self.positions,
            membership.payload(),
        ) else {
            return Ok(());
        };
        let Some(mut track) = active_track.payload().copied().flatten() else {
            return Ok(());
        };
        if let Some(&cmd) = command
            .payload()
            .filter(|cmd| cmd.epoch > self.command.epoch && cmd.epoch > track.epoch)
        {
            // All receivers solve at the trigger phase, even if commands arrive on different ticks.
            let advancing = control.payload().is_some_and(|control| control.advance);
            let sample_tick = crate::epoch::flight_tick(ctx).saturating_sub(u64::from(advancing));
            track.tick = track
                .tick
                .saturating_sub(sample_tick.saturating_sub(cmd.start_tick));
            self.command = cmd;
            self.current = Some(track);
            self.positions.fill(None);
            self.emitted = false;
        }
        if self.emitted || self.command.epoch <= track.epoch {
            return Ok(());
        }
        let own = ctx.instance_id() as usize;
        if let Some(p) = local_position
            .payload()
            .filter(|p| p.epoch == self.command.epoch)
        {
            self.positions[own] = Some(p.xyz);
        }
        for sample in peer_positions
            .payload()
            .into_iter()
            .flat_map(|batch| &batch.0)
        {
            if let Some((sender, p)) = drone_sample(ctx.subsystem_code(), sample)
                && sender != own
                && p.epoch == self.command.epoch
                && view.contains(sender as u32)
            {
                self.positions[sender].get_or_insert(p.xyz);
            }
        }
        let visible = || {
            view.members()
                .map(|id| id as usize)
                .take_while(|&id| id < COUNT)
        };
        if !view.contains(own as u32) || visible().any(|id| self.positions[id].is_none()) {
            return Ok(());
        }
        let members = visible()
            .filter_map(|id| self.positions[id].map(|xyz| (id, xyz)))
            .collect();
        out.set_payload(Snapshot {
            command: self.command,
            members,
            current: self.current,
        });
        out.tov = peer_positions.tov;
        self.emitted = true;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{flight::Track, planning::Control};

    #[test]
    fn peer_samples_require_a_drone_origin_in_the_inventory() {
        let mut msg = CuMsg::new(Some(42u32));
        assert_eq!(drone_sample(3, &msg), None);
        msg.metadata.set_origin(CuMsgOrigin {
            subsystem_code: 3,
            instance_id: 2,
            cl_id: 1,
        });
        assert_eq!(drone_sample(3, &msg), Some((2, &42)));
        assert_eq!(drone_sample(4, &msg), None);
        msg.metadata.origin.as_mut().unwrap().instance_id = COUNT as u32;
        assert_eq!(drone_sample(3, &msg), None);
    }

    #[test]
    fn complete_snapshot_is_emitted_once_and_excludes_departures() {
        let (clock, _) = RobotClock::mock();
        let ctx = CuContext::from_runtime_metadata(clock, 0, 0, 0, &[]);
        let mut peers = PeerManager::new(None, ()).unwrap();
        let command = CuMsg::new(Some(Command {
            epoch: 4,
            ..Default::default()
        }));
        let track = CuMsg::new(Some(Some(Track::opening(0))));
        let control = CuMsg::new(Some(Control::default()));
        let position = |epoch, x| Position {
            epoch,
            xyz: [x, 0, 0],
            attempt: 0,
        };
        let received = |values: &[(usize, u64, i32)]| {
            let mut batch = Positions::default();
            for &(sender, epoch, x) in values {
                let mut msg = CuMsg::new(Some(position(epoch, x)));
                msg.metadata.set_origin(CuMsgOrigin {
                    subsystem_code: ctx.subsystem_code(),
                    instance_id: sender as u32,
                    cl_id: 42,
                });
                batch.0.push(msg);
            }
            batch
        };
        let own = CuMsg::new(Some(position(4, 1)));

        let mut view = Membership::default();
        for id in 0..4 {
            view.set(id, true);
        }
        let inbox = received(&[(3, 4, 3), (1, 3, 9), (COUNT, 4, 9), (0, 4, 9)]);
        let mut out = CuMsg::default();
        peers
            .process(
                &ctx,
                &(
                    &own,
                    &command,
                    &track,
                    &CuMsg::new(Some(inbox)),
                    &control,
                    &CuMsg::new(Some(view)),
                ),
                &mut out,
            )
            .unwrap();
        assert!(out.payload().is_none());

        view.set(3, false);
        let membership = CuMsg::new(Some(view));
        let inbox = received(&[(2, 4, 2), (1, 4, 1), (1, 4, 9)]);
        let packet = CuMsg::new(Some(inbox));
        let empty = CuMsg::default();
        let inputs = (&empty, &command, &track, &packet, &control, &membership);
        peers.process(&ctx, &inputs, &mut out).unwrap();
        assert_eq!(
            out.payload().unwrap().members,
            [(0, [1, 0, 0]), (1, [1, 0, 0]), (2, [2, 0, 0])]
        );
        peers.process(&ctx, &inputs, &mut out).unwrap();
        assert!(out.payload().is_none());
    }
}
