//! The planner only proposes. The active track changes on a matching authorization.
use crate::{
    COUNT, Cue, assignment,
    flight::{ActiveTrack, Track},
    peer::Snapshot,
};
use cu29::{bincode, prelude::*};

#[derive(
    Default,
    PartialEq,
    Eq,
    Debug,
    Clone,
    Copy,
    Reflect,
    serde::Serialize,
    serde::Deserialize,
    bincode::Encode,
    bincode::Decode,
)]
#[bincode(crate = "cu29::bincode")]
pub struct Commit {
    pub vote: Vote,
    /// Flight tick after which the new track begins.
    pub switch_tick: u64,
}

#[derive(
    Default,
    PartialEq,
    Eq,
    Debug,
    Clone,
    Copy,
    Reflect,
    serde::Serialize,
    serde::Deserialize,
    bincode::Encode,
    bincode::Decode,
)]
#[bincode(crate = "cu29::bincode")]
pub struct Vote {
    pub epoch: u64,
    pub digest: u64,
}

#[derive(
    Default,
    Debug,
    Clone,
    Copy,
    Reflect,
    serde::Serialize,
    serde::Deserialize,
    bincode::Encode,
    bincode::Decode,
)]
#[bincode(crate = "cu29::bincode")]
pub struct Control {
    pub advance: bool,
    pub disabled: bool,
    #[cfg(test)]
    pub initial: Option<Track>,
    #[cfg(test)]
    pub drop_next_commit: bool,
}

#[derive(
    Default,
    Debug,
    Clone,
    Copy,
    Reflect,
    serde::Serialize,
    serde::Deserialize,
    bincode::Encode,
    bincode::Decode,
)]
#[bincode(crate = "cu29::bincode")]
pub struct Proposal {
    vote: Vote,
    cue: Cue,
    slot: usize,
    count: usize,
    restart: bool,
    staged: bool,
    hold_pad: bool,
}

#[derive(Reflect)]
pub struct Assignment;
impl Freezable for Assignment {}
impl CuTask for Assignment {
    type Resources<'r> = ();
    type Input<'m> = input_msg!(Snapshot);
    type Output<'m> = output_msg!(Proposal);
    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self)
    }
    fn process(
        &mut self,
        ctx: &CuContext,
        input: &Self::Input<'_>,
        out: &mut Self::Output<'_>,
    ) -> CuResult<()> {
        out.clear_payload();
        let Some(snapshot) = input.payload() else {
            return Ok(());
        };
        let current = snapshot
            .current
            .ok_or_else(|| CuError::from("No track for planning"))?;
        let cmd = snapshot.command;
        let cue = cmd.restart.unwrap_or(current.cue);
        let phase = if cmd.restart.is_some() {
            0
        } else {
            current.tick
        };
        // Preserve pad columns during departure and aborted launches. In flight,
        // solve Cube with the same assignment and vote as the other formations.
        let staged = cue == Cue::Cube && (current.cue == Cue::Parked || current.launching());
        let hold_pad = current.launching() && cue == Cue::Landing;
        let mut proposal = Proposal {
            vote: Vote {
                epoch: cmd.epoch,
                digest: cue as u64,
            },
            cue,
            slot: current.slot,
            count: COUNT,
            restart: cmd.restart.is_some(),
            staged,
            hold_pad,
        };
        if !hold_pad && !staged && cue != Cue::Parked {
            let count = snapshot.members.len();
            let targets = (0..count)
                .map(|slot| {
                    (
                        slot,
                        assignment::millimetres(cue.sample(slot, phase, count)),
                    )
                })
                .collect();
            let map = assignment::solve(assignment::Snapshot {
                members: snapshot.members.clone(),
                targets,
            });
            let mut digest = 0xcbf29ce484222325u64 ^ phase.rotate_left(1) ^ cue as u64;
            for &(id, slot) in &map {
                digest = (digest ^ ((id * COUNT + slot) as u64)).wrapping_mul(0x100000001b3);
            }
            proposal.vote.digest = digest;
            proposal.count = count;
            proposal.slot = map
                .iter()
                .find(|p| p.0 == ctx.instance_id() as usize)
                .ok_or_else(|| CuError::from("Missing local slot in assignment"))?
                .1;
        }
        out.set_payload(proposal);
        out.tov = input.tov;
        Ok(())
    }
}

#[derive(Default, Reflect, bincode::Encode, bincode::Decode)]
#[bincode(crate = "cu29::bincode")]
pub struct PlanCommit {
    pub active: ActiveTrack,
    pending: Option<Proposal>,
    switch_tick: Option<u64>,
    wait: u64,
}
impl Freezable for PlanCommit {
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
impl CuTask for PlanCommit {
    type Resources<'r> = ();
    type Input<'m> = input_msg!(
        'm,
        Control,
        Proposal,
        Commit,
        crate::epoch::Command,
        cu_sensor_payloads::BarometerPayload,
        cu_gnss_payloads::GnssFixSolution
    );
    type Output<'m> = output_msg!(ActiveTrack, Vote);
    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self::default())
    }
    fn process(
        &mut self,
        ctx: &CuContext,
        (local_control, proposal, commit, command, barometer, gnss): &Self::Input<'_>,
        out: &mut Self::Output<'_>,
    ) -> CuResult<()> {
        let control = local_control
            .payload()
            .ok_or_else(|| CuError::from("Missing local control"))?;
        out.0.tov = local_control.tov;
        out.1.clear_payload();
        #[cfg(test)]
        if control.initial.is_some() {
            self.active = control.initial;
        }
        if control.disabled {
            self.active = None;
            self.pending = None;
            self.switch_tick = None;
            out.0.set_payload(None);
            return Ok(());
        }
        let track = self
            .active
            .get_or_insert_with(|| Track::opening(ctx.instance_id() as usize));
        // A landing request cancels outstanding layer launches immediately.
        // Airborne drones keep flying until the scheduled landing switch.
        if track.cue == Cue::Cube
            && !track.armed()
            && command
                .payload()
                .is_some_and(|cmd| cmd.epoch > track.epoch && cmd.restart == Some(Cue::Landing))
        {
            track.launch_inhibited = true;
        }
        if track.cue == Cue::Landing
            && control.advance
            && matches!(local_control.tov, Tov::Time(_))
            && barometer.tov == local_control.tov
            && gnss.tov == local_control.tov
            && let Some((&baro, &fix)) = barometer.payload().zip(gnss.payload())
            && fix.gnss_fix_ok
            && track.at_rest_on_pad(crate::flight::navigation(fix, baro))
        {
            track.cue = Cue::Parked;
        }
        if let Some(&p) = proposal.payload().filter(|p| {
            p.vote.epoch > track.epoch
                && self.pending.is_none_or(|old| old.vote.epoch < p.vote.epoch)
        }) {
            self.pending = Some(p);
            self.switch_tick = None;
            self.wait = 0;
        }
        if let Some(p) = self.pending
            && let Some(commit) = commit.payload().filter(|c| c.vote == p.vote)
        {
            self.switch_tick.get_or_insert(commit.switch_tick);
        }
        // Finish the current flight interval on the old track. The next
        // interval starts at phase zero, or catches up after late delivery.
        out.0.set_payload(Some(*track));
        if control.advance {
            track.tick += 1;
        }
        let now = crate::epoch::flight_tick(ctx);
        if let (Some(p), Some(at)) = (self.pending, self.switch_tick)
            && now >= at
        {
            *track = Track {
                epoch: p.vote.epoch,
                staged: p.staged,
                launch_inhibited: false,
                cue: if p.hold_pad && !track.armed() {
                    Cue::Parked
                } else {
                    p.cue
                },
                slot: p.slot,
                count: p.count,
                tick: if p.restart { now - at } else { track.tick },
            };
            self.pending = None;
            self.switch_tick = None;
        }
        if let Some(p) = self.pending
            && self.switch_tick.is_none()
        {
            if self.wait == 0 {
                out.1.set_payload(p.vote);
                out.1.tov = Tov::Time(ctx.now());
                self.wait = crate::epoch::RETRY;
            }
            self.wait -= 1;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn retries_a_lost_vote_until_local_log_applies() {
        let mut task = PlanCommit::default();
        let (clock, _mock) = RobotClock::mock();
        let ctx = CuContext::from_runtime_metadata(clock, 0, 0, 0, &[]);
        let vote = Vote {
            epoch: 1,
            digest: 12,
        };
        let control = CuMsg::new(Some(Control::default()));
        let mut proposal = CuMsg::new(Some(Proposal {
            vote,
            ..Default::default()
        }));
        let authorization = CuMsg::new(Some(Commit {
            vote,
            switch_tick: 0,
        }));
        let mut out = (CuMsg::default(), CuMsg::default());
        for tick in 0..=crate::epoch::RETRY {
            task.process(
                &ctx,
                &(
                    &control,
                    &proposal,
                    &CuMsg::default(),
                    &CuMsg::default(),
                    &CuMsg::default(),
                    &CuMsg::default(),
                ),
                &mut out,
            )
            .unwrap();
            assert_eq!(task.active.unwrap().epoch, 0);
            assert_eq!(
                out.1.payload().copied(),
                tick.is_multiple_of(crate::epoch::RETRY).then_some(vote)
            );
            proposal.clear_payload();
        }
        task.process(
            &ctx,
            &(
                &control,
                &proposal,
                &authorization,
                &CuMsg::default(),
                &CuMsg::default(),
                &CuMsg::default(),
            ),
            &mut out,
        )
        .unwrap();
        assert_eq!(task.active.unwrap().epoch, 1);
        assert!(out.1.payload().is_none());
    }

    #[test]
    fn scheduled_restart_does_not_pause_and_late_delivery_catches_up() {
        let (clock, mock) = RobotClock::mock();
        let ctx = CuContext::from_runtime_metadata(clock, 0, 0, 0, &[]);
        let proposal = Proposal {
            vote: Vote {
                epoch: 1,
                digest: 42,
            },
            cue: Cue::Sphere,
            restart: true,
            count: COUNT,
            ..Default::default()
        };
        let control = CuMsg::new(Some(Control {
            advance: true,
            ..Default::default()
        }));
        let mut on_time = PlanCommit::default();
        let mut late = PlanCommit::default();
        for tick in 1..=9 {
            mock.set_value(tick * 1_000_000_000 / u64::from(crate::flight::HZ));
            for (task, delivery) in [(&mut on_time, 2), (&mut late, 8)] {
                let commit = CuMsg::new((tick == delivery).then_some(Commit {
                    vote: proposal.vote,
                    switch_tick: 5,
                }));
                task.process(
                    &ctx,
                    &(
                        &control,
                        &CuMsg::new((tick == 1).then_some(proposal)),
                        &commit,
                        &CuMsg::default(),
                        &CuMsg::default(),
                        &CuMsg::default(),
                    ),
                    &mut (CuMsg::default(), CuMsg::default()),
                )
                .unwrap();
                let t = task.active.unwrap();
                if tick < 5.max(delivery) {
                    assert_eq!((t.epoch, t.tick), (0, tick));
                } else {
                    assert_eq!((t.epoch, t.tick), (1, tick - 5));
                }
            }
        }
    }

    #[test]
    fn only_matching_authorization_applies_the_latest_proposal_once() {
        let (clock, _mock) = RobotClock::mock();
        let ctx = CuContext::from_runtime_metadata(clock, 0, 0, 0, &[]);
        let mut task = PlanCommit::default();
        let mut out = (CuMsg::default(), CuMsg::default());
        let proposal = |epoch| Proposal {
            vote: Vote { epoch, digest: 42 },
            cue: Cue::Helix,
            slot: 5,
            count: COUNT,
            restart: true,
            staged: false,
            hold_pad: false,
        };
        let mut cycle = |p, authorize: Option<Vote>| {
            let control = CuMsg::new(Some(Control {
                advance: true,
                ..Default::default()
            }));
            let commit = CuMsg::new(authorize.map(|vote| Commit {
                vote,
                switch_tick: 0,
            }));
            task.process(
                &ctx,
                &(
                    &control,
                    &CuMsg::new(p),
                    &commit,
                    &CuMsg::default(),
                    &CuMsg::default(),
                    &CuMsg::default(),
                ),
                &mut out,
            )
            .unwrap();
            let track = out.0.payload().unwrap().unwrap();
            (track.epoch, track.tick)
        };
        let old = proposal(1);
        let new = proposal(2);
        assert_eq!(cycle(Some(old), None), (0, 0));
        assert_eq!(cycle(Some(new), Some(old.vote)), (0, 1));
        assert_eq!(
            cycle(
                Some(old),
                Some(Vote {
                    epoch: 2,
                    digest: 43
                })
            ),
            (0, 2)
        );
        assert_eq!(cycle(None, Some(new.vote)), (0, 3));
        assert_eq!(cycle(None, None), (2, 0));
        assert_eq!(cycle(Some(new), Some(new.vote)), (2, 1));
    }
}
