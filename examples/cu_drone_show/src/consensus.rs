//! Each controller owns one Raft voter. Only applied log entries can start
//! planning or authorize a switch. The station has no vote.
use crate::{
    COUNT, Cue,
    epoch::{Command, RETRY, flight_tick},
    flight::ActiveTrack,
    link::Membership,
    planning::{Commit, Control, Vote},
    radio::{Mask, contains},
};
use cu_raft::{Proposal, Role};
use cu29::{bincode, prelude::*};

const BATCH: usize = 512;
pub type Replica = cu_raft::Raft<Decision, BATCH>;
pub type Incoming = cu_raft::RaftInbox<BATCH>;
pub type Outgoing = cu_raft::RaftBatch<BATCH>;
pub type Applied = cu_raft::Committed<Decision>;
pub type Request = Proposal<Decision>;
pub type Votes = CuRxBatch<PlanVote, COUNT>;
pub type SendVote = CuTxBatch<PlanVote, 1>;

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
pub struct Leadership {
    pub term: u64,
    pub leader: Option<u8>,
    pub matching: u8,
    pub conflict: bool,
}

/// Local ballot event for the lamp, omitted on ticks without a vote.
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
pub enum Ballot {
    #[default]
    Election,
    Launch,
}

#[derive(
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
pub enum Decision {
    Plan(Command, Mask),
    Switch(Commit),
}

impl Default for Decision {
    fn default() -> Self {
        Self::Plan(Command::default(), Mask::default())
    }
}

/// A formation agreement vote. The sender is the Copper message origin.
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
pub struct PlanVote {
    term: u64,
    vote: Vote,
}

/// Show-specific policy. Only committed entries authorize a plan or a switch.
#[derive(Default, Reflect, bincode::Encode, bincode::Decode)]
#[reflect(from_reflect = false)]
#[bincode(crate = "cu29::bincode")]
pub struct Consensus {
    membership: CuLatchedState<Membership>,
    command: Command,
    roster: Mask,
    departed: Mask,
    commit: Option<Commit>,
    intent: Option<Command>,
    seen: Mask,
    vote: Option<Vote>,
    last_ballot: Option<(u64, u32)>,
    status: Leadership,
    #[cfg(test)]
    drop_next_commit: bool,
}

pub fn full_roster(view: &Membership) -> bool {
    (0..COUNT).all(|id| view.contains(id as u32))
}

impl Consensus {
    fn record(&mut self, id: usize, vote: Vote) {
        if self.commit.is_some() || vote.epoch != self.command.epoch || contains(&self.roster, id) {
            return;
        }
        if *self.vote.get_or_insert(vote) != vote {
            self.status.conflict = true
        } else if !contains(&self.seen, id) {
            self.seen[id / 8] |= 1 << (id % 8);
            self.status.matching += 1;
        }
    }

    fn reset_votes(&mut self) {
        self.seen = self.roster;
        self.vote = None;
        self.status.matching = 0;
        self.status.conflict = false;
    }

    fn apply(&mut self, decision: Decision) {
        match decision {
            Decision::Plan(command, roster) => {
                self.command = command;
                self.roster = roster;
                self.commit = None;
                self.reset_votes();
            }
            Decision::Switch(commit) => {
                self.commit = Some(commit);
                self.status.matching =
                    COUNT as u8 - self.roster.iter().map(|b| b.count_ones() as u8).sum::<u8>();
            }
        }
    }

    fn proposal(
        &self,
        leader: &cu_raft::Leadership,
        now: u64,
        track: crate::flight::Track,
    ) -> Option<Request> {
        if !leader.ready
            || self
                .commit
                .is_some_and(|c| now <= c.switch_tick || track.epoch < c.vote.epoch)
        {
            return None;
        }
        let term = leader.term;
        // Liveliness can request a removal. Only the replicated configuration changes quorum.
        let mut voters = leader.voters;
        for id in leader.voters.members() {
            if contains(&self.departed, id as usize) {
                voters.set(id, false);
            }
        }
        if voters != leader.voters {
            return Some(Proposal::SetVoters { term, voters });
        }
        let planning = self.command.epoch > track.epoch;
        let cue = self
            .intent
            .filter(|i| i.epoch == track.epoch)
            .and_then(|i| i.restart)
            .filter(|&c| track.cue.accepts(c) && (!track.launching() || c == Cue::Landing));
        let repair = self.departed != self.roster && track.cue != Cue::Landing;
        let decision = if repair || cue.is_some() && (!planning || cue != self.command.restart) {
            let restart = cue.or_else(|| planning.then_some(self.command.restart).flatten());
            Decision::Plan(
                Command {
                    epoch: self.command.epoch + 1,
                    start_tick: now.saturating_sub(1),
                    restart,
                },
                self.departed,
            )
        } else if planning
            && !self.status.conflict
            && self.seen.iter().all(|&b| b == 255)
            && let Some(vote) = self.vote
        {
            Decision::Switch(Commit {
                vote,
                switch_tick: now + 2 * RETRY,
            })
        } else {
            return None;
        };
        Some(Proposal::Append { term, decision })
    }
}

impl Freezable for Consensus {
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

impl CuTask for Consensus {
    type Resources<'r> = ();
    type Input<'m> = input_msg!('m, Membership, Command, Vote, ActiveTrack, Control, Applied, cu_raft::Leadership, Votes);
    type Output<'m> = output_msg!(Commit, Command, Leadership, Ballot, Request, SendVote);

    fn new(_: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        Ok(Self {
            status: Leadership {
                matching: COUNT as u8,
                ..Default::default()
            },
            ..Default::default()
        })
    }

    fn process(
        &mut self,
        ctx: &CuContext,
        (membership, command, local_vote, active_track, control, applied, leadership, peer_votes): &Self::Input<'_>,
        out: &mut Self::Output<'_>,
    ) -> CuResult<()> {
        out.0.clear_payload();
        out.1.clear_payload();
        out.2.clear_payload();
        out.3.clear_payload();
        out.4.clear_payload();
        out.5.clear_payload();
        #[cfg(test)]
        {
            self.drop_next_commit |= control.payload().is_some_and(|c| c.drop_next_commit);
        }
        if let Some(view) = membership.payload() {
            if let Some(previous) = self.membership.get() {
                // Only Raft can change the voter set. Failed airframes stay out for this show.
                for id in view
                    .left_since(previous)
                    .filter(|&id| (id as usize) < COUNT)
                {
                    self.departed[id as usize / 8] |= 1 << (id % 8);
                }
            } else if !full_roster(view) {
                // Discovery is incremental. A partial initial view is not a failure.
                return Ok(());
            }
            self.membership.set(*view);
        }
        if self.membership.is_unset()
            || !control.payload().is_some_and(|c| c.advance && !c.disabled)
        {
            return Ok(());
        }
        if let Some(&cmd) = command.payload()
            && command.metadata.origin.as_ref().is_some_and(|o| {
                o.subsystem_code == crate::link::ground_code() && o.instance_id == 0
            })
        {
            self.intent = Some(cmd);
        }
        let track = active_track
            .payload()
            .copied()
            .flatten()
            .unwrap_or_else(|| crate::flight::Track::opening(ctx.instance_id() as usize));
        let Some(leader) = leadership.payload() else {
            return Ok(());
        };
        if self.status.term != leader.term
            && self.commit.is_none()
            && self.command.epoch > track.epoch
        {
            self.reset_votes();
        }
        self.status.term = leader.term;
        self.status.leader = leader
            .leader
            .map(|id| id as u8)
            .filter(|id| !contains(&self.departed, *id as usize));
        for id in 0..COUNT {
            if !leader.voters.contains(id as u32) {
                self.departed[id / 8] |= 1 << (id % 8);
            }
        }
        if let Some(entries) = applied.payload() {
            for entry in &entries.0 {
                self.apply(entry.decision);
            }
        }
        if leader.role == Role::Leader
            && let Some(batch) = peer_votes.payload()
        {
            for msg in &batch.0 {
                if let Some((sender, packet)) = crate::link::drone_sample(ctx.subsystem_code(), msg)
                    && leader.voters.contains(sender as u32)
                    && packet.term == leader.term
                {
                    self.record(sender, packet.vote);
                }
            }
        }
        let vote = local_vote.payload().copied();
        if let (Some(vote), Some(to)) = (vote, leader.leader) {
            if to == ctx.instance_id() {
                self.record(to as usize, vote);
            } else {
                out.5.tov = local_vote.tov;
                out.5.payload_mut().get_or_insert_default().send_to(
                    to,
                    PlanVote {
                        term: leader.term,
                        vote,
                    },
                )?;
            }
        }
        if let Some(proposal) = self.proposal(leader, flight_tick(ctx), track) {
            out.4.set_payload(proposal);
        }
        let ballot = leader.voted_for.map(|id| (leader.term, id));
        let election_vote = ballot.is_some() && ballot != self.last_ballot;
        self.last_ballot = ballot;
        let cube_vote = track.cue == Cue::Parked
            && leader.leader.is_some()
            && self.command.restart == Some(Cue::Cube)
            && vote.is_some_and(|v| v.epoch == self.command.epoch);
        if election_vote {
            out.3.set_payload(Ballot::Election);
        } else if cube_vote {
            out.3.set_payload(Ballot::Launch);
        }
        out.2.set_payload(self.status);
        if self.command.epoch > track.epoch {
            out.1.set_payload(self.command);
            if let Some(commit) = self.commit {
                #[cfg(test)]
                if std::mem::take(&mut self.drop_next_commit) {
                    return Ok(());
                }
                out.0.set_payload(commit);
            }
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn discovery_waits_for_every_drone_regardless_of_join_order() {
        let mut view = Membership::default();
        for id in (0..COUNT as u32).rev() {
            assert!(!full_roster(&view));
            view.set(id, true);
        }
        assert!(full_roster(&view));
    }
}
