//! One in-memory Raft replica per Copper instance. All communication is through graph edges.
//! See the crate README for the session lifetime and configuration contract.
use bincode::{Decode, Encode};
use cu29::prelude::*;
mod engine;
use engine::protocol::ConfState;
use engine::{Config, storage::MemStorage};
use serde::{Deserialize, Serialize};
use std::marker::PhantomData;

mod checkpoint;
mod replica;
use replica::Replica;

mod message;
pub use message::{RaftBatch, RaftInbox, RaftMessage, RaftMessageKind};

/// Request from local policy. A proposal is valid only for its observed term.
#[derive(Clone, Debug, Serialize, Deserialize, Encode, Decode, Reflect)]
#[reflect(opaque, from_reflect = false, no_field_bounds)]
pub enum Proposal<D: Clone> {
    Append {
        term: u64,
        decision: D,
    },
    /// Replace the voter set within the initial inventory, using joint consensus when needed.
    SetVoters {
        term: u64,
        voters: CuInstanceSet,
    },
}

impl<D: Default + Clone> Default for Proposal<D> {
    fn default() -> Self {
        Self::Append {
            term: 0,
            decision: D::default(),
        }
    }
}

/// A replicated application decision in log order. Indices can skip internal Raft entries.
#[derive(Default, Clone, Debug, Serialize, Deserialize, Encode, Decode, Reflect)]
#[reflect(opaque, from_reflect = false, no_field_bounds)]
pub struct Entry<D: Clone> {
    pub term: u64,
    pub index: u64,
    pub decision: D,
}

/// Each of two flushes can apply one entry before persistence and one after.
/// Remaining catch-up entries stay in the Raft log.
pub type Committed<D> = CuArrayVec<Entry<D>, 4>;

#[derive(
    Default, Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Encode, Decode, Reflect,
)]
pub enum Role {
    #[default]
    Follower,
    PreCandidate,
    Candidate,
    Leader,
}

/// Current local view. All IDs on the graph are zero-based Copper instance IDs.
#[derive(
    Default, Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize, Encode, Decode, Reflect,
)]
#[reflect(from_reflect = false)]
pub struct Leadership {
    pub term: u64,
    pub role: Role,
    pub leader: Option<u32>,
    pub voted_for: Option<u32>,
    pub commit_index: u64,
    pub voters: CuInstanceSet,
    /// True only for a leader with its current-term barrier applied and no pending proposal.
    pub ready: bool,
}

fn error(e: impl std::fmt::Display) -> CuError {
    CuError::from(e.to_string())
}

fn instance(id: u64) -> Option<u32> {
    u32::try_from(id.checked_sub(1)?).ok()
}

/// Host-side Raft task. N bounds both the received and transmitted batch per tick.
#[derive(Reflect)]
#[reflect(no_field_bounds, from_reflect = false)]
pub struct Raft<D, const N: usize> {
    #[reflect(ignore)]
    config: Config,
    count: u32,
    #[reflect(ignore)]
    replica: Option<Replica>,
    #[reflect(ignore)]
    decision: PhantomData<D>,
}

impl<D, const N: usize> Raft<D, N> {
    fn configure_instance(&mut self, id: u32) {
        self.config.id = u64::from(id) + 1;
    }
}

impl<D: CuMsgPayload, const N: usize> CuTask for Raft<D, N> {
    type Resources<'r> = ();
    type Input<'m> = input_msg!('m, RaftInbox<N>, Proposal<D>);
    type Output<'m> = output_msg!(RaftBatch<N>, Committed<D>, Leadership);

    fn new(cfg: Option<&ComponentConfig>, _: ()) -> CuResult<Self> {
        let cfg = cfg.ok_or(CuError::from("Raft: missing configuration"))?;
        let count = cfg
            .get::<u32>("voters")?
            .ok_or(CuError::from("Raft: missing voters"))?;
        if count == 0 || count as usize > CuInstanceSet::<32>::CAPACITY || N < count as usize {
            return Err(
                "Raft: voters must fit both the batch and the 256-instance inventory".into(),
            );
        }
        let config = Config {
            id: 1,
            heartbeat_tick: cfg.get::<u32>("heartbeat_ticks")?.unwrap_or(8) as usize,
            election_tick: cfg.get::<u32>("election_ticks")?.unwrap_or(32) as usize,
            check_quorum: cfg.get::<bool>("check_quorum")?.unwrap_or(true),
            pre_vote: cfg.get::<bool>("pre_vote")?.unwrap_or(true),
            // Serialize one outstanding append per peer. The leader also accepts one proposal at a time.
            max_inflight_msgs: 1,
            // raft-rs always yields the first entry even with a zero byte budget.
            max_committed_size_per_ready: 0,
            ..Default::default()
        };
        if config.election_tick > usize::MAX / 2 {
            return Err("Raft: election timeout too large".into());
        }
        config.validate().map_err(error)?;
        Ok(Self {
            config,
            count,
            replica: None,
            decision: PhantomData,
        })
    }

    fn start(&mut self, ctx: &CuContext) -> CuResult<()> {
        if ctx.instance_id() >= self.count {
            return Err("Raft: local instance outside inventory".into());
        }
        if self
            .replica
            .as_ref()
            .is_some_and(|r| r.raft.id != u64::from(ctx.instance_id()) + 1)
        {
            return Err("Raft: replica instance changed".into());
        }
        self.configure_instance(ctx.instance_id());
        if self.replica.is_none() {
            let store = MemStorage::new_with_conf_state(ConfState {
                voters: (1..=u64::from(self.count)).collect(),
                ..Default::default()
            });
            self.replica = Some(Replica::new(&self.config, store)?);
        }
        Ok(())
    }

    fn process(
        &mut self,
        ctx: &CuContext,
        input: &Self::Input<'_>,
        out: &mut Self::Output<'_>,
    ) -> CuResult<()> {
        let replica = self
            .replica
            .as_mut()
            .ok_or_else(|| CuError::from("Raft: replica not started"))?;
        out.0.clear_payload();
        out.1.clear_payload();
        out.2.clear_payload();
        if let Some(batch) = input.0.payload() {
            for sample in &batch.0 {
                replica.receive(ctx, sample, self.count)?;
            }
        }
        replica.raft.tick();
        replica.flush(&mut out.0, &mut out.1)?;
        replica.propose(input.1.payload(), self.count)?;
        replica.flush(&mut out.0, &mut out.1)?;
        out.2.set_payload(replica.leadership());
        Ok(())
    }
}

#[cfg(test)]
mod tests;
