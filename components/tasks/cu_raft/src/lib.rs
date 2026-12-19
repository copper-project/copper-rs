//! One in-memory Raft replica per Copper instance. All communication is through graph edges.
//! See the crate README for the session lifetime and configuration contract.
use bincode::{Decode, Encode};
use cu29::prelude::*;
mod engine;
use engine::protocol::Wire;
use engine::protocol::{
    ConfChangeSingle, ConfChangeTransition, ConfChangeType, ConfChangeV2, ConfState, EntryType,
    Message, MessageType,
};
use engine::{Config, RawNode, StateRole, storage::MemStorage};
use serde::{Deserialize, Serialize};
use std::marker::PhantomData;

mod checkpoint;

/// Protocol traffic accepted from the network. Local Raft control commands never cross the bus.
#[derive(
    Default, Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Encode, Decode, Reflect,
)]
pub enum RaftMessageKind {
    #[default]
    PreVote,
    PreVoteResponse,
    RequestVote,
    VoteResponse,
    AppendEntries,
    AppendResponse,
    Heartbeat,
    HeartbeatResponse,
}

impl RaftMessageKind {
    fn from_wire(kind: MessageType) -> Option<Self> {
        use MessageType::*;
        Some(match kind {
            MsgRequestPreVote => Self::PreVote,
            MsgRequestPreVoteResponse => Self::PreVoteResponse,
            MsgRequestVote => Self::RequestVote,
            MsgRequestVoteResponse => Self::VoteResponse,
            MsgAppend => Self::AppendEntries,
            MsgAppendResponse => Self::AppendResponse,
            MsgHeartbeat => Self::Heartbeat,
            MsgHeartbeatResponse => Self::HeartbeatResponse,
            _ => return None,
        })
    }
}

/// Inspectable protocol header and the corresponding cu-bincode frame.
#[derive(Default, Clone, Debug, Serialize, Deserialize, Encode, Decode, Reflect)]
pub struct RaftMessage {
    pub kind: RaftMessageKind,
    pub term: u64,
    pub rejected: bool,
    frame: Vec<u8>,
}

/// Incoming protocol messages with independent sender metadata.
pub type RaftInbox<const N: usize> = CuRxBatch<RaftMessage, N>;
/// Addressed outgoing protocol messages.
pub type RaftBatch<const N: usize> = CuTxBatch<RaftMessage, N>;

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

/// Applied decisions in log order. Two flushes each yield a Ready and a LightReady,
/// each with at most one entry. Remaining catch-up entries stay in the Raft log.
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

fn role(state: StateRole) -> Role {
    match state {
        StateRole::Follower => Role::Follower,
        StateRole::PreCandidate => Role::PreCandidate,
        StateRole::Candidate => Role::Candidate,
        StateRole::Leader => Role::Leader,
    }
}

struct Replica {
    node: RawNode<MemStorage>,
    voters: CuInstanceSet,
    joint: bool,
    applied_term: u64,
}

impl Replica {
    fn new(config: &Config, store: MemStorage) -> CuResult<Self> {
        let node = RawNode::new(
            config,
            store,
            &slog::Logger::root(slog::Discard, slog::o!()),
        )
        .map_err(error)?;
        let mut replica = Self {
            node,
            voters: CuInstanceSet::default(),
            joint: false,
            applied_term: 0,
        };
        replica.update_voters();
        Ok(replica)
    }

    fn update_voters(&mut self) {
        let conf = self.node.raft.prs().conf().to_conf_state();
        self.joint = !conf.voters_outgoing.is_empty();
        self.voters = CuInstanceSet::default();
        for id in conf.voters {
            if let Some(id) = instance(id) {
                self.voters.set(id, true);
            }
        }
    }

    fn receive(
        &mut self,
        ctx: &CuContext,
        sample: &CuMsg<RaftMessage>,
        count: u32,
    ) -> CuResult<()> {
        let (Some(origin), Some(packet)) = (&sample.metadata.origin, sample.payload()) else {
            return Ok(());
        };
        if origin.subsystem_code != ctx.subsystem_code()
            || origin.instance_id >= count
            || origin.instance_id == ctx.instance_id()
        {
            return Ok(());
        }
        let Ok(msg) = Message::parse_from_bytes(&packet.frame) else {
            return Ok(());
        };
        if msg.from != u64::from(origin.instance_id) + 1
            || msg.to != self.node.raft.id
            || RaftMessageKind::from_wire(msg.msg_type) != Some(packet.kind)
            || msg.term != packet.term
            || msg.reject != packet.rejected
            || msg.snapshot.is_some()
            || msg.request_snapshot != 0
        {
            return Ok(());
        }
        match self.node.step(msg) {
            Ok(()) | Err(engine::Error::StepPeerNotFound) => Ok(()),
            Err(e) => Err(error(e)),
        }
    }

    fn apply<D: CuMsgPayload>(
        &mut self,
        entries: Vec<engine::protocol::Entry>,
        output: &mut CuMsg<Committed<D>>,
    ) -> CuResult<()> {
        for entry in entries {
            self.applied_term = entry.term;
            if entry.entry_type == EntryType::EntryConfChangeV2 {
                // Raft automatically leaves joint consensus with an empty entry.
                let change = if entry.data.is_empty() {
                    ConfChangeV2::default()
                } else {
                    ConfChangeV2::parse_from_bytes(&entry.data).map_err(error)?
                };
                let state = self.node.apply_conf_change(&change).map_err(error)?;
                self.node.store().wl().set_conf_state(state);
                self.update_voters();
            } else if !entry.data.is_empty() {
                // A presence tag distinguishes a zero-byte application value from a Raft barrier.
                let (Some(decision), consumed) = bincode::decode_from_slice::<Option<D>, _>(
                    &entry.data,
                    bincode::config::standard(),
                )
                .map_err(error)?
                else {
                    return Err("Raft: empty decision".into());
                };
                if consumed != entry.data.len() {
                    return Err("Raft: trailing decision bytes".into());
                }
                output
                    .payload_mut()
                    .get_or_insert_default()
                    .0
                    .try_push(Entry {
                        term: entry.term,
                        index: entry.index,
                        decision,
                    })
                    .map_err(|_| CuError::from("Raft: committed batch full"))?;
            }
        }
        Ok(())
    }

    fn flush<D: CuMsgPayload, const N: usize>(
        &mut self,
        tx: &mut CuMsg<RaftBatch<N>>,
        committed: &mut CuMsg<Committed<D>>,
    ) -> CuResult<()> {
        if !self.node.has_ready() {
            return Ok(());
        }
        let mut ready = self.node.ready();
        {
            let mut store = self.node.store().wl();
            store.append(ready.entries()).map_err(error)?;
            if let Some(hs) = ready.hs() {
                store.set_hardstate(hs.clone());
            }
        }
        let messages = ready
            .take_messages()
            .into_iter()
            .chain(ready.take_persisted_messages());
        self.apply(ready.take_committed_entries(), committed)?;
        let mut light = self.node.advance(ready);
        if let Some(index) = light.commit_index() {
            self.node.store().wl().mut_hard_state().commit = index;
        }
        self.apply(light.take_committed_entries(), committed)?;
        self.node.advance_apply();
        // raft-rs marks a removed leader non-promotable but leaves it in the leader role.
        let raft = &mut self.node.raft;
        if raft.state == StateRole::Leader && !raft.promotable() {
            let term = raft.term;
            raft.become_follower(term, 0);
        }
        for msg in messages.chain(light.take_messages()) {
            let kind = RaftMessageKind::from_wire(msg.msg_type)
                .ok_or_else(|| CuError::from("Raft: unsupported message"))?;
            let to = instance(msg.to).ok_or_else(|| CuError::from("Raft: invalid peer"))?;
            tx.payload_mut().get_or_insert_default().send_to(
                to,
                RaftMessage {
                    kind,
                    term: msg.term,
                    rejected: msg.reject,
                    frame: msg.write_to_bytes().map_err(error)?,
                },
            )?;
        }
        Ok(())
    }

    fn can_propose(&self) -> bool {
        let raft = &self.node.raft;
        raft.state == StateRole::Leader
            && self.applied_term == raft.term
            && raft.raft_log.applied == raft.raft_log.last_index()
    }

    fn propose<D: CuMsgPayload>(
        &mut self,
        proposal: Option<&Proposal<D>>,
        count: u32,
    ) -> CuResult<()> {
        if !self.can_propose() {
            return Ok(());
        }
        let term = self.node.raft.term;
        if self.joint {
            return self
                .node
                .propose_conf_change(vec![], ConfChangeV2::default())
                .map_err(error);
        }
        match proposal {
            Some(Proposal::Append {
                term: observed,
                decision,
            }) if *observed == term => {
                let bytes = bincode::encode_to_vec(Some(decision), bincode::config::standard())
                    .map_err(error)?;
                self.node.propose(vec![], bytes).map_err(error)
            }
            Some(Proposal::SetVoters {
                term: observed,
                voters,
            }) if *observed == term && *voters != self.voters => {
                if voters.count() == 0 || voters.members().any(|id| id >= count) {
                    return Err("Raft: voter set empty or outside inventory".into());
                }
                let mut change = ConfChangeV2::default();
                for id in 0..count {
                    if self.voters.contains(id) == voters.contains(id) {
                        continue;
                    }
                    let mut item = ConfChangeSingle {
                        node_id: u64::from(id) + 1,
                        ..Default::default()
                    };
                    item.change_type = if voters.contains(id) {
                        ConfChangeType::AddNode
                    } else {
                        ConfChangeType::RemoveNode
                    };
                    change.changes.push(item);
                }
                if change.changes.len() > 1 {
                    change.transition = ConfChangeTransition::Explicit;
                }
                self.node.propose_conf_change(vec![], change).map_err(error)
            }
            _ => Ok(()),
        }
    }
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
        // Stagger candidates deterministically. A singleton range makes every reset replayable.
        self.config.min_election_tick = self.config.election_tick + 2 * id as usize;
        self.config.max_election_tick = self.config.min_election_tick + 1;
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
            .is_some_and(|r| r.node.raft.id != u64::from(ctx.instance_id()) + 1)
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
        let r = self
            .replica
            .as_mut()
            .ok_or_else(|| CuError::from("Raft: replica not started"))?;
        out.0.clear_payload();
        out.1.clear_payload();
        out.2.clear_payload();
        if let Some(batch) = input.0.payload() {
            for sample in &batch.0 {
                r.receive(ctx, sample, self.count)?;
            }
        }
        r.node.tick();
        r.flush(&mut out.0, &mut out.1)?;
        r.propose(input.1.payload(), self.count)?;
        r.flush(&mut out.0, &mut out.1)?;
        let raft = &r.node.raft;
        out.2.set_payload(Leadership {
            term: raft.term,
            leader: instance(raft.leader_id),
            role: role(raft.state),
            voted_for: instance(raft.vote),
            commit_index: raft.raft_log.committed,
            ready: r.can_propose() && !r.joint,
            voters: r.voters,
        });
        Ok(())
    }
}

#[cfg(test)]
mod tests;
