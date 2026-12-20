// Modified for Copper from TiKV raft-rs 0.7.0 (Apache-2.0).
// Copyright 2019 TiKV Project Authors. Licensed under Apache-2.0.

// Copyright 2015 The etcd Authors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

//! Synchronous Raft processing for a Copper task tick.
use super::*;
use engine::protocol::{
    self, ConfChangeSingle, ConfChangeTransition, ConfChangeType, ConfChangeV2, EntryType,
    HardState, Message, MessageType, Wire,
};

pub(super) struct Replica {
    pub(super) raft: engine::Raft<MemStorage>,
    persisted: HardState,
    voters: CuInstanceSet,
    joint: bool,
    pub(super) applied_term: u64,
}

impl Replica {
    pub(super) fn new(config: &Config, store: MemStorage) -> CuResult<Self> {
        let raft = engine::Raft::new(config, store).map_err(error)?;
        let mut replica = Self {
            persisted: raft.hard_state(),
            raft,
            voters: CuInstanceSet::default(),
            joint: false,
            applied_term: 0,
        };
        replica.update_voters();
        Ok(replica)
    }

    fn update_voters(&mut self) {
        let voters = &self.raft.prs().conf().voters;
        self.joint = !voters.outgoing.is_empty();
        self.voters = CuInstanceSet::default();
        for &id in voters.incoming.ids() {
            if let Some(id) = instance(id) {
                self.voters.set(id, true);
            }
        }
    }

    pub(super) fn receive(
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
        let Some(msg) = packet.for_replica(origin.instance_id, ctx.instance_id()) else {
            return Ok(());
        };
        // Requests can arrive from a newly configured voter. Responses need
        // an existing progress record for their sender.
        if packet.kind.is_response() && self.raft.prs().get(msg.from).is_none() {
            return Ok(());
        }
        self.raft.step(msg).map_err(error)
    }

    fn take_committed(&mut self, since: u64) -> Vec<protocol::Entry> {
        let entries = self
            .raft
            .raft_log
            .next_entries_since(since, Some(self.raft.max_committed_size_per_ready))
            .unwrap_or_default();
        self.raft.reduce_uncommitted_size(&entries);
        entries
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
                let state = self.raft.apply_conf_change(&change).map_err(error)?;
                self.raft.store().wl().set_conf_state(state);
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

    pub(super) fn flush<D: CuMsgPayload, const N: usize>(
        &mut self,
        tx: &mut CuMsg<RaftBatch<N>>,
        committed: &mut CuMsg<Committed<D>>,
    ) -> CuResult<()> {
        let state = self.raft.hard_state();
        let log = &self.raft.raft_log;
        if self.raft.msgs.is_empty()
            && state == self.persisted
            && log.unstable_entries().is_empty()
            && !log.has_next_entries()
        {
            return Ok(());
        }

        // Copper owns the in-memory store. Append directly from the unstable
        // slice and remember its boundary before applying any voter changes.
        let applied = log.applied;
        let entries = self.take_committed(applied);
        let messages = std::mem::take(&mut self.raft.msgs);
        let pending = self.raft.raft_log.unstable_entries();
        let last = pending.last().map(|e| (e.index, e.term));
        if last.is_some() || state != self.persisted {
            let mut store = self.raft.store().wl();
            store.append(pending).map_err(error)?;
            if state != self.persisted {
                store.set_hardstate(state.clone());
                self.persisted = state;
            }
        }
        let applied = entries.last().map_or(applied, |e| e.index);
        self.apply(entries, committed)?;
        if let Some((index, term)) = last {
            self.raft.raft_log.stable_entries(index, term);
            self.raft.on_persist_entries(index, term);
        }

        // Persisting the leader's own append can advance quorum. Drain that
        // second batch before marking either batch applied, in log order.
        let entries = self.take_committed(applied);
        let after_persist = std::mem::take(&mut self.raft.msgs);
        assert!(after_persist.is_empty() || self.raft.state == Role::Leader);
        let index = self.raft.raft_log.committed;
        if index > self.persisted.commit {
            self.raft.store().wl().mut_hard_state().commit = index;
            self.persisted.commit = index;
        }
        assert_eq!(self.raft.hard_state(), self.persisted);
        self.raft.commit_apply(applied);
        let applied = entries.last().map_or(applied, |e| e.index);
        self.apply(entries, committed)?;
        self.raft.commit_apply(applied);
        // A removed leader must step down before the next local proposal.
        let raft = &mut self.raft;
        if raft.state == Role::Leader && !raft.promotable() {
            let term = raft.term;
            raft.become_follower(term, 0);
        }
        for msg in messages.into_iter().chain(after_persist) {
            let packet = RaftMessage::try_from(msg)?;
            tx.payload_mut()
                .get_or_insert_default()
                .send_to(packet.to, packet)?;
        }
        Ok(())
    }

    pub(super) fn leadership(&self) -> Leadership {
        let raft = &self.raft;
        Leadership {
            term: raft.term,
            leader: instance(raft.leader_id),
            role: raft.state,
            voted_for: instance(raft.vote),
            commit_index: raft.raft_log.committed,
            ready: self.can_propose() && !self.joint,
            voters: self.voters,
        }
    }

    fn can_propose(&self) -> bool {
        let raft = &self.raft;
        raft.state == Role::Leader
            && self.applied_term == raft.term
            && raft.raft_log.applied == raft.raft_log.last_index()
    }

    fn append(&mut self, entry_type: EntryType, data: Vec<u8>) -> CuResult<()> {
        self.raft
            .step(Message {
                msg_type: MessageType::MsgPropose,
                from: self.raft.id,
                entries: vec![protocol::Entry {
                    entry_type,
                    data: data.into(),
                    ..Default::default()
                }],
                ..Default::default()
            })
            .map_err(error)
    }

    fn change_voters(&mut self, change: ConfChangeV2) -> CuResult<()> {
        self.append(
            EntryType::EntryConfChangeV2,
            change.write_to_bytes().map_err(error)?,
        )
    }

    pub(super) fn propose<D: CuMsgPayload>(
        &mut self,
        proposal: Option<&Proposal<D>>,
        count: u32,
    ) -> CuResult<()> {
        if !self.can_propose() {
            return Ok(());
        }
        let term = self.raft.term;
        if self.joint {
            return self.change_voters(ConfChangeV2::default());
        }
        match proposal {
            Some(Proposal::Append {
                term: observed,
                decision,
            }) if *observed == term => {
                let bytes = bincode::encode_to_vec(Some(decision), bincode::config::standard())
                    .map_err(error)?;
                self.append(EntryType::EntryNormal, bytes)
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
                self.change_voters(change)
            }
            _ => Ok(()),
        }
    }
}
