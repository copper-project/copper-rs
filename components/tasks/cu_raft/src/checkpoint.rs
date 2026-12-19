//! Capture a fully advanced replica between calls to process. No transport state is retained.
use super::*;
use bincode::error::{DecodeError, EncodeError};
use engine::ProgressState;
use engine::protocol::HardState;

#[derive(Encode, Decode)]
struct Peer {
    id: u64,
    matched: u64,
    next: u64,
    committed: u64,
    replicating: bool,
    paused: bool,
    active: bool,
    in_flight: bool,
}

#[derive(Encode, Decode)]
struct Checkpoint<Q = Vec<Message>> {
    instance: u32,
    hard_state: HardState,
    configuration: ConfState,
    entries: Vec<engine::protocol::Entry>,
    role: Role,
    leader: u64,
    election_elapsed: usize,
    heartbeat_elapsed: usize,
    applied: u64,
    applied_term: u64,
    pending_conf: u64,
    peers: Vec<Peer>,
    ballots: Vec<(u64, bool)>,
    queued: Q,
}

impl<D, const N: usize> Freezable for Raft<D, N> {
    fn freeze<E: bincode::enc::Encoder>(&self, encoder: &mut E) -> Result<(), EncodeError> {
        let Some(replica) = &self.replica else {
            return None::<Checkpoint>.encode(encoder);
        };
        let raft = &replica.node.raft;
        let prs = raft.prs();
        let mut peers = Vec::new();
        for (&id, p) in prs.iter() {
            if p.state == ProgressState::Snapshot || p.ins.count() > 1 {
                return Err(EncodeError::Other("Unsupported Raft replication state"));
            }
            peers.push(Peer {
                id,
                matched: p.matched,
                next: p.next_idx,
                committed: p.committed_index,
                replicating: p.state == ProgressState::Replicate,
                paused: p.paused,
                active: p.recent_active,
                in_flight: p.ins.full(),
            });
        }
        peers.sort_unstable_by_key(|p| p.id);
        let mut ballots: Vec<_> = prs
            .votes()
            .iter()
            .map(|(&id, &granted)| (id, granted))
            .collect();
        ballots.sort_unstable();
        let mut conf = prs.conf().to_conf_state();
        conf.voters.sort_unstable();
        conf.voters_outgoing.sort_unstable();
        Some(Checkpoint {
            instance: (raft.id - 1) as u32,
            hard_state: raft.hard_state(),
            configuration: conf,
            entries: raft.raft_log.all_entries(),
            role: role(raft.state),
            leader: raft.leader_id,
            election_elapsed: raft.election_elapsed,
            heartbeat_elapsed: raft.heartbeat_elapsed(),
            applied: raft.raft_log.applied,
            applied_term: replica.applied_term,
            pending_conf: raft.pending_conf_index,
            peers,
            ballots,
            queued: &raft.msgs,
        })
        .encode(encoder)
    }

    fn thaw<R: bincode::de::Decoder>(&mut self, decoder: &mut R) -> Result<(), DecodeError> {
        let Some(saved) = Option::<Checkpoint>::decode(decoder)? else {
            self.replica = None;
            return Ok(());
        };
        let conf = saved.configuration;
        let hs = saved.hard_state;
        let entries = saved.entries;
        if saved.instance >= self.count
            || saved.applied > hs.commit
            || hs.commit > entries.len() as u64
            || saved.heartbeat_elapsed >= self.config.heartbeat_tick
            || entries
                .iter()
                .enumerate()
                .any(|(i, e)| e.index != i as u64 + 1)
        {
            return Err(DecodeError::Other("Invalid Raft checkpoint"));
        }
        self.configure_instance(saved.instance);
        let store = MemStorage::new_with_conf_state(conf);
        store
            .wl()
            .append(&entries)
            .map_err(|e| DecodeError::OtherString(e.to_string()))?;
        store.wl().set_hardstate(hs);
        let config = Config {
            applied: saved.applied,
            ..self.config.clone()
        };
        let mut replica =
            Replica::new(&config, store).map_err(|e| DecodeError::OtherString(e.to_string()))?;
        replica.applied_term = saved.applied_term;
        let raft = &mut replica.node.raft;
        raft.state = match saved.role {
            Role::Leader => StateRole::Leader,
            Role::Follower => StateRole::Follower,
            Role::Candidate => StateRole::Candidate,
            Role::PreCandidate => StateRole::PreCandidate,
        };
        // The private heartbeat counter is advanced without crossing either timeout.
        if saved.role == Role::Leader {
            for _ in 0..saved.heartbeat_elapsed {
                raft.tick();
            }
        }
        raft.leader_id = saved.leader;
        raft.election_elapsed = saved.election_elapsed;
        raft.pending_conf_index = saved.pending_conf;
        for peer in saved.peers {
            let p = raft
                .mut_prs()
                .get_mut(peer.id)
                .ok_or(DecodeError::Other("Unknown Raft peer"))?;
            p.matched = peer.matched;
            p.next_idx = peer.next;
            p.committed_index = peer.committed;
            p.state = if peer.replicating {
                ProgressState::Replicate
            } else {
                ProgressState::Probe
            };
            p.paused = peer.paused;
            p.recent_active = peer.active;
            // max_inflight_msgs is one, so only the most recent append can be outstanding.
            if peer.in_flight {
                p.ins.add(
                    peer.next
                        .checked_sub(1)
                        .ok_or(DecodeError::Other("Invalid Raft append"))?,
                );
            }
        }
        for (id, granted) in saved.ballots {
            raft.mut_prs().record_vote(id, granted);
        }
        raft.msgs = saved.queued;
        self.replica = Some(replica);
        Ok(())
    }
}
