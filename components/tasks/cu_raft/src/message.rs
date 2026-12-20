//! Only peer traffic crosses the Copper bus. Engine-local commands stay private.
use super::{error, instance};
use crate::engine::protocol::{Message, MessageType, Wire};
use bincode::{Decode, Encode};
use cu29::prelude::*;
use serde::{Deserialize, Serialize};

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
    pub(super) fn is_response(self) -> bool {
        matches!(
            self,
            Self::PreVoteResponse
                | Self::VoteResponse
                | Self::AppendResponse
                | Self::HeartbeatResponse
        )
    }

    fn from_engine(kind: MessageType) -> Option<Self> {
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

/// Peer traffic addressed by zero-based Copper instance IDs.
/// Only nonempty appends carry a separately encoded log batch.
#[derive(Default, Clone, Debug, Serialize, Deserialize, Encode, Decode, Reflect)]
pub struct RaftMessage {
    pub kind: RaftMessageKind,
    pub from: u32,
    pub to: u32,
    pub term: u64,
    pub rejected: bool,
    pub log_term: u64,
    pub index: u64,
    pub commit: u64,
    pub commit_term: u64,
    pub reject_hint: u64,
    entries: Vec<u8>,
}

/// Incoming protocol messages with independent sender metadata.
pub type RaftInbox<const N: usize> = CuRxBatch<RaftMessage, N>;
/// Addressed outgoing protocol messages.
pub type RaftBatch<const N: usize> = CuTxBatch<RaftMessage, N>;

impl TryFrom<Message> for RaftMessage {
    type Error = CuError;

    fn try_from(msg: Message) -> CuResult<Self> {
        let kind = RaftMessageKind::from_engine(msg.msg_type)
            .ok_or_else(|| CuError::from("Raft: unsupported message"))?;
        if msg.snapshot.is_some()
            || msg.request_snapshot != 0
            || !msg.context.is_empty()
            || msg.priority != 0
            || msg.deprecated_priority != 0
            || (!msg.entries.is_empty() && kind != RaftMessageKind::AppendEntries)
        {
            return Err("Raft: unsupported peer fields".into());
        }
        Ok(Self {
            kind,
            from: instance(msg.from).ok_or_else(|| CuError::from("Raft: invalid sender"))?,
            to: instance(msg.to).ok_or_else(|| CuError::from("Raft: invalid peer"))?,
            term: msg.term,
            rejected: msg.reject,
            log_term: msg.log_term,
            index: msg.index,
            commit: msg.commit,
            commit_term: msg.commit_term,
            reject_hint: msg.reject_hint,
            entries: if msg.entries.is_empty() {
                Vec::new()
            } else {
                msg.entries.write_to_bytes().map_err(error)?
            },
        })
    }
}

impl RaftMessage {
    pub(super) fn for_replica(&self, sender: u32, local: u32) -> Option<Message> {
        if self.from != sender || self.to != local {
            return None;
        }
        use RaftMessageKind::*;
        Some(Message {
            msg_type: match self.kind {
                PreVote => MessageType::MsgRequestPreVote,
                PreVoteResponse => MessageType::MsgRequestPreVoteResponse,
                RequestVote => MessageType::MsgRequestVote,
                VoteResponse => MessageType::MsgRequestVoteResponse,
                AppendEntries => MessageType::MsgAppend,
                AppendResponse => MessageType::MsgAppendResponse,
                Heartbeat => MessageType::MsgHeartbeat,
                HeartbeatResponse => MessageType::MsgHeartbeatResponse,
            },
            from: u64::from(sender) + 1,
            to: u64::from(local) + 1,
            term: self.term,
            reject: self.rejected,
            log_term: self.log_term,
            index: self.index,
            commit: self.commit,
            commit_term: self.commit_term,
            reject_hint: self.reject_hint,
            entries: if self.entries.is_empty() {
                Vec::new()
            } else if self.kind == AppendEntries {
                Vec::parse_from_bytes(&self.entries).ok()?
            } else {
                return None;
            },
            ..Default::default()
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::engine::protocol::Entry;

    #[test]
    fn copper_packets_preserve_peer_fields_and_validate_addresses() {
        use MessageType::*;
        for msg_type in [
            MsgRequestPreVote,
            MsgRequestPreVoteResponse,
            MsgRequestVote,
            MsgRequestVoteResponse,
            MsgAppend,
            MsgAppendResponse,
            MsgHeartbeat,
            MsgHeartbeatResponse,
        ] {
            let mut msg = Message {
                msg_type,
                from: 1,
                to: 200,
                term: 23,
                log_term: 17,
                index: 1025,
                commit: 910,
                commit_term: 15,
                reject: msg_type == MsgAppendResponse,
                reject_hint: 507,
                ..Default::default()
            };
            if msg_type == MsgAppend {
                msg.entries.push(Entry {
                    index: 1026,
                    term: 23,
                    ..Default::default()
                });
            }
            let packet = RaftMessage::try_from(msg.clone()).unwrap();
            assert_eq!(packet.entries.is_empty(), msg.entries.is_empty());
            let bytes = packet.write_to_bytes().unwrap();
            let packet = RaftMessage::parse_from_bytes(&bytes).unwrap();
            assert!(packet.for_replica(1, 199).is_none());
            assert!(packet.for_replica(0, 198).is_none());
            assert_eq!(packet.for_replica(0, 199), Some(msg));
        }
    }

    #[test]
    fn local_commands_never_cross_the_bus() {
        use MessageType::*;
        for kind in [
            MsgHup,
            MsgBeat,
            MsgPropose,
            MsgSnapshot,
            MsgUnreachable,
            MsgSnapStatus,
            MsgCheckQuorum,
            MsgTransferLeader,
            MsgTimeoutNow,
            MsgReadIndex,
            MsgReadIndexResp,
        ] {
            assert_eq!(RaftMessageKind::from_engine(kind), None);
        }
    }

    #[test]
    fn malformed_batches_stay_out_of_consensus() {
        let mut packet = RaftMessage {
            to: 1,
            kind: RaftMessageKind::AppendEntries,
            entries: vec![1],
            ..Default::default()
        };
        assert!(packet.for_replica(0, 1).is_none());
        packet.entries = vec![0, 0];
        assert!(packet.for_replica(0, 1).is_none());
        packet.kind = RaftMessageKind::Heartbeat;
        packet.entries = vec![0];
        assert!(packet.for_replica(0, 1).is_none());
    }
}
