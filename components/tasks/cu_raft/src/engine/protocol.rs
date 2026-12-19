//! Native consensus types adapted from TiKV raft-proto 0.7.0 (Apache-2.0).
//! Field order and enum order define the Copper wire format.
use bincode::{
    Decode, Encode,
    error::{DecodeError, EncodeError},
};
use bytes::Bytes;
use std::ops::Deref;

// Preserve cheap entry clones when replicating the same payload to multiple peers.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Buffer(Bytes);

impl<T: Into<Bytes>> From<T> for Buffer {
    fn from(value: T) -> Self {
        Self(value.into())
    }
}
impl Deref for Buffer {
    type Target = [u8];
    fn deref(&self) -> &[u8] {
        &self.0
    }
}
impl Encode for Buffer {
    fn encode<E: bincode::enc::Encoder>(&self, encoder: &mut E) -> Result<(), EncodeError> {
        self.0.as_ref().encode(encoder)
    }
}
impl<C> Decode<C> for Buffer {
    fn decode<D: bincode::de::Decoder<Context = C>>(decoder: &mut D) -> Result<Self, DecodeError> {
        Vec::<u8>::decode(decoder).map(Into::into)
    }
}
bincode::impl_borrow_decode!(Buffer);

pub trait Wire: Encode + Decode<()> + Sized {
    fn write_to_bytes(&self) -> Result<Vec<u8>, EncodeError> {
        bincode::encode_to_vec(self, bincode::config::standard())
    }
    fn parse_from_bytes(bytes: &[u8]) -> Result<Self, DecodeError> {
        // Bound allocation claims from untrusted length prefixes.
        let (value, used) = bincode::decode_from_slice(
            bytes,
            bincode::config::standard().with_limit::<{ 64 * 1024 * 1024 }>(),
        )?;
        if used != bytes.len() {
            return Err(DecodeError::Other("Trailing Raft frame data"));
        }
        Ok(value)
    }
    fn compute_size(&self) -> u32 {
        let mut size = bincode::enc::write::SizeWriter::default();
        bincode::encode_into_writer(self, &mut size, bincode::config::standard())
            .expect("Raft entry size");
        size.bytes_written.try_into().unwrap_or(u32::MAX)
    }
}
impl<T: Encode + Decode<()>> Wire for T {}
#[derive(Clone, Debug, Default, PartialEq, Eq, Encode, Decode, Copy)]
pub enum EntryType {
    #[default]
    EntryNormal,

    EntryConfChangeV2,
}

#[derive(Clone, Debug, Default, PartialEq, Eq, Encode, Decode)]
pub struct Entry {
    pub entry_type: EntryType,
    pub term: u64,
    pub index: u64,
    pub data: Buffer,
    pub context: Buffer,
    pub sync_log: bool,
}

#[derive(Clone, Debug, Default, PartialEq, Eq, Encode, Decode)]
pub struct SnapshotMetadata {
    pub conf_state: ConfState,
    pub index: u64,
    pub term: u64,
}

#[derive(Clone, Debug, Default, PartialEq, Eq, Encode, Decode)]
pub struct Snapshot {
    pub data: Buffer,
    pub metadata: SnapshotMetadata,
}

#[derive(Clone, Debug, Default, PartialEq, Eq, Encode, Decode, Copy)]
#[allow(clippy::enum_variant_names)] // Keep upstream Raft terminology.
pub enum MessageType {
    #[default]
    MsgHup,
    MsgBeat,
    MsgPropose,
    MsgAppend,
    MsgAppendResponse,
    MsgRequestVote,
    MsgRequestVoteResponse,
    MsgSnapshot,
    MsgHeartbeat,
    MsgHeartbeatResponse,
    MsgUnreachable,
    MsgSnapStatus,
    MsgCheckQuorum,
    MsgTransferLeader,
    MsgTimeoutNow,
    MsgReadIndex,
    MsgReadIndexResp,
    MsgRequestPreVote,
    MsgRequestPreVoteResponse,
}

#[derive(Clone, Debug, Default, PartialEq, Eq, Encode, Decode)]
pub struct Message {
    pub msg_type: MessageType,
    pub to: u64,
    pub from: u64,
    pub term: u64,
    pub log_term: u64,
    pub index: u64,
    pub entries: Vec<Entry>,
    pub commit: u64,
    pub commit_term: u64,
    pub snapshot: Option<Snapshot>,
    pub request_snapshot: u64,
    pub reject: bool,
    pub reject_hint: u64,
    pub context: Buffer,
    pub deprecated_priority: u64,
    pub priority: i64,
}

#[derive(Clone, Debug, Default, PartialEq, Eq, Encode, Decode)]
pub struct HardState {
    pub term: u64,
    pub vote: u64,
    pub commit: u64,
}

#[derive(Clone, Debug, Default, PartialEq, Eq, Encode, Decode, Copy)]
pub enum ConfChangeTransition {
    #[default]
    Auto,
    Implicit,
    Explicit,
}

#[derive(Clone, Debug, Default, PartialEq, Eq, Encode, Decode)]
pub struct ConfState {
    pub voters: Vec<u64>,
    pub learners: Vec<u64>,
    pub voters_outgoing: Vec<u64>,
    pub learners_next: Vec<u64>,
    pub auto_leave: bool,
}

#[derive(Clone, Debug, Default, PartialEq, Eq, Encode, Decode, Copy)]
#[allow(clippy::enum_variant_names)] // Keep upstream Raft terminology.
pub enum ConfChangeType {
    #[default]
    AddNode,
    RemoveNode,
    AddLearnerNode,
}

#[derive(Clone, Debug, Default, PartialEq, Eq, Encode, Decode)]
pub struct ConfChangeSingle {
    pub change_type: ConfChangeType,
    pub node_id: u64,
}

#[derive(Clone, Debug, Default, PartialEq, Eq, Encode, Decode)]
pub struct ConfChangeV2 {
    pub transition: ConfChangeTransition,
    pub changes: Vec<ConfChangeSingle>,
    pub context: Buffer,
}

impl Snapshot {
    pub fn is_empty(&self) -> bool {
        self.metadata.index == 0
    }
}
impl SnapshotMetadata {
    pub fn get_conf_state(&self) -> &ConfState {
        &self.conf_state
    }
}
impl Message {
    pub fn take_entries(&mut self) -> Vec<Entry> {
        std::mem::take(&mut self.entries)
    }
}
impl Entry {
    pub fn take_data(&mut self) -> Buffer {
        std::mem::take(&mut self.data)
    }
}
impl ConfState {
    pub fn get_voters(&self) -> &[u64] {
        &self.voters
    }
    pub fn get_learners(&self) -> &[u64] {
        &self.learners
    }
    pub fn get_voters_outgoing(&self) -> &[u64] {
        &self.voters_outgoing
    }
    pub fn get_learners_next(&self) -> &[u64] {
        &self.learners_next
    }
}
impl<A: IntoIterator<Item = u64>, B: IntoIterator<Item = u64>> From<(A, B)> for ConfState {
    fn from((voters, learners): (A, B)) -> Self {
        Self {
            voters: voters.into_iter().collect(),
            learners: learners.into_iter().collect(),
            ..Self::default()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn append_roundtrip_preserves_payload_and_size() {
        let change = ConfChangeV2 {
            transition: ConfChangeTransition::Explicit,
            changes: vec![ConfChangeSingle {
                change_type: ConfChangeType::RemoveNode,
                node_id: 300,
            }],
            ..Default::default()
        };
        let entry = Entry {
            entry_type: EntryType::EntryConfChangeV2,
            term: 300,
            index: 65536,
            data: change.write_to_bytes().unwrap().into(),
            ..Default::default()
        };
        assert_eq!(
            entry.compute_size() as usize,
            entry.write_to_bytes().unwrap().len()
        );
        let frame = Message {
            msg_type: MessageType::MsgAppend,
            entries: vec![entry],
            ..Default::default()
        };
        let bytes = frame.write_to_bytes().unwrap();
        let decoded = Message::parse_from_bytes(&bytes).unwrap();
        assert_eq!(frame, decoded);
        assert_eq!(
            change,
            ConfChangeV2::parse_from_bytes(&decoded.entries[0].data).unwrap()
        );
    }

    #[test]
    fn reject_malformed_frames() {
        let mut bytes = Message::default().write_to_bytes().unwrap();
        assert!(Message::parse_from_bytes(&bytes[..bytes.len() - 1]).is_err());
        bytes.push(0);
        assert!(Message::parse_from_bytes(&bytes).is_err());
        assert!(Message::parse_from_bytes(&[99]).is_err());
        let oversized = (usize::MAX).write_to_bytes().unwrap();
        assert!(Buffer::parse_from_bytes(&oversized).is_err());
    }
}
