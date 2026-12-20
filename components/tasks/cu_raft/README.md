# cu-raft

Run one in-memory Raft replica per Copper instance. The task consumes a batch
of peer messages and an optional local proposal. It emits addressed messages,
applied decisions and a leadership snapshot. The application owns the policy
for proposing decisions and changing voters.

## Wire a three-robot group

Use one subsystem with three instances. Choose an application payload that
implements `CuMsgPayload`. Here a decision is a waypoint ID.

```rust
pub type Decision = u32;
pub type Replica = cu_raft::Raft<Decision, 16>;
pub type Incoming = cu_raft::RaftInbox<16>;
pub type Outgoing = cu_raft::RaftBatch<16>;
pub type Request = cu_raft::Proposal<Decision>;
pub type Applied = cu_raft::Committed<Decision>;
```

Declare the wire type `cu_raft::RaftMessage` in both channel macros and
in the [Multi-Copper bus](../../../examples/cu_drone_show/multi_copper.ron).

```ron
(
    id: "raft",
    publishers: ["robot/zenoh/raft_tx"],
    subscribers: ["robot/zenoh/raft_rx"],
    msg: "cu_raft::RaftMessage",
    delivery: addressed,
    batch_rx: true,
)
```

Use the same route prefix on both Zenoh channels. Add these entries to
the [robot graph](../../../examples/cu_drone_show/copperconfig.ron).

```ron
// tasks
(id: "raft", type: "crate::Replica", config: {"voters": 3}),

// zenoh channels
Tx(id: "raft_tx", route: "fleet/raft"),
Rx(id: "raft_rx", route: "fleet/raft", config: {"ring_size": 64}),

// cnx
(src: "zenoh/raft_rx", dst: "raft", msg: "crate::Incoming"),
(src: "raft", dst: "zenoh/raft_tx", msg: "crate::Outgoing"),
(src: "raft", dst: "policy", msg: "crate::Applied"),
(src: "raft", dst: "policy", msg: "cu_raft::Leadership"),
(src: "policy", dst: "raft", msg: "crate::Request", delivery: next),
```

## Propose and apply

```rust
request.clear_payload();
if leadership.ready && let Some(waypoint) = pending {
    request.set_payload(cu_raft::Proposal::Append {
        term: leadership.term,
        decision: waypoint,
    });
}
if let Some(entries) = applied.payload() {
    for entry in &entries.0 {
        apply(entry.index, entry.decision);
    }
}
```

Only applied decisions authorize action. The feedback edge delivers a
proposal on the next cycle. A leader accepts one at a time after applying
its current-term barrier. Followers and busy leaders ignore requests, as
does any replica whose term changed. Use application IDs to deduplicate
retries. Internal Raft entries can create gaps in the reported indices.

* `voters` sets the initial inventory of 1–256 instances, numbered from zero.
  `Proposal::SetVoters { term, voters }` takes a nonempty `CuInstanceSet`
  within that inventory. Multiple changes use joint consensus. Liveliness
  alone never changes quorum.
* One process call advances one tick. Defaults are `heartbeat_ticks: 8`,
  `election_ticks: 32`, `pre_vote: true` and `check_quorum: true`. Election
  timeouts add two ticks per lower-numbered voter in the applied membership.
  Joint configurations count each voter in either set once. Removing voters
  closes gaps in the schedule without changing Copper instance IDs.
* Size the batch for bursts in both directions. It must fit at least the
  initial voter count. A full transmit batch returns an error. The task
  applies up to four log entries per cycle and retains the rest for catch-up.
* The bus connects one trusted subsystem. The task checks the Copper origin,
  sender and destination instance IDs before decoding append entries.
  These checks assume trusted peers and do not authenticate traffic.

## Lifetime

This `std` task uses cu-bincode and an in-memory log. It allocates and
retains the full log for the session. Copper keyframes capture replica state
for replay with the same configuration. There is no durable restart protocol
or log compaction. Start a fresh group after losing replica state.

See the [drone show](../../../examples/cu_drone_show) for formation votes,
voter removal and leader failover.

## Engine and compatibility

The private engine in `src/engine` is adapted from
[TiKV raft-rs 0.7.0](https://github.com/tikv/raft-rs/tree/10c6e9db6792b85c81784e44fc278f895d5f0ab0)
under [Apache-2.0](LICENSE-raft). The crate includes the engine, native protocol
types and upstream unit and data-driven tests. It needs no code generator.
Copper uses deterministic election timeouts and only the V2 membership protocol.
The task drives the state machine directly. Each tick persists pending entries
to the in-memory log before publishing peer traffic. A leader can reach quorum
on its own append, so the task checks for new commits again after persistence.

Copper records the message kind, instance IDs, term, log position, commit
position and rejection information as typed fields. Votes, heartbeats and
responses carry no nested frame. Only nonempty appends encode log entries.
Peer messages, membership changes and keyframes use cu-bincode. Upgrade
every replica together and start a new session. Earlier development builds
used incompatible protobuf or opaque cu-bincode frames. The decoder rejects
trailing bytes and limits allocation claims for an append batch or membership
change to 64 MiB.
