# cu-zenoh-bridge

Bidirectional Copper bridge over Zenoh, with multiple typed channels per bridge.

## Config

Bridge-level config:
- `zenoh_config_file`: path to a Zenoh config file (optional). This should be a JSON5 file following
  Zenoh's session configuration schema. You can start from the default config:
  https://github.com/eclipse-zenoh/zenoh/blob/main/DEFAULT_CONFIG.json5
  See the configuration docs: https://zenoh.io/docs/manual/configuration/
- `zenoh_config_json`: Zenoh config as an inline JSON5 string (optional). This is useful when you
  want to embed a small config directly in your Copper config instead of providing a file.
  The schema is the same as the JSON5 file above.
- `wire_format`: default wire format (`bincode`, `json`, or `cbor`).

Per-channel config (inside `channels`):
- `route`: Zenoh key expression for the channel.
- `config.wire_format`: override the default wire format per channel.
- `config.queue_mode` (**Rx only**): `ring` (default) or `fifo`.
- `config.ring_size`: ring depth (default `1`, i.e. latest-wins). Setting it alone is enough;
  `queue_mode` need not be spelled out.

### Choosing a queue mode

An ordinary data channel consumes **at most one sample per `receive` call**, i.e. one per graph iteration. So a
channel whose publisher is faster than the consuming graph's rate falls behind, and under the
`fifo` handler it falls behind *losslessly and without bound*: the consumer keeps reading
ever-older samples, in order, with nothing dropped and no error on either side.

Measured on a loopback link, 724 B at 200 Hz against a consumer draining 100/s: the consumer
received sequence numbers 0..2490 contiguously while the publisher had reached 5908 — 12 s behind
and growing linearly. The publisher was not slowed (197 Hz sustained), so this is staleness, not
back-pressure, and it is invisible to a consumer that only checks *whether* samples arrive.

- `ring` with `ring_size: 1` (**the default**) — drops the oldest sample when full, so `receive`
  always yields the most recent one available. Right for sensor streams, and the default because
  the failure it avoids is silent while the one it causes is not.
- `fifo` — ask for it when every sample matters and the consumer is guaranteed to keep up:
  commands, events, anything where dropping one is a lost instruction.

Neither mode costs determinism. Resim copies every recorded task and bridge output out of the
CopperList and skips the implementation, so no subscriber runs at replay time and `queue_mode` has
no effect there. A drop reaches the log as an empty message with no origin, which removes a
provenance edge rather than dangling one — see `engine_replays_deterministically_when_a_ring_rx_leaks`
in `cu29_runtime::distributed_replay`.

`queue_mode` on a **Tx** channel is rejected at construction rather than ignored: it reads like it
bounds the publisher and would do nothing at all.

Tx empty-message behavior is static and comes from the Rust channel declaration, not from
`copperconfig.ron`:
- Tx channels skip `send` by default when their `CuMsg` payload is empty.
- Prefix a `tx_channels!` declaration with `[publish_empty]` to keep metadata-only publishes enabled.

Example declaration:
```rust
tx_channels! {
    ping_bin => Ping,
    [publish_empty] heartbeat => Tick = "demo/heartbeat",
}
```

With `cu-zenoh-bridge`, `[publish_empty]` means the bridge will still publish a sample with an
empty body and an attachment carrying `tov`, provenance, and a flag marking the payload as absent.

## Wire layout

Each sample carries:
- **Body**: the payload alone, encoded with the channel's `wire_format`. With `json`, a `Ping { seq, note }`
  payload is sent as `{"seq":7,"note":"hi"}`.
- **Attachment**: Copper metadata, bincode-encoded: the sender's
  `{subsystem_code, instance_id, cl_id}` provenance, the message `tov`, and whether a payload is present.

On receive, a sample with an attachment gets the sender's `tov` and provenance restored. A sample
without an attachment is treated as coming from a non-Copper publisher: its body is decoded as the
payload, `tov` is set to the receive time, and no provenance is recorded. `process_time` is always
stamped locally by the runtime around `receive`.

All Copper peers on a Zenoh network must run the same Copper version. There is no per-message
layout version or negotiation. This wire layout breaks compatibility with the previous full
`CuMsg` body; upgrade every peer together. Recorded log layouts are unchanged by this bridge change.

The attachment fields, in order, are `subsystem_code: u16`, `instance_id: u32`, `cl_id: u64`,
`tov: Tov`, `has_payload: bool`, encoded with standard bincode (little endian, variable integers).
`Tov` has discriminants `None = 0`, `Time = 1` followed by nanoseconds as `u64`, and `Range = 2`
followed by start and end nanoseconds as `u64`. The presence flag is necessary: bincode encodes
`()` as zero bytes, just like an absent payload's body. A payload-less attachment must have an
empty body. Attachments and bincode payloads must be consumed completely.

`ZenohBridge<Tx, Rx>` gives each bincode payload and each Copper attachment
a 16 MiB decode budget. Set the optional third type argument to choose a budget
in bytes for the bridge. For example, an application can give its command bridge
a 64 KiB budget in the Rust type alias referenced by its Copper configuration.

```rust
pub type CommandBridge = cu_zenoh_bridge::ZenohBridge<TxChannels, RxChannels, { 64 * 1024 }>;
```

Bincode accounts for decoded container elements, so a compact wire payload can
exceed the budget. The bridge returns a receive error when a decode exceeds it.

### Clock contract

ToV is measurement validity time, not transport arrival time. The bridge preserves `Tov::None`,
`Tov::Time` and both `Tov::Range` endpoints without rebasing. Comparing remote ToV requires peers
to share a usable execution epoch, clock domain/root/session and time scale. With v0 clock sync,
external PTP references establish that contract independently of Zenoh; enabling `clock-sync`
alone does not establish it. Locked or usable holdover quality and valid reference/error bounds
are required. The bridge does not validate remote clock domains or carry clock quality.

Moving ToV into the attachment needs no Zenoh clock-sync transport and no feature gate: it
preserves the previous full-message semantics. Unconfigured clocks start at independent local
epochs, so their remote timestamps cannot be compared directly. Bare third-party messages use
local receive time as a best-effort fallback, which includes acquisition and transport delay.
A synchronized third-party publisher may supply the documented attachment to preserve its own
measurement time; it must use the same epoch/time scale and meaningful sender provenance.

### Execution cost

This bridge currently serializes, allocates and calls Zenoh directly in `send`/`receive`, which
run in the graph's execution path. Payload-only bodies do not make it suitable for a hard
real-time loop. Bincode payloads and metadata are decoded directly from Zenoh's existing buffers, including
fragmented samples, without allocating or copying a temporary contiguous message. Fixed-size
bincode payloads and metadata decode without heap allocation. JSON/CBOR currently flatten
fragmented samples, and owned fields such as `String`/`Vec` can allocate during decoding.

Transmit encodes from the borrowed CopperList payload and transfers the resulting `Vec` to
Zenoh. Payloads are not cloned into a worker queue. Further work should encode directly into
preallocated transport buffers and hand off buffer handles; buffers may be reused only after
Zenoh releases them. Bounded payload representations are needed for allocation-free decoding.
Moving work into `preprocess`/`postprocess` alone would still run it on the runtime thread.

### Talking to non-Copper processes

A non-Copper process publishes the bare payload on an Rx route and subscribes to the bare payload
on a Tx route, ignoring the attachment. With a `json` channel, that is plain JSON matching the
payload's serde layout. See `examples/cu_zenoh_bridge_demo` for a Python client talking to a Copper
app.

Example:
```ron
bridges: [
  (
    id: "zenoh",
    type: "bridges::DemoZenohBridge",
    config: {
      "wire_format": "bincode",
      "zenoh_config_file": "/path/to/zenoh.json5",
    },
    channels: [
      Tx(id: "ping_bin", route: "demo/ping/bin"), // default to bincode as per bridge config
      Tx(id: "ping_json", route: "demo/ping/json", config: { "wire_format": "json" }),
      Rx(id: "pong_bin", route: "demo/pong/bin"),
      Rx(id: "pong_json", route: "demo/pong/json", config: { "wire_format": "json" }),
      // A sensor stream: keep only the newest sample rather than falling behind in order.
      Rx(id: "odom", route: "demo/odom", config: { "queue_mode": "ring", "ring_size": 1 }),
    ],
  ),
],
```

Inline JSON5 example:
```ron
config: {
  "zenoh_config_json": r#"
    {
      scouting: { timeout_ms: 1000 },
      transport: { unicast: { max_links: 2 } }
    }
  "#,
}
```

### Broadcast routes

Use the same route at both ends. Copper carries the sender's subsystem,
instance and CopperList ID in the attachment. A plain payload broadcasts
once to all subscribers.

```ron
Tx(id: "position_tx", route: "show/position"),
Rx(id: "position_rx", route: "show/position", config: {"ring_size": 800}),
```

For interoperability with an existing key layout, ordinary routes still
expand `{instance_id}` to the local instance ID at startup and accept Zenoh
wildcards on receive.

A Multi-Copper bus describes the group in the deployment manifest. Configure
peer connectivity separately through the Zenoh session configuration.
The manifest neither establishes mesh links nor guarantees delivery.

### Bounded drains

For applications driving the bridge directly, call
`bridge.receive_batch(&ctx, &Rx::DATA, &mut slots)?` with a reusable slice of
`CuMsg<T>`. Iterate only the returned prefix. Every sample keeps its own ToV
and origin, including metadata-only publications. No waiting occurs when the
queue is empty. Size the queue for the expected burst independently of the
slice length. A ring of one can still discard earlier samples before the poll.

A host polling batches directly must record the observed prefix itself for replay.
Generated graphs use scalar receives by default. Set `batch_rx: true` on the
Multi-Copper bus to drain a bounded batch directly into the CopperList.
The graph edge then carries `CuRxBatch<T, N>`. Each entry keeps its own
origin and ToV for distributed replay. Empty queues produce an absent batch.
Excess samples remain queued subject to the configured queue policy.

In simulation, a successful batched receive calls
`SimStep::<Bridge>Rx<Channel>Received(&mut CuMsg<CuRxBatch<T, N>>)` even
when the queue is empty. A simulator can delay or drop whole samples here
before downstream tasks run. A pre-receive override that supplies recorded
data skips both the bridge receive and this callback. See the
[drone radio simulation](../../../examples/cu_drone_show/src/sim.rs).

### Addressed buses

Use the same plain route prefix on both channels, for example `fleet/updates`.
Declare the inner wire type in both channel macros and in the deployment manifest.

```ron
buses: [(
    id: "updates",
    publishers: ["robot/link/updates_tx"],
    subscribers: ["robot/link/updates_rx"],
    msg: "u32",
    delivery: addressed,
    batch_rx: true,
)],
```

A `CuTxBatch<T, N, BYTES>` can mix all three delivery modes on one channel.
The destination selector stays local. Each publication carries the same
inner payload and Copper attachment as a plain broadcast.

```rust
type Outgoing = CuTxBatch<u32, 8, 25>;
type Incoming = CuRxBatch<u32, 64>;

let batch = output.payload_mut().get_or_insert_default();
batch.0.clear();
batch.send_to(CuRecipients::All, 10)?;
batch.send_to(CuRecipients::One(17), 20)?;
batch.send_to(CuRecipients::Many(selected_instances), 30)?;
```

`All` publishes once to the destination subsystem, including the sender
if subscribed. `One` publishes to one instance. `Many` encodes the payload
once and publishes to each selected instance. On a bus with several
subscriber subsystems use `send_to_subsystem(code, recipients, value)`.

The bridge resolves the group key and instance keys at startup. Both
subscriptions feed one FIFO or ring per addressed channel. Use `batch_rx`
independently on addressed and ordinary broadcast buses.

A full transmit batch returns an error. An empty set sends nothing. An unknown
destination or an instance outside the declared inventory rejects the batch before
publication. Delivery is best effort and congestion can drop publications.
See the [three-instance example](../../../examples/cu_zenoh_bridge_demo/tests/addressed.rs).

### Instance liveliness

Enable the optional `membership` Cargo feature on `cu-zenoh-bridge` and
declare a typed Rx channel in your bridge's channel set.

```rust
rx_channels! {
    members => cu29::payload::CuMembership,
}
```

Use a concrete group prefix as the route. Connect the channel to any tasks
that need to observe changes.

```ron
// In the bridge's channels
Rx(id: "members", route: "fleet/live", config: {"membership": "participant"}),

// In cnx
(src: "zenoh/members", dst: "peers", msg: "cu29::payload::CuMembership"),
```

A `participant` advertises `fleet/live/{instance_id}` from bridge start to stop.
An `observer` only watches. Both see a local snapshot of the group, including
their own token if present. A partition can make a participant disappear.
Use a unique decimal ID under each prefix. The default 32-byte bitmap covers
IDs 0 through 255. The bridge rejects an out-of-range local participant at
startup and ignores remote tokens outside the configured range.

Zenoh reports existing tokens as well as new ones. Discovery can span several
iterations, so the first snapshot may be partial or empty. After that the
bridge publishes a snapshot only when the visible set changes. An absent
payload means keep the previous view. An empty bitmap means nobody is visible.
Changes that cancel between observations produce no update. With task logging
enabled, replay receives the recorded snapshots on the same iterations.

For example, a task can keep `members: CuLatchedState<CuMembership>` and
inspect departures only when it gets a new snapshot.

```rust
if let Some(current) = input.payload() {
    if let Some(previous) = self.members.get() {
        for id in current.left_since(previous) {
            // Discard observations from this participant.
        }
    }
    self.members.set(*current);
}
```

Use `contains(id)`, `count()`, or `members()` to query the current view.
`joined_since(previous)` and `left_since(previous)` iterate in ascending ID order.
Include the latched view in the task's keyframe if it affects future outputs.

To size the bitmap by participant count, use the same type alias in the
Rx channel and graph connection. Let the bridge derive its byte count from
the alias. For example, 1,024 IDs use 128 bytes.

```rust
type Members = cu29::cu_membership!(1024);
type Bridge = ZenohBridge<Tx, Rx, { 16 * 1024 * 1024 }, { size_of::<Members>() }>;
```

The third parameter sets the decode limit. Membership channels do not use
data queues or wire formats.

### Shared sessions

For co-located simulations, call `bridge.set_shared_sessions(&tx, &rx)?`
before startup to share caller-owned sessions across bridge instances.
Each bridge retains its own channels and membership. This overrides the
bridge session configuration. Stopping a bridge leaves shared sessions open.

Before starting the bridge, a host that models packet loss can move
unscheduled Rx channels into a separately driven bridge with
`bridge.split_rx(&[Rx::POSITION.id, Rx::MOTION.id])?`. Start that bridge
with the same instance context and use `receive_batch` for those channels.
Leave all channels connected to graph tasks on the original bridge.
