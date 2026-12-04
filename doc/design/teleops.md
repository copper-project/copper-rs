# Teleoperation over the telemetry return link

**Proposal.** Enable `cu29/teleops` on the robot and console. Each operator input enters the robot graph through an ordinary `CuSrcTask`. Customer tasks own safety policy.

## Application API

```rust
#[derive(Teleops)]
pub struct OperatorInputs {
    pub stick: Latest<Pilot>,               // Pilot { held: bool, axes: Axes }
    pub mode: Latched<Mode>,
    pub take_photo: Event<PhotoRequest, 4>, // Four pending clicks
}
```

The derive generates one typed update and one robot inbox per field. Submit the update
against the CopperList on screen. An absent sample leaves that input alone. A latch
can explicitly send `Clear`, and an event field holds up to its declared capacity.

```rust
let (builder, mut operator) = Twin::from_telemetry(PlainUdpRx::new(rx))
    .with_teleops::<OperatorInputs>(synced_clock, return_tx)?;
let (twin, frames) = builder.spawn()?;

let mut update = operator_inputs::Update {
    stick: Some(operator.sampler.sample(Pilot { held: pad.enable(), axes: pad.axes() })),
    ..Default::default()
};
if let Some(click) = ui.next_photo_request() {
    assert!(update.take_photo.try_push(operator.sampler.sample(click)).is_ok());
}
operator.submit(displayed_copperlist_id, &mut update)?;
```

```rust
let (publish, inboxes) = OperatorInputs::inboxes()?;
let robot = Robot::builder()
    .with_resources(move |cfg| app_resources(cfg, inboxes))
    .with_telemetry_tx(boot_session_id, move |clock| {
        PlainUdpTx::builder(data_tx)
            .with_teleops(return_rx, publish, clock)
            .build()
    }, buffers)
    .build()?;
```

```ron
// One generated source and its application consumer, excerpted from the graph.
tasks: [
    (id: "stick", type: "app::operator_inputs::StickSource", resources: {"inbox": "ops.stick"}),
    (id: "control", type: "app::Control"),
],
cnx: [(src: "stick", dst: "control", msg: "app::Pilot")],
```

| Channel | Graph behavior |
| --- | --- |
| `Latest<Pilot>` | Select the newest sample in the batch for each observed robot CL. Send at most once per field per CL. Axes and enable switch share one ToV. |
| `Latched<Mode>` | Latest `Set` or `Clear` wins. Its ToV dates the transition. Consumers retain `CuLatchedState<Mode>`. |
| `Event<PhotoRequest, 4>` | FIFO, one event per iteration. Drop incoming events when full. For confirmed actions, deduplicate by request ID and publish the result. |

Idle sources emit empty messages. A full console sender returns `WouldBlock`. Success means local submission.

## Which CopperList did the operator see?

| Evidence | Meaning |
| --- | --- |
| `observed_copperlist_id: u64` | Robot frame displayed **when the input was sampled**. Scoped to the robot session. Wait for a frame before sending. |
| `CuMsg.tov` | Sample validity in robot time. Queueing and retries preserve it. |
| Accepting CopperList ID | Robot iteration in which the source emitted the command. Available from the enclosing CopperList. |

To acknowledge the displayed CopperList in a graph task, wire the same inbox into
`cu29::teleops::ObservedSource<T>` and use `cu29::teleops::Observed<T>` as the
connection payload. Read `observed_copperlist_id` and `value` from the payload
and the sample time from `CuMsg.tov`.

For policy that needs the whole update before publication, implement
`cu29::teleops::Dispatch` with the generated schema type (for example,
`type Update = operator_inputs::Update;`) and pass that dispatcher to
`with_teleops`. Copper validates the session, looks up the displayed CopperList's
robot tick, and decodes the complete update within the configured bound before
calling `dispatch`. The dispatcher can delegate to the generated publishers to
apply channel ordering and capacity checks.

The source checks the original observed CL against its actual iteration immediately before emission. Its RON setting `max_lag_cl` is the largest allowed difference (default 1). Future and expired samples are dropped. A newer observed CL supersedes an older pending joystick position. Multiple events and latch transitions within one CL retain their own transport ordering.

For an input sampled on displayed CL 812, submit the newest available reading once, using the last reading as the update’s optional stick sample. An empty batch emits nothing. Pass `Some(clock)` at console setup when that clock reads robot time. The sampler reads it at the input event, so queueing and retries preserve the original stamp. For a forwarded message it keeps the existing ToV. Pass `None` for an unsynchronized station. Its samples carry `Tov::None`, which the robot resolves to the observed CopperList’s tick. The observed ID is required in both modes.

## Deadman and replay

Example policy in `Control::process`. Start with `self.manual = None`. Read `now` from a captured robot tick every iteration, including during silence.

```rust
if let Some(pilot) = stick.payload() {
    self.manual = match (pilot.held, stick.tov) {
        (true, Tov::Time(t)) if t <= now => Some((pilot.axes, t + self.hold_time)),
        _ => None,
    };
}
match self.manual {
    Some((axes, until)) if now < until => out.set_payload(self.command(axes)),
    _ => out.set_payload(self.safe_command()),
}
```

With a 150 ms hold time, a sample already 120 ms old grants at most 30 ms of control. Capture source outputs and ToVs. Keyframe the customer's latch, command, deadline and action deduplication state so replay takes the same branch.

## Transport and verification

```text
CUOP | version | robot session | observed CopperList | sequence
     | typed update (optional samples and bounded event lists, each sample carrying its validity)
```

One reader per endpoint routes `CUFB` to FEC and `CUOP` to typed inboxes. Custom transports can publish into the same inboxes. Use a trusted or authenticated carrier. Build the robot and console from the same channel and payload definitions. Validate framing, session, ordering and queue capacity before publishing any part of the update.

Use preallocated inboxes, bounded polling on host even during telemetry silence, and a fixed packet budget in the threadless `CuTelemetryTx::poll`. [FEC worker](../../core/cu29_logstream/src/worker.rs) · [Plain UDP example](../../examples/cu_udp_telemetry/src/lib.rs)

Verify host and embedded UDP, mixed feedback and commands, and event overflow. Freeze the displayed frame while newer telemetry arrives and check the recorded observed ID. Delay a held sample past expiry, then replay from a mid-hold keyframe and compare the exact safe-mode iteration.

A proposed [telemetry clock-sync protocol](telemetry-clock-sync.md) would let the console acquire robot time over this link and fall back to the observed tick when sync expires.
