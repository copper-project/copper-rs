# Distributed replay in TimeTraveler

**Proposal and implementation checklist.** Open one recorded run of a
Multi-Copper system, scrub a participant’s timeline, and inspect any participating runtime.
Selecting a drone in the formation or a joint in a humanoid should bring up
its task graph, messages, state and logs at the current frontier.

## Vocabulary

A **system** is the deployment described by [Multi-Copper](multi-buses.md).
A **subsystem** names a graph. A **participant** is one running instance of
that graph, identified within the selected run by `(subsystem_id, instance_id)`.
A **distributed debug session** owns the participant sessions.
The **frontier** is the distributed cursor. It gives each participant's local
position, even when the clocks have unrelated origins.

| System | Participants | Application view |
| --- | --- | --- |
| Drone show | `drone/0..199`, `ground/0` | Swarm formation |
| One humanoid | `joint/0..79`, `zone/0..3`, `ai/0` | Articulated body |

Four zones are illustrative. Both systems have a participant numbered zero
in several subsystems. Keep “fleet”, “swarm” and “robot” in application labels.
A Copper mission already selects a graph configuration. Keep that meaning.

## Proposed application API

All new Rust and RPC surfaces below are sketches. The host resim binary enables
`cu29/remote-debug`, plus `cu29/rerun` and `cu-rerun` for spatial views.
Reuse the [show manifest](../../examples/cu_drone_show/multi_copper.ron)
and generated simulation types. No additional RON keys are needed.

```rust
let mut session = DistributedReplayPlan::builder("multi_copper.ron")?
    .discover_logs_under("logs/show")?
    .register::<Controller>("drone")?
    .register::<Station>("ground")?
    .inventory(Inventory::Declared)
    .open_debug(Coverage::AllowPartial)?;

session.representation::<Controller>("formation", formation)?;
session.serve_remote_debug("show/resim")?;
```

Use the same builder for the humanoid with registrations for `Joint`, `Zone`
and `Ai`. The application supplies the mapping from joint IDs to links and
the kinematics. Copper supplies samples at each participant's frontier position.

### Always available

Seek on a named participant's execution clock. Resolve its CopperList (CL)
first, then follow recorded dependencies to position the other participants.

```rust
let a = Participant::new("drone", 42);
let b = Participant::new("drone", 127);

let local = CuTime::from_nanos(12_000_000_000); // Drone 42's clock
session.seek_local_time(&a, local)?; // Focus a, resolve its CL, derive peers
session.step(1)?;                // Next local CopperList on a
session.focus(&b)?;              // Keep the entire frontier fixed
session.goto_cl(&b, 1542)?;      // Pin this exact CL and derive peers
let frame = session.frontier().unwrap(); // A successful seek established a frame
let state = session.materialize(&b)?; // Reconstruct on demand
```

The [navigation session](../../core/cu29_runtime/src/distributed_replay/navigation.rs)
indexes the recording before starting any participant apps. Use
`session.recorded::<DataSet>(&b)?` to read a recorded CopperList directly.
For reconstructed state, use `state.downcast_ref::<Controller>()` with the
registered application type. The session retains up to eight recently used
apps. Eviction leaves the indexed frontier intact.

Follow one actual delivery back through a batch, even after delay or loss.
Output indexes follow `cumsgs()` order. Sample indexes start at zero and
include samples without provenance. Use zero for a scalar output.

```rust
let origin = session.origin(&b, output_index, sample_index)?;
session.goto_origin(origin)?;    // Focus sender and pin its originating CL
```

For a humanoid, the same operation can trace a joint setpoint through the zone
controller to the AI computer. If the sender is absent, show the recorded origin
and keep the current selection.

### Only with `cu29/clock-sync`

The runtime gates the session-wide method at compile time. Participant-local
navigation remains available in both builds.

```rust
session.seek_local_time(&who, t)?;

// In a clock-sync build, T belongs to the session's validated reference.
session.seek_time(t)?;
```

## Existing pieces and gaps

| Today | Extension |
| --- | --- |
| [DistributedReplayCatalog and builder](../../core/cu29_runtime/src/distributed_replay.rs) discover log families, read lifecycle identity and register typed apps. The builder resolves discovered, declared or explicit participants. | Use `open_debug(Coverage::AllowPartial)` and inspect `missing()` and `unresolved()`. |
| [DistributedReplayEngine](../../core/cu29_runtime/src/distributed_replay.rs) orders local CLs and recorded origins, including batches. `goto` resets and rebuilds the graph. | Use the indexed debug session for interactive navigation. |
| [CuDebugSession](../../core/cu29_runtime/src/debug.rs) reads recorded CLs, restores keyframes and replays ranges. It shares local recovery with distributed replay. | Read `ParticipantFrame::recovery` for local availability and `DistributedFrame::complete` for causal coverage. |
| [Remote debug](../../core/cu29_runtime/src/remote_debug.rs) opens one log per session. TimeTraveler's `src/app/launcher.rs` picks one catalog entry and `src/debugger.rs` indexes one session by CL. | Open a group through one endpoint. Route inspection to the focused participant. |
| [Representations](../../core/cu29_runtime/src/remote_debug/representations.rs) encode messages and task states. [cu-rerun](../../components/libs/cu_rerun/src/lib.rs) supports composites and overlays. | Let the resim application combine samples from several participants into one snapshot. |

### Inventory and coverage

Keep the current builder behavior for existing callers, including the
[distributed demo](../../examples/cu_distributed_resim_demo/multi_copper.ron)
with externally assigned IDs. In declared mode enumerate each subsystem's
`0..instances` independently. Allow an explicit list of pairs for deployments
with custom IDs. Select one run per participant before indexing. Reject
ambiguous duplicates, wrong subsystem codes and incompatible configurations.

Strict coverage requires the expected logs and resolved provenance.
Partial browsing lists missing participants and unresolved origins. With only
the 200 drone logs, ground commands can still be inspected at their receivers.
Report incomplete causal verification separately from local replay success.

## Resolving the frontier

```rust
struct DistributedFrame {
    anchor: Anchor,
    revision: u64,
    focus: Participant,
    participants: Vec<ParticipantFrame>,
}

enum Anchor {
    Local(DistributedReplayCursor),
    #[cfg(feature = "clock-sync")]
    Synchronized { domain: ClockDomain, epoch: ClockEpoch, time: CuTime },
}

struct ParticipantFrame {
    participant: Participant,
    cursor: Option<DistributedReplayCursor>,
    local_time: Option<CuTime>, // This participant’s execution clock
    recovery: Recovery,
}

enum Recovery {
    Continue,
    RestoreKeyframe(u64),
    ReplayFromStart,
    RecordedOnly,
    Unavailable,
}
```

### Local time → exact CL → causal frontier

Index local CL IDs, execution timestamps, recovery boundaries and received
message origins offline. The proposed default is the **smallest causal
frontier** that includes the selected CL. It answers “what had to happen by
this CL?” Concurrent events can have several valid orderings.

1. Find the last CL at or before the requested time on the named participant
   only. Break ties by local log order. If none exists, return an error and
   preserve the previous frame. Exact CL seeks and local steps skip this lookup.
2. Pin that CL. Walk its local history and the origins of received messages,
   including individual batch samples. Each origin requires the sender's
   history through its originating CL. Repeat for newly required history
   until no participant advances.
3. Return the latest required CL per participant. Leave unrelated cursors
   unset. Distinguish “no known dependency” from missing history or unresolved
   provenance. Mark the latter frontier incomplete. Never compare local
   timestamps across participants or fill in peers from a previous seek.

```text
seek_local_time(drone/42, 12 s) → drone/42 CL 1542
  CL 1530 received from drone/127 CL 880  (local 37 s)
    CL 870 received from ground/0 CL 51  (local  5 s)

frontier = { drone/42: 1542, drone/127: 880, ground/0: 51, drone/9: None, ... }
```

Changing focus keeps the anchor and frontier. Stepping on a positioned
participant makes its new CL the anchor and recomputes the frontier. A peer
can move backward as a result. The causal scheduler's tie order would include
arbitrary concurrent work, so reserve it for full replay and verification.

### Shared reference time → local CLs

With `clock-sync`, validate the recorded [clock domain, session, epoch and
uncertainty](clock-sync.md). The feature enables the API. The recording
determines whether the requested time is usable. Reject a seek with no usable
reference. In partial mode mark unaligned participants unavailable. In strict
mode require coverage for every expected participant.

For `session.seek_time(t)`, independently select each aligned participant's
last CL at or before T on the common execution timeline. Recorded execution
timestamps already include clock corrections. Flag any receive whose send
falls beyond the selected frontier under clock uncertainty. Keep this time
slice distinct from a verified causal frontier. The first successful shared seek pins the first usable reference in
participant key order for the rest of the session. `DistributedAnchor::Synchronized`
reports the selected domain, epoch, timestamp and deliveries whose sends
lie beyond the selected cursors. The simulator's shared mock
clock is a test convenience and supplies no guarantee for deployed robots.

### Independent recovery

Materialize only participants needed for inspection or replayed views.
Continue from valid cached state or restore the nearest usable keyframe at
or before each local target and replay through that target.

```text
Local targets                   *
                                |
drone/42    ----K---------K-----*---------
drone/43    --------K-----------*---K-----
drone/44    start---------------*---------  complete history
drone/45    ----K------[ gap ]--?-----K---  recorded only until K
ground/0    ----------K------K--*---------
```

Without a keyframe, start fresh only if deterministic initialization, inputs
and complete history from CL 0 are available. Enforce
[replay continuity](../../core/cu29_runtime/src/continuity.rs). A later
keyframe restores subsequent state and leaves the gap visible. Keep recorded
messages readable when task state cannot be reconstructed. No synchronized
keyframe schedule or extra on-device snapshots are required.

## Shared Rerun views

The show's [traffic output](../../examples/cu_drone_show/src/traffic.rs)
already publishes `Observation { tick, motion }` with GNSS validity time.
[Reports](../../examples/cu_drone_show/src/epoch.rs) are staggered at 10 Hz
per drone. Reading only the selected CL would hide most of the formation.

```rust
// Proposed typed adapter in the resim app. The output selector is illustrative.
fn formation(view: &SystemView<Controller>, scene: &mut Scene) -> CuResult<()> {
    for drone in view.participants() {
        let Some(obs) = drone.latest(
            outputs::TRAFFIC_MOTION,
            Duration::from_millis(200),
        )? else {
            continue;
        };
        scene.log(
            drone.id(),
            "position",
            &rerun::Points3D::new([obs.motion.metres().to_array()])
                .with_radii([0.15]),
        )?;
    }
    Ok(())
}
```

Read only through each selected CL. For a local seek, measure sample age
against that participant's own execution time and omit unpositioned peers.
Label the scene as causal history. Points may represent different instants.
For a synchronized seek, measure age against T. Exclude future samples.
The 200 ms age limit is a view choice. Clear expired points and never carry
samples across unknown history. Use the show's common coordinates in metres
(east, up, south). These positions are navigation estimates. A higher-rate
view can use the same GNSS and barometer calculation as `flight::navigation`.

The host callback borrows typed samples. A single response carries a complete
RRD snapshot and a mapping from entity paths to participants. Use one
`Spatial3DView` at `world` with a sequence timeline keyed by frame revision.
Add `system_time` only for synchronized frames. Show the anchor and each
participant's local CL and time in the inspector. Replace the owned subtree atomically, including clears.

```text
world/drone/42/position  -> focus(drone/42)
world/drone/42/target    -> focus(drone/42)
world/joint/17/link      -> focus(joint/17)   # humanoid view
```

## TimeTraveler and cost

Expose optional `debug.v1` methods under `distributed.*`. Keep single-log
sessions working. TimeTraveler owns selection and rendering. The resim server
owns the indexes, typed apps, replay workers and bounded session cache.

| Method | Result |
| --- | --- |
| `open`, `list` | Session, participants, coverage and clock quality |
| `seek_local_time`, `goto_cl`, `step`, `focus`, `goto_origin` | Revised frame with anchor, focus and local cursors |
| `seek_time` | Shared reference seek, advertised only with `clock-sync` |
| `frontier` | Current frame without mutation |
| `representation` | One scene snapshot for the requested revision |

TimeTraveler defaults to a named participant's timeline. Enable the shared
time control only when the server advertises it and the recording has a usable
reference. Show the clock owner beside the scrubber.

At 120 Hz, 200 continuously active drones produce 14.4 million CLs in ten
minutes. Build compact per-log indexes and lazily decode sections. Avoid
building the entire causal graph for browsing. Cache local snapshots by run,
participant, CL and recorded/replayed mode. Keep only the newest pending scrub
request. Discard stale replies by revision, including after a focus change.
Close readers and release cached apps on session close.

## Implementation tracker

- [x] **Inventory** — `DistributedReplayBuilder::build()` requires complete
  coverage. Use `.inventory(Inventory::Declared)` or
  `.inventory(Inventory::Explicit(pairs))` with `.resolve(Coverage::AllowPartial)`
  to inspect `assignments()` and `missing()` before starting replay.
- [x] **Recording fixture** — [Record the show](../../examples/cu_drone_show/README.md#record-a-show)
  with `--features record -- --record NEW_DIR`. The [headless tests](../../examples/cu_drone_show/src/sim/recording.rs)
  discover all 201 participants and compare a drone and station against
  uninterrupted execution across startup, flight, refresh and failure.
- [x] **Local recovery** — [Debug](../../core/cu29_runtime/src/debug.rs) and
  [distributed replay](../../core/cu29_runtime/src/distributed_replay.rs) share
  seek planning. Tests cover staggered keyframes, complete history from CL 0,
  truncation and recovery after gaps. Rewinding before the first keyframe
  requires a fresh participant session.
- [x] **Distributed causal navigation** — `DistributedDebugSession` seeks by
  local time or CL, follows individual deliveries and reconstructs state on
  demand. Tests cover tied timestamps, reverse steps, focus changes, delayed
  batch samples, missing history and the three-clock example from several
  initial positions.
- [x] **Shared reference time** — Local seeks work in both builds. A compile-fail
  test checks that `seek_time` is absent without `clock-sync`. Recorded snapshots
  cover uncertainty, shared seeks, mismatched references, expiry and partial coverage.
- [x] **Protocol** — [Remote debug](../../core/cu29_runtime/src/remote_debug.rs)
  exposes opt-in group sessions, paged timelines and revision-checked navigation
  and inspection. Tests cover identical CL IDs and shared seek feature gating.
- [ ] **TimeTraveler UI** — Extend TimeTraveler's
  `src/app/{launcher,session,replay}.rs` and `src/debugger.rs`. Switch between
  two participants with identical CL IDs and check that state never leaks.
  Enable shared seeking only for servers and recordings that support it.
- [ ] **Scene** — Extend the representation protocol and TimeTraveler's
  `src/representations.rs` and `src/app/representations.rs`. Pick a drone in
  the formation, verify the inspector follows, then expire its observation
  and verify the point disappears.
- [ ] **End-to-end** — Record the full show, then test a copy with one missing
  log and one truncated log. Compare every reconstructible sampled state with
  the uninterrupted baseline. Report cold open time, peak memory, p95 seek
  latency and scene bytes per frame. Confirm one scene RPC per refresh and
  no full-system reset on seek.
