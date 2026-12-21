# Copper Drone Show

This example simulates a fully autonomous, self-healing swarm of 200 drones.
Try disabling the leader while the drones are flying a double helix.
You can watch the gap close as the helix keeps spinning.

![200 simulated drones flying a violet and green double helix above a mountain valley](doc/helix.png)

```sh
cargo run -r
```

Press **Q** to disconnect the console. The preview keeps running until you close its window.
Reconnect with `cargo run -r -- --console`.

Press **A** for Cube. From the pads this authorizes one flight and starts
the five-layer launch sequence. Landing clears the authorization.
In flight, switch between **A** Cube, **S** Sphere, **H** Helix and
**R** Cheetah. Press **D** to land, including during takeoff.

## How the swarm flies itself

The ground station sends a single cue like “helix.”
Each drone runs [its own Copper graph](copperconfig.ron) at 120 Hz, reading
its sensors, [dodging its neighbors](src/traffic.rs) and [driving four motors](src/sim.rs).

During landing, each drone checks its current barometer and GNSS samples for
pad height, alignment and low speed before disarming. The preview keeps the
actual touchdown pose. The height tolerance assumes the demo’s ideal sensors.

**Every drone solves the entire formation.** They exchange
positions over Zenoh, then each independently [matches every drone to a slot](src/assignment.rs)
to minimize the sum of squared flight distances. Each keeps its own slot
and sends the leader a fingerprint of the whole plan.

The graph connects `zenoh/membership` to consensus, peer tracking and collision
avoidance. The `cu_membership!(COUNT)` type uses 25 bytes for 200 drones.
These tasks keep the latest snapshot until the visible roster changes.
Each drone’s Zenoh bridge advertises its own presence. The ground station
observes the same group and can request a cue. Only the 200 drones participate
in discovery, elections and plan votes. Once the drones accept a cue, they
can finish the switch and repair the formation without the station.

A simulated failure drops the drone’s controller and its bridge. The peers
and ground station observe the departure independently. The preview marks
the falling airframe in red. Its telemetry stops. A missed lamp report alone
does not count as a departure.

Now take out the leader. The other 199 keep flying while they [elect a new
leader using Raft](../../components/tasks/cu_raft) and calculate a 199-light helix. Once
all 199 fingerprints match, the new leader proposes the exact tick to
[switch formations](src/planning.rs). The drones close the gaps without
restarting the rotation, even if you disconnect the ground station.

## Follow a decision through the graph

```text
zenoh/raft_rx → raft → zenoh/raft_tx
                 ↓ applied decisions and leadership
zenoh/vote_rx → consensus → zenoh/vote_tx
                 └─ proposal → raft (next cycle)

zenoh/position_rx → peers
zenoh/motion_rx   → traffic
```

[Raft](../../components/tasks/cu_raft) handles elections, log replication
and voter changes. The [show policy](src/consensus.rs) collects matching
plan fingerprints on a separate addressed bus. Only a committed plan or
switch can change the show. A departure triggers a proposal to change
voters, which still needs a quorum.

All drones use the same route for each topic. Position, motion and color
broadcasts use plain payloads. Receivers read the sender's subsystem and
instance from Copper metadata. Raft and plan votes use addressed batches
to select recipients on their respective routes.

```ron
Tx(id: "position_tx", route: "show/position"),
Rx(id: "position_rx", route: "show/position", config: {"ring_size": 800}),
```

The [Zenoh bridge](src/link.rs) receives batches directly into graph slots.
Each sample carries its own Copper origin and time of validity. The
[simulator](src/sim.rs) applies loss and delay to whole position and motion
samples before the graph consumes them. The preview runs with task logging
disabled by default.

## Define a fleet view

The [formation renderer](src/sim/resim.rs) registers
`SystemView::spatial_3d("formation", "Formation")`. During indexing, the
application projects each logged traffic observation to a position in metres.
The view chooses the axes, marker style and a 200 ms age limit.

```rust
scene.each("drone", |vehicle| {
    if let Some(&position) = vehicle.latest::<[f32; 3]>(200_000_000) {
        vehicle.log("position", &rerun::Points3D::new([position]))?;
    }
    Ok(())
})
```

Copper visits the recorded instances, resolves their causal cursors and binds
each point to its owner. The same local name works across the entire fleet.
An instance can draw several parts, each with its own local name.
The backend builds the pick map and encodes a single scene per revision.

## Debug the full system

Run `just debug` to record two simulated seconds of the 200 drones and
ground station without opening the preview. For a longer interactive show,
record it as described below and run `just debug logs`.

One debugger process serves the system, all 200 drones and the station.
Open **Connect** in TimeTraveler on the same host, refresh, and attach to
the system. The debugger stays available until you press Ctrl+C in the
example terminal. Recordings are build-dependent. Record a new show if
payload formats change.

## Record and debug a show

1. Run `just sim-logs` in this directory to start the preview and console.
2. Close the preview window to finish recording. **Q** only disconnects the console.
3. Run `just resim` to serve the recording over the local Zenoh debug API.

The server waits for debugger requests. Connect to
`copper/examples/cu_drone_show/debug/v1` and call `distributed.open` with
`{"log_root":"logs"}`. Use the returned session ID to call
`distributed.goto_cl` with, for example,
`{"participant":{"subsystem_id":"drone","instance_id":42},"cl":3}`.
For single-drone replay, call `session.open` with the absolute `log_base`
of that drone. See the [debug.v1 API](../../core/cu29_runtime/src/remote_debug.rs).

Before recording another show, move the previous `.copper` files out of `logs/`.
The console redirects preview stdout and stderr to `logs/preview.log` on
each launch. This text file is separate from the replay data.

Allow several GiB for even a short run.
Each of the 200 drones and the station writes its own
log family under `logs`, with base names `drone-0.copper` through
`drone-199.copper` and `ground-0.copper`. The `record` feature compiles
keyframes into both graphs. Each runtime checkpoints every 120 local
CopperLists, including refresh and polling iterations.

The recording boundary is the Copper graph. Operator requests, local
permission, membership, sensor samples and delivered radio messages
enter through recorded inputs. The simulator's physics and radio delay
queues stay outside replay. Use [`sim::replay_step`](src/sim.rs) for drone
state replay so paused tasks stay paused. The station uses the generated
debug callback. The display and its delay queue live outside the graph.

Run the headless recording checks with

```sh
cargo test --features record sim::recording -- --test-threads=1
```
