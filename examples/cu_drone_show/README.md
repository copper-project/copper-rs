# Copper Drone Show

This example simulates a fully autonomous, self-healing swarm of 200 drones.
Try disabling the leader while the drones are flying a double helix.
You can watch the gap close as the helix keeps spinning.

![200 simulated drones flying a violet and green double helix above a mountain valley](doc/helix.png)

## Try the browser preview

Run `rustup target add wasm32-unknown-unknown` once. With Python 3 and a
WebGPU-capable browser, run **`just web`** here. It builds the demo and opens
it on localhost. The first build also compiles wasm-bindgen-cli into
`target/tools`. Stop the server with Ctrl+C or use `just web 8090` to change ports.

The gold border marks keyboard focus. Click either pane or press **Tab**.

1. In the Ratatui console, press **A** to launch. Once all five layers
   are airborne, press **H** for Helix, **S** for Sphere or **R** for Cheetah.
2. In the Bevy scene, drag to orbit, scroll to zoom or right-click a drone
   to follow it. **H** cycles holograms, **G** cycles gusts and **R** resets the view.
3. In the console, click a drone in the fleet grid and press **Enter** to
   disable it. **C** clears selection. **D** lands the fleet. Reload to reset.

![Browser following a drone with its ID hologram and the Ratatui fleet console](doc/web-focus.png)

The browser runs all 200 Copper controllers and the ground station from
[the same task graphs](multi_copper.ron). Each drone uses simulated sensors,
motor-driven flight dynamics, collision avoidance, its own assignment solve
and a Raft voter. To watch an election, disable the crowned drone and watch
the term and leader ID. A surviving minority cannot commit a new formation.

The browser runs the controllers sequentially with a fixed 120 Hz simulation
clock. On slower machines the show may run slower than real time. The
[in-memory bridge](web/src/bus.rs) delivers Copper messages within the tab,
including addressed Raft traffic and membership updates. The console uses
the local ground station. Use the native build for Zenoh, the separate UDP
console, audio and recording.

Run `just web-dist` to build `target/web/drone-show/`. In Bunny storage,
open the `copper` zone’s `demo/` directory and drag the **drone-show** folder
into it. The entry point is `demo/drone-show/index.html`. For other hosts,
serve the folder over HTTPS with `.wasm` as `application/wasm`.

## Run the native simulation

Run `just run` or `cargo run -r` from this directory to open the preview and console without recording.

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
`SystemView::spatial_3d("formation", "Formation")`. The grid is at pad height.
A ground ring with a 30 m radius gives Rerun a consistent footprint for automatic framing
while leaving orbit and zoom under viewer control.

The yellow point is the drone that reports itself as leader in the latest
observed election term. Other live drones are lavender. Red points line up
in ID order in front of the pads. These are selectable markers for departed
drones. Their positions are illustrative.

The renderer reads the ground station's recorded membership and the drones'
traffic observations. A stopped controller's local clock can freeze at its
last transmission. When the ground cursor still precedes the departure,
the renderer also checks each observation against the newest flight tick
in the selected frame. A gap of more than 200 ms (two report periods)
puts that drone in the red row. Seeking back rebuilds the markers from
the selected observations.

```rust
scene.each("drone", |vehicle| {
    if let Some((position, color)) = frame.marker(vehicle.instance_id() as usize) {
        let point = rerun::Points3D::new([position.to_array()]).with_colors([color]);
        vehicle.log("position", &point)?;
    }
    Ok(())
})
```

Copper visits the recorded instances, resolves their causal cursors and binds
each point to its owner. The same local name works across the entire fleet.
An instance can draw several parts, each with its own local name.
The backend builds the pick map and encodes a single scene per revision.

## Record and debug a show

1. Run `just record` (`cargo run -r --features record`) and press **A** to launch.
2. Close the preview window to finish recording. **Q** only disconnects the console.
3. Run `just debug`. In TimeTraveler, open **Connect**, refresh and attach to `cu-drone-show`.

By default, the debugger reuses valid replay indexes and keeps newly built indexes
in memory. To save missing or stale indexes beside the logs for later sessions, run
`cargo run -r --features resim -- --debug --create-index` in place of `just debug`.
You can delete the `.cuidx` files at any time while the server is stopped.

One process serves all 200 drones and the ground station. Press Ctrl+C in the terminal to stop it.
Save any show you want to keep before recording again. The simulator reuses the same log paths.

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

Run the recording tests with

```sh
cargo test --features record sim::recording -- --test-threads=1
```
