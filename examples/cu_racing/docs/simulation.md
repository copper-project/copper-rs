# Copper Racing simulation

[Run the demo and learn the controls](../README.md)

## From survey to race

The car starts racing on an initial line as soon as the survey closes. A background anytime task refines it in batches
using calibrated acceleration and braking, corner grip, and grade. Each
published refinement lowers the modeled lap time and bounds the change in
position and heading for a mid-lap handoff. MPCC receives the line geometry
and chooses speed in its own rollout. Twin draws that prediction in green.

Run `just graph` for MPCC or `just graph pursuit` for pure pursuit. Both use the
[same sensor and survey tasks](../copperconfig.ron). The simulation supplies
only VESC feedback and Hokuyo scans to the graph. Twin replays those inputs
and captures the exact racing-line refinements delivered by the background task.

- **Survey** runs dead reckoning at 250 Hz. At 40 Hz, corridor detection measures
  the wall offsets and preview distance. Survey control steers between the walls
  while the track builder accumulates the centerline.
- **Lap closure** finishes the last survey command. Copper moves the corrected
  pose and immutable centerline from `track` to `map` and transfers the brake
  latch without stopping it. The race graph is prepared before driving begins.
- **Racing** processes the next 4 ms sample and corrects inertial motion by
  matching scans to the track. [MPCC](../mpcc.ron) solves every fifth tick.
  [Pure pursuit](../pursuit.ron) computes a racing line once and follows it every tick.
- **Actuation** latches braking on a missing controller command. The drive
  adapter converts normalized controls to VESC units.

The simulator records survey and race in `logs/racer.copper`. Close the
simulator or press **Ctrl+C** in its terminal to finish the recording. Keep
the numbered `racer_*.copper` slabs with it. The next simulator launch
replaces the recording.

## Simulation lap records

The [Laguna lap-time history](laguna-lap-times.md) records benchmark results,
controller changes and the commands for repeating comparisons.

## GPS-free skidpad

Press **P** in the simulator to start the `skidpad` mission. When the panel
shows **Tracking**, press **I** to drive a 3 m radius circle and brake near the
start. Press **I** during a lap to take over or **R** to restart and open a new
recording. Press **C** to cycle to the overhead view. The traces show IMU dead
reckoning, the LiDAR-corrected estimate, and the simulator reference.

Each run replaces `logs/skidpad.copper`. After leaving the pad or closing the
simulator, extract the recording:

```sh
just race --skidpad-report logs/skidpad.copper > skidpad.csv
```

The CSV contains the maneuver phase, tracking status,
pose, circle radius, speed, sideslip, yaw rate, lateral acceleration, and
command at each sample. Filter to tracked `Circle` rows for characterization.
The simulator reference is display-only.

For a physical pad, measure the six panel centerlines and mark the known
starting pose using the coordinates in `src/mapping/skidpad.rs` (forward is −Z).
The mission uses timestamped IMU and LiDAR messages and an operator command.
The current entry point supplies those messages from the simulator. A
hardware entry point must bind the VESC, Hokuyo and operator inputs and
calibrate their timing, mounts, and actuation.

## Run the car and Twin separately

From this directory, start the viewer on the laptop first. Choose a trusted
network and allow inbound UDP on the selected port.

```sh
just race --listen 0.0.0.0:7447
```

On the simulator host, replace the example address with the laptop's IP.

```sh
just race --send-to 192.0.2.10:7447
```

Use `just pursuit` on both machines to switch controllers. Build both sides
from the same commit. For a single machine, `just race` opens both windows
using the same UDP transport on an ephemeral loopback port.

The sender uses Copper's paced sliding-window FEC for sensor captures and
RaptorQ for session manifests and runtime lifecycle events. Each mission
starts its own list sequence at zero. Twin checks the manifest, replays
the survey and transfers its own reconstructed track on the race start event.
The mission banner and event times come from received telemetry.

The stream is one-way and unauthenticated. There are no keyframes. After a
late join or an unrecoverable gap, restart the survey to rebuild the map.
The sender still simulates the physical sensors and drive.
