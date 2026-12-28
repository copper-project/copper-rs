# RoboRacer hardware bring-up

The [Core Kit](https://orders.ambimat.com/product/roboracer-core-kit/) is the reference build. Record the markings on the delivered controller, motor, servo and scanner before choosing firmware or connecting power. The [TRAMPA VESC 6 MkVI manual](https://trampa.co.uk/wp-content/uploads/2023/12/VESC-6-Mk6.pdf) covers the controller connectors. Confirm pin orientation and power specifications against the actual board revision.

## Signal paths

| Connection | Function | Copper endpoint |
|---|---|---|
| Jetson USB ↔ VESC USB | Serial requests, replies and actuator commands | `jetson.serial0` in [vesc.ron](../vesc.ron) |
| VESC motor phase outputs → brushless motor | Phase current for propulsion and braking | `vesc/drive` |
| VESC PPM port → steering servo | Servo pulse output when enabled in VESC Tool | `vesc/drive` |
| Motor electrical speed and onboard IMU → VESC USB | ERPM, bus voltage, fault code, acceleration and angular velocity | `vesc/feedback` |
| Hokuyo UST-10LX → Jetson Ethernet | 2D scans independent of USB | `laser` and [scanner datasheet](../../../components/sources/cu_hokuyo/docs/UST-10LX.pdf) |

No Jetson GPIO encoder is assumed. Shaft speed includes wheel slip. Steering is a commanded position with no measured wheel angle in this protocol subset.

## Simulation graph

Run `just race --track gymkhana` for an open garage floor with shoebox gates,
a soda-can turnaround, a binder jump, and an appliance carton with a narrow
cutout just before a 90° right.
Gymkhana opens in the overview and starts the survey automatically. Press
**C** for chase view, hold **M** for the overview or
**H** for the turnaround camera or **J** for the carton exit. Press **R** to
reset to the grid.
Press **Tab** after the survey to switch to manual driving with **A/Z** and **,/.**.
Twin shows the left and right limits from the survey. The shoebox banks and the
carton replace rail sections at their openings.
The active racing line is pink in Twin. The car starts racing on a seed line
as soon as the survey closes. A background anytime task refines it in batches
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

| Track | Controller | Best verified flying lap | Conditions |
|---|---|---:|---|
| Laguna Seca | MPCC with fourth-power lateral cost | 32.699 s | Dry asphalt, surveyed racing line, zero rail contacts across both race laps |

The Laguna benchmark times the interval between the first two race crossings,
using simulator position and interpolating between 250 Hz ticks. Twin's
**Best** shows the fastest lap in the current timing session.

To reproduce the Laguna benchmark from this directory:

```sh
cargo test --release -p cu-racing --bin cu-racing tests::laguna_lap_times -- --ignored --exact --nocapture
```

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

## First connection

1. Secure the car on a stand with every wheel clear. Keep people, cables and tools away from moving parts. Follow the [RoboRacer VESC setup guide](https://f1tenth.readthedocs.io/en/main/getting_started/firmware/firmware_vesc.html) for power, motor identification and controller setup. Back up both application and motor settings in VESC Tool. Record board ID, firmware version, IMU orientation, motor poles and timeout behavior. Avoid flashing an unknown board.
2. Close VESC Tool and any ROS serial driver. Locate the USB device with `ls -l /dev/serial/by-id/`. Set `serial0_dev` in [vesc.ron](../vesc.ron) to its persistent path if available. The example defaults to `/dev/ttyACM0`. Verify the device identity and read/write access.
3. From this example run `just vesc`. The [bench graph](../bench.ron) sends telemetry requests only. It has no drive producer. Every half second the monitor reports complete pairs per second, electrical RPM, volts, fault number, acceleration in g and gyro in degrees per second. Ctrl-C ends monitoring.
4. At rest compare voltage and fault code with VESC Tool in a separate session. Expect near-zero ERPM and angular rates, and an acceleration magnitude near 1 g. Check axis signs by tilting and rotating the chassis by hand. The racing estimator assumes forward, left, up with positive yaw to the left. Configure board alignment before using those readings.
5. If no pairs arrive, verify the port and firmware support for both [requests](protocol.md). Check whether the IMU is enabled. Zero motion readings alone do not establish that an IMU is present. Reported Hz is the completed pair rate, which can be lower than the 250 Hz graph tick.

## Before allowing motion

The racing graph runs in simulation. Copper substitutes both VESC channels directly and opens no USB device. Twin reconstructs the controller from the same sensor messages. The separate Linux bench exercises real serial I/O. It cannot arm the car.

For a future powered graph, add a deadman, test independent emergency cutoff and firmware timeout, and enforce calibrated travel, current and braking limits. Ensure missing or stale sensor data inhibits propulsion. The bridge disables drive by default. A positive `limit_ma` is a symmetric rejection threshold for a future TX producer. It does not configure the VESC itself. Missing or faulted feedback suppresses new drive writes. This does not cancel a command already accepted by the controller.

Measure steering center, sign and end stops without binding. The PPM output requires **Enable Servo Output** and saving the application settings in VESC Tool. Follow the [odometry calibration guide](https://f1tenth.readthedocs.io/en/main/getting_started/driving/drive_calib_odom.html) to fit ERPM against measured travel at low slip. The simulation assumes two pole pairs, a 54/18 × 37/13 drive reduction and 109.2 mm tires. Its servo range of 100–900, motor current model and brake limits are simulation values only. Measure sampling jitter and handle asynchronous feedback before connecting the fixed-step estimator to hardware.
