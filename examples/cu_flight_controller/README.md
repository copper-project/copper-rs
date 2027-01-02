# cu-flight-controller

A bare-metal quadcopter flight controller implemented end-to-end using Copper components.

## Overview

This example demonstrates a complete flight controller running on the MicoAir H743 board (STM32H743), plus a separate host Copper runtime intended for onboard compute. It showcases Copper's ability to run deterministic, real-time control loops on embedded hardware with zero dynamic allocation during runtime.

The deployment has one multi-Copper root, `flight_controller.ron`, with independent MCU and
compute subsystems. Cargo features select coherent graph fragments inside each subsystem: firmware
and BevyMon use the manual/preview fragments, while `sim` and `end2end` select the closed-loop
autonomy fragments and typed Zenoh interconnects.

The simulator runs these same graphs in `sim_mode`; it replaces external hardware and transport
at the graph boundaries without changing the application topology.

The real camera is enabled by the `end2end` feature and uses `cu_zed::Zed`. The simulator starts both subsystem runtimes in one Bevy process, preempts the hardware ZED source, and transfers the normal typed bridge messages through a simulator-owned link. On a deployed system the compute-side Copper Zenoh bridge listens on `udp/0.0.0.0:7447` and uses bincode for the two fixed-size messages. Binding a no-std UDP network resource and Zenoh backend on the H743 is intentionally deferred; the firmware graph remains buildable without pretending that transport exists.

## Hardware

- **MCU**: STM32H743VIT @ 400MHz
- **IMU**: BMI088 (accelerometer + gyroscope)
- **RC Input**: CRSF protocol (ExpressLRS compatible)
- **ESC Output**: BDShot (bidirectional DShot with telemetry)
- **VTX/OSD**: MSP DisplayPort protocol
- **Storage**: MicroSD card for logging
- **Battery**: ADC voltage monitoring

See [doc/PINOUT.md](doc/PINOUT.md) for the complete pinout reference.

## Architecture

Manual and AUTO commands join at one MCU-side mode supervisor before the existing cascaded controller:

```
GNSS + AHRS + heading -> navigation -> round-trip mission -> MCU context bridge
                                                               |
                                                               v
                                                        ZED -> ViTFly (compute)
                                                               |
                                                               v
RC Input -> RC Mapper -------------------------------> mode supervisor -> attitude -> rate -> mixers
                    \-> AUTO mission/controller <- MCU command bridge ---/
```

### Task Graph

| Task | Description |
|------|-------------|
| `bmi088` | BMI088 IMU driver (accelerometer + gyroscope) |
| `imu_cal` | Stationary gyroscope bias calibration before first arm |
| `ahrs` | Attitude and Heading Reference System |
| `mapper` | RC channel mapping and arm/mode logic |
| `navigation` | Latches GNSS, AHRS, and true heading into a freshness-checked navigation state |
| `auto_mission` | Latches home and a point 500 m ahead / 8 m up, then alternates forever |
| `autonomy_context` | Publishes the fixed-size ViTFly context at approximately 30 Hz |
| `auto_controller` | Tracks fresh ViTFly world-frame `[north, west, up]` commands toward the current waypoint |
| `mode_supervisor` | Selects manual or AUTO controls before the cascaded flight controller |
| `attitude` | Outer loop PID (angle to rate setpoint) |
| `rate` | Inner loop PID (rate to motor commands) |
| `mixer0-3` | QuadX motor mixing |
| `battery_adc` | Battery voltage monitoring |
| `vtx_osd` | MSP DisplayPort OSD rendering |
| `led_blink` | Status LED heartbeat |

### Flight Modes

- **Angle**: Self-leveling mode with attitude hold
- **Acro**: Rate mode for aerobatic flight
- **Position Hold**: (placeholder for GPS integration)
- **Auto**: SC middle position. Each entry latches the current position/heading, creates a target
  500 m ahead at current MSL altitude + 8 m, and alternates between that point and home forever.
  SC high remains reserved for forced recovery.

### Features

- **Airmode**: Maintains control authority at zero throttle for aerobatic maneuvers
- **Expo curves**: Configurable stick expo for smoother control
- **Gyro calibration**: Hold still for 500 ms before first arm. Cycle an early arm request back to disarmed. The accepted bias is retained across disarm and rearm until restart.
- **Zero-copy logging**: Binary logs to SD card via unified logger

## Building

### Task graph

```bash
just graph flight_controller.ron graph.svg default sim
```

This renders the complete simulated deployment using the `default` mission.
The recipe accepts `config`, `output`, `mission`, and `features` in that order;
for example, `just graph flight_controller.ron graph.svg flow end2end`.

### Distributed subsystem compile check

```bash
just end2end-check
```

This checks the real ZED/ViTFly/Zenoh compute graph and the current buildable STM32 firmware graph.
The autonomy MCU graph becomes the firmware entrypoint once its no-std UDP resource
and bridge backend are bound.

To compile or run the real ZED-enabled compute graph:

```bash
just end2end-check
just end2end
```

### Firmware (for flashing to hardware)

`just fw [features] [profile]` defaults to rotating ESC telemetry, no diagnostics, and the `screaming` profile.

| Command | What you get |
|---|---|
| `just fw` | Lean flight firmware. No monitor, SD recording, or text logs |
| `just fw logmon` | Loop rate and latency over the probe |
| `just fw logmon,full-esc-telemetry` | Live timing with full-rate ESC telemetry capture |
| `just fw sdcard-logging` | Binary flight recording to SD |
| `just fw textlogs` | Info-level text logs and above |
| `just fw textlogs,log-level-debug` | Text logs including debug messages |
| `just fw logmon,sdcard-logging` | Live rates plus SD recording |
| `just fw logmon,sdcard-logging,textlogs,log-level-debug` | All diagnostics |

By default, all four ESCs receive their normal command frames every loop.
The STM32 samples one reply per loop, rotating across the four outputs. At a
2,778 Hz loop rate each ESC has about 694 capture opportunities per second.
Successful eRPM updates depend on the ESC's replies. Startup uses full capture.

The optional second argument selects `screaming`, `release`, or `dev`. For example, `just fw logmon release` measures rates on the release build, and `just fw "" dev` flashes a lean debug build. This single recipe replaces `fwr` and `fwd`.

### Log Reader (host tool)

```bash
# Extract CopperLists from log file
just logextract-native logs/embedded.copper

# Check log file integrity
just fsck log=logs/embedded.copper

# Extract text logs (requires log index)
just textlogs log=logs/embedded.copper
```

### Headless compute logging on Linux

From the repository root, run the compute subsystem with deterministic
320 × 240 stereo, depth and confidence inputs. The simulation callback
replaces ZED capture and MCU communication. The rate limiter, ViTFly CPU
inference and command adapter run in the generated graph. No Bevy window,
camera, flight hardware or network peer is required.

```sh
cargo build -r -p cu-flight-controller --no-default-features --features compute-logging --example compute_logging
for backend in mmap uring; do
    RAYON_NUM_THREADS=4 target/release/examples/compute_logging "$backend" 180 paced
done
```

Omit `paced` to run without wall-clock sleeps. The simulation clock still
advances at 30 Hz. Both backends use the same binary, 64 MiB slab or growth
size and 8 MiB sections. Allow about 1.4 MiB per frame in the working
directory's `logs/`. The example removes each temporary log after readback.

Timing begins after task startup and includes shutdown and final file sync.
The per-iteration percentiles exclude pacing sleeps and final sync. Linux
process counters cover user and system CPU seconds, minor and major faults,
output in 512-byte blocks and `/proc/self/io` write calls. The latter does
not count individual ring submissions. After timing, the example checks
clean close, frame order, every stereo byte, depth and confidence sample,
and the presence of a prediction for every frame.

See [image ownership and codec paths](../../doc/design/io-uring.md#image-ownership-and-log-codecs)
and [measurements](../../doc/design/io-uring.md#headless-flight-compute).

### Record and debug a flight

From `examples/cu_flight_controller`, run `just run` or `cargo run -r` to fly without recording.

Physics and Copper advance once per rendered frame, by at most 1/60 second.
Below 60 FPS, simulated time runs slower than wall time so the IMU can still
calibrate without extra physics or controller steps per frame.

1. Run `just record` (`cargo run -r --features record`) and fly the simulator.
2. Close the window to finish writing `logs/flight_controller_sim.copper` and `logs/flight_compute_sim.copper`.
3. Run `just debug`. In TimeTraveler, open **Connect**, refresh and attach to `quad-system-resim`.

Select a board to inspect its replay. Press Ctrl+C in the terminal to stop the server.
Save any flight you want to keep before recording again. The simulator reuses the same log paths.

### Debug a single subsystem

To replay a recorded simulation log through the remote debug API:

```bash
cd examples/cu_flight_controller
just resim-mcu-debug
```

For a firmware recording downloaded with `just probe-logs`, select the firmware
graph with the last argument. Pass the slab base name without `_0`. For example,

```bash
just resim-mcu-debug copper/examples/cu_flight_controller/run34/debug/v1 \
  logs/flight-07e19bf234b6-run34.copper logs/run34-flight-resim.copper firmware
```

Connect TimeTraveler to the namespace in the first argument. Use Messages for
recorded values. Recomputed state between keyframes can differ when the firmware
omitted a sensor payload, such as the magnetometer.

The MCU debug recipe enables the optional `rerun` feature. In TimeTraveler, open
Messages → `ahrs` → `AhrsPose`, or State → `ahrs` → `CuAhrsDebugState`, and use
`+` to open a 3D view. Forward, Right, and Down arrows rotate with the recorded
Euler-angle payload or the task's quaternion state. Replayed views retain their
own geometry when restoring cached frames.

Only the replay server needs this feature; firmware and recorded logs are unchanged.
To build a debugger without these representations, use `--features sim-debug`.

To inspect the compute-side log in Time Traveler—including the depth raster
that was actually passed to ViTFly—run:

```bash
# Generate a flight_compute_sim.copper log, then exit the simulator.
just record

# Serve that compute-side log to Time Traveler.
just resim-compute-debug
```

Then attach Time Traveler to
`copper/examples/cu_flight_controller/compute/debug/v1`.
The compute debug recipe also enables `rerun`. Use the `+` on the
`vitfly_context` message header to view its `AhrsPose` as rotating 3D body axes.

The replay target uses the standardized replay contract:

- `--debug-base` selects the remote debug namespace
- `--log-base` selects the recorded Copper log to inspect
- `--replay-log-base` selects the per-session replay log template

If you are building another replay target, follow the same pattern with
`cu29::replay::{ReplayCli, ReplayDefaults, per_session_replay_log_base, serve_remote_debug}`.

### Define a two-subsystem view

The [airframe renderer](src/system_resim.rs) registers
`SystemView::spatial_3d("airframe", "Airframe")`. Its indexed mesh describes
the mounting deck, motor assemblies and boards. The ownership declarations
use subsystem names from `flight_controller.ron`.

```rust
scene.log("frame", &chassis.mesh())?;
scene.part("mcu", "flight_controller", &fc.mesh())?;
scene.part("compute", "companion", &computer.mesh())
```

The frame is decorative. Copper resolves the boards against the recording,
generates entity paths and sends the pick map alongside the geometry. Use
`scene.each` when a subsystem has multiple instances.

### Embedded payload catalogs

The `self-describing-logs` feature records a compressed payload catalog automatically
when the generated runtime is built. Simulation, host compute, and firmware enable
this feature. Schema serialization and Heatshrink compression run once at startup
with bounded memory, including on `no_std` targets. Each subsystem seals one catalog
covering all its missions in static metadata outside the rotating data region.
Matching appended runs reuse that catalog; section contexts select each run's mission.
Payload dependencies supply their encoding recipes directly; the application
enables `cu29/self-describing-logs` once.

Choose the decoder explicitly:

| Recipe | Payload decoder | Export formats |
| --- | --- | --- |
| `just logextract-catalog [log] [format]` | Self-describing catalog embedded in the log | `jsonl` (default), `json`, `csv` |
| `just logextract-native [log]` | Compiled MCU Rust message types | `json` |
| `just compute-logextract-native [log]` | Compiled compute Rust message types | `json` |

For example, `just logextract-catalog logs/flight_controller_sim.copper csv > logs/mcu.csv`.
Use `just logtool-catalog <log> <subcommand> [flags]` for the full catalog-backed CLI.

Run these commands from this directory. `demo` exits cleanly and finalizes both logs.

```bash
just record
just catalog
just catalog logs/flight_compute_sim.copper
just logextract-catalog > logs/mcu.jsonl
just logextract-catalog logs/flight_compute_sim.copper > logs/compute.jsonl
just deep-fsck
just deep-fsck logs/flight_compute_sim.copper
```

Use `just catalog logs/flight_controller_sim.copper --export-format ron` for the full
catalog, or `just logtool-catalog logs/flight_controller_sim.copper list-runs` to inspect
appended runs. Select a run with
`just logtool-catalog logs/flight_controller_sim.copper --run 0 catalog`.

### Python GNSS Extraction

The PyO3 bindings require Python 3.9 or newer.
You can use them to iterate CopperLists directly from Python and
extract GNSS fields without going through JSON.

This is an offline log-analysis workflow, not a runtime Python task. Python only
touches data that Copper has already recorded, so this does not affect the
realtime behavior of the flight controller itself.

```bash
# Build the Python extension module
just py-build

# Print GNSS latitude/longitude from the flight-controller sim log
just py logs/flight_controller_sim.copper
```

The script is at `python/print_gnss_from_log.py` and can also be run directly:

```bash
python3 python/print_gnss_from_log.py logs/flight_controller_sim.copper
```

Implementation notes:

- `src/python_module.rs` exposes an app-specific `#[pymodule]`
- it uses `gen_cumsgs!("mcu_config.ron")` so the CopperList type matches this app
- the Python script imports that module and iterates typed CopperLists plus runtime lifecycle records

This pattern is the recommended Python story in Copper: post-process logs in Python
after the run, keep Python off the control path during the run.

### RC Tester (simulation)

```bash
# Test RC input via joystick
just rc
```

### Simulator (Bevy + Copper)

```bash
# Run the normal full-window simulator with MCU + compute Copper runtimes
just

# Run the autonomous demo, then exit cleanly after 45 simulated seconds
just demo

# Run the split BevyMon simulator
just bevy

# Fly the urban scene manually in a WebGPU browser
just web-urban

# Watch the forest ViTFly demo auto-arm and fly
just web-forest

# Build a deployable browser bundle in dist/forest or dist/urban
just web-dist forest
just web-dist urban
```

Maintainers can run `just deploy` locally to build both bundles and publish them to
`demo/fc-urban/` and `demo/fc-forest/` on `cdn.copper-robotics.com`. Export
`BUNNY_STORAGE_PASSWORD` and `BUNNY_API_KEY` first. To preview the upload, run
`BUNNY_DRY_RUN=1 just deploy`.

The forest browser bundle enables the compile-time `autonomous-demo` profile: it arms in Angle mode and
engages AUTO once the IMU passes its stationary calibration, then keeps running. The native `just demo` profile uses
the same autonomous start and exits after 45 simulated seconds. Record that flight with `cargo run -r --features autonomous-demo,record`.

The split BevyMon path reuses the same `cu_bevymon::spawn_split_layout(...)` shell as
`cu_rp_balancebot` and `cu_bevymon_demo`, but the left panel still runs the real flight-controller
sim world, OSD, and help overlays.

The simulated compute subsystem publishes ZED2i-compatible 320×240 stereo RGBA images at a 100°
vertical field of view, matching the 4:3 projection used to train and evaluate ViTFly. It also
publishes depth and confidence maps, calibration and rig transforms, plus IMU, magnetometer,
barometer, and frame metadata. Bevy performs the camera rendering and GPU depth readback; the
simulator injects those buffers into the preempted `cu_zed::Zed` source. The compute graph runs
ViTFly inference on the CPU by default and draws its predicted velocity over the top-right depth
inset. Use `just sim-cuda` for GPU inference with the NVIDIA CUDA toolkit.
With Intel oneAPI MKL installed, use `just sim-mkl` for accelerated CPU inference. It defaults
to `MKLROOT=/opt/intel/oneapi` and `MKL_NUM_THREADS=1`; both can be overridden in the environment.
For a direct Cargo launch, use `cargo run --release --features vitfly-mkl`.

The simulator has mutually exclusive `forest-world` and `urban-world` features. `forest-world` is
the default for `cargo run` and `just run`. Use `just sim-urban` for the original city scene. The
equivalent Cargo commands are:

```bash
cargo run
cargo run --no-default-features --features sim,urban-world
```

The forest is a deterministic 635 m hilly world built from the CC0 Kenney Nature Kit. Its source
GLBs, license, editable Blender scene, final GLB, and spawn-point preview live under `assets/`.
Regenerate the scene with:

```bash
just forest-assets
```

Both world GLBs are resolved through the same Copper CDN asset path as the quadcopter and lighting
assets. Atmospheric fog is enabled only for the forest observer camera, so the simulated ZED depth
camera continues to measure scene geometry without a cosmetic fog layer. Each world feature carries
its own scale, bounds, spawn position, and spawn yaw.

CPU runs use `RAYON_NUM_THREADS=8` from the checked-in `.cargo/config.toml`. Making the pool size
explicit prevents Candle from repeatedly probing Linux CPU topology while retaining parallelism for
Bevy and Avian. The setting is scoped to this example, and an existing shell value takes precedence.

### RC Input In Simulation

The simulator reads RC input from a host joystick device (`evdev`). By default it only auto-connects to
radio-style joystick profiles, to avoid false positives from keyboards/mice/gamepads that also expose joystick interfaces.

To prefer a device by name or allow generic joysticks, pass a simulator option.

```bash
cargo run -r -- --joystick radiomaster
cargo run -r -- --allow-generic-joystick
```

Notes:
- If no compatible RC joystick is found, the sim falls back to keyboard controls.
- When connected, the bottom-right help panel shows the selected device name and technical axis bindings (`ABS_X`, `ABS_RY`, etc.).
- USB and Bluetooth radios both work if they appear as a joystick device on the host.
- `R` resets the rigid body, controller/estimator state, AUTO mission, camera cache, and ViTFly
  recurrent state. With a joystick, move ARM low and AUTO off after resetting before the interlock
  permits rearming.

### Compatible TX/RX Notes

- **Simulation path**: no receiver is used directly; input is read from the host joystick interface.
- **Auto-detected TX joystick profiles**:
  - ExpressLRS-style joystick names (`expresslrs`, `elrs`, `radiomaster`)
  - OpenTX / EdgeTX USB joystick names (`opentx`, `edgetx`)
- **ExpressLRS BLE mapping**: CH1-CH8 are joystick axes and CH9-CH16 are buttons. The sim uses
  CH5 / SA (`ABS_Z`) for arm, CH6 / SB (`ABS_RZ`) for Acro/Angle/Position Hold, and
  CH7 / SC (`ABS_THROTTLE`) middle position for Auto; the high position is reserved for forced
  recovery mode.
- **Keyboard mapping**: `1`/`2`/`3` select Acro/Angle/Position Hold and `4` toggles Auto.
- **Firmware path (real hardware)**: RC input is CRSF on UART, so use a CRSF-compatible RX link
  (for example ExpressLRS/Crossfire-class receivers and compatible transmitters).

## Configuration

`mcu_config.ron` selects recording settings for the shared MCU graph in `mcu_config.ron.in`.
`compute_config.ron` defines the shared compute graph. Feature-gated manual, preview, and
autonomy fragments add the nodes and connections that differ.
The 500 m / 8 m waypoint geometry and infinite repetition are fixed demo constants, not RON
parameters. Key configurable parameters:

### Rate Controller
```ron
config: {
    "kp": 0.04,
    "ki": 0.0,
    "kd": 0.0005,
    "airmode": true,
    "airmode_start_throttle_percent": 20.0,
}
```

### Attitude Controller
```ron
config: {
    "angle_limit_deg": 60.0,
    "acro_rate_dps": 180.0,
    "acro_expo": 0.3,
    "kp": 1.0,
}
```

### RC Mapper
```ron
config: {
    "arm_channel": 4,
    "arm_min": 1700,
    "arm_max": 1811,
    "mode_channel": 5,
}
```

## Motor Layout

QuadX configuration (props out):

```
    Front
  3       1
    \   /
      X
    /   \
  2       0
    Rear
```

| Motor | Position | Rotation |
|-------|----------|----------|
| 0 | Rear Right | CCW |
| 1 | Front Right | CW |
| 2 | Rear Left | CW |
| 3 | Front Left | CCW |

## Development

### Attaching to Running Target

```bash
just attach
```

### Viewing Logs

The `sdcard-logging` build records BMI088 IMU samples, body-rate setpoints, PID commands, and
individual motor commands to the SD card. It omits GNSS, barometer, magnetometer, magnetic heading,
and battery payloads. Use the log reader tools to extract and analyze the recording.

On each boot the MicoAir logger starts a new run after existing sections on the Copper
partition. By default, append requires matching application metadata. Flash with
`just fw multi-build-log-append` to enable SD recording across firmware revisions
using the same log format. Each boot then records its own revision, configuration,
and decoding catalog. Use a reader from this branch to select a run.
At capacity the logger wraps and reuses the oldest sections. The active build's
metadata and catalog stay on the card. When space is reclaimed from an older build's
metadata, its remaining data sections are retired together. A run interrupted by power loss keeps its open-section markers.

To offload a run, disarm, unplug the flight battery, and power the board through USB
with the CMSIS-DAP probe attached. Recovery temporarily runs a read-only SD reader
in SRAM and restarts the installed firmware afterward. Each restart can create a new run.

```bash
just probe-logs list
just probe-logs download 28
```

The download prints its path under `logs/flight-<revision>-run<ID>_0.copper`.
Existing downloads are protected. For the catalog reader, pass the base name
without the slab suffix, for example `just logtool-catalog logs/flight-ea561ce48b32-run28.copper list-runs`.

The flight controller queues complete records in a 256 KiB RAM buffer. The SD writer
uses SDMMC1 DMA and services the controller while the card is busy. If the queue
fills, the recorder skips new records until space becomes available. Missing
CopperList IDs identify gaps in the recording.

The MicoAir logger commits CopperLists in batches of 32. A power loss can discard
queued records and the current uncommitted batch. A clean shutdown drains the queue
and closes the sections.

```bash
# Extract structured data
just logextract-native

# Extract text logs (when compiled with textlogs feature)
just textlogs
```

## Dependencies

Key Copper components used:
- `cu29` - Core runtime
- `cu-ahrs` - Attitude estimation
- `cu-bdshot` - Bidirectional DShot ESC protocol
- `cu-crsf` - CRSF RC protocol (ExpressLRS)
- `cu-msp-bridge` - MSP protocol for VTX/OSD
- `cu-pid` - PID controller
- `cu-micoairh743` - MicoAir H743 HAL bundle
- `cu-logmon` - Log monitoring
