# Copper Racing

A simulated 1:10 car gets one lap to learn Laguna Seca. Then it races.

From `examples/cu_racing`, run

```sh
just race
```

The simulator runs on the left. The **Copper Twin** console on the right
shows the 1:10 track, lap times and a ten-second speed trace. Speed is the
model’s speed in m/s. **CL/s** counts completed CopperLists per real second
at the viewer, including during fast-forward.
The car finds the track edges with LiDAR and estimates motion from the IMU
and motor speed. Hold **F** to fast-forward through the survey.

At the next grid crossing, the car starts racing. Twin draws the racing
line in pink and the controller’s two-second prediction in green.
The map follows the car and shows nearby LiDAR returns. Hold **X** for the full circuit.
Hold **I** for wheel loads, slip angles and motor readings during a race.

| Simulator keys | Action |
| --- | --- |
| Hold **F** or the **Fast forward** button | Run at 8× speed |
| **H** | Show or hide the simulator controls |
| **Tab** after the survey | Take the wheel or hand back control |
| **A** / **Z** | Accelerate / brake |
| **,** / **.** | Steer left / right |
| **C** / hold **M** | Cycle cameras / see the whole track |
| **R** | Reset to the grid |

Try `just pursuit` for pure pursuit, `just race --grip-seed 42` for
repeatable slippery patches, or `just graph` to inspect the Copper missions.

## Inspect the racing LUTs

1. Run `just debug` here. It restores the bundled survey checkpoint, drives
   headlessly through handoff and records one second of MPCC control. Each run
   replaces `logs/debug-survey.copper` and `logs/debug-race.copper`. It leaves
   the interactive simulator's recording alone.
2. In Timetraveler, choose **Attach to Running** and attach to **cu-racing**.
3. In the state inspector, click **+** on **race** to add the calibration
   layout. Scrub the recording to compare steering and pedal commands with
   the speed-dependent skidpad limits. Right-click **+** to choose a child.
4. Press Ctrl+C in the example terminal to stop the server.

The tire panels show front and rear cornering gain versus wheel load and
traction versus combined demand. The predictor queries them many times per
search, so there is no single recorded tire query. The other two panels use
the lap planner's braking and acceleration slices of the skidpad table.
Markers evaluate those limits at the selected vehicle's forward speed in
m/s. They are model estimates, not measured acceleration.

## Browser demo

Run `just web` for the same Rust/Bevy simulator and telemetry panel.
The browser reads the graph and simulated car directly. Native Twin
reconstructs the car’s instruments from UDP replay.
Hold **F** or the **Fast forward** button for 8× speed. Use **C** to change cameras and **R** to restart.
The build needs Rust's `wasm32-unknown-unknown` target, wasm-bindgen CLI
0.2.130 and Python 3. Open the demo in a WebGPU browser on localhost or HTTPS.
`just web-dist` builds the static site in `target/web/racing`.

The web crate enables `survey-keyframe` by default. It restores a dry lap
with about 2.5 seconds of survey left. The car finishes mapping, crosses
the grid and switches to racing live. Run `just web 8084 grid` to drive the
whole survey. The browser refines the racing line once per request on the
main thread.

Native runs start at the grid. To try the same checkpoint at startup,
run `cargo run -r --features survey-keyframe`. Both ends of a split Twin
session need the feature. Native **R** still resets to the grid.

After changing the survey graph or vehicle state, check the capture order
in `Sensors::finish_capture` against the generated restore order. Regenerate
the checkpoint and verify the live transition with

```sh
cargo test -r --bin cu-racing --features survey-keyframe export_web_survey -- --ignored
cargo test -r --bin cu-racing --features survey-keyframe survey_keyframe_reaches_live_handoff
```

[Simulation and lap timing](docs/simulation.md) · [VESC bench setup](docs/hardware.md)
