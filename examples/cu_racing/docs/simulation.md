# Racing simulation

[Run the demo and learn the controls](../README.md)

## From survey to race

The [survey mission](../copperconfig.ron) integrates IMU and motor feedback
at 250 Hz. Each 40 Hz LiDAR scan updates the wall offsets and the distance
the car can see ahead. The car steers between the walls while it builds
a centerline.

At lap closure, Copper transfers the corrected pose, track and brake latch
to the [race mission](../race.ron). Racing starts on the next 4 ms tick.
Scan matching corrects drift against the surveyed track. A missing control
command latches the brakes.

Both controllers start on a geometric line. A background task refines it
using measured acceleration, braking, grip and grade. The controller accepts
updates during the first race lap. Twin replays the sensors and the published
line updates.

| Command | Controller | Graph |
| --- | --- | --- |
| `just race` | Model predictive contouring control (MPCC), replans every 20 ms | `just graph` |
| `just pursuit` | Pure pursuit, steers toward a point ahead every 4 ms | `just graph pursuit` |

Each launch replaces `logs/racer.copper`. Close the simulator or press
**Ctrl+C** to finish recording. Keep the numbered slabs with the base file.

## Compare lap times

Run these headless MPCC tests from `examples/cu_racing`. The first uses
background updates. The second finishes the search before racing and
holds that line fixed.

```sh
cargo test -r --bin cu-racing tests::laguna_lap_times -- --ignored --exact --nocapture
cargo test -r --bin cu-racing tests::laguna_fixed_line -- --ignored --exact --nocapture
```

The first timed lap starts at handoff. The flying lap runs from grid to
grid. Both use simulated seconds. The background worker runs in wall time,
so its updates can land at different points on each run.

## Skidpad

Press **P** to switch to the pad. Once **Tracking** appears, press **I**
to drive a 3 m radius circle and brake near the start. Press **I** again
to take over. Cycle cameras with **C** to compare the IMU trace, the
LiDAR-corrected estimate and the simulated path from overhead.

Each restart replaces `logs/skidpad.copper`. Leave the pad before exporting.

```sh
just race --skidpad-report logs/skidpad.copper > skidpad.csv
```

Filter the CSV to tracked `Circle` samples to compare speed, sideslip and
lateral acceleration. To regenerate the dry calibration tables from the
vehicle model, run `just train`. Use `just train --check` to verify them
without writing.

## Run Twin on another machine

Use the same revision and controller on both machines. Start Twin first
on a trusted network with inbound UDP enabled.

```sh
just race --listen 0.0.0.0:7447
```

On the simulator host, substitute the viewer’s IP.

```sh
just race --send-to 192.0.2.10:7447
```

The stream is one-way and unauthenticated. If Twin joins late or reports
a telemetry gap, press **R** in the simulator to restart the survey.
