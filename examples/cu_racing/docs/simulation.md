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

Run these headless tests from `examples/cu_racing`. Add `--features pursuit`
after `cargo test` to compare pure pursuit with MPCC. The first uses
background updates. The second finishes the search before racing and
holds that line fixed.

```sh
cargo test -r --bin cu-racing tests::timing::laguna_lap_times -- --ignored --exact --nocapture
cargo test -r --bin cu-racing tests::timing::laguna_fixed_line -- --ignored --exact --nocapture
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

## Headless checks

Run these from `examples/cu_racing`. The second command runs a full survey,
checks the mission handoff and exercises manual takeover during a race lap.

```sh
cargo test -r -p cu-racing --all-targets
cargo test -r --bin cu-racing tests::missions::survey_race -- --ignored --exact
```

## Vehicle and sensors

The 1:10 vehicle model uses Avian to integrate a sprung body at 250 Hz.
Each suspension ray measures wheel contact and load. The drivetrain, tire
forces and aerodynamic loads all act on the same body.

The [reference parameters](../../../doc/design/f1tenth-gym.json) document the
baseline vehicle. The shell silhouettes in `../assets/` determine its planform
area and aerodynamic center.

The rolling scan covers 270° in 18.75 ms and arrives at 40 Hz. Each beam
uses the interpolated sensor pose at emission time. VESC feedback converts
shaft speed, specific force and angular velocity to ERPM, g and degrees/s.
The drive adapter clamps the commands and converts them to servo position
and milliamps. A missing command latches full braking.
