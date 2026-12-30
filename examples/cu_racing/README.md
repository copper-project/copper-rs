# Copper Racing

Drive a simulated 1:10 car around Laguna Seca. Run from `examples/cu_racing`.

```sh
just race
```

| Simulator keys | Action |
| --- | --- |
| **A** / **Z** | Accelerate / brake |
| **,** / **.** | Steer left / right |
| **C** / hold **M** | Cycle cameras / see the whole track |
| **R** / **Backspace** | Reset to the grid / rejoin the track |
| **P** | Switch between track and skidpad |

Try `just race --grip-seed 42` for repeatable slippery patches.

The 1:10 vehicle model uses Avian to integrate a sprung body at 250 Hz.
Each suspension ray measures wheel contact and load. The drivetrain, tire
forces and aerodynamic loads all act on the same body.

Run the handling tests without a window or GPU.

```sh
cargo test -r -p cu-racing --lib
```

The [reference parameters](../../doc/design/f1tenth-gym.json) document the
baseline vehicle. The shell silhouettes in `assets/` determine its planform
area and aerodynamic center.

## Simulated sensors and actuators

Run the headless tests to inspect the sensor and actuator interfaces.
The manual simulator still drives the plant directly.

```sh
cargo test -r --bin cu-racing
```

The rolling scan covers 270° in 18.75 ms and arrives at 40 Hz. Each beam
uses the interpolated sensor pose at emission time. VESC feedback converts
shaft speed, specific force and angular velocity to ERPM, g and degrees/s.
The drive adapter clamps the commands and converts them to servo position
and milliamps. A missing command latches full braking.
