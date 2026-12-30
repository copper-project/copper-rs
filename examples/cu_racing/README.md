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
