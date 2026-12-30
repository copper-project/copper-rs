# Copper Racing

A simulated 1:10 car gets one lap to learn Laguna Seca. Then it races.

From `examples/cu_racing`, run

```sh
just race
```

Watch the car in the simulator and the map taking shape in **Copper Twin**.
The car finds the track edges with LiDAR and estimates motion from the IMU
and motor speed. Hold **F** to fast-forward through the survey.

At the next grid crossing, the car starts racing. Twin draws the racing
line in pink and the controller’s two-second prediction in green.
Hold **X** in Twin to zoom in.

| Simulator keys | Action |
| --- | --- |
| **Tab** after the survey | Take the wheel or hand back control |
| **A** / **Z** | Accelerate / brake |
| **,** / **.** | Steer left / right |
| **C** / hold **M** | Cycle cameras / see the whole track |
| **R** | Reset to the grid |

Try `just pursuit` for pure pursuit, `just race --grip-seed 42` for
repeatable slippery patches, or `just graph` to inspect the Copper missions.

[Simulation and lap timing](docs/simulation.md) · [VESC bench setup](docs/hardware.md)
