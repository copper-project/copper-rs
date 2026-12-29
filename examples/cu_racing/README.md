# Copper Racing

A simulated 1:10 car gets one lap to learn Laguna Seca. Then it races.

The car starts without a map. It finds the edges of the track with LiDAR
and estimates its motion from the IMU and motor speed. When it crosses the
start line again, Copper hands the map to the race controller without
stopping the car.

## Watch it race

From `examples/cu_racing`, run

```sh
just race
```

Two windows open. Follow the car in the **simulator** and watch **Copper Twin**
rebuild the circuit from the same sensor readings. Hold **F** to fast-forward
through the survey.

Once racing starts, hold **X** in Twin to zoom in on a corner. The **pink**
line is the racing line. The **green** curve shows where the controller
expects the car to go.

## Take the wheel

Press **Tab** after the survey to take over. Press it again to hand back control.

| Keys | Action |
| --- | --- |
| **A** / **Z** | Accelerate / brake |
| **,** / **.** | Steer left / right |
| **C** / hold **M** | Cycle cameras / see the whole track |
| **R** | Reset to the grid |

## Try another run

- Run `just pursuit` to compare pure pursuit with the default model predictive contouring controller (MPCC).
- Run `just race --grip-seed 42` to add slippery patches. Reuse the seed to repeat the layout.
- Run `just graph` to see how Copper connects the [survey and race missions](copperconfig.ron).

[Simulation guide](docs/simulation.md) · [Lap times](docs/laguna-lap-times.md) · [RoboRacer hardware setup](docs/README.md)
