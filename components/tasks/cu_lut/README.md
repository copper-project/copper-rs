# cu-lut

**How much thrust does a motor produce at 50% throttle and 11 V?**
With the four sample measurements below, `cu-lut` interpolates **3 N**.
Use the same table as a Copper task or call it directly from Rust.

## Turn measurements into a task

Enable the `csv` feature on `cu-lut`. Save `thrust.csv` beside your app's
`Cargo.toml`, with one row for each throttle and voltage combination.

```csv
throttle_pct,battery_v,thrust_n
25,10,1
25,12,2
75,10,4
75,12,5
```

Declare the CSV units in Rust. Copper converts the values at build time
and embeds the table in your app, including on `no_std` targets.

```rust
use cu29::units::si::f32::{ElectricPotential, Force, Ratio};
use cu_lut::CuLut;

cu_lut::csv! {
    Motor: (Ratio(percent), ElectricPotential(volt)) => [Force(newton); 1] {
        file: "thrust.csv",
        inputs: ["throttle_pct", "battery_v"],
        outputs: ["thrust_n"],
    }
}

type ThrustTask = CuLut<Motor>;
```

## Wire it into Copper

Send throttle and voltage together in one message. Replace `Telemetry`
and `Controller` with your source and sink in `copperconfig.ron`.

```ron
(
    tasks: [
        (id: "motor", type: "Telemetry"),
        (id: "thrust", type: "ThrustTask", kind: stateless_task),
        (id: "control", type: "Controller"),
    ],
    cnx: [
        (src: "motor", dst: "thrust", msg: "(Ratio, ElectricPotential)"),
        (src: "thrust", dst: "control", msg: "[Force; 1]"),
    ],
)
```

Rust checks the message types at compile time. The task preserves the
input's time of validity and clears the output for missing or out-of-range inputs.

## Try the lookup directly

```rust
use cu29::units::si::{electric_potential::volt, force::newton, ratio::percent};

let point = (Ratio::new::<percent>(50.0), ElectricPotential::new::<volt>(11.0));
let mut thrust = [Force::default()];

assert!(Motor::TABLE.sample(&point, &mut thrust));
assert_eq!(thrust[0].get::<newton>(), 3.0);
```

Outside the measured range, `sample` returns `false` and leaves `thrust` unchanged.

## Choose how to look up a value

| Task | Input | Result |
| --- | --- | --- |
| `CuLut<Motor>` | `(Ratio, ElectricPotential)` | Interpolate between measurements |
| `CuLut<Motor, cu_lut::Nearest>` | `(Ratio, ElectricPotential)` | Pick the closest measurement |
| `CuLut<Motor, cu_lut::Exact>` | `[u32; 2]` | Read a measurement by zero-based indices |

All three produce `[Force; 1]`. If you already have a typed `.lut` file,
replace the `csv!` block with `embed!` and keep the same task and wiring.

```rust
type ThrustMap<'a> = cu_lut::Table<'a, (Ratio, ElectricPotential), [Force; 1], 2, 1>;
cu_lut::embed!(Motor: ThrustMap<'static> = "thrust.lut");
```

[CSV formats and multiple outputs](src/csv.rs) ·
[Generate a table, compute slopes, or fit a smooth curve](tests/units.rs)

## Inspect a calibration in Timetraveler

Enable `cu-lut/rerun` on the debug host and click the task's **+**. Each
output gets a panel. Linear tables show curves or triangulated surfaces.
On surfaces, grid lines follow the knots and dashed guides project the query
onto the input plane. Nearest and exact lookups show discrete samples.
The orange point shows the selected input and output. It disappears when
either message is missing.
For three or more inputs the first two axes vary and the rest stay at the
query coordinates, falling back to middle knots without a valid query.

The axes are normalized for display. Labels show the ranges and query in
coherent units for typed tables. Large plots sample up to 512 knots per
curve or 64 per surface axis, including the endpoints. The surface is a
visual approximation between knots.

Tasks that use linear tables internally can compose `Table::view` and
`UniformTable::view` directly. Give each table a distinct name. For example,
`self.tires.gain.view("gain", None, None)` shows the calibration without
claiming a particular wheel load was observed.

Pass `PlotLabels { id: "front", title: "Front cornering", inputs: ["Load"],
output: "Gain" }` in place of the name for a custom title and axis names.
The table supplies the unit symbols. Use `channel::<0>()` to plot one output
of a multichannel table independently.

### Rerun gallery

These Rerun captures use synthetic calibrations. Read across each row to
compare one input (a 2D plot) with two inputs (a 3D view).

| Lookup | 1D LUT | 2D LUT |
| --- | --- | --- |
| Linear | ![Interpolated gain curve](doc/linear1.png) | ![Triangulated gain surface](doc/linear2.png) |
| Nearest | ![Query between knots at the nearest gain](doc/nearest1.png) | ![Nearest sample in a point cloud](doc/nearest2.png) |
| Exact | ![Query on a knot](doc/exact1.png) | ![Indexed sample in a point cloud](doc/exact2.png) |

At demand 0.64 the linear curve returns 0.70. Nearest returns 0.65
from the knot at 0.60 while the orange marker stays at 0.64. Exact
selects that same knot by index, so the marker sits at 0.60.

| Uneven knots with typed axes | Linear curve without a query |
| --- | --- |
| ![Force in newtons against angle in radians](doc/typed.png) | ![Curve with the cursor cleared](doc/missing.png) |

| 2D LUT with linear demand and nearest load | 4D LUT with bias fixed at 0.75 and trim at 0.40 |
| --- | --- |
| ![Mixed interpolation shown as discrete knots](doc/mixed.png) | ![Surface through two of four inputs](doc/four.png) |

For this **3D LUT**, demand and load vary across both surfaces. Each panel
shows one output. With no query, bias moves to its middle knot and the
orange markers disappear.

| Bias at the query (0.75) | Bias at the middle knot (0.50) |
| --- | --- |
| ![Two outputs at the selected bias](doc/slice.png) | ![Both outputs without a query](doc/middle.png) |
