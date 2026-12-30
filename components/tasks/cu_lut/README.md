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
