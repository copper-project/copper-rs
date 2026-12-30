# cu-lut

Use a uniform or rectilinear grid for a calibrated function of up to eight variables.
Each grid node holds one or more outputs. The host generates the bytes once.
The application links them into its image with the `embed!` macro.
The `no_std` lookup borrows the image directly and needs no allocator,
filesystem, alignment padding or mutable cache.

## Generate on a host

Enable the `std` feature for the generator. This example stores two channels
on a 101 by 21 grid.

```rust
use cu_lut::{Axis, encode};

let x = Axis { min: 0., max: 10., count: 101 };
let y = Axis { min: -1., max: 1., count: 21 };
let bytes = encode([x, y], |[x, y]| [x * y, x + y]).unwrap();
std::fs::write("gain.lut", bytes).unwrap();
```

## Use on a target

Disable default features for embedded builds. Bind the table to a concrete
type in the application. Use that alias in the Copper graph with input
and output payloads of type `[f32; 2]`.

```rust
use cu_lut::CuLut;

cu_lut::embed!(pub Gain: [f32; 2] => [f32; 2] = "gain.lut");
pub type GainTask = CuLut<Gain>;

let mut output = [0.; 2];
assert!(Gain::TABLE.sample(&[2., 0.5], &mut output));
```

Declare the alias as a `CuStatelessTask` so Copper can run lookups for
different CopperLists concurrently. Copper manages the empty keyframe slot.

```ron
(id: "gain", type: "GainTask", kind: stateless_task)
```

Paths start at the application manifest directory. The compiler checks
the image once. Task construction performs no scan. The task propagates
time of validity and clears the output on missing or invalid input.
A direct query returns false on a miss and leaves caller storage untouched.
Replay with the same bytes.

For runtime assets use `Lut::<2, 2>::from_bytes` for uniform f32 tables or
`Image::<f64, u32, 2, 1>::from_bytes` for a typed index table. Both validate
once and borrow the bytes.

```rust
use cu_lut::{CuLut, Exact, Nearest};

cu_lut::embed!(pub Routes: [f64; 2] => [u32; 1] = "routes.lut");
pub type RouteTask = CuLut<Routes, Nearest>; // [f64; 2] -> [u32; 1]
pub type NodeTask = CuLut<Routes, Exact>;    // [u32; 2] -> [u32; 1]
```

## Choose a query at compile time

```rust
use cu_lut::{Linear, Nearest};

lut.interpolate::<Linear>(&point, &mut output);  // same as sample
lut.interpolate::<Nearest>(&point, &mut output); // same as nearest
```

Nearest reads one node and breaks midpoint ties toward the lower index.
The policy type adds no runtime dispatch.

## Native tables

A `Curve` maps one input to one output. The three values below are samples
at evenly spaced inputs 0, 1, and 2. At 1.5, linear interpolation gives 20,
halfway between 10 and 30.

```rust
use cu_lut::{Curve, Grid, Lut, uniform};

static CURVE: Curve = Lut::curve(0.0..=2.0, &[0., 10., 30.]);
let grid = Grid::new([uniform(0_f64, 1., 2)])?;
let ids = grid.bind(&[[16_777_217_u32], [1]])?;
let mut id = [0];
assert!(ids.nearest(&[0.5], &mut id));
assert_eq!(id, [16_777_217]);
```

Use `at` with integer indices or `nearest` with coordinates for any
`Copy` value. Linear queries use matching `f32` or `f64` coordinates and values.

## Reuse a Mach search

```rust
use cu_lut::{Grid, Linear, Nearest, knots, uniform};

let grid = Grid::new([
    knots(&[0.3_f64, 0.8, 0.95, 1.0, 1.2]),
    uniform(-0.2, 0.2, 41),
    uniform(0., 3., 4),
])?;
let lift = grid.bind(lift_nodes)?;
let mode = grid.bind(mode_ids)?;
let cell = grid.locate(&[mach, alpha, flap]).ok_or("Outside envelope")?;
cell.interpolate::<(Linear, Linear, Nearest)>(&lift, &mut cl)?;
cell.nearest(&mode, &mut id)?;
```

The tuple blends four corners on the nearest flap plane. Both fields
share the same search. A cell rejects fields from another grid.

## Store Mach contiguously

```rust
use cu_lut::{Image, Layout};

let layout = Layout::fastest_first([0, 2, 1]).planar();
let bytes = grid.encode_with(layout, coefficients)?;
let table = Image::<f64, f64, 3, 2>::from_bytes(&bytes)?;
let lift = table.channel::<0>().line::<0>([alpha_index, flap_index])?;
assert!(lift.sample(&[mach], &mut cl));
```

Layout changes physical storage only. Supply fixed indices in logical
order, skipping the varying axis. The line borrows the original bytes.
