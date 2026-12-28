# cu-lut

Use a regular grid for a calibrated function of up to eight variables.
Each grid node holds one or more outputs. The host generates the bytes once.
The application links them into its image with Rust's `include_bytes!`.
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
use cu29::prelude::*;
use cu_lut::{CuLut, Lut, LutSource};

#[derive(Reflect)]
pub struct Gain;
impl LutSource for Gain {
    const BYTES: &'static [u8] = include_bytes!("gain.lut");
}
pub type GainTask = CuLut<Gain, 2, 2>;
```

The task validates the table once in `new`, propagates the input time of
validity, and clears the output for missing, nonfinite or out-of-range
queries. For many lookups within a solver, construct
`Lut::<2, 2>::from_bytes(Gain::BYTES)` once and reuse its
`sample(&point, &mut output)` method. Check the boolean result. On failure
the destination retains its previous contents. Multilinear interpolation
reads up to 2^D nodes for D axes. The immutable table is part of the
application version. Replay with the same bytes.

## Binary format v1

All multibyte fields are little endian. The header is ASCII `CULUT`, a
one-byte version (1), then one byte each for axis and channel counts.
For each axis store minimum and maximum as two finite f32 values followed
by the point count as u32. Bounds are inclusive. Each count must be at
least two. The last axis varies fastest. Store each node as consecutive
finite f32 channels with no trailing data. The task also requires array
sizes supported by Copper's message traits. Keep channel order, units and
calibration provenance with the generating application.
