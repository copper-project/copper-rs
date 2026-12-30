# cu-lut proposal

## Proposed unit contract

Replace the scalar signatures in the physical examples below before merging
the remaining stack. A coordinate has a quantity, a CSV number has a source
unit, and a column name only selects data. Never infer units from spelling.

### Application API

```rust
cu_lut::csv! {
    pub Aero: (Angle(degree), Angle(degree), Ratio) => [Ratio; 3] {
        file: "calibration/aerodynamics.csv",
        inputs: ["alpha_deg", "beta_deg", "mach"],
        outputs: ["CL", "CD", "CM"],
    }
}

pub type AeroTask = cu_lut::CuLut<Aero>;
let mut coefficients = [Ratio::default(); 3];
assert!(Aero::TABLE.sample(&(alpha, beta, mach), &mut coefficients));
```

`Angle(degree)` is proposed macro syntax. The Rust input is
`(Angle, Angle, Ratio)` from `cu29::units::si::f32`. Both the solver and
the stateless task receive angles in Copper's coherent representation.
Callers can construct them with `Angle::new::<degree>(5.)` or supply angles
already in radians. The output is `[Ratio; 3]`. Types catch Mach in an angle
slot. They cannot distinguish alpha from beta. Keep ordered column names
with the static schema for inspection.

Use `Angle(radian)` for a radian export. Require a source unit on physical
CSV quantities, including outputs. Define bare `Ratio` as a fraction and
`Ratio(percent)` as a percentage. Default the macro to f32 storage, with
`Aero<f64>` for double precision and separate input and output widths
(`Aero<f64, f32>`) for nearest or exact queries. Resolve these tokens in
the macro so the host knows the precision before encoding. Keep the
`csv` feature and existing RON task alias. No unit settings in RON.

### Implementation order

1. **Before merging the embedded task**, enable `cu29/units` in
   `components/tasks/cu_lut/Cargo.toml`. In `src/lib.rs` and `src/task.rs`,
   carry the quantity schema on the table type so `TaskMethod` and direct
   lookup agree. Use tuples for mixed quantities and arrays for uniform
   ones. Keep integer indices for `Exact` and integer IDs for discrete
   outputs. Verify incorrect quantities fail compilation in both APIs.
2. **Bind the data to the schema.** Today `src/image.rs` checks shape and
   scalar encoding. Have the host encoder include ordered quantity IDs from
   `cu29-value-types` in a new image version with coherent storage. Check
   once in `embed!` at compile time or when opening a runtime asset. Reject
   same-shape, wrong-quantity assets. Keep v1/v2 readable as raw images.
   Regenerate physical assets from known units before typed use.
3. **Keep scalar arithmetic internal.** In `src/grid.rs`, `src/field.rs`,
   `src/image.rs` and `src/kernel.rs`, specialize coordinate reads and
   in-place channel writes for typed storage. Avoid tuple layout casts and
   staging arrays. Carry the schema through cells, lines and channels.
   Preserve misses and `tov`. Compare optimized code, stack and cycles
   against the same coherent scalar data on `no_std` before accepting.
4. **Before Jacobians and smooth fits**, normalize knots and values before
   fitting. Type each partial as output per input in `src/jacobian.rs` and
   `src/smooth.rs`. Extend `cu29-units` for missing quotient types and
   metadata. Check force per angle displays as N/rad and a linear slope
   of 1 N/° becomes 180/π N/rad.
5. **CSV import.** In `components/tasks/cu_lut_derive/src/csv.rs`, reuse
   the `cu29_units::constant` catalogue and normalization functions for
   rows and matrices. Reject incompatible units, nonfinite results and
   collapsed knots at the selected precision. In `cu_lut/src/csv.rs`,
   emit the same typed binding as `embed!`. Test the existing fixture
   with `(Angle(degree), Ratio, Angle(degree))`. At 5°, Mach 0.5 and
   5° flap, expect CL ≈ 0.62 and CD ≈ 0.06. Compare a radian query
   against the same image. Verify inspection shows rad and 1 without
   adding per-sample tags.

## One table, two callers

```rust
// Host generator, feature "std". Existing racing API.
let load = Axis { min: 0., max: 40., count: 161 };
let bytes = encode([load], |[n]| [front_gain(n), rear_gain(n)])?;
std::fs::write("gain.lut", bytes)?;

// Firmware, default-features = false. Proposed API.
cu_lut::embed!(pub Gain: [f32; 1] => [f32; 2] = "assets/gain.lut");

let mut gain = [0.; 2];
assert!(Gain::TABLE.sample(&[10.125], &mut gain));  // solver
assert_eq!(gain, [4.4129066, 4.721637]);          // cu-racing fixture

pub type GainTask = CuLut<Gain>;                  // graph
```

```text
                       today                         proposed
host                   encode → asset                encode → asset
application build      include_bytes!                embed! → checked static table
startup                from_bytes → scan samples     borrow static table
solver / task          Lut::sample                   locate → read → reduce
```

Keep [`Lut::<5, 13>::from_bytes`](../../components/tasks/cu_lut/src/lib.rs)
for borrowed, possibly unaligned inputs. Validate once when opened.
For embedded assets, check shape, types, finite values, axes, length and
target-sized stride products at build time. Emit one immutable data image.
Keep the encoding private.

## Small tables

```rust
static CURVE: Curve = Lut::curve(0.0..=2.0, &[0.0, 10.0, 30.0]);
let mut y = [0.0];
assert!(CURVE.interpolate::<Linear>(&[1.5], &mut y));
assert_eq!(y, [20.0]);
assert!(CURVE.nearest(&[1.5], &mut y));
assert_eq!(y, [10.0]);                         // ties go low
assert!(!CURVE.sample(&[2.1], &mut y));
assert_eq!(y, [10.0]);                         // untouched on miss

let xy = Grid::new([uniform(0., 1., 2), uniform(0., 1., 2)])?;
let z = xy.bind(&[[0.], [2.], [10.], [12.]])?; // z = 10x + 2y
assert!(z.interpolate::<Linear>(&[0.25, 0.5], &mut y)); // bilinear
assert_eq!(y, [3.5]);
```

| Method | Query | Stored values | Nodes read at most |
| --- | --- | --- | --- |
| `at` | Exact integer indices | Integers or floats | 1 |
| `interpolate::<Nearest>` (`nearest`) | Physical coordinates | Integers or floats | 1 |
| `interpolate::<Linear>` (`sample`) | Physical coordinates | Floats | 2, 4, 8, …, 2ᴰ |
| `sample_with_jacobian` | Physical coordinates | Floats | Same corners, analytic partials |

`curve` checks static inputs during const evaluation. For runtime data use
`Grid::new` and `bind`, both fallible. Use the same `sample` call for
linear, bilinear, trilinear and higher dimensions.
Keep D and channel count C static. Start with the current 1–8 interpolated
axes. Exact and nearest queries require no corner mask. Accept both endpoints.
Reject nonfinite queries and out-of-range indices. Keep saturation explicit
in the caller, as in racing's `demand.min(limit)`.

## Integer indirection and f64 astronomy

```rust
let time = Grid::new([knots(&[0.0_f64, 0.125, 1.0])])?; // seconds from epoch
let ids = time.bind(&[[2_u32], [0], [1]])?;
let xyz = time.bind(&[[1.0_f64, 2., 3.], [4., 5., 6.], [7., 8., 9.]])?;

let mut id = [0_u32];
let mut position = [0.0_f64; 3];
assert!(ids.nearest(&[0.1], &mut id));          // [0]
assert!(xyz.at(&id, &mut position));           // [1, 2, 3]
assert!(xyz.sample(&[0.0625], &mut position)); // [2.5, 3.5, 4.5]
// ids.sample(...) fails to compile
```

Infer coordinate precision from axes and storage from nodes. Support
`f32` and `f64` end to end. Initially require matching float precision for
interpolation. Integer IDs never pass through a float. A future fixed-point
kernel must specify widening, rounding and saturation separately.

## MPC, one search for several aerodynamic tables

```rust
// Build once. Mach, angle of attack (rad), elevator deflection (rad).
let grid = Grid::new([
    knots(&[0.3_f64, 0.8, 0.95, 1.0, 1.05, 1.2, 2.0]),
    uniform(-0.2, 0.2, 41),
    uniform(-0.3, 0.3, 31),
])?;
let forces = grid.bind(force_nodes)?;           // &[[f64; 3]]
let moments = grid.bind(moment_nodes)?;         // &[[f64; 3]]
let regime = grid.bind(regime_ids)?;            // &[[u16; 1]]

// Once per predicted state. Caller owns all outputs.
let cell = grid.locate(&[mach, alpha, elevator]).ok_or(OutsideEnvelope)?;
cell.sample_with_jacobian(&forces, &mut cf, &mut dcf)?;
cell.sample(&moments, &mut cm)?;
cell.nearest(&regime, &mut mode)?;
```

- `locate` computes a lower index and fraction per axis. Use arithmetic for
  uniform spacing and bounded binary search for strictly increasing knots.
  Reject duplicate or indistinguishable knots at construction.
- A cell borrows its grid. Reject a field from another grid before writing,
  even for equal shapes. Store logical indices so each field can use its own strides.
- `dcf[channel][axis]` includes inverse cell width. Take the right derivative
  at interior knots and the left at the upper endpoint. Slopes may jump.
  Ordinary sampling performs no derivative work.

## Compile-time interpolation

```rust
curve.interpolate::<Linear>(&[x], &mut out);         // linear, 2 nodes
map.interpolate::<Linear>(&[x, y], &mut out);        // bilinear, 4 nodes
volume.interpolate::<Linear>(&[x, y, z], &mut out);  // trilinear, 8 nodes
skidpad.interpolate::<Linear>(&state, &mut out);     // 5D, 32 nodes
skidpad.interpolate::<Nearest>(&state, &mut out);    // 1 node

// Bilinear in Mach and angle of attack at the nearest flap detent.
let point = [mach, alpha, detent];
lut.interpolate::<(Linear, Linear, Nearest)>(&point, &mut cl); // 4 corners
```

Rust specializes the query for the policy type. A single policy applies
to every axis. A tuple supplies one policy per axis in logical input order.
There is no runtime branch to select the policy. Cell location, bounds
checks and interpolation arithmetic still use the runtime coordinates.

`sample` and `nearest` are shorthand for `interpolate::<Linear>` and
`interpolate::<Nearest>`. Reuse the same policy type for a located cell
and a Copper task.

```rust
type FlapPolicy = (Linear, Linear, Nearest);
type LiftTask = CuLut<Lift, FlapPolicy>;

let cell = flap_grid.locate(&point).ok_or(OutsideEnvelope)?;
cell.interpolate::<FlapPolicy>(&lift, &mut cl)?;
```

Each axis policy selects one node or a weighted pair. Combine them in
logical order. Only the k blended axes contribute to the 2ᵏ corner count.
Keep the uniform all-linear and all-nearest paths independent of tuple arity.

## Choose storage from the query

```rust
// Host only. Axis numbers always refer to [Mach, alpha, elevator].
let sweep = Layout::fastest_first([0, 2, 1]).planar();
let bytes = grid.encode_with(sweep, |[m, a, e]| coefficients(m, a, e))?;
```

| Access pattern | Fastest → slowest |
| --- | --- |
| All coefficients together, default | channel, elevator, alpha, Mach |
| Sweep Mach for one coefficient | Mach, elevator, alpha, channel |
| Sweep elevator for one coefficient | elevator, alpha, Mach, channel |

Validate the permutation once. Compute offsets as
`sum(index[i] * stride[i]) + channel * channel_stride`.
Keep logical corner order fixed across layouts. Benchmark each layout on
the target before changing defaults.

## Racing, specialize a slice

```rust
// LapModel::calibrated, once for each pedal endpoint.
// Axes are speed, sideslip, yaw rate, steering and pedal.
let ax = skidpad.channel::<6>().line::<0>([4, 2, 2, pedal_index])?;
let mut acceleration = [0.];
assert!(ax.sample(&[8.0], &mut acceleration));
assert_eq!(acceleration, [4.703102]);          // pedal_index = 4
```

`line` fixes the other axes at **node indices** in logical order. Borrow
the remaining strided curve. An off-knot slice needs interpolation.

| Probe on cu-racing `72c3d65`, 16 speeds × 2 pedals | Scalar terms per query | Bit matches |
| --- | ---: | ---: |
| Existing 5D × 13 channels | 32 × 13 | 32/32 |
| Channel 6 along speed, `(1-t)*a + t*b` | 2 | 32/32 |
| Same two samples, `a + t*(b-a)` | 2 | 27/32 |

Standalone Rust probe using the existing sampler and direct strided reads.
Counts describe the algorithm. Measure elapsed time separately.

## Copper adapter

```rust
cu_lut::embed!(pub Routes: [f64; 2] => [u32; 1] = "routes.lut");
pub type RouteTask = CuLut<Routes, Nearest>;
pub type NodeTask  = CuLut<Routes, Exact>; // [u32; 2] → [u32; 1]
```

`CuLut<Source, Method = Linear>` infers payloads from source and method.
Require `CuMsgPayload` only at the adapter. Use the alias in the graph.
Borrow the input, write into the output slot, propagate `tov`, clear on
missing input or miss. Use `CuStatelessTask` with `kind: stateless_task`. No runtime method selection.
This replaces the unreleased `LutSource::BYTES` and `CuLut<Gain, 1, 2>`
wiring. Keep the racing library calls intact.

## Proposed PR stack

Branch each PR from the previous one. The racing demo can merge after PR 1.

| PR | Change | Merge check |
| --- | --- | --- |
| 1 | Land the existing uniform f32 library, generator and task | Check racing's 1×1, 1×2 and 5×13 tables. Record release timing and stack use. |
| 2 | Add `interpolate::<Policy>` with `Linear` and `Nearest` in `src/kernel.rs` | Preserve `sample` arithmetic and all 32 racing results. Test midpoint ties, endpoints and multilinear polynomials in 1–5D. Compare optimized assembly and timings with handwritten kernels. Verify no policy dispatch. |
| 3 | Add `Grid::new`, `bind`, `curve` and `at` in `src/grid.rs` and `src/field.rs` | Support f64 and integer fields. Preserve ID 16,777,217. Reject interpolation of IDs at compile time. |
| 4 | Add irregular knots, shared `locate` and per-axis policies | One Mach search for three fields. Reject cross-grid use. Match `interpolate::<(Linear, Linear, Nearest)>` against a selected 2D plane and check for four corner reads. |
| 5 | Add layout-aware generation and borrowed slices in `src/layout.rs` | All six 3D permutations × both channel orders agree. Reproduce the racing probe with `channel` and `line`. |
| 6 | Add `embed!` and switch the unreleased task to `CuLut<Source, Method>` | Invalid assets fail the build. Verify no startup scan, task parity, missing payloads, reflection and replay. |
| 7 | Add `sample_with_jacobian` for MPC | Check analytic partials on irregular grids and one-sided derivatives at knots. Confirm unchanged value-only cost. |

Optional follow-up for smooth 1D curves, independent after PR 4.
Precompute monotone cubic Hermite (PCHIP) coefficients on the host.
Check knot values, slope continuity and absence of overshoot on monotone data.

Every pass checks `no_std`, zero heap use in queries, optimized code size
and cycles for the two tire curves. Compare coherent sweeps and random
queries separately. Keep the existing path if a generalization adds latency.

## Prior art

| Reference | Decision |
| --- | --- |
| [Rust interpn](https://docs.rs/interpn/latest/interpn/multilinear/rectilinear/struct.MultilinearRectilinear.html) | Benchmark its allocation-free scalar interpolation and gradients before specializing kernels. |
| [SciPy RegularGridInterpolator](https://docs.scipy.org/doc/scipy/reference/generated/scipy.interpolate.RegularGridInterpolator.html) | Cross-check irregular grids and nearest midpoint ties. |
| [Simulink Prelookup](https://www.mathworks.com/help/simulink/slref/prelookup.html) | Reuse index and fraction across fields. |
| [CasADi lookup tables](https://web.casadi.org/docs/#using-lookup-tables) | Expose analytic derivatives to solvers. |
| [Kokkos View](https://kokkos.org/kokkos-core-wiki/ProgrammingGuide/View.html#layout) | Separate index order from physical strides. |
