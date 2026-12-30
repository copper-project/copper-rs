# cu29-units

Copper-native SI quantity wrappers with a `uom`-shaped API, plus serde/bincode support and optional reflection support.

## Feature Flags

- `default` = `["std"]`
- `std`: enables `uom/std`
- `reflect`: enables `bevy_reflect` derive/traits for wrapped unit types
- `textlogs`: compatibility no-op for downstream feature forwarding

## Namespace via `cu29`

When using the `cu29` facade crate with its `units` feature (enabled by default), these types are available at:

```rust
use cu29::units::si::f32::Length;
use cu29::units::si::length::meter;
```

You can also depend on `cu29-units` directly:

```rust
use cu29_units::si::f32::Length;
use cu29_units::si::length::meter;
```

## Value description metadata

The quantity wrappers in both scalar widths declare typed `ValueDecode::METADATA`
using the shared `cu29-value-types` catalogue. Each quantity records its coherent
storage unit; named dimensionless quantities retain `rad`, `sr`, `bit`, or
`bit·s⁻¹`. The metadata is borrowed from static data and packaged by offline
value-description tooling.

Coherent storage symbols use conventional Unicode SI notation, such as `V`, `T`,
`N·m`, and `m·s⁻¹`, from the shared `cu29-value-types` catalogue.

## Coherent numerical interfaces

The experimental `Quantity` trait exposes coherent storage, including borrowed
slices, and a pair of permanent quantity IDs. `Per<Force, Angle>` represents
a slope in N/rad. Multiplying by an `Angle` yields a `Force`. Use
`Quantity::SYMBOLS` for the numerator and denominator when inspecting a slope.
