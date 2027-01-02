//! Build static lookup tables from CSV files.

/// Compile a CSV file into the same static table format used by [`embed!`](crate::embed).
///
/// Enable the `csv` feature on `cu-lut`. Only the build host reads CSV. Save the
/// file relative to the application's Cargo.toml and rebuild after edits.
/// The target needs neither a filesystem nor `std`.
///
/// # What the table author and application developer should agree on
///
/// The signature declares the quantity and source unit for every column.
/// `Angle(degree)` accepts degrees in the CSV. The host converts them to
/// radians before building the grid. The caller passes a Copper `Angle`.
/// `Ratio` denotes a fraction and `Ratio(percent)` accepts percentages.
/// Headers are exact labels after trimming. No unit is inferred from a label.
/// Keep the CSV with the application source for replay.
///
/// Use tuples of up to 8 axes or 16 mixed channels, or an array of one
/// quantity for up to 255 channels. Use the unit names supported by Copper
/// configuration constants. A missing or incompatible unit fails the build.
///
/// ## One row per input combination (1–8 inputs, 1–255 outputs)
///
/// Use UTF-8 CSV with a single header row. Each input column defines one axis.
/// Each output column gives one result for that combination of inputs.
///
/// A sampled curve can rise and fall. If it folds back so that one input has
/// multiple results, use a parameter such as `t` as the input and store `x` and
/// `y` as outputs. For a decision table with numeric action codes, use exact
/// node indices or nearest lookup to avoid interpolating between codes.
///
/// In this example, lift and drag coefficients give **two outputs on a
/// three-dimensional grid**.
///
/// ```csv
/// alpha_deg,mach,flap_deg,CL,CD
/// 0,0.2,0,0.10,0.02
/// 0,0.2,10,0.30,0.04
/// 0,0.5,0,0.12,0.03
/// 0,0.5,10,0.32,0.05
/// 5,0.2,0,0.50,0.04
/// 5,0.2,10,0.70,0.06
/// 5,0.5,0,0.52,0.05
/// 5,0.5,10,0.72,0.07
/// ```
///
/// The importer collects the distinct values in each input column. Each axis
/// needs at least two values and may have uneven spacing. Include **every
/// combination exactly once**. Here two angles × two Mach numbers × two flap
/// settings require eight rows. Adding Mach 0.35 requires four more rows, one
/// per angle/flap pair. Adding another output only adds a column.
///
/// Missing or duplicate input combinations fail the build. If needed,
/// combine repeated measurements or fit scattered data to a grid before export. Check the expected
/// ranges yourself. If an entire Mach plane is absent, the file alone cannot
/// tell Copper that this Mach number was planned.
///
/// # Example
///
/// ```rust
/// cu_lut::csv! {
///     pub Aero: (Angle(degree), Ratio, Angle(degree)) => [Ratio; 2] {
///         file: "tests/data/aero.csv",
///         inputs: ["alpha_deg", "mach", "flap_deg"],
///         outputs: ["CL", "CD"],
///     }
/// }
/// type AeroTask = cu_lut::CuLut<Aero>;
/// use cu29::units::si::{angle::degree, f32::{Angle, Ratio}, ratio::ratio};
/// let point = (Angle::new::<degree>(5.), Ratio::new::<ratio>(0.5), Angle::new::<degree>(10.));
/// let mut result = [Ratio::default(); 2];
/// assert!(Aero::TABLE.sample(&point, &mut result));
/// assert_eq!(result.map(|x| x.raw()), [0.72, 0.07]);
/// ```
///
/// Rows and columns may be reordered. The two lists in Rust determine array
/// order. Here input zero is angle and output zero is the lift coefficient, wherever those
/// columns appear in the file. Extra named columns such as a run ID are ignored.
///
/// ## Matrix alternative (two inputs, one output)
///
/// Put `row_axis/column_axis:output` in the top left cell. Write the second
/// input's coordinates across the top and the first input's down the left.
/// Each interior cell contains one result. Here the flap is fixed at zero.
///
/// ```csv
/// alpha_deg/mach:CL,0.2,0.5
/// 0,0.10,0.12
/// 5,0.50,0.52
/// ```
///
/// ```rust
/// cu_lut::csv! {
///     Lift<f64, f32>: (Angle(degree), Ratio) => [Ratio; 1] {
///         file: "tests/data/lift.csv",
///         matrix: ["alpha_deg", "mach"],
///         outputs: ["CL"],
///     }
/// }
/// use cu29::units::si::{angle::degree, f64::{Angle, Ratio}, ratio::ratio};
/// let mut result = [cu29::units::si::f32::Ratio::default()];
/// assert!(Lift::TABLE.nearest(&(Angle::new::<degree>(5.),Ratio::new::<ratio>(0.2)), &mut result));
/// assert_eq!(result[0].raw(), 0.50);
/// ```
///
/// ## Export checklist for both forms
///
/// - Use commas between fields and a decimal point in numbers. Scientific
///   notation such as `1.5e-3` is fine. Export calculated values without
///   thousands separators, units in numeric cells, comments or totals.
/// - Use unique, nonempty headers. Names are case sensitive. Surrounding
///   whitespace is trimmed. Standard CSV double quoting is supported.
///   Every record must have the same field count. Empty lines are skipped.
/// - Fill every selected cell with a finite number. Blanks, NaN and infinity
///   are errors. Diagnostic record numbers count the header as record 1.
/// - Both widths default to `f32`. Use `Aero<f64>` for double precision
///   or `Aero<f64, f32>` to specify input and output widths separately.
///   Use matching types for linear interpolation and mixed types with nearest
///   or exact lookup. Coordinates are compared at the declared input precision.
///   If two nearby values round to the same coordinate, increase the input
///   precision or revise the export.
#[macro_export]
macro_rules! csv {
    ($vis:vis $name:ident: $($body:tt)*) => {
        $crate::csv!($vis $name<f32, f32>: $($body)*);
    };
    ($vis:vis $name:ident<$q:ident>: $($body:tt)*) => {
        $crate::csv!($vis $name<$q, $q>: $($body)*);
    };
    ($vis:vis $name:ident<$q:ident, $t:ident>: $input:tt => $output:tt {
        file: $path:literal, $mode:ident: [$($axis:literal),+ $(,)?], outputs: [$($channel:literal),+ $(,)?] $(,)?
    } $(,)?) => {
        const _: &[u8] = include_bytes!(concat!(env!("CARGO_MANIFEST_DIR"), "/", $path));
        $crate::embed!(@typed $vis $name: $crate::Table<'static,
            $crate::csv!(@row $q $input), $crate::csv!(@row $t $output),
            {[$($axis),+].len()}, {[$($channel),+].len()}, $q, $t
        > = $crate::__encode_csv!($path $q $t $input $output $mode [$($axis),+] [$($channel),+]));
        impl $name {
            /// Axis and channel labels in logical order.
            pub const INPUTS: &'static [&'static str] = &[$($axis),+];
            pub const OUTPUTS: &'static [&'static str] = &[$($channel),+];
        }
    };
    (@row $width:ident ($($quantity:ident $(($unit:ident))?),+ $(,)?)) => {
        ($($crate::__si::$width::$quantity,)+)
    };
    (@row $width:ident [$quantity:ident $(($unit:ident))?; $n:literal]) => {
        [$crate::__si::$width::$quantity; $n]
    };
}
