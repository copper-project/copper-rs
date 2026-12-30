//! Build static lookup tables from CSV files.

/// Compile a CSV file into the same static table format used by [`embed!`](crate::embed).
///
/// Enable the `csv` feature on `cu-lut`. Only the build host reads CSV. Save the
/// file relative to the application's Cargo.toml and rebuild after edits.
/// The target needs neither a filesystem nor `std`.
///
/// # What the table author and application developer should agree on
///
/// Agree on **names, units, axis ranges and precision** before exporting. For
/// example, `alpha_deg` means the caller supplies degrees. The macro matches column
/// names after trimming whitespace and performs no unit conversion. Keep the CSV
/// with the application source so a replay can use the same table.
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
///     pub Aero: [f32; 3] => [f32; 2] {
///         file: "tests/data/aero.csv",
///         inputs: ["alpha_deg", "mach", "flap_deg"],
///         outputs: ["CL", "CD"],
///     }
/// }
/// type AeroTask = cu_lut::CuLut<Aero>;
/// let mut result = [0.; 2];
/// assert!(Aero::TABLE.sample(&[5., 0.5, 10.], &mut result));
/// assert_eq!(result, [0.72, 0.07]);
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
///     Lift: [f64; 2] => [f32; 1] {
///         file: "tests/data/lift.csv",
///         matrix: ["alpha_deg", "mach"],
///         outputs: ["CL"],
///     }
/// }
/// let mut result = [0.];
/// assert!(Lift::TABLE.nearest(&[5., 0.2], &mut result));
/// assert_eq!(result, [0.50]);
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
/// - Choose `f32` or `f64` separately for inputs and outputs.
///   Use matching types for linear interpolation and mixed types with nearest
///   or exact lookup. Coordinates are compared at the declared input precision.
///   If two nearby values round to the same coordinate, increase the input
///   precision or revise the export.
#[macro_export]
macro_rules! csv {
    ($vis:vis $name:ident: [$q:ident; $d:literal] => [$t:ident; $c:literal] {
        file: $path:literal, $mode:ident: $inputs:tt, outputs: $outputs:tt $(,)?
    } $(,)?) => {
        // Track edits even though the proc macro reads the file itself.
        const _: &[u8] = include_bytes!(concat!(env!("CARGO_MANIFEST_DIR"), "/", $path));
        $crate::embed!(@bytes $vis $name: [$q; $d] => [$t; $c] =
            $crate::__encode_csv!($path $q $d $t $c $mode $inputs $outputs));
    };
}
