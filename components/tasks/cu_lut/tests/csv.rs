//! Check host import against the public binary encoder.
#![cfg(feature = "csv")]

#[cfg(feature = "std")]
use cu_lut::{Grid, Layout, knots};

#[test]
#[cfg(feature = "std")]
fn csv_matches_grid_encoder_with_reordered_channels() {
    let bytes = cu_lut::__encode_csv!("tests/data/aero.csv" f32 3 f32 2 inputs ["mach","alpha_deg","flap_deg"] ["CD","CL"]);
    let grid = Grid::new([knots(&[0.2_f32, 0.5]), knots(&[0., 5.]), knots(&[0., 10.])]).unwrap();
    let mut samples = [
        [0.02, 0.10],
        [0.04, 0.30],
        [0.04, 0.50],
        [0.06, 0.70],
        [0.03, 0.12],
        [0.05, 0.32],
        [0.05, 0.52],
        [0.07, 0.72],
    ]
    .into_iter();
    let expected = grid
        .encode_with::<f32, 2>(Layout::default(), |_| samples.next().unwrap())
        .unwrap();
    assert_eq!(bytes.as_slice(), expected);
}

cu_lut::csv! {
    Aero: [f32; 3] => [f32; 2] {
        file: "tests/data/aero.csv",
        inputs: ["alpha_deg", "mach", "flap_deg"],
        outputs: ["CL", "CD"],
    }
}

#[test]
fn interpolates_between_flap_settings() {
    let mut result = [0.; 2];
    assert!(Aero::TABLE.sample(&[5., 0.5, 5.], &mut result));
    assert!((result[0] - 0.62).abs() < 1e-6);
    assert!((result[1] - 0.06).abs() < 1e-6);
}
