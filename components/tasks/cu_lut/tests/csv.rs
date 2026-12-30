//! Verify coherent quantities at the solver and Copper task boundaries.
#![cfg(feature = "csv")]
use cu29::units::si::{
    angle::{degree, radian},
    f32::{Angle, Ratio},
    ratio::ratio,
};

cu_lut::csv! {
    Aero: (Angle(degree), Ratio, Angle(degree)) => [Ratio; 2] {
        file: "tests/data/aero.csv",
        inputs: ["alpha_deg", "mach", "flap_deg"],
        outputs: ["CL", "CD"],
    }
}

#[test]
fn interpolates_between_flap_settings() {
    let mut result = [Ratio::default(); 2];
    let alpha = Angle::new::<degree>(5.);
    let mach = Ratio::new::<ratio>(0.5);
    let flap = Angle::new::<radian>(5_f32.to_radians());
    assert!(Aero::TABLE.sample(&(alpha, mach, flap), &mut result));
    assert!((result[0].raw() - 0.62).abs() < 1e-6);
    assert!((result[1].raw() - 0.06).abs() < 1e-6);
    assert_eq!(Aero::INPUTS[0], "alpha_deg");
    assert_eq!(Aero::OUTPUTS, ["CL", "CD"]);
}

#[cfg(feature = "std")]
#[test]
fn csv_matches_grid_encoder_with_reordered_channels() {
    use cu_lut::{Layout, PhysicalGrid, knots};
    let bytes = cu_lut::__encode_csv!("tests/data/aero.csv" f32 f32 (Ratio,Angle(degree),Angle(degree)) [Ratio;2] inputs ["mach","alpha_deg","flap_deg"] ["CD","CL"]);
    let mach = [0.2, 0.5].map(Ratio::new::<ratio>);
    let alpha = [0., 5.].map(Angle::new::<degree>);
    let flap = [0., 10.].map(Angle::new::<degree>);
    let grid =
        PhysicalGrid::<(Ratio, Angle, Angle), 3>::new((knots(&mach), knots(&alpha), knots(&flap)))
            .unwrap();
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
        .encode_with(Layout::default(), |_| {
            samples.next().unwrap().map(Ratio::new::<ratio>)
        })
        .unwrap();
    assert_eq!(bytes.as_slice(), expected);
}

#[cfg(feature = "std")]
#[test]
fn task_uses_the_same_quantities() {
    use cu29::prelude::*;
    let task = cu_lut::CuLut::<Aero>::new(None, ()).unwrap();
    let mut out = CuMsg::new(None);
    let input = CuMsg::new(Some((
        Angle::default(),
        Ratio::new::<ratio>(0.2),
        Angle::default(),
    )));
    task.process(&CuContext::new_with_clock(), &input, &mut out)
        .unwrap();
    assert_eq!(out.payload().unwrap()[0], Ratio::new::<ratio>(0.1));
}
