#![cfg(feature = "std")]
use cu_lut::{CuLut, Exact, Grid, Layout, Nearest, embed, uniform};
use cu29::prelude::*;

embed!(pub Routes: [f64; 2] => [u32; 1] = "tests/data/routes.lut");

#[test]
fn integer_routes_use_exact_or_physical_coordinates() {
    let grid = Grid::new([uniform(0_f64, 1., 2); 2]).unwrap();
    let generated = grid
        .encode_with(Layout::default(), |[x, y]| {
            let index = (2. * x + y) as u32;
            [if index == 0 { 16_777_217 } else { index }]
        })
        .unwrap();
    assert_eq!(generated, include_bytes!("data/routes.lut"));
    let ctx = CuContext::new_with_clock();
    let mut output = CuMsg::new(None);
    CuLut::<Routes, Nearest>::new(None, ())
        .unwrap()
        .process(&ctx, &CuMsg::new(Some([0.5_f64, 0.])), &mut output)
        .unwrap();
    assert_eq!(output.payload(), Some(&[16_777_217_u32]));
    CuLut::<Routes, Exact>::new(None, ())
        .unwrap()
        .process(&ctx, &CuMsg::new(Some([1_u32, 0])), &mut output)
        .unwrap();
    assert_eq!(output.payload(), Some(&[2]));
}
