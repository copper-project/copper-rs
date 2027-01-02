use cu_lut::{Grid, knots};

#[test]
fn irregular_slopes_use_the_right_cell_except_at_the_upper_bound() {
    let axes = [knots(&[0_f64, 1., 3.])];
    let grid = Grid::new(axes).unwrap();
    let field = grid.bind(&[[4.], [7.], [3.]]).unwrap();
    let (mut out, mut jac) = ([0.], [[0.]]);
    for (x, value, slope) in [(0., 4., 3.), (1., 7., -2.), (3., 3., -2.)] {
        assert!(field.sample_with_jacobian(&[x], &mut out, &mut jac));
        assert_eq!((out, jac), ([value], [[slope]]));
    }
    let cell = grid.locate(&[2.]).unwrap();
    cell.sample_with_jacobian(&field, &mut out, &mut jac)
        .unwrap();
    assert_eq!((out, jac), ([5.], [[-2.]]));
    let other = Grid::new(axes).unwrap();
    let foreign = other.bind(&[[0.]; 3]).unwrap();
    assert!(
        cell.sample_with_jacobian(&foreign, &mut out, &mut jac)
            .is_err()
    );
    assert!(!field.sample_with_jacobian(&[f64::NAN], &mut out, &mut jac));
    assert_eq!((out, jac), ([5.], [[-2.]]));
}

#[cfg(feature = "std")]
#[test]
fn planar_jacobian_matches_polynomial_and_central_differences() {
    use cu_lut::{Image, Layout, uniform};
    let grid = Grid::new([
        knots(&[0_f64, 1., 3.]),
        uniform(-2., 2., 3),
        uniform(0., 4., 2),
    ])
    .unwrap();
    let f = |[x, y, z]: [f64; 3]| [x * y * z + 2. * x - y, y * z - 3. * x * z + 4. * y];
    let bytes = grid
        .encode_with(Layout::fastest_first([0, 2, 1]).planar(), f)
        .unwrap();
    let image = Image::<f64, f64, 3, 2>::from_bytes(&bytes).unwrap();
    let p = [1.5, -0.5, 3.];
    let [x, y, z] = p;
    let (mut out, mut jac) = ([0.; 2], [[0.; 3]; 2]);
    assert!(image.sample_with_jacobian(&p, &mut out, &mut jac));
    assert_eq!(out, f(p));
    assert_eq!(
        jac,
        [
            [y * z + 2., x * z - 1., x * y],
            [-3. * z, z + 4., y - 3. * x]
        ]
    );
    let h = 1e-5;
    for axis in 0..3 {
        let sample = |delta| {
            let mut q = p;
            q[axis] += delta;
            let mut v = [0.; 2];
            assert!(image.sample(&q, &mut v));
            v
        };
        let (a, b) = (sample(-h), sample(h));
        for (c, row) in jac.iter().enumerate() {
            assert!((row[axis] - (b[c] - a[c]) / (2. * h)).abs() < 1e-8);
        }
    }
    assert!(!image.sample_with_jacobian(&[x, y, 5.], &mut out, &mut jac));
    assert_eq!(out, f(p));
    assert_eq!(jac[1], [-3. * z, z + 4., y - 3. * x]);
}

#[cfg(feature = "std")]
#[test]
fn unaligned_uniform_table_has_physical_slopes() {
    use cu_lut::{Axis, Lut, encode};
    let axis = Axis {
        min: 0.,
        max: 4.,
        count: 3,
    };
    let mut bytes = vec![0];
    bytes.extend(encode([axis], |[x]| [x * x, 1. - x]).unwrap());
    let lut = Lut::<1, 2>::from_bytes(&bytes[1..]).unwrap();
    let (mut out, mut jac) = ([0.; 2], [[0.]; 2]);
    assert!(lut.sample_with_jacobian(&[2.], &mut out, &mut jac));
    assert!(!lut.sample_with_jacobian(&[-1.], &mut out, &mut jac));
    assert_eq!((out, jac), ([4., -1.], [[6.], [-1.]]));
}
