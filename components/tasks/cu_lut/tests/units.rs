//! Verify physical identity separately from scalar width, shape and layout.
#![cfg(feature = "std")]
use cu_lut::Table;
use cu29::units::si::angle::{degree, radian};
use cu29::units::si::f32::{Angle, Force, Mass, Ratio};
use cu29::units::si::force::newton;
use cu29::units::si::ratio::ratio;
use cu29::units::{Per, Quantity};

type Map<'a> = Table<'a, (Angle, Ratio), [Force; 1], 2, 1>;

#[test]
fn quantity_identity_and_views() {
    let end = Angle::new::<degree>(90.);
    let bytes = Map::encode(
        Default::default(),
        (end, Ratio::new::<ratio>(1.)),
        [2, 2],
        |(angle, throttle)| [Force::new::<newton>(angle.get::<degree>() * throttle.raw())],
    )
    .unwrap();
    assert!(Table::<(Ratio, Angle), [Force; 1], 2, 1>::from_bytes(&bytes).is_err());
    assert!(Table::<(Angle, Ratio), [Mass; 1], 2, 1>::from_bytes(&bytes).is_err());
    for n in 0..bytes.len() {
        assert!(Map::from_bytes(&bytes[..n]).is_err());
    }
    let compact =
        cu_lut::UniformTable::<(Angle, Ratio), [Force; 1], 2, 1>::from_bytes(&bytes).unwrap();
    let map = Map::from_bytes(&bytes).unwrap();
    assert_eq!(map.axis::<0>(), (Angle::default(), end, 2));
    let mut out = [Force::default()];
    let half = Angle::new::<radian>(core::f32::consts::FRAC_PI_4);
    assert!(map.sample(&(half, Ratio::new::<ratio>(0.5)), &mut out));
    assert!((out[0].get::<newton>() - 22.5).abs() < 1e-5);
    let mut compact_out = [Force::default()];
    assert!(compact.sample(&(half, Ratio::new::<ratio>(0.5)), &mut compact_out));
    assert_eq!(out, compact_out);
    let line = map.channel::<0>().line::<0>([1]).unwrap();
    assert!(line.sample(&[half], &mut out));
    let previous = out;
    assert!((out[0].get::<newton>() - 45.).abs() < 1e-5);
    assert!(!line.sample(&[Angle::new::<radian>(2.)], &mut out));
    assert_eq!(out, previous);
}

#[test]
fn gain_cancels_angle() {
    type Gain = Per<Ratio, Angle>;
    let g = Gain::from_coherent(2.);
    assert_eq!(size_of::<Gain>(), size_of::<f32>());
    assert_eq!((g * Angle::new::<radian>(0.25)).raw(), 0.5);
    assert_eq!(Gain::SYMBOLS, ["1", "rad"]);
    assert_ne!(Gain::IDS, Ratio::IDS);
}

#[test]
fn typed_grid_reuses_search() {
    use cu_lut::{PhysicalGrid, knots, uniform};
    let angles = [0., 20., 90.].map(Angle::new::<degree>);
    let grid = PhysicalGrid::<(Angle, Ratio), 2>::new((
        knots(&angles),
        uniform(Ratio::default(), Ratio::new::<ratio>(1.), 2),
    ))
    .unwrap();
    let values = [[Force::new::<newton>(4.)]; 6];
    let forces = grid.bind(&values).unwrap();
    let ratios = [[Ratio::new::<ratio>(0.5)]; 6];
    let ratios = grid.bind(&ratios).unwrap();
    let cell = grid.locate(&(angles[1], Ratio::default())).unwrap();
    let mut out = [Force::default()];
    cell.sample(&forces, &mut out).unwrap();
    assert_eq!(out[0].raw(), 4.);
    let mut out = [Ratio::default()];
    cell.sample(&ratios, &mut out).unwrap();
    assert_eq!(out[0].raw(), 0.5);
}

#[test]
fn typed_slope_is_per_radian() {
    use cu_lut::Jacobian;
    type Curve<'a> = Table<'a, [Angle; 1], [Force; 1], 1, 1>;
    let x = Angle::new::<degree>(1.);
    let bytes = Curve::encode([Angle::default()], [x], [2], |[a]| {
        [Force::new::<newton>(a.get::<degree>())]
    })
    .unwrap();
    let curve = Curve::from_bytes(&bytes).unwrap();
    let mut jac = Jacobian::default();
    let mut force = [Force::default()];
    assert!(curve.sample_with_jacobian(&[x], &mut force, &mut jac));
    let slope: Per<Force, Angle> = jac.partial::<0, 0>();
    assert_eq!(Per::<Force, Angle>::SYMBOLS, ["N", "rad"]);
    assert!((slope.coherent() - 180. / core::f32::consts::PI).abs() < 1e-4);
}

#[cfg(feature = "smooth")]
#[test]
fn cubic_coefficients_keep_their_scale() {
    use cu_lut::{Jacobian, MonotoneCubic, PhysicalCurve};
    type Curve<'a> = PhysicalCurve<'a, Angle, [Force; 1], 1>;
    let x = [0., 1., 2.].map(Angle::new::<radian>);
    let y = [0., 3., 6.].map(|v| [Force::new::<newton>(v)]);
    let fit = Curve::fit::<MonotoneCubic>(&x, &y).unwrap();
    let curve = Curve::from_coefficients(&x, fit.coefficients()).unwrap();
    let mut jac = Jacobian::default();
    let mut out = [Force::default()];
    assert!(curve.sample_with_jacobian(&[x[1]], &mut out, &mut jac));
    let slope: Per<Force, Angle> = jac.partial::<0, 0>();
    assert_eq!(slope * x[1], out[0]);
}

#[cfg(feature = "rerun")]
#[test]
fn surface_and_query_share_a_native_view() {
    let point = (Angle::new::<degree>(90.), Ratio::new::<ratio>(1.));
    let bytes = Map::encode(Default::default(), point, [3, 2], |(a, t)| {
        [Force::new::<newton>(a.raw() * t.raw())]
    })
    .unwrap();
    let table = Map::from_bytes(&bytes).unwrap();
    let mut output = Default::default();
    assert!(table.sample(&point, &mut output));
    let context = cu29::app::DebugRepresentationContext {
        entity_path: "wing",
        culistid: 12,
        time_ns: 0,
    };
    let snapshot = table
        .view("lift", Some(&point), Some(&output))
        .snapshot(&context)
        .unwrap();
    assert!(snapshot.blueprint.is_some());
    for name in ["surface", "grid", "nodes", "scale", "query", "guides"] {
        assert!(
            snapshot
                .entities
                .iter()
                .any(|e| e.path == format!("wing/lift_{name}") && !e.bytes.is_empty())
        );
    }
    let cleared = table
        .view("lift", Some(&point), None)
        .snapshot(&context)
        .unwrap();
    assert!(cleared.entities.iter().any(|e| e.path == "wing/lift_grid"));
    assert!(
        cleared
            .entities
            .iter()
            .all(|e| !matches!(e.path.as_str(), "wing/lift_query" | "wing/lift_guides"))
    );
}
