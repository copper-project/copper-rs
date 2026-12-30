use super::*;
#[test]
fn embedded_skidpad_matches_plant_and_calibration() {
    let record: serde_json::Value =
        serde_json::from_str(include_str!("../../assets/skidpad.json")).unwrap();
    let digest = blake3::hash(include_bytes!("../../assets/skidpad.lut"));
    assert_eq!(record["blake3"], digest.to_hex().as_str());
    for (name, bytes) in [
        (
            "gain.lut",
            include_bytes!("../../assets/gain.lut").as_slice(),
        ),
        (
            "traction.lut",
            include_bytes!("../../assets/traction.lut").as_slice(),
        ),
    ] {
        assert_eq!(
            record["tires"][name]["blake3"],
            blake3::hash(bytes).to_hex().as_str()
        );
    }
    assert_eq!(record["hz"], HZ);
    assert_eq!(
        record["parameters"]["mass_kg"],
        serde_json::json!(car::MASS)
    );

    let (mut app, id) = fixture();
    let mut car = app.world_mut().entity_mut(id);
    car.get_mut::<Car>().unwrap().motor.speed = 7.;
    car.get_mut::<LinearVelocity>().unwrap().0 = Vec3::NEG_Z * 7.;
    app.insert_resource(Controls {
        steer: 0.5,
        pedal: 1.,
    });
    advance(&mut app, 25);
    let car = app.world().entity(id);
    let q = car.get::<Rotation>().unwrap().0;
    let local = q.inverse() * car.get::<LinearVelocity>().unwrap().0;
    use crate::calibration::{Maneuver, Response};
    use cu_lut::Row;
    let mut predicted = Response::from_coherent([0.; 13]);
    let point = Maneuver::from_coherent([7., 0., 0., 0.5, 1.]);
    assert!(Responses::TABLE.sample(&point, &mut predicted));
    assert!((predicted.3.raw() + local.z).abs() < 0.001);
    assert!((predicted.4.raw() + local.x).abs() < 0.001);
    assert!((predicted.5.raw() - car.get::<AngularVelocity>().unwrap().y).abs() < 0.001);
    assert!(predicted.5.raw() > 0.);
    let outside = Maneuver::from_coherent([17., 0., 0., 0., 0.]);
    assert!(!Responses::TABLE.sample(&outside, &mut predicted));
}
