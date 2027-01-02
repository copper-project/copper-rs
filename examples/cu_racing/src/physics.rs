use crate::{car::*, fixture::*};
use avian3d::prelude::*;
use bevy::prelude::*;
#[test]
fn static_equilibrium() {
    let (app, id) = fixture();
    let body = app.world().entity(id);
    let height = body.get::<Position>().unwrap().y;
    let loads = body.get::<Car>().unwrap().wheels.map(|wheel| wheel.load);
    assert!((height - 0.074).abs() < 0.001, "{height}, {loads:?}");
    assert!((loads.iter().sum::<f32>() - 3.74 * 9.81).abs() < 0.1);
    assert!(loads[0] > loads[2]);
}

#[test]
fn launch_and_braking() {
    let (mut app, id) = fixture();
    app.world_mut().resource_mut::<Controls>().pedal = 1.;
    advance(&mut app, 200);
    let body = app.world().entity(id);
    let speed = -body.get::<LinearVelocity>().unwrap().z;
    let wheels = body.get::<Car>().unwrap().wheels;
    assert!((5.0..7.7).contains(&speed), "{speed}");
    assert!(wheels[0].load < wheels[2].load && wheels[0].slip > 0.);
    assert!(body.get::<Rotation>().unwrap().0.x > 0.);
    app.world_mut().insert_resource(Controls {
        pedal: -1.,
        ..default()
    });
    advance(&mut app, 50);
    let body = app.world().entity(id);
    let wheels = body.get::<Car>().unwrap().wheels;
    assert!(wheels[0].load > wheels[2].load && wheels[2].slip < 0.);
    assert!(body.get::<Rotation>().unwrap().0.x < 0.);
    advance(&mut app, 250);
    assert!(app.world().get::<LinearVelocity>(id).unwrap().length() < 0.05);
}

#[test]
fn left_turn_loads_outside_and_builds_slip() {
    let (mut app, id) = fixture();
    app.world_mut().resource_mut::<Controls>().pedal = 1.;
    advance(&mut app, 180);
    app.world_mut().insert_resource(Controls {
        steer: 1.,
        ..default()
    });
    advance(&mut app, 35);
    let body = app.world().entity(id);
    let wheels = body.get::<Car>().unwrap().wheels;
    assert!(wheels[1].load > wheels[0].load);
    assert!(wheels[1].angle > 0.1);
    assert!(body.get::<AngularVelocity>().unwrap().y > 0.);
    assert!(body.get::<Rotation>().unwrap().0.z < 0.);
}

#[test]
fn braking_with_initial_sideslip() {
    let baseline = braking_yaw(0.);
    let aligned = braking_yaw(Alignment::default().rear_toe);
    assert!(
        // Both setups should arrest the disturbance. Toe also consumes
        // lateral grip, so its effect on peak yaw can change under braking.
        aligned < 2. && baseline < 2.,
        "peak yaw {aligned}°, zero toe {baseline}°"
    );
}

fn braking_yaw(toe: f32) -> f32 {
    let (mut app, id) = fixture();
    app.world_mut().resource_mut::<Controls>().pedal = 1.;
    advance(&mut app, 375);
    app.world_mut().insert_resource(Controls::default());
    advance(&mut app, 75);
    let speed = -app.world().get::<LinearVelocity>(id).unwrap().z;
    assert!((10.4..10.8).contains(&speed));
    // Switch only alignment at the brake command for a matched-state comparison.
    app.world_mut().resource_mut::<Alignment>().rear_toe = toe;
    app.world_mut().get_mut::<LinearVelocity>(id).unwrap().x = speed * 2f32.to_radians().tan();
    app.world_mut().resource_mut::<Controls>().pedal = -1.;
    let mut yaw = 0f32;
    let mut slip = 0f32;
    for _ in 0..500 {
        app.update();
        let body = app.world().entity(id);
        yaw = yaw.max(
            body.get::<Rotation>()
                .unwrap()
                .0
                .to_euler(EulerRot::YXZ)
                .0
                .to_degrees()
                .abs(),
        );
        if body.get::<LinearVelocity>().unwrap().length() > 2. {
            for w in body.get::<Car>().unwrap().wheels {
                slip = slip.max(-w.slip);
            }
        }
    }
    assert!(slip < 0.5, "peak braking slip {slip}");
    assert!(app.world().get::<LinearVelocity>(id).unwrap().length() < 0.05);
    yaw
}

#[test]
fn trail_braking_transfers_load_and_brakes_both_axles() {
    let (mut app, id) = enter_trail_braking(0.25, 1.);
    advance(&mut app, 100);
    let car = app.world().get::<Car>(id).unwrap();
    let [fl, fr, rl, rr] = car.wheels;
    assert!(car.motor.current < 0.);
    assert!(fl.load + fr.load > rl.load + rr.load);
    assert!(fl.longitudinal + fr.longitudinal < 0.);
    assert!(rl.longitudinal + rr.longitudinal < 0.);
    assert!(fr.load > fl.load && rr.load > rl.load);
}

#[test]
fn countersteering_with_partial_power_recovers_from_a_slide() {
    let (mut app, id) = fixture();
    app.world_mut().resource_mut::<Controls>().pedal = 1.;
    advance(&mut app, 375);
    app.world_mut().insert_resource(Controls::default());
    advance(&mut app, 75);
    app.world_mut().resource_mut::<Controls>().steer = 0.5;
    advance(&mut app, 50);
    let sample = |app: &App| {
        let body = app.world().entity(id);
        let v =
            body.get::<Rotation>().unwrap().0.inverse() * body.get::<LinearVelocity>().unwrap().0;
        (v.length(), v.x.atan2(-v.z).to_degrees().abs())
    };
    let (entry, slip) = sample(&app);
    assert!(slip > 10.);
    app.world_mut().insert_resource(Controls {
        steer: -0.25,
        pedal: 0.4,
    });
    advance(&mut app, 25);
    app.world_mut().resource_mut::<Controls>().steer = 0.;
    advance(&mut app, 75);
    let (speed, recovered) = sample(&app);
    assert!(
        recovered < 3. && speed > 0.95 * entry,
        "{recovered} degrees at {speed} m/s"
    );
}

#[test]
fn dry_skidpad() {
    let (mut app, id) = fixture();
    app.world_mut().resource_mut::<Controls>().pedal = 1.;
    advance(&mut app, 180);
    app.world_mut().insert_resource(Controls {
        steer: 0.5,
        pedal: 0.2,
    });
    advance(&mut app, 500);
    let mut speed = app.world().get::<LinearVelocity>(id).unwrap().0;
    let initial = speed.length();
    let mut lateral = 0.;
    for _ in 0..250 {
        app.update();
        let next = app.world().get::<LinearVelocity>(id).unwrap().0;
        lateral += (next - speed)
            .dot(speed.cross(Vec3::Y).normalize_or_zero())
            .abs();
        speed = next;
    }
    // Integrating perpendicular acceleration for one second excludes
    // longitudinal acceleration and changes in the body sideslip angle.
    let g = lateral / 9.81;
    assert!((speed.length() - initial).abs() < 0.2);
    assert!((0.75..1.05).contains(&g), "lateral acceleration {g} g");
}

#[test]
fn accelerating_turn_preserves_yaw_direction() {
    for steer in [0.1, 0.25, 0.5] {
        let (mut app, id) = fixture();
        app.world_mut()
            .insert_resource(Controls { pedal: 1., steer });
        for _ in 0..750 {
            app.update();
            let b = app.world().entity(id);
            let v = b.get::<Rotation>().unwrap().0.inverse() * b.get::<LinearVelocity>().unwrap().0;
            if v.length() > 1. {
                let slip = v.x.atan2(-v.z).to_degrees();
                assert!(slip.abs() < 20., "steering {steer}, sideslip {slip}");
                assert!(b.get::<AngularVelocity>().unwrap().y > 0.);
            }
        }
    }
}

#[test]
fn rolling_circle_to_full_power() {
    for sign in [-1., 1.] {
        let (mut app, id) = fixture();
        // Establish a rolling circle at 3 m/s with direct steering and pedal commands.
        app.insert_resource(Controls {
            pedal: 0.4,
            steer: sign * 0.25,
        });
        advance(&mut app, 200);
        app.world_mut().resource_mut::<Controls>().pedal = 0.06;
        advance(&mut app, 500);
        let sample = |app: &App| {
            let b = app.world().entity(id);
            let v = b.get::<Rotation>().unwrap().0.inverse() * b.get::<LinearVelocity>().unwrap().0;
            (
                v.length(),
                sign * v.x.atan2(-v.z).to_degrees(),
                sign * b.get::<AngularVelocity>().unwrap().y,
            )
        };
        let (speed, angle, yaw) = sample(&app);
        assert!((2.8..3.2).contains(&speed) && angle.abs() < 2. && yaw > 0.5);
        app.insert_resource(Controls {
            pedal: 1.,
            steer: sign * 0.75,
        });
        for tick in 1..=750 {
            app.update();
            let (speed, angle, yaw) = sample(&app);
            assert!(
                yaw > 0. && angle.abs() < 60.,
                "tick {tick}, yaw {yaw}, sideslip {angle}"
            );
            if tick >= 250 {
                // A sustained slide with both axles pulling, without spinning in place.
                let [fl, fr, rl, rr] = app.world().get::<Car>(id).unwrap().wheels;
                assert!(
                    fl.longitudinal + fr.longitudinal > 5.
                        && rl.longitudinal + rr.longitudinal > 5.
                );
                assert!(
                    speed > 5. && angle > 20.,
                    "tick {tick}, speed {speed}, sideslip {angle}"
                );
            }
        }
    }
}

fn enter_trail_braking(steer: f32, brake: f32) -> (App, Entity) {
    let (mut app, id) = fixture();
    app.world_mut().resource_mut::<Controls>().pedal = 1.;
    advance(&mut app, 375);
    app.world_mut().insert_resource(Controls::default());
    advance(&mut app, 75);
    app.world_mut().resource_mut::<Controls>().steer = steer;
    advance(&mut app, 25);
    app.world_mut().resource_mut::<Controls>().pedal = -brake;
    (app, id)
}

#[test]
fn trail_braking_retains_cornering_force_without_spinning() {
    for steer in [-0.25, 0.25] {
        for brake in [0.6, 1.] {
            let (mut app, id) = enter_trail_braking(steer, brake);
            let mut previous = app.world().get::<LinearVelocity>(id).unwrap().0;
            let mut lateral = 0.;
            let mut peak = 0_f32;
            for tick in 1..=250 {
                app.update();
                let body = app.world().entity(id);
                let v = body.get::<LinearVelocity>().unwrap().0;
                let local = body.get::<Rotation>().unwrap().0.inverse() * v;
                peak = peak.max(local.x.atan2(-local.z).to_degrees().abs());
                if tick <= 150 {
                    lateral +=
                        (v - previous).dot(Vec3::Y.cross(previous.normalize())) * steer.signum();
                }
                previous = v;
            }
            // Require both slowing and turning. Simply sliding straight
            // through the turn would also give a small sideslip angle.
            let g = lateral / (0.6 * 9.81);
            let speed = previous.length();
            assert!(
                peak < 20. && g > 0.35 && speed < 5.5,
                "steer {steer}, brake {brake}, peak {peak}°, lateral {g} g, exit {speed} m/s"
            );
        }
    }
}

#[test]
fn full_brake_distances() {
    let (mut app, id) = fixture();
    let scaled = 150. / 3.6 / 10_f32.sqrt();
    for (style, speed, expected_entry, expected_stop) in [
        (BodyStyle::Shell, scaled, 9.41, 11.87),
        (BodyStyle::Shell, 18., 18.66, 21.13),
        (BodyStyle::Shell, 20., 23.12, 25.58),
        (BodyStyle::Deck, scaled, 9.33, 11.80),
        (BodyStyle::Deck, 18., 18.44, 20.89),
        (BodyStyle::Deck, 20., 22.78, 25.24),
    ] {
        app.world_mut().resource_mut::<Aerodynamics>().style = style;
        let mut body = app.world_mut().entity_mut(id);
        body.insert((
            Car::default(),
            Position(START),
            Rotation::default(),
            Transform::from_translation(START),
            AngularVelocity::default(),
            LinearVelocity(Vec3::NEG_Z * speed),
        ));
        body.get_mut::<Car>().unwrap().motor.speed = speed;
        app.world_mut().resource_mut::<Controls>().pedal = -1.;
        let mut entry = None;
        let mut stop = None;
        for _ in 0..1000 {
            app.update();
            let car = app.world().entity(id);
            let v = car.get::<LinearVelocity>().unwrap().length();
            let distance = -car.get::<Position>().unwrap().z;
            if v <= 6. {
                entry.get_or_insert(distance);
            }
            if v <= 0.05 {
                stop = Some(distance);
                break;
            }
        }
        let entry = entry.expect("did not reach corner speed");
        let stop = stop.expect("did not stop in four seconds");
        assert!((entry - expected_entry).abs() < 0.15);
        assert!((stop - expected_stop).abs() < 0.15);
    }
}
