//! Exercise the same suspension, wheel and rigid body systems without a GPU.
use super::*;
use bevy::mesh::MeshPlugin;
use bevy::time::TimeUpdateStrategy;
use std::time::Duration;

fn fixture() -> (App, Entity) {
    fixture_on(false)
}

fn fixture_on(circuit: bool) -> (App, Entity) {
    build_fixture(circuit.then_some(track::spawn_fixture as RoadSetup))
}

type RoadSetup = fn(Commands, ResMut<Assets<Mesh>>, ResMut<Assets<StandardMaterial>>);

fn build_fixture(road: Option<RoadSetup>) -> (App, Entity) {
    let (mut app, id) = spawn_fixture(road);
    advance(&mut app, 250);
    (app, id)
}

fn spawn_fixture<M>(road: Option<impl IntoSystem<(), (), M>>) -> (App, Entity) {
    let mut app = App::new();
    app.add_plugins((
        MinimalPlugins,
        TransformPlugin,
        AssetPlugin::default(),
        MeshPlugin,
        simulation,
    ))
    .insert_resource(TimeUpdateStrategy::ManualDuration(Duration::from_secs_f64(
        1. / HZ,
    )));
    let flat_ground = road.is_none();
    if let Some(setup) = road {
        app.init_asset::<StandardMaterial>()
            .add_systems(Startup, setup);
    }
    app.finish();
    app.cleanup();
    if flat_ground {
        app.world_mut().spawn((
            RigidBody::Static,
            Collider::cuboid(200., 1., 200.),
            Transform::from_xyz(0., -0.5, 0.),
        ));
    }
    let id = app.world_mut().spawn(chassis()).id();
    (app, id)
}

fn advance(app: &mut App, ticks: usize) {
    for _ in 0..ticks {
        app.update();
    }
}

#[test]
fn fast_forward_runs_more_fixed_ticks_at_the_same_step_size() {
    let (mut app, _) = fixture();
    app.init_resource::<ButtonInput<KeyCode>>()
        .add_systems(PreUpdate, fast_forward);
    let step = Duration::from_secs_f64(1. / HZ);
    for multiplier in [1, 8, 8, 1] {
        let mut keys = app.world_mut().resource_mut::<ButtonInput<KeyCode>>();
        if multiplier == 8 {
            keys.press(KeyCode::KeyF);
        } else {
            keys.release(KeyCode::KeyF);
        }
        app.update();
        // Bevy advances virtual time before PreUpdate reads this frame's keys.
        app.world_mut()
            .resource_mut::<ButtonInput<KeyCode>>()
            .clear();
        let before = app.world().resource::<Time<Fixed>>().elapsed();
        app.update();
        let fixed = app.world().resource::<Time<Fixed>>();
        assert_eq!(fixed.delta(), step);
        assert_eq!(fixed.elapsed() - before, step * multiplier);
        assert_eq!(app.world().resource::<Time<Real>>().delta(), step);
    }
}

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
fn straight_crest_jump_lands_and_recovers() {
    let (mut app, id) = fixture_on(true);
    let mut keys = ButtonInput::default();
    keys.press(KeyCode::KeyA);
    app.insert_resource(keys)
        .add_systems(FixedUpdate, manual_input.before(drive));
    let mut previous_speed = 0.;
    let mut airborne = false;
    let mut checked_crest = false;
    for _ in 0..1100 {
        app.update();
        let body = app.world().entity(id);
        let p = body.get::<Position>().unwrap().0;
        let wheels = &body.get::<Car>().unwrap().wheels;
        let speed = -body.get::<LinearVelocity>().unwrap().z;
        if !checked_crest {
            assert!(p.x.abs() < 0.01 && p.y > 0.04, "approach {p}");
            if p.z < -18.6 {
                let load: f32 = wheels.iter().map(|w| w.load).sum();
                assert!(load < 32., "{load} N at {p}");
                checked_crest = true;
            }
        } else {
            airborne |= wheels.iter().all(|w| w.load == 0.);
            // A snag on a mesh edge used to cost over 10 m/s in one tick.
            assert!(
                previous_speed - speed < 1.,
                "{previous_speed} to {speed} m/s at {p}"
            );
            let up = body.get::<Rotation>().unwrap().0 * Vec3::Y;
            assert!(up.y > 0.7, "chassis tipped at {p}");
            if p.z < -34. {
                assert!(airborne && wheels.iter().all(|w| w.load > 0.));
                assert!(up.y > 0.98 && speed > 12. && p.x.abs() < 1., "landing {p}");
                return;
            }
        }
        previous_speed = speed;
    }
    panic!("car did not clear the descent");
}

#[test]
fn descent_length_drop_and_seam() {
    let road = track::circuit();
    let descent = &road[240..=380];
    let distance: f32 = descent
        .windows(2)
        .map(|pair| pair[0].center.distance(pair[1].center))
        .sum();
    assert!((distance - 13.72).abs() < 0.001);
    assert!((road[380].center.y + 1.8).abs() < 0.001);
    let seam = road[0].center - road.last().unwrap().center;
    assert!(seam.length() < 0.1 && seam.normalize().dot(Vec3::NEG_Z) > 0.999);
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
fn keyboard_modulates_power_and_steering() {
    let (mut app, id) = fixture();
    let mut keys = ButtonInput::default();
    keys.press(KeyCode::KeyA);
    keys.press(KeyCode::Comma);
    app.insert_resource(keys)
        .add_systems(FixedUpdate, manual_input.before(drive));
    advance(&mut app, 25);
    let input = app.world().resource::<Controls>();
    assert!((input.steer - 1. / 6.).abs() < 0.001 && input.pedal == input.steer);
    let angle = app.world().get::<Car>(id).unwrap().steering.to_degrees();
    assert!((2.5..4.).contains(&angle));

    let mut keys = app.world_mut().resource_mut::<ButtonInput<KeyCode>>();
    keys.release(KeyCode::Comma);
    keys.release(KeyCode::KeyA);
    advance(&mut app, 25);
    let input = app.world().resource::<Controls>();
    assert!((input.steer - 1. / 15.).abs() < 0.001 && input.pedal == input.steer);

    let mut keys = app.world_mut().resource_mut::<ButtonInput<KeyCode>>();
    keys.press(KeyCode::Period);
    keys.press(KeyCode::KeyZ);
    advance(&mut app, 160);
    let input = app.world().resource::<Controls>();
    assert_eq!((input.steer, input.pedal), (-1., -1.));

    // Countersteer and accelerate while the original keys are still down.
    let mut keys = app.world_mut().resource_mut::<ButtonInput<KeyCode>>();
    keys.clear();
    keys.press(KeyCode::Comma);
    keys.press(KeyCode::KeyA);
    app.update();
    app.world_mut()
        .resource_mut::<ButtonInput<KeyCode>>()
        .clear();
    advance(&mut app, 24);
    let input = app.world().resource::<Controls>();
    assert!(input.pedal > 0. && input.pedal < 0.1 && input.steer == input.pedal);
}

#[test]
fn pulses_hold_partial_input_and_cross_neutral_quickly() {
    for sign in [-1., 1.] {
        let mut pedal = 0.;
        for _ in 0..100 {
            pedal = ramp_axis(pedal, sign, 0.004);
        }
        let start = pedal;
        // 60 ms held and 100 ms released should maintain a partial request.
        for _ in 0..10 {
            for _ in 0..15 {
                pedal = ramp_axis(pedal, sign, 0.004);
            }
            for _ in 0..25 {
                pedal = ramp_axis(pedal, 0., 0.004);
            }
        }
        assert!((pedal - start).abs() < 0.001);
        for _ in 0..100 {
            pedal = ramp_axis(pedal, sign, 0.004);
        }
        assert_eq!(pedal, sign);
        for _ in 0..20 {
            pedal = ramp_axis(pedal, -sign, 0.004);
        }
        assert!(pedal.abs() < 0.001);
        for _ in 0..50 {
            pedal = ramp_axis(pedal, -sign, 0.004);
        }
        assert!((pedal + sign / 3.).abs() < 0.001);
        for _ in 0..100 {
            pedal = ramp_axis(pedal, 0., 0.004);
        }
        assert_eq!(pedal, 0.);
    }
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
fn full_power_circles_settle_in_both_directions() {
    for (key, sign) in [(KeyCode::Comma, 1.), (KeyCode::Period, -1.)] {
        let (mut app, id) = fixture_on(true);
        let start = START + track::PAD;
        app.world_mut().spawn((
            bevy::window::PrimaryWindow,
            Window {
                focused: true,
                ..default()
            },
        ));
        let mut keys = ButtonInput::default();
        keys.press(KeyCode::KeyP);
        app.insert_resource(keys)
            .add_systems(PreUpdate, reset)
            .add_systems(FixedUpdate, manual_input.before(drive));
        app.update();
        assert!(app.world().get::<Position>(id).unwrap().0.distance(start) < 0.001);
        let mut keys = app.world_mut().resource_mut::<ButtonInput<KeyCode>>();
        keys.clear();
        keys.release(KeyCode::KeyP);
        keys.press(KeyCode::KeyA);
        keys.press(key);
        advance(&mut app, 1000);
        let mut min = f32::MAX;
        let mut max = f32::MIN;
        let mut center = Vec3::ZERO;
        for tick in 0..500 {
            app.update();
            let b = app.world().entity(id);
            let yaw = b.get::<AngularVelocity>().unwrap().y * sign;
            let pos = b.get::<Position>().unwrap().0;
            let v = b.get::<LinearVelocity>().unwrap().0;
            // For a settled circle the instantaneous center stays in place.
            let pivot = pos + Vec3::Y.cross(v) / (sign * yaw);
            if tick == 0 {
                center = pivot;
            }
            min = min.min(yaw);
            max = max.max(yaw);
            assert!(
                yaw > 0. && pos.distance(start) < 8. && pivot.distance(center) < 0.6,
                "{tick} {pivot} {center} {yaw}"
            );
        }
        assert!(max - min < 0.5 && min > 2. && max < 12.);
    }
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
fn gamepad_steering_uses_expo_and_releases_immediately() {
    let (mut app, _) = fixture();
    app.init_resource::<ButtonInput<KeyCode>>()
        .add_systems(FixedUpdate, manual_input.before(drive));
    let mut pad = Gamepad::default();
    pad.analog_mut().set(GamepadAxis::LeftStickX, -0.535);
    pad.analog_mut().set(GamepadAxis::RightStickY, 1.);
    let id = app.world_mut().spawn(pad).id();
    app.update();
    let input = app.world().resource::<Controls>();
    // Half of the usable stick range requests 20% steering.
    assert!((input.steer - 0.2).abs() < 1e-6);
    assert_eq!(input.pedal, 1.);
    for sign in [-1., 1.] {
        let mut pad = app.world_mut().get_mut::<Gamepad>(id).unwrap();
        pad.analog_mut().set(GamepadAxis::LeftStickX, sign * 0.3025);
        pad.analog_mut().set(GamepadAxis::RightStickY, 0.535);
        app.update();
        let input = app.world().resource::<Controls>();
        assert!((input.steer + sign * 0.0625).abs() < 1e-6);
        assert!((input.pedal - 0.5).abs() < 1e-6);
    }
    {
        let mut pad = app.world_mut().get_mut::<Gamepad>(id).unwrap();
        pad.analog_mut().set(GamepadAxis::LeftStickX, 1.);
        pad.analog_mut().set(GamepadAxis::RightStickY, -0.535);
    }
    app.update();
    let input = app.world().resource::<Controls>();
    assert_eq!(input.steer, -1.);
    assert!((input.pedal + 0.5).abs() < 1e-6);
    {
        let mut pad = app.world_mut().get_mut::<Gamepad>(id).unwrap();
        pad.analog_mut().set(GamepadAxis::LeftStickX, 0.04);
        pad.analog_mut().set(GamepadAxis::RightStickY, -0.05);
    }
    app.update();
    let input = app.world().resource::<Controls>();
    assert_eq!((input.steer, input.pedal), (0., 0.));
    app.world_mut()
        .get_mut::<Gamepad>(id)
        .unwrap()
        .analog_mut()
        .set(GamepadAxis::RightStickY, 1.);
    app.update();
    assert_eq!(app.world().resource::<Controls>().pedal, 1.);
    app.world_mut().despawn(id);
    app.update();
    assert_eq!(app.world().resource::<Controls>().pedal, 0.);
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

#[test]
fn restart_keeps_grip_until_new_seed_requested() {
    let (mut app, id) = fixture();
    app.world_mut().spawn((
        bevy::window::PrimaryWindow,
        Window {
            focused: true,
            ..default()
        },
    ));
    app.insert_resource(grip::Grip(Some(42)))
        .add_systems(PreUpdate, reset);
    for (key, seed) in [
        (KeyCode::KeyR, 42),
        (KeyCode::KeyG, 43),
        (KeyCode::KeyR, 43),
    ] {
        app.world_mut().get_mut::<Position>(id).unwrap().0.x = 10.;
        let mut keys = ButtonInput::default();
        keys.press(key);
        app.insert_resource(keys);
        app.update();
        assert_eq!(app.world().resource::<grip::Grip>().0, Some(seed));
        let expected_x = if key == KeyCode::KeyG { 10. } else { 0. };
        assert!((app.world().get::<Position>(id).unwrap().0.x - expected_x).abs() < 0.01);
    }
}

#[test]
fn center_diff_selection_survives_reset() {
    let (mut app, id) = fixture();
    app.world_mut().spawn((
        bevy::window::PrimaryWindow,
        Window {
            focused: true,
            ..default()
        },
    ));
    app.init_resource::<ButtonInput<KeyCode>>()
        .add_systems(PreUpdate, reset);
    for (key, expected) in [
        (KeyCode::KeyD, CenterDiff::Stiff),
        (KeyCode::KeyR, CenterDiff::Stiff),
        (KeyCode::KeyD, CenterDiff::Soft),
    ] {
        let mut keys = ButtonInput::default();
        keys.press(key);
        app.insert_resource(keys);
        app.update();
        assert_eq!(app.world().get::<Car>(id).unwrap().motor.setting, expected);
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
fn laguna_road_matches_suspension_rays() {
    let mut app = App::new();
    app.add_plugins((
        MinimalPlugins,
        TransformPlugin,
        AssetPlugin::default(),
        MeshPlugin,
        simulation,
    ))
    .init_asset::<StandardMaterial>()
    .insert_resource(TimeUpdateStrategy::ManualDuration(Duration::from_secs_f64(
        1. / HZ,
    )))
    .add_systems(Startup, track::spawn);
    app.finish();
    app.cleanup();
    advance(&mut app, 4);
    let mut query = bevy::ecs::system::SystemState::<SpatialQuery>::new(app.world_mut());
    let spatial = query.get(app.world()).unwrap();
    let filter = SpatialQueryFilter::from_mask(LayerMask::DEFAULT);
    let world = app.world();
    for (i, s) in laguna::course().road.iter().enumerate() {
        for lateral in [-0.98, 0., 0.98] {
            let hit = spatial
                .cast_ray(s.point(lateral) + Vec3::Y, Dir3::NEG_Y, 1.1, true, &filter)
                .unwrap();
            assert!(
                (hit.distance - 1.).abs() < 0.001
                    && hit.normal.y > if lateral == 0. { 0.97 } else { 0.9 }
                    && world.get::<Grass>(hit.entity).is_none(),
                "section {i} offset {lateral} {hit:?}"
            );
        }
    }
}

#[test]
fn gymkhana_has_solid_box_gates_and_wider_turnaround_rails() {
    let (mut app, _) = spawn_fixture(Some(track::spawn));
    app.insert_resource(track::Track::Gymkhana);
    advance(&mut app, 4);
    let mut query = bevy::ecs::system::SystemState::<SpatialQuery>::new(app.world_mut());
    let spatial = query.get(app.world()).unwrap();
    let origin = gymkhana::ORIGIN;
    let floor = SpatialQueryFilter::from_mask(LayerMask::DEFAULT);
    for (x, z, expected) in [(-3., -14., 1.), (5.8, -9., 0.85), (7., -9., 1.)] {
        let hit = spatial
            .cast_ray(origin + Vec3::new(x, 1., z), Dir3::NEG_Y, 1.1, true, &floor)
            .unwrap();
        assert!((hit.distance - expected).abs() < 0.001, "{hit:?}");
    }
    let obstacles = SpatialQueryFilter::from_mask(0b10);
    let hit = spatial
        .cast_ray(
            origin + Vec3::new(1.12, START.y + crate::lidar::LASER_OFFSET.y, -8.7),
            Dir3::X,
            2.,
            true,
            &obstacles,
        )
        .unwrap();
    assert!((hit.distance - 0.6925).abs() < 0.005, "{hit:?}");
    let exit = gymkhana::CARTON_EXIT;
    let entry_ray = |x, y| {
        spatial.cast_ray(
            origin + Vec3::new(exit.x + x, y, exit.y - 1.12),
            Dir3::Z,
            1.23,
            true,
            &obstacles,
        )
    };
    assert!(
        entry_ray(0., 0.2).is_none(),
        "the truck must fit through the carton"
    );
    for hit in [entry_ray(-0.40, 0.2), entry_ray(0.40, 0.2)] {
        let hit = hit.unwrap();
        assert!((0.98..1.12).contains(&hit.distance), "{hit:?}");
    }
    assert!((entry_ray(0., 0.4).unwrap().distance - 1.111).abs() < 0.005);
    for (direction, expected) in [(Dir3::NEG_Z, 1.45), (Dir3::Z, 1.20)] {
        let hit = spatial
            .cast_ray(
                origin + gymkhana::CAN + Vec3::new(0., 0.21, -1.27),
                direction,
                3.,
                true,
                &obstacles,
            )
            .unwrap();
        assert!((hit.distance - expected).abs() < 0.015, "{hit:?}");
    }
}

#[test]
#[cfg(not(feature = "pursuit"))]
fn gymkhana_survey_and_race_clear_the_props() {
    let (mut app, id) = spawn_fixture(Some(track::spawn));
    app.insert_resource(track::Track::Gymkhana);
    app.init_resource::<ButtonInput<KeyCode>>()
        .add_systems(PreUpdate, reset);
    app.world_mut().spawn((
        bevy::window::PrimaryWindow,
        Window {
            focused: true,
            ..default()
        },
    ));
    app.world_mut()
        .entity_mut(id)
        .insert(Transform::from_translation(track::Track::Gymkhana.start()));
    driving(&mut app);
    let mut previous_z = 0.;
    let mut laps = 0;
    let mut lap_start = None;
    let mut last_distance = 0.;
    let mut stationary = 0;
    let mut entry_speeds = Vec::new();
    let mut exit_speeds = Vec::new();
    let mut exit_slip = 0_f32;
    for tick in 0..42_000 {
        app.update();
        let world = app.world();
        let p = world.get::<Position>(id).unwrap().0 - gymkhana::ORIGIN;
        let pilot = world.non_send::<navigation::Pilot>();
        for pair in world.resource::<ContactGraph>().contact_pairs_with(id) {
            let other = if pair.collider1 == id {
                pair.collider2
            } else {
                pair.collider1
            };
            assert!(
                !pair.is_touching()
                    || (world.get::<Position>(other).is_none_or(|p| p.0.y < 0.02)
                        && world.get::<Mesh3d>(other).is_none()),
                "hit a prop or rail on lap {} at tick {tick}: car {p:?}, speed {:.2}, obstacle {:?}",
                laps + 1,
                world.get::<LinearVelocity>(id).unwrap().0.length(),
                world.get::<Position>(other).map(|p| p.0 - gymkhana::ORIGIN),
            );
        }
        if let Some(sensors) = &pilot.sensors
            && sensors.has_track()
        {
            let mission = sensors.mission();
            let start = *lap_start.get_or_insert(tick);
            let speed = world.get::<LinearVelocity>(id).unwrap().0.length();
            let exit = gymkhana::CARTON_EXIT;
            if (p.x - exit.x).abs() < 0.7 {
                if previous_z < exit.y - 0.95 && p.z >= exit.y - 0.95 {
                    entry_speeds.push(speed);
                }
                if previous_z < exit.y && p.z >= exit.y {
                    exit_speeds.push(speed);
                }
            }
            if (exit.x - 1.85..exit.x + 1.1).contains(&p.x)
                && (exit.y + 0.35..exit.y + 2.1).contains(&p.z)
                && speed > 2.
            {
                let q = world.get::<Rotation>(id).unwrap().0;
                let v = q.inverse() * world.get::<LinearVelocity>(id).unwrap().0;
                exit_slip = exit_slip.max(v.x.abs().atan2((-v.z).max(0.)).to_degrees());
            }
            stationary = if speed < 0.3 { stationary + 1 } else { 0 };
            assert!(
                !mission.stopped && stationary < 250 && tick - start < 5_500,
                "lap {} stalled at tick {tick}: car {p:?}, pose {:?}, velocity {:?}, drive {:?}, brake {}, matches {}",
                laps + 1,
                mission.position,
                mission.velocity,
                world.resource::<Controls>(),
                mission.stopped,
                mission.matches.len()
            );
            if mission.distance - last_distance > 35.
                && previous_z > 0.
                && p.z <= 0.
                && p.x.abs() < 1.
            {
                last_distance = mission.distance;
                lap_start = Some(tick);
                laps += 1;
                if laps == 8 {
                    eprintln!(
                        "Carton entry {entry_speeds:.2?} m/s, exit {exit_speeds:.2?} m/s, peak exit slip {exit_slip:.1}°"
                    );
                    assert!(
                        mission
                            .road
                            .iter()
                            .any(|s| (s.limits[0] - s.limits[1]).abs() > 0.20)
                    );
                    assert!(mission.road.iter().any(|s| {
                        s.center.xz().distance(gymkhana::CARTON_EXIT) < 0.5
                            && s.limits.iter().sum::<f32>() < 0.80
                    }));
                    return;
                }
            }
        }
        previous_z = p.z;
    }
    let world = app.world();
    let sensors = world
        .non_send::<navigation::Pilot>()
        .sensors
        .as_ref()
        .unwrap();
    let pose = world.get::<Position>(id).unwrap().0 - gymkhana::ORIGIN;
    let mission = sensors.mission();
    panic!(
        "completed {laps} of eight laps: {} at {pose:?}, estimated {:?}, distance {} m",
        sensors.status(),
        mission.position,
        mission.distance
    );
}

// Rolling start with matched tread speed and no residual drive current.
// These distances describe the provisional 64 A / 550 W setup only.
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
        let gym_entry = (speed * speed - 36.) / (2. * 9.51);
        println!(
            "{style:?} {speed:.2} to 6 m/s in {entry:.2} m (Gym {gym_entry:.2} m), stop in {stop:.2} m"
        );
        assert!((entry - expected_entry).abs() < 0.15);
        assert!((stop - expected_stop).abs() < 0.15);
    }
}

#[test]
fn shell_load_reaches_both_axles_and_follows_body_selection() {
    let (mut app, id) = fixture();
    app.init_resource::<ButtonInput<KeyCode>>()
        .add_systems(PreUpdate, model::select_body);
    app.world_mut().get_mut::<Car>(id).unwrap().motor.speed = 18.;
    let mut loads = Vec::new();
    for style in [BodyStyle::Shell, BodyStyle::Deck, BodyStyle::Bare] {
        if style != BodyStyle::Shell {
            app.world_mut()
                .resource_mut::<ButtonInput<KeyCode>>()
                .press(KeyCode::KeyV);
        }
        // Hold speed at the center of mass and let the suspension settle.
        for _ in 0..200 {
            app.world_mut().get_mut::<LinearVelocity>(id).unwrap().z = -18.;
            app.update();
            app.world_mut()
                .resource_mut::<ButtonInput<KeyCode>>()
                .reset_all();
        }
        assert_eq!(app.world().resource::<Aerodynamics>().style, style);
        let car = app.world().get::<Car>(id).unwrap();
        let [fl, fr, rl, rr] = car.wheels;
        loads.push(Vec2::new(fl.load + fr.load, rl.load + rr.load));
        if style == BodyStyle::Shell {
            assert!((car.downforce - 1.388).abs() < 0.01);
        } else {
            assert_eq!(car.downforce, 0.);
        }
    }
    let delta = loads[0] - loads[1];
    assert!(delta.abs_diff_eq(Vec2::new(0.63, 0.76), 0.03), "{delta:?}");
    assert!(loads[1].abs_diff_eq(loads[2], 0.01));
}

mod skidpad;

#[test]
fn automatic_start_and_manual_takeover() {
    let (mut app, id) = spawn_fixture(Some(track::spawn));
    app.world_mut().spawn((
        bevy::window::PrimaryWindow,
        Window {
            focused: true,
            ..default()
        },
    ));
    app.init_resource::<ButtonInput<KeyCode>>()
        .add_systems(PreUpdate, reset);
    driving(&mut app);
    advance(&mut app, 250);
    assert!(app.world().get::<LinearVelocity>(id).unwrap().length() < 0.1);
    advance(&mut app, 375);
    assert!(app.world().get::<LinearVelocity>(id).unwrap().length() > 2.);
    let distance = app
        .world()
        .non_send::<navigation::Pilot>()
        .sensors
        .as_ref()
        .unwrap()
        .mission()
        .distance;
    app.world_mut()
        .resource_mut::<ButtonInput<KeyCode>>()
        .press(KeyCode::KeyG);
    app.update();
    let pilot = app.world().non_send::<navigation::Pilot>();
    assert!(pilot.sensors.as_ref().unwrap().mission().distance > distance);
    assert!(app.world().get::<LinearVelocity>(id).unwrap().length() > 2.);
    for automatic in [false, true] {
        let mut keys = ButtonInput::default();
        keys.press(KeyCode::Tab);
        app.insert_resource(keys);
        app.update();
        assert_eq!(
            app.world()
                .get_non_send::<crate::navigation::Pilot>()
                .is_some(),
            automatic
        );
        assert_eq!(app.world().resource::<Controls>().pedal, 0.);
    }
}

#[test]
fn embedded_skidpad_matches_plant_and_calibration() {
    let responses = SkidpadResponses::embedded();
    let record: serde_json::Value = serde_json::from_str(responses.calibration).unwrap();
    let digest = blake3::hash(include_bytes!("../assets/skidpad.lut"));
    assert_eq!(record["blake3"], digest.to_hex().as_str());
    for (name, bytes) in [
        ("gain.lut", include_bytes!("../assets/gain.lut").as_slice()),
        (
            "traction.lut",
            include_bytes!("../assets/traction.lut").as_slice(),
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
    let mut predicted = [0.; 13];
    assert!(
        responses
            .table
            .sample(&[7., 0., 0., 0.5, 1.], &mut predicted)
    );
    assert!((predicted[3] + local.z).abs() < 0.001);
    assert!((predicted[4] + local.x).abs() < 0.001);
    assert!((predicted[5] - car.get::<AngularVelocity>().unwrap().y).abs() < 0.001);
    assert!(predicted[5] > 0.);
    assert!(
        !responses
            .table
            .sample(&[17., 0., 0., 0., 0.], &mut predicted)
    );
}

#[test]
fn test_launch_options() {
    let defaults = Options::parse_from(["cu-racing"]);

    assert_eq!(defaults.grip_seed.0, None);
    let replay = Options::parse_from(["cu-racing", "--grip-seed", "42"]);
    assert_eq!(replay.grip_seed.0, Some(42));
    assert!(Options::try_parse_from(["cu-racing", "--controller", "map"]).is_err());
    assert!(Options::try_parse_from(["cu-racing", "--grip-seed", "-1"]).is_err());
}

#[test]
fn lidar_grid() {
    let (mut app, _) = spawn_fixture(Some(track::spawn));
    app.insert_non_send(crate::navigation::Pilot::default())
        .add_systems(
            FixedUpdate,
            crate::navigation::automatic_input.before(drive),
        );
    #[cfg(feature = "twin")]
    {
        let rx = crate::twin::Receiver::bind("127.0.0.1:0".parse().unwrap());
        app.insert_resource(rx.destination()).insert_non_send(rx);
    }
    advance(&mut app, 251);
    let mut scans = 0;
    for _ in 0..250 {
        app.update();
        #[cfg(feature = "twin")]
        {
            app.world_mut()
                .non_send_mut::<crate::twin::Receiver>()
                .update();
            let pilot = app.world().non_send::<crate::navigation::Pilot>();
            let rx = app.world().non_send::<crate::twin::Receiver>();
            assert_eq!(rx.command, Some(pilot.issued()));
        }
        if let Some(scan) = &app
            .world()
            .non_send::<crate::navigation::Pilot>()
            .sensors
            .as_ref()
            .unwrap()
            .scan
        {
            if scans == 0 {
                for i in [180, 900] {
                    assert!(
                        (1170..1230).contains(&scan.ranges_mm[i]),
                        "{i} {}",
                        scan.ranges_mm[i]
                    );
                }
            }
            assert_eq!(scan.ranges_mm.len(), 1081);
            scans += 1;
        }
    }
    assert_eq!(scans, 40);
}

#[test]
#[ignore = "one survey lap and a race lap"]
fn survey_race() {
    let (mut app, id) = spawn_fixture(Some(track::spawn));
    driving(&mut app);
    app.world_mut().spawn((
        bevy::window::PrimaryWindow,
        Window {
            focused: true,
            ..default()
        },
    ));
    app.init_resource::<ButtonInput<KeyCode>>()
        .add_systems(PreUpdate, reset);
    #[cfg(feature = "twin")]
    {
        let rx = crate::twin::Receiver::bind("127.0.0.1:0".parse().unwrap());
        app.insert_resource(rx.destination()).insert_non_send(rx);
    }
    let mut last_z = 0.;
    let mut surveyed = false;
    let mut finished = false;
    let mut takeover = None;
    let mut active_line = None;
    let mut refinements = 0;
    #[cfg(feature = "twin")]
    let mut race_start_tick = None;
    for i in 0..59000 {
        // Coast briefly after the survey, then resume from the moving car.
        let mut keys = ButtonInput::default();
        if let Some(start) = takeover
            && (i == start || i == start + 25)
        {
            keys.press(KeyCode::Tab);
        }
        app.insert_resource(keys);
        app.update();
        #[cfg(feature = "twin")]
        app.world_mut()
            .non_send_mut::<crate::twin::Receiver>()
            .update();
        let pilot = app.world().non_send::<crate::navigation::Pilot>();
        let Some(sensors) = &pilot.sensors else {
            assert!(!surveyed, "lost the completed survey");
            continue;
        };
        let m = sensors.mission();
        if !m.racing_line.is_empty() {
            let line = m.racing_line.as_ptr();
            if active_line
                .replace(line)
                .is_some_and(|previous| previous != line)
            {
                refinements += 1;
                eprintln!("Refinement {refinements} adopted at {:.2} m", m.distance);
            }
        }
        if let Some(start) = takeover {
            assert!(!m.road.is_empty());
            assert_eq!(pilot.manual, (start..start + 25).contains(&i));
            if pilot.manual {
                assert_eq!(*app.world().resource::<Controls>(), Controls::default());
            }
        }
        #[cfg(feature = "twin")]
        {
            let rx = app.world().non_send::<crate::twin::Receiver>();
            let caught_up = if m.road.is_empty() {
                true
            } else {
                let start = *race_start_tick.get_or_insert(i);
                let sent = (i - start + 1) as u64;
                let received = rx.race_lists();
                assert!(
                    (received..=received + 4).contains(&sent),
                    "Twin fell behind at tick {i}"
                );
                sent == received
            };
            if caught_up {
                assert_eq!(rx.command, Some(pilot.issued()));
                let twin = rx.mission().unwrap();
                assert_eq!(twin.position, m.position, "tick {i}");
                assert_eq!(twin.rotation, m.rotation, "tick {i}");
                assert_eq!(twin.velocity, m.velocity, "tick {i}");
                assert_eq!(twin.distance, m.distance, "tick {i}");
                assert_eq!(twin.road.len(), m.road.len());
                assert_eq!(twin.stopped, m.stopped);
                assert_eq!(twin.matches, m.matches);
                #[cfg(not(feature = "pursuit"))]
                assert_eq!(rx.prediction().is_some(), !m.road.is_empty() && !m.stopped);
                if i % 250 == 0 {
                    assert_eq!(twin.trace, m.trace);
                    assert_eq!(twin.racing_line, m.racing_line);
                    assert!(
                        twin.road
                            .iter()
                            .map(|s| s.center)
                            .eq(m.road.iter().map(|s| s.center))
                    );
                }
            }
        }
        let p = app.world().entity(id).get::<Position>().unwrap().0;
        if i % 1000 == 0 {
            eprintln!(
                "{i} {} {:.1} true {p:.2} estimated {:.2}",
                pilot.status(),
                m.distance,
                m.position
            );
        }
        assert!(
            !pilot.status().contains("Stopped"),
            "{i} {p} {} est {} matches {}",
            m.distance,
            m.position,
            m.matches.len()
        );
        if !surveyed && !m.road.is_empty() {
            #[cfg(feature = "twin")]
            app.world()
                .non_send::<crate::twin::Receiver>()
                .assert_transition();
            eprintln!("Survey closed after {:.2} s", (i - 250) as f32 * 0.004);
            assert!(i < 30000, "survey should beat a single 3 m/s lap");
            crate::mapping::racing_line::check(m.road, m.racing_line);
            surveyed = true;
            takeover = Some(i + 50);
        }
        if surveyed && m.distance > 300. && last_z > 0. && p.z <= 0. && p.x.abs() < 1. {
            finished = true;
        }
        // The replayed position can cross a few sensor ticks after the chassis.
        #[cfg(feature = "twin")]
        let finished = finished
            && app
                .world()
                .non_send::<crate::twin::Receiver>()
                .timing
                .last
                .is_some();
        if finished {
            assert!(refinements > 0, "race never adopted a refined line");
            return;
        }
        last_z = p.z;
    }
    panic!("did not complete race");
}

#[test]
#[cfg(not(feature = "pursuit"))]
#[ignore = "headless Laguna lap timing"]
fn laguna_lap_times() {
    let (mut app, id) = spawn_fixture(Some(track::spawn));
    app.init_resource::<ButtonInput<KeyCode>>();
    driving(&mut app);
    let course = crate::laguna::course();
    let approach = (25. / crate::laguna::STEP).round() as usize;
    let exit = (5. / crate::laguna::STEP).round() as usize;
    let gates = [course.turns[7] - approach, course.turns[8] + exit].map(|i| {
        let gate = course.road[i];
        (gate.center, Vec3::Y.cross(gate.right))
    });
    let mode = if std::env::var_os("COPPER_LAGUNA_FIXED_LINE").is_some() {
        "fixed optimized"
    } else {
        "anytime"
    };

    let mut rail_contacts = 0;
    let mut last_rail_contact = false;
    let mut race_start = None;
    let mut first_crossing = None;
    let mut first_lap = 0.;
    let mut previous = Vec3::ZERO;
    let mut corkscrew = [None; 2];
    let mut updates = 0;
    let mut active_line = None;
    for tick in 0..100_000 {
        app.update();
        let world = app.world();
        let p = world.get::<Position>(id).unwrap().0;
        let pilot = world.non_send::<navigation::Pilot>();
        if let Some(sensors) = &pilot.sensors
            && sensors.has_track()
        {
            let start = *race_start.get_or_insert(tick as f32);
            let mission = sensors.mission();
            let line = mission.racing_line.as_ptr();
            if active_line.replace(line).is_some_and(|last| last != line) {
                updates += 1;
            }
            let contact = world
                .resource::<ContactGraph>()
                .contact_pairs_with(id)
                .any(|pair| {
                    let other = if pair.collider1 == id {
                        pair.collider2
                    } else {
                        pair.collider1
                    };
                    pair.is_touching() && world.get::<Mesh3d>(other).is_some()
                });
            if contact && !last_rail_contact {
                rail_contacts += 1;
                eprintln!("Laguna rail contact tick {tick}, position {p:?}");
            }
            last_rail_contact = contact;
            assert!(!mission.stopped, "race stopped at {p:?}, tick {tick}");
            for ((center, forward), crossing) in gates.iter().zip(&mut corkscrew) {
                let before = (previous - center).dot(*forward);
                let after = (p - center).dot(*forward);
                if crossing.is_none()
                    && before < 0.
                    && after >= 0.
                    && p.distance_squared(*center) < 9.
                {
                    *crossing = Some(tick as f32 - 1. + before / (before - after));
                }
            }
            if previous.z > 0. && p.z <= 0. && p.x.abs() < 1. && mission.distance > 300. {
                let crossing = tick as f32 - 1. + previous.z / (previous.z - p.z);
                let hz = HZ as f32;
                let [Some(entry), Some(exit)] = corkscrew else {
                    panic!("missing a Corkscrew sector gate");
                };
                let sector = (exit - entry) / hz;
                if let Some((first, distance)) = first_crossing {
                    if mission.distance - distance > 300. {
                        let flying = (crossing - first) / hz;
                        let before_corkscrew = (entry - first) / hz;
                        let after_corkscrew = (crossing - exit) / hz;
                        eprintln!("Laguna flying lap {flying:.3} s");
                        eprintln!(
                            "Flying sectors: {before_corkscrew:.3} / {sector:.3} / {after_corkscrew:.3} s"
                        );
                        eprintln!("Laguna rail contacts across both race laps: {rail_contacts}");
                        eprintln!("Racing line mode: {mode}, {updates} updates");
                        let optimized = crate::mapping::racing_line::solve(mission.road);
                        let line_difference = mission
                            .racing_line
                            .iter()
                            .zip(&optimized.points)
                            .map(|(active, target)| active.distance(*target))
                            .fold(0., f32::max);
                        eprintln!(
                            "Maximum active line difference from full search: {line_difference:.3} m"
                        );
                        if let Ok(label) = std::env::var("COPPER_LAGUNA_RECORD") {
                            use std::io::Write as _;
                            assert!(!label.trim().is_empty() && !label.contains(['|', '\n', '\r']));
                            let mut history = std::fs::OpenOptions::new()
                                .append(true)
                                .open(concat!(
                                    env!("CARGO_MANIFEST_DIR"),
                                    "/docs/laguna-lap-times.md"
                                ))
                                .expect("open Laguna lap history");
                            writeln!(
                                history,
                                "| {label} | {mode} | {first_lap:.3} | {flying:.3} | {before_corkscrew:.3} / {sector:.3} / {after_corkscrew:.3} | {rail_contacts} | {updates} | {line_difference:.3} |"
                            )
                            .expect("append Laguna lap result");
                        }
                        return;
                    }
                } else {
                    first_crossing = Some((crossing, mission.distance));
                    first_lap = (crossing - start) / hz;
                    eprintln!("Laguna first race lap {first_lap:.3} s");
                    eprintln!(
                        "First race sectors: {:.3} / {sector:.3} / {:.3} s",
                        (entry - start) / hz,
                        (crossing - exit) / hz
                    );
                    corkscrew = [None; 2];
                }
            }
        }
        previous = p;
    }
    panic!("Laguna timed run did not complete two race laps");
}

#[test]
fn orbit_respects_view_distance_and_height() {
    let chase = Vec3::new(0., 0.86, 2.57);
    let mut orbit = Orbit::default();
    assert!(orbit.offset(chase).distance(chase) < 1e-5);
    assert!(orbit.offset(Vec3::Y * 9.).distance(Vec3::Y * 9.) < 1e-5);
    orbit.yaw = std::f32::consts::FRAC_PI_2;
    orbit.zoom = -1.;
    let side = orbit.offset(chase);
    assert!(side.x > 0. && side.z.abs() < 1e-5 && side.length() < chase.length());
    orbit.zoom = 2.;
    orbit.elevation = -1.5;
    let far = orbit.offset(chase);
    assert!(far.y > 0. && far.length() > chase.length());
}

#[test]
fn patches_follow_seed_and_only_affect_pavement() {
    let (mut app, id) = spawn_fixture(Some(track::spawn));
    app.init_asset::<Image>()
        .add_systems(PreUpdate, track::update_patches)
        .add_systems(Update, track::draw_patches)
        .insert_resource(grip::Grip(Some(0)));
    advance(&mut app, 100);
    let mut overlays = app
        .world_mut()
        .query_filtered::<Entity, With<track::WetAsphalt>>();
    let overlay = overlays.single(app.world()).unwrap();
    let mut surfaces = app.world_mut().query::<&mut grip::Patches>();
    let initial = surfaces.single(app.world()).unwrap().spots.clone();
    assert!(!initial.is_empty());
    app.insert_resource(grip::Grip(Some(1)));
    app.update();
    assert_ne!(overlay, overlays.single(app.world()).unwrap());
    assert_ne!(initial, surfaces.single(app.world()).unwrap().spots);

    let center = (app.world().get::<Position>(id).unwrap().0 + mount(0)).xz();
    surfaces.single_mut(app.world_mut()).unwrap().spots =
        vec![grip::Patch::new(center, Vec2::splat(0.1), 0., 0.12)];
    app.update();
    let wheels = app.world().get::<Car>(id).unwrap().wheels;
    assert_eq!(wheels.map(|wheel| wheel.grip_loss), [0.12, 0., 0., 0.]);
    app.insert_resource(grip::Grip(None));
    app.update();
    assert_eq!(overlays.iter(app.world()).count(), 0);
    assert!(surfaces.single(app.world()).unwrap().spots.is_empty());
}
