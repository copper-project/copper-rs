use super::*;
use crate::drivetrain::CenterDiff;
use bevy::mesh::MeshPlugin;
use bevy::time::TimeUpdateStrategy;
use std::time::Duration;
#[test]
fn fast_forward_runs_more_fixed_ticks_at_the_same_step_size() {
    let (mut app, _) = fixture();
    app.init_resource::<ButtonInput<KeyCode>>()
        .init_resource::<ButtonInput<MouseButton>>()
        .init_resource::<Touches>()
        .add_systems(PreUpdate, crate::toolbar::buttons);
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
fn fast_forward_button_releases_without_cancelling_the_keyboard() {
    let (mut app, _) = fixture();
    app.init_resource::<ButtonInput<KeyCode>>()
        .init_resource::<ButtonInput<MouseButton>>()
        .init_resource::<Touches>()
        .add_systems(PreUpdate, crate::toolbar::buttons);
    app.world_mut().spawn((
        crate::toolbar::Shortcut(KeyCode::KeyF),
        bevy::ui::RelativeCursorPosition {
            cursor_over: true,
            ..default()
        },
        BackgroundColor::default(),
    ));
    for (mouse, key, speed) in [
        (true, false, 8.),
        (false, false, 1.),
        (true, true, 8.),
        (false, true, 8.),
        (false, false, 1.),
    ] {
        let mut buttons = ButtonInput::default();
        if mouse {
            buttons.press(MouseButton::Left);
        }
        let mut keys = ButtonInput::default();
        if key {
            keys.press(KeyCode::KeyF);
        }
        app.insert_resource(buttons).insert_resource(keys);
        app.update();
        assert_eq!(
            app.world().resource::<Time<Virtual>>().relative_speed(),
            speed
        );
    }
}

#[test]
fn straight_crest_jump_lands_and_recovers() {
    let (mut app, id) = build_fixture(Some(track::spawn_fixture));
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
fn full_power_circles_settle_in_both_directions() {
    for (key, sign) in [(KeyCode::Comma, 1.), (KeyCode::Period, -1.)] {
        let (mut app, id) = build_fixture(Some(track::spawn_fixture));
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

// Rolling start with matched tread speed and no residual drive current.
// These distances describe the provisional 64 A / 550 W setup only.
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
