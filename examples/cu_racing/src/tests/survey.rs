use super::*;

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
        .distance();
    app.world_mut()
        .resource_mut::<ButtonInput<KeyCode>>()
        .press(KeyCode::KeyG);
    app.update();
    let pilot = app.world().non_send::<navigation::Pilot>();
    assert!(pilot.sensors.as_ref().unwrap().distance() > distance);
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
#[ignore = "one survey lap"]
fn complete_lap() {
    let (mut app, _) = spawn_fixture(Some(track::spawn));
    driving(&mut app);
    app.init_resource::<ButtonInput<KeyCode>>();
    for _ in 0..30_000 {
        app.update();
        let pilot = app.world().non_send::<navigation::Pilot>();
        if let Some(sensors) = &pilot.sensors
            && sensors.completed()
        {
            advance(&mut app, 3);
            assert_eq!(app.world().resource::<Controls>().pedal, -1.);
            return;
        }
    }
    panic!("survey did not close");
}
