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
    super::replay::attach(&mut app);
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
        super::replay::compare(&app, pilot, &m, i, &mut race_start_tick);
        let p = app.world().entity(id).get::<Position>().unwrap().0;
        assert!(
            !m.stopped,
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
            assert!(i < 30000, "survey should beat a single 3 m/s lap");
            crate::racing_line::check(m.road, m.racing_line);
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
