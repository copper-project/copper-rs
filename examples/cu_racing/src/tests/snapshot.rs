//! Export and verify a late survey checkpoint for the optional rolling start.
use super::*;
use crate::resume::Snapshot;

fn dry_survey() -> (App, Entity) {
    let (mut app, id) = spawn_fixture(Some(track::spawn));
    app.init_resource::<ButtonInput<KeyCode>>();
    driving(&mut app);
    (app, id)
}

fn ticks_to_handoff(app: &mut App) -> usize {
    for tick in 1..=120 * HZ as usize {
        app.update();
        #[cfg(feature = "twin")]
        if let Some(mut receiver) = app.world_mut().get_non_send_mut::<crate::twin::Receiver>() {
            receiver.update();
        }
        if app
            .world()
            .non_send::<navigation::Pilot>()
            .sensors
            .as_ref()
            .is_some_and(|s| s.has_track())
        {
            return tick;
        }
    }
    panic!("survey did not close in 120 simulated seconds");
}

/// Regenerate with `cargo test -r --bin cu-racing --features survey-keyframe export_web_survey -- --ignored`.
#[test]
#[ignore = "run two dry surveys and replace web/assets/survey.bin"]
fn export_web_survey() {
    let handoff = ticks_to_handoff(&mut dry_survey().0);
    let (mut app, id) = dry_survey();
    advance(&mut app, handoff - 5 * HZ as usize / 2);
    let world = app.world_mut();
    let mut pilot = world.non_send_mut::<navigation::Pilot>();
    let (keyframe, laser, previous) = pilot.sensors.as_mut().unwrap().finish_capture();
    let queue = pilot.queue.clone();
    let ticks = pilot.ticks;
    let snapshot = Snapshot {
        keyframe,
        laser,
        previous,
        queue,
        ticks,
        position: world.get::<Position>(id).unwrap().0,
        rotation: world.get::<Rotation>(id).unwrap().0,
        velocity: world.get::<LinearVelocity>(id).unwrap().0,
        angular_velocity: world.get::<AngularVelocity>(id).unwrap().0,
        car: world.get::<Car>(id).unwrap().clone(),
        controls: *world.resource::<Controls>(),
    };
    let bytes = bincode::encode_to_vec(snapshot, bincode::config::standard()).unwrap();
    let frame = Snapshot::decode(&bytes).unwrap();
    eprintln!(
        "Captured CL {} at {:?}, {:?}, velocity {:?}",
        frame.keyframe.culistid, frame.keyframe.timestamp, frame.position, frame.velocity
    );
    std::fs::create_dir_all("web/assets").unwrap();
    std::fs::write("web/assets/survey.bin", bytes).unwrap();
}

#[test]
fn survey_keyframe_reaches_live_handoff() {
    let (mut app, _) = dry_survey();
    #[cfg(feature = "twin")]
    super::replay::attach(&mut app);
    crate::resume::restart(app.world_mut());
    let ticks = ticks_to_handoff(&mut app);
    assert!(
        (2 * HZ as usize..=3 * HZ as usize).contains(&ticks),
        "{ticks}"
    );
    let pilot = app.world().non_send::<navigation::Pilot>();
    let mission = pilot.sensors.as_ref().unwrap().mission();
    assert!(!mission.stopped);
    assert!(mission.road.len() > 3000);
    assert_eq!(mission.road.len(), mission.racing_line.len());
    #[cfg(feature = "twin")]
    super::replay::compare(&app, pilot, &mission, ticks, &mut None);
}
