use super::*;
#[test]
#[ignore = "headless Laguna lap timing"]
fn laguna_lap_times() {
    time_laguna(false);
}

#[test]
#[ignore = "headless Laguna lap timing with the final line from the start"]
fn laguna_fixed_line() {
    time_laguna(true);
}

fn time_laguna(fixed_line: bool) {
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
    if fixed_line {
        // Wait for the one-second settling period and the first sensor tick.
        advance(&mut app, HZ as usize + 2);
        app.world_mut()
            .non_send_mut::<navigation::Pilot>()
            .sensors
            .as_mut()
            .unwrap()
            .use_fixed_line();
    }
    let mut rail_contacts = 0;
    let mut last_rail_contact = false;
    let mut race_start = None;
    let mut first_crossing = None;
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
                        eprintln!("Racing line updates: {updates}");
                        let optimized = crate::racing_line::solve(mission.road);
                        let line_difference = mission
                            .racing_line
                            .iter()
                            .zip(&optimized.points)
                            .map(|(active, target)| active.distance(*target))
                            .fold(0., f32::max);
                        eprintln!(
                            "Maximum active line difference from full search: {line_difference:.3} m"
                        );
                        if fixed_line {
                            assert_eq!(updates, 0);
                            assert_eq!(line_difference, 0.);
                        }
                        return;
                    }
                } else {
                    first_crossing = Some((crossing, mission.distance));
                    let first_lap = (crossing - start) / hz;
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
