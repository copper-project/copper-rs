//! End-to-end flight, election and recovery tests for the simulated fleet.
use super::*;

pub(super) fn test_fleet() -> Fleet {
    test_network().0
}

fn parked_network() -> (Fleet, epoch::Network) {
    open_network(epoch::Network::open)
}

fn open_network(
    open: fn(u64) -> zenoh::Result<(Fleet, epoch::Network)>,
) -> (Fleet, epoch::Network) {
    // Copper initializes a process-wide logger when the first controller starts.
    static START: std::sync::Mutex<()> = std::sync::Mutex::new(());
    let _guard = START.lock().unwrap();
    open(42).unwrap()
}

pub(super) fn test_network() -> (Fleet, epoch::Network) {
    cheetah(parked_network())
}

// Keep same-tick Raft delivery in drone order and ground commands on the
// local Zenoh session. Packet loss and simulated link delays still apply.
fn trajectory(run: fn((Fleet, epoch::Network))) {
    rayon::ThreadPoolBuilder::new()
        .num_threads(1)
        .build()
        .unwrap()
        .install(|| run(open_network(epoch::Network::local)));
}

fn cheetah((mut fleet, net): (Fleet, epoch::Network)) -> (Fleet, epoch::Network) {
    for (id, track) in fleet.tracks.iter_mut().enumerate() {
        track.as_mut().unwrap().cue = Cue::Cheetah;
        fleet.bodies[id] = Body::target(Cue::Cheetah, id, 0, COUNT);
    }
    fleet.load_test_tracks();
    fleet.refresh_lights().unwrap();
    (fleet, net)
}

fn submit(net: &mut epoch::Network, request: radio::Request, show: &mut Show, fleet: &mut Fleet) {
    request.apply(net, show, fleet);
}

fn apply(net: &mut epoch::Network, show: &mut Show, fleet: &mut Fleet, request: radio::Request) {
    let start = show.epoch + 1;
    for _ in start..start + 1000 {
        submit(net, request, show, fleet);
        if show.epoch >= start || show.live == 0 {
            return;
        }
        assert!(fly_one_tick(show, fleet) > 0.56);
        std::thread::sleep(std::time::Duration::from_millis(1));
    }
    panic!("only {} of {} ready", show.matching, show.live);
}

#[test]
fn fleet_elects_and_repairs_without_ground_down_to_three_voters() {
    let (mut fleet, mut net) = test_network();
    let mut show = Show {
        cue: Cue::Cheetah,
        ..default()
    };
    let mut leader = None;
    for _ in 0..500 {
        show.fly(&mut fleet);
        leader = net.receive_status().unwrap().leader;
        if leader.is_some() {
            break;
        }
        std::thread::sleep(std::time::Duration::from_millis(1));
    }
    let first = leader.expect("telemetry names elected coordinator") as usize;
    drop(net);
    for remaining in [199, 110, 60, 32, 17, 9, 5, 3] {
        let mut mask = radio::Mask::default();
        let mut remove = show.live - remaining;
        for id in (0..COUNT).map(|i| (first + i) % COUNT) {
            if remove > 0 && fleet.tracks[id].is_some() {
                mask[id / 8] |= 1 << (id % 8);
                remove -= 1;
            }
        }
        fleet.inject_failure(mask, &mut show);
        let epoch = show.epoch + 1;
        for _ in 0..600 {
            show.fly(&mut fleet);
            if show.epoch == epoch {
                break;
            }
        }
        assert_eq!(show.epoch, epoch, "repair at {remaining} survivors");
        assert_eq!(show.live, remaining);
        assert!(
            fleet
                .tracks
                .iter()
                .flatten()
                .all(|t| t.count == remaining && t.epoch == epoch && t.tick + 1 == fleet.tick)
        );
    }
}

#[test]
fn losing_a_majority_cannot_authorize_a_new_plan() {
    let (mut fleet, net) = test_network();
    drop(net);
    let mut show = Show {
        cue: Cue::Cheetah,
        ..default()
    };
    let mut mask = [255; COUNT.div_ceil(8)];
    mask[0] = 0b1111_1000;
    fleet.inject_failure(mask, &mut show);
    for _ in 0..400 {
        show.fly(&mut fleet);
    }
    assert_eq!(show.live, 3);
    assert!(
        fleet
            .tracks
            .iter()
            .flatten()
            .all(|t| t.epoch == 0 && t.tick + 1 == 400)
    );
}

#[test]
fn retrying_a_combined_request_does_not_restart_the_cue_twice() {
    let (mut fleet, mut net) = test_network();
    let mut show = Show {
        cue: Cue::Cheetah,
        ..default()
    };
    let mut request = radio::Request {
        cue: Some((Cue::Sphere, 0)),
        ..default()
    };
    request.disable[0] = 1;
    submit(&mut net, request, &mut show, &mut fleet);
    assert_eq!(show.epoch, 0);
    assert!(fleet.tracks.iter().flatten().all(|t| t.cue == Cue::Cheetah));
    show.fly(&mut fleet);
    request.disable[0] |= 2;
    // Skip one local notification after the replicated switch is applied.
    fleet.controllers[2].as_mut().unwrap().drop_next_commit = true;
    for _ in 2..1000 {
        submit(&mut net, request, &mut show, &mut fleet);
        if show.epoch != 0 {
            break;
        }
        assert!(
            fleet
                .tracks
                .iter()
                .flatten()
                .all(|t| t.cue == Cue::Cheetah && t.tick + 1 == fleet.tick)
        );
        show.fly(&mut fleet);
        std::thread::sleep(std::time::Duration::from_millis(1));
    }
    assert_eq!(show.cue, Cue::Sphere);
    assert_eq!((show.live, show.epoch), (COUNT - 2, 1));
    assert!(!fleet.controllers[2].as_ref().unwrap().drop_next_commit);
    assert!(
        fleet
            .tracks
            .iter()
            .flatten()
            .all(|t| t.epoch == 1 && t.tick == 0)
    );
    fleet.tracks[2].as_mut().unwrap().tick = 12;
    submit(&mut net, request, &mut show, &mut fleet);
    assert_eq!(
        (fleet.tracks[2].unwrap().tick, show.epoch, show.matching),
        (12, 1, COUNT - 2)
    );
}

#[test]
fn restarting_a_half_turn_preserves_each_drones_position() {
    let (mut fleet, mut net) = test_network();
    let mut show = Show {
        cue: Cue::Cheetah,
        ..default()
    };
    for track in fleet.tracks.iter_mut().flatten() {
        track.cue = Cue::Helix;
        track.tick = formation::PERIOD / 2;
    }
    fleet.load_test_tracks();
    show.cue = Cue::Helix;
    fleet.bodies = std::array::from_fn(|id| {
        Body::target(show.cue, (id + 37) % COUNT, formation::PERIOD / 2, COUNT)
    });
    let trigger = fleet.bodies;
    apply(
        &mut net,
        &mut show,
        &mut fleet,
        radio::Request {
            cue: Some((Cue::Helix, 0)),
            ..default()
        },
    );
    assert!(fleet.tracks.iter().flatten().all(|t| t.tick == 0));
    for (body, track) in trigger.iter().zip(fleet.tracks) {
        let after = assignment::millimetres(show.cue.sample(track.unwrap().slot, 0, COUNT));
        let before = assignment::millimetres(formation::point(body.position));
        for axis in 0..3 {
            assert!(before[axis].abs_diff(after[axis]) <= 1);
        }
    }
}

#[test]
fn failures_preserve_phase_and_only_replan_once() {
    trajectory(|network| check_repairs(cheetah(network)));
}

fn check_repairs((mut fleet, mut net): (Fleet, epoch::Network)) {
    let mut show = Show {
        cue: Cue::Cheetah,
        ..default()
    };
    for (cue, ids) in [
        (Cue::Helix, vec![7, 19, 42, 43, 44, 45, 46, 47, 48, 49]),
        (Cue::Sphere, vec![0, 2, 199]),
        (Cue::Cheetah, vec![3, 4, 5]),
    ] {
        let epoch = show.epoch;
        apply(
            &mut net,
            &mut show,
            &mut fleet,
            radio::Request {
                cue: Some((cue, epoch)),
                ..default()
            },
        );
        for _ in 0..85 {
            show.fly(&mut fleet);
        }
        let tick = fleet.tracks[1].unwrap().tick;
        let start = fleet.tick;
        let epoch = show.epoch;
        let mut mask = radio::Mask::default();
        for &id in &ids {
            mask[id / 8] |= 1 << (id % 8);
        }
        let live = show.live - ids.len();
        apply(
            &mut net,
            &mut show,
            &mut fleet,
            radio::Request {
                disable: mask,
                ..default()
            },
        );
        assert!(
            fleet
                .tracks
                .iter()
                .flatten()
                .all(|t| t.tick == tick + (fleet.tick - start))
        );
        assert_eq!((show.epoch, show.live), (epoch + 1, live));
        let mut slots: Vec<_> = (0..COUNT)
            .filter_map(|id| fleet.tracks[id].map(|t| t.slot))
            .collect();
        slots.sort_unstable();
        assert_eq!(slots, (0..live).collect::<Vec<_>>());
        let frozen = fleet.bodies;
        // Animated targets can briefly leave tolerance during a stride.
        // Require the full half-second hold within ten seconds of repair.
        let mut healed = false;
        for _ in 0..10 * flight::HZ {
            let closest = fly_one_tick(&mut show, &mut fleet);
            assert!(
                closest > 0.56,
                "{cue:?} at tick {} approached to {closest} m",
                fleet.tick
            );
            healed |= show.healed();
        }
        assert!(healed, "{cue:?} did not settle after repair");
        for id in ids {
            assert_eq!(fleet.bodies[id].position, frozen[id].position);
        }
    }
    let mut all = radio::Mask::default();
    all.fill(255);
    apply(
        &mut net,
        &mut show,
        &mut fleet,
        radio::Request {
            disable: all,
            ..default()
        },
    );
    assert_eq!(show.live, 0);
    assert!(!show.healed());
}

#[test]
fn cube_voters_flash_and_transfer_the_leader_light() {
    use flight::Light;
    let (mut fleet, mut net) = parked_network();
    let mut show = Show::default();
    let mut voted = false;
    for _ in 0..500 {
        show.fly(&mut fleet);
        assert!(!fleet.lights.contains(&Light::LAUNCH_VOTE));
        voted |= fleet.lights.contains(&Light::ELECTION);
        if net.receive_status().unwrap().leader.is_some() {
            break;
        }
    }
    assert!(voted);
    let first = net.receive_status().unwrap().leader.unwrap() as usize;
    assert_eq!(fleet.lights[first], Light::LEADER);
    apply(
        &mut net,
        &mut show,
        &mut fleet,
        radio::Request {
            cue: Some((Cue::Cube, 0)),
            ..default()
        },
    );
    for _ in 0..6 * flight::HZ {
        show.fly(&mut fleet);
    }
    assert!(!fleet.lights.contains(&Light::ELECTION));
    let mut mask = radio::Mask::default();
    mask[first / 8] |= 1 << (first % 8);
    fleet.inject_failure(mask, &mut show);
    voted = false;
    for _ in 0..600 {
        show.fly(&mut fleet);
        assert!(!fleet.lights.contains(&Light::LAUNCH_VOTE));
        voted |= fleet.lights.contains(&Light::ELECTION);
        if net
            .receive_status()
            .unwrap()
            .leader
            .is_some_and(|id| id as usize != first)
        {
            break;
        }
    }
    assert!(voted);
    let next = net.receive_status().unwrap().leader.unwrap() as usize;
    assert_ne!(first, next);
    assert_eq!(fleet.lights[next], Light::LEADER);
    // The preview marks the missing airframe throughout the fall.
    for _ in 0..2 * flight::HZ {
        show.fly(&mut fleet);
    }
    for (id, light) in fleet.lights.iter().enumerate() {
        assert_eq!(
            *light,
            if id == first {
                Light::FAILURE
            } else if id == next {
                Light::LEADER
            } else {
                Light::WHITE
            }
        );
    }
}

#[test]
fn one_cue_survives_ground_loss_before_the_switch() {
    let (mut fleet, mut net) = parked_network();
    net.request(Some((Cue::Cube, 0)));
    for _ in 0..500 {
        fleet.step(None).unwrap();
        if fleet.lights.contains(&flight::Light::LAUNCH_VOTE) {
            break;
        }
        std::thread::sleep(std::time::Duration::from_millis(1));
    }
    assert!(fleet.lights.contains(&flight::Light::LAUNCH_VOTE));
    assert!(fleet.tracks.iter().flatten().all(|t| t.cue == Cue::Parked));
    assert!(!fleet.launch_permitted());
    drop(net);
    // Stale preview data cannot grant or block local launch permission.
    fleet.tracks[0].as_mut().unwrap().epoch = 42;
    for _ in 0..500 {
        fleet.step(None).unwrap();
        if fleet.tracks.iter().flatten().all(|t| t.cue == Cue::Cube) {
            break;
        }
    }
    assert!(fleet.launch_permitted());
    assert!(
        fleet
            .tracks
            .iter()
            .flatten()
            .all(|t| t.cue == Cue::Cube && t.epoch == 1)
    );
}

#[test]
fn staged_launch_and_landing() {
    trajectory(check_staged_flight);
}

fn check_staged_flight((mut fleet, mut net): (Fleet, epoch::Network)) {
    let mut show = Show::default();
    let request = |cue, epoch| radio::Request {
        cue: Some((cue, epoch)),
        ..default()
    };
    assert!(!fleet.launch_permitted());
    show.fly(&mut fleet);
    assert!(fleet.bodies.iter().all(|b| b.rpm == [0.; 4]));
    assert!(fleet.lights.iter().all(|l| *l == flight::Light::default()));
    submit(&mut net, request(Cue::Sphere, 0), &mut show, &mut fleet);
    assert_eq!(show.cue, Cue::Parked);
    assert!(!fleet.launch_permitted());
    apply(&mut net, &mut show, &mut fleet, request(Cue::Cube, 0));
    assert!(fleet.launch_permitted());
    assert!(fleet.lights.contains(&flight::Light::LAUNCH_VOTE));
    let leader = fleet
        .lights
        .iter()
        .position(|l| *l == flight::Light::LEADER)
        .unwrap();
    let sample = flight::HZ as usize * 3 / 4;
    for layer in 0..formation::LAYERS {
        // Sample after the launch vote has faded, before this layer lifts.
        fly_and_check_clearance(&mut show, &mut fleet, sample);
        for id in 0..COUNT {
            assert_eq!(
                fleet.lights[id],
                if id == leader {
                    flight::Light::LEADER
                } else if id / formation::LAYER <= layer {
                    flight::Light::WHITE
                } else {
                    flight::Light::default()
                }
            );
            assert_eq!(
                fleet.bodies[id].rpm != [0.; 4],
                id / formation::LAYER < layer
            );
        }
        fly_and_check_clearance(&mut show, &mut fleet, flight::HZ as usize - sample);
    }
    fly_and_check_clearance(&mut show, &mut fleet, 1000);
    assert!(show.healed());
    for cue in [Cue::Sphere, Cue::Cube, Cue::Helix, Cue::Cheetah] {
        let epoch = show.epoch;
        apply(&mut net, &mut show, &mut fleet, request(cue, epoch));
        fly_and_check_clearance(&mut show, &mut fleet, 1100);
        assert!(show.healed(), "{cue:?} did not settle");
    }
    apply(&mut net, &mut show, &mut fleet, request(Cue::Landing, 5));
    let mut blink = Vec::new();
    for _ in 0..11 {
        fly_and_check_clearance(&mut show, &mut fleet, 100);
        blink.push(fleet.lights[0]);
    }
    assert!(blink.contains(&flight::Light::FAILURE));
    assert_eq!(blink.last(), Some(&flight::Light::default()));
    assert_eq!(show.cue, Cue::Parked);
    assert!(fleet.bodies.iter().all(|b| b.rpm == [0.; 4]));
    assert!(!fleet.launch_permitted());
    submit(&mut net, request(Cue::Cube, 0), &mut show, &mut fleet);
    assert!(!fleet.launch_permitted());
    apply(&mut net, &mut show, &mut fleet, request(Cue::Cube, 6));
    assert_eq!(show.cue, Cue::Cube);
    fly_and_check_clearance(&mut show, &mut fleet, 180);
    // Landing from the cheetah reassigns pads, so layer membership follows slots.
    let armed = |fleet: &Fleet| fleet.tracks.map(|t| t.unwrap().armed());
    let before = armed(&fleet);
    assert_eq!(before.iter().filter(|&&a| a).count(), formation::LAYER);
    apply(&mut net, &mut show, &mut fleet, request(Cue::Landing, 7));
    assert_eq!(armed(&fleet), before);
    // The first layer continued climbing during the landing vote.
    fly_and_check_clearance(&mut show, &mut fleet, 6 * flight::HZ as usize);
    assert_eq!(show.cue, Cue::Parked);
}

#[test]
fn cheetah_flies_a_full_stride_in_logo_colors() {
    let mut fleet = test_fleet();
    let mut show = Show {
        cue: Cue::Cheetah,
        ..default()
    };
    for (id, light) in fleet.lights.iter().enumerate() {
        assert_eq!(light.srgb(), formation::cheetah_color(id));
    }
    fly_and_check_clearance(&mut show, &mut fleet, formation::PERIOD as usize);
    assert!(show.healed());
}

#[test]
fn transitions_and_midflight_reversal_keep_airframes_clear() {
    trajectory(|network| check_reversals(cheetah(network)));
}

fn check_reversals((mut fleet, mut net): (Fleet, epoch::Network)) {
    let mut show = Show {
        cue: Cue::Cheetah,
        ..default()
    };
    for (cue, ticks, should_settle) in [
        (Cue::Sphere, 840, true),
        (Cue::Helix, 840, true),
        (Cue::Helix, 840, true),
        (Cue::Sphere, 840, true),
        (Cue::Sphere, 840, true),
        (Cue::Helix, 840, true),
        (Cue::Sphere, 83, false),
        // The outbound flight now continues throughout the reversal vote.
        (Cue::Helix, 960, true),
    ] {
        let epoch = show.epoch;
        apply(
            &mut net,
            &mut show,
            &mut fleet,
            radio::Request {
                cue: Some((cue, epoch)),
                ..default()
            },
        );
        assert!(!show.healed());
        fly_and_check_clearance(&mut show, &mut fleet, ticks);
        assert_eq!(show.healed(), should_settle);
    }
}

fn fly_and_check_clearance(show: &mut Show, fleet: &mut Fleet, ticks: usize) {
    let mut closest = f32::INFINITY;
    for _ in 0..ticks {
        closest = closest.min(fly_one_tick(show, fleet));
    }
    // Each airframe fits inside a 0.28 m radius, including blades.
    assert!(closest > 0.56, "closest approach was {closest} m");
}

fn fly_one_tick(show: &mut Show, fleet: &mut Fleet) -> f32 {
    let mut closest = f32::INFINITY;
    let before = fleet.bodies;
    show.fly(fleet);
    for (id, body) in fleet.bodies.iter().enumerate() {
        if fleet.tracks[id].is_none() {
            continue;
        }
        assert!(body.position.is_finite());
        // Minimize relative distance along both swept segments.
        for (j, other) in fleet.bodies[..id].iter().enumerate() {
            if fleet.tracks[j].is_none() {
                continue;
            }
            let start = before[id].position - before[j].position;
            let delta = body.position - other.position - start;
            let t =
                (-start.dot(delta) / delta.length_squared().max(f32::MIN_POSITIVE)).clamp(0., 1.);
            closest = closest.min((start + t * delta).length());
        }
    }
    closest
}
