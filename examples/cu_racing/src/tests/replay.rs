//! Compare the receiver with the live graph at matching CopperList ticks.
use crate::{missions::MissionView, navigation::Pilot, twin::Receiver};
use bevy::prelude::App;

pub(super) fn attach(app: &mut App) {
    let rx = Receiver::bind("127.0.0.1:0".parse().unwrap());
    app.insert_resource(rx.destination()).insert_non_send(rx);
}

pub(super) fn compare(
    app: &App,
    pilot: &Pilot,
    m: &MissionView<'_>,
    i: usize,
    race_start_tick: &mut Option<usize>,
) {
    let rx = app.world().non_send::<Receiver>();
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
        {
            let mut forecast = crate::optimizer::Prediction::default();
            twin.predict_into(&mut forecast);
            assert_eq!(!forecast.poses.is_empty(), !m.road.is_empty() && !m.stopped);
        }
        if i.is_multiple_of(crate::car::HZ as usize) {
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
