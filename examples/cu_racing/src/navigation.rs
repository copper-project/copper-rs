//! Fixed-step adapter between the simulated sensors and delayed actuators.
use crate::{
    car::{Car, Controls},
    missions::Sensors,
};
use avian3d::prelude::{AngularVelocity, LinearVelocity, Position, Rotation, SpatialQuery};
use bevy::prelude::{NonSendMut, ResMut, Single, With};

#[cfg(not(any(test, target_arch = "wasm32")))]
#[derive(bevy::prelude::Resource)]
pub(crate) struct RaceRecording(
    pub [std::sync::Arc<std::sync::Mutex<cu29::prelude::UnifiedLoggerWrite>>; 2],
);

#[derive(Default)]
pub struct Pilot {
    pub sensors: Option<Sensors>,
    // Keep localization, planning and replay running during a racing takeover.
    pub manual: bool,
    pub(crate) queue: crate::control::actuation::CommandDelay,
    pub(crate) ticks: usize,
    pub(crate) initial: Option<Box<crate::missions::SensorStart>>,
}
impl Pilot {
    #[cfg(all(test, feature = "twin"))]
    pub fn issued(&self) -> Controls {
        self.queue.command(self.ticks)
    }
}
pub fn automatic_input(
    car: Single<(&Position, &Rotation, &LinearVelocity, &AngularVelocity), With<Car>>,
    spatial: SpatialQuery,
    vehicle: Single<&Car>,
    #[cfg(not(any(test, target_arch = "wasm32")))] recording: bevy::prelude::Res<RaceRecording>,
    #[cfg(feature = "twin")] destination: Option<bevy::prelude::Res<crate::twin::Destination>>,
    pilot: Option<NonSendMut<Pilot>>,
    mut input: ResMut<Controls>,
) {
    let Some(mut pilot) = pilot else { return };
    let (p, q, v, omega) = *car;
    pilot.ticks += 1;
    if pilot.ticks <= crate::car::HZ as usize {
        *input = Controls::default();
        return;
    }
    let tick = pilot.ticks;
    if !pilot.manual {
        *input = pilot.queue.command(tick);
    }
    let pilot = &mut *pilot;
    let sensors = pilot.sensors.get_or_insert_with(|| {
        Sensors::new(
            v.0,
            pilot.initial.take(),
            #[cfg(not(any(test, target_arch = "wasm32")))]
            recording.0.clone(),
            #[cfg(any(test, target_arch = "wasm32"))]
            std::array::from_fn(|_| {
                std::sync::Arc::new(std::sync::Mutex::new(cu29::prelude::NoopLogger::new()))
            }),
            #[cfg(feature = "twin")]
            destination.and_then(|peer| {
                crate::twin::Publisher::new(peer.0)
                    .inspect_err(|error| eprintln!("Twin telemetry unavailable: {error}"))
                    .ok()
            }),
        )
        .expect("start racing graph")
    });
    *pilot.queue.slot(tick) = sensors
        .sample(&spatial, p.0, q.0, v.0, omega.0, vehicle.motor.speed)
        .expect("racing graph tick");
}
