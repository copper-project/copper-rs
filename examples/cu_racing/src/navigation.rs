//! Fixed-step adapter between the simulated sensors and delayed actuators.
use crate::{
    car::{Car, Controls},
    lidar::Sensors,
};
use avian3d::prelude::{AngularVelocity, LinearVelocity, Position, Rotation, SpatialQuery};
use bevy::prelude::{NonSendMut, ResMut, Single, Vec3, With};

#[cfg(not(test))]
#[derive(bevy::prelude::Resource)]
pub(crate) struct RaceRecording(
    pub std::sync::Arc<std::sync::Mutex<cu29::prelude::UnifiedLoggerWrite>>,
);

pub(crate) fn sensor_axes(v: Vec3) -> [f32; 3] {
    [-v.z, -v.x, v.y].map(|x| (x * 1000.).round() / 1000.)
}

pub(crate) fn specific_force(q: bevy::math::Quat, v: Vec3, previous: Vec3) -> Vec3 {
    q.inverse() * ((v - previous) * 250. + Vec3::Y * 9.80665)
}

#[derive(Default)]
pub struct Pilot {
    pub sensors: Option<Sensors>,
    // Keep localization, planning and replay running during a racing takeover.
    pub manual: bool,
    // Two committed inputs plus the first actuated tick give 12 ms response.
    queue: [Controls; 2],
    ticks: usize,
}
impl Pilot {
    #[cfg(all(test, feature = "twin"))]
    pub fn issued(&self) -> Controls {
        self.queue[self.ticks % 2]
    }
    #[cfg(test)]
    pub fn status(&self) -> &'static str {
        self.sensors
            .as_ref()
            .map_or("AUTO   Settling", Sensors::status)
    }
}
pub fn automatic_input(
    car: Single<(&Position, &Rotation, &LinearVelocity, &AngularVelocity), With<Car>>,
    spatial: SpatialQuery,
    vehicle: Single<&Car>,
    #[cfg(not(test))] recording: bevy::prelude::Res<RaceRecording>,
    #[cfg(feature = "twin")] destination: Option<bevy::prelude::Res<crate::twin::Destination>>,
    pilot: Option<NonSendMut<Pilot>>,
    mut input: ResMut<Controls>,
) {
    let Some(mut pilot) = pilot else { return };
    let (p, q, v, omega) = *car;
    pilot.ticks += 1;
    if pilot.ticks <= 250 {
        *input = Controls::default();
        return;
    }
    let slot = pilot.ticks % 2;
    if !pilot.manual {
        *input = pilot.queue[slot];
    }
    let sensors = pilot.sensors.get_or_insert_with(|| {
        Sensors::new(
            v.0,
            #[cfg(not(test))]
            recording.0.clone(),
            #[cfg(test)]
            std::sync::Arc::new(std::sync::Mutex::new(cu29::prelude::NoopLogger::new())),
            #[cfg(feature = "twin")]
            destination.and_then(|peer| {
                crate::twin::Publisher::new(peer.0)
                    .inspect_err(|error| eprintln!("Twin telemetry unavailable: {error}"))
                    .ok()
            }),
        )
        .expect("start racing graph")
    });
    pilot.queue[slot] = sensors
        .sample(&spatial, p.0, q.0, v.0, omega.0, vehicle.motor.speed)
        .expect("racing graph tick");
}
