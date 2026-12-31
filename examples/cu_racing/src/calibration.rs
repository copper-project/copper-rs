//! Skidpad calibration shared by the offline plant and the lap model.
use cu_lut::Table;
use cu29::units::si::f32::{
    Acceleration, Angle, AngularAcceleration, AngularVelocity, Length, Ratio, Velocity,
};

/// Speed, sideslip, yaw rate, steering command and pedal command.
pub type Maneuver = (Velocity, Angle, AngularVelocity, Ratio, Ratio);

/// Body displacement, yaw, body velocity, yaw rate, mean accelerations and
/// four tread speeds (front left, front right, rear left, rear right).
pub type Response = (
    Length,
    Length,
    Angle,
    Velocity,
    Velocity,
    AngularVelocity,
    Acceleration,
    Acceleration,
    AngularAcceleration,
    Velocity,
    Velocity,
    Velocity,
    Velocity,
);

pub type Skidpad<'a> = Table<'a, Maneuver, Response, 5, 13>;

/// Longitudinal acceleration at the two pedal limits, with sideslip, yaw
/// rate and steering fixed at zero. Shared by the lap planner and inspector.
pub fn longitudinal_curves(
    table: &Skidpad<'static>,
) -> [cu_lut::Line<'static, Velocity, [Acceleration; 1], 1>; 2] {
    let forward = table.channel::<6>();
    [0, 4].map(|pedal| {
        forward
            .line::<0>([4, 2, 2, pedal])
            .expect("skidpad pedal plane")
    })
}
