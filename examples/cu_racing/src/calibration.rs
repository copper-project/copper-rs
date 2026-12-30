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
