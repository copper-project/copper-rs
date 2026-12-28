//! Onboard steering experiments and closed-course control.
pub mod curbs;
pub mod predictor;
pub mod track;
use cu29::bincode::{Decode, Encode};
use cu29::prelude::*;

use cu29::units::si::f32::Angle;
use serde::{Deserialize, Serialize};

/// Equivalent tread velocity measured at the motor before wheel slip.
#[derive(Default, Clone, Copy, Debug, Serialize, Deserialize, Encode, Decode, Reflect)]
pub struct ShaftSpeed(pub cu29::units::si::f32::Velocity);
