//! Exercise the same suspension, wheel and rigid body systems without a GPU.
use super::*;
use crate::car::*;
use avian3d::prelude::*;
#[path = "fixture.rs"]
mod fixtures;
use fixtures::*;
mod manual;

mod calibration;
mod missions;
mod sensors;
mod skidpad;
mod timing;

#[cfg(feature = "twin")]
mod replay;

#[cfg(feature = "survey-keyframe")]
mod snapshot;
