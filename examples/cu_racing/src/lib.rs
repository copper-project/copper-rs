//! Vehicle dynamics shared by the racing simulator and headless tests.
pub mod calibration;
pub mod car;
pub mod drivetrain;
pub mod grip;
pub mod predictor;
pub mod shell;
pub mod tires;

#[cfg(test)]
mod fixture;
#[cfg(test)]
mod physics;
