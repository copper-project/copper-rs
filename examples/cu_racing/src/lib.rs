//! Vehicle dynamics shared by the racing simulator and headless tests.
pub mod car;
pub mod drivetrain;
pub mod grip;
pub mod shell;

#[cfg(test)]
mod fixture;
#[cfg(test)]
mod physics;
