//! Ratatui rendering and pointer input for Bevy, independent of Copper monitor state.
mod backend;
pub mod focus;
pub mod split;
pub mod terminal;

use bevy::prelude::Component;
use focus::{CuBevyMonFocusBorder, CuBevyMonSurface, CuBevyMonSurfaceNode};

/// The image node displaying the terminal grid.
#[derive(Component)]
pub struct CuBevyMonPanel;
