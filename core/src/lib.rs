//! Aircraft geometry, embedded-boundary grids and compressible flow solvers.
//!
//! Axes: x runs aft from the nose, y towards the right wing tip, z up. Lengths are metres.
//! Flow variables are scaled so that free-stream density and sound speed are 1.

pub mod aircraft;
pub mod detail;
pub mod embed;
pub mod flight;
pub mod fluid;
pub mod geometry;
pub mod grid;
pub mod material;
pub mod sim;
pub mod structure;
pub mod theory;
