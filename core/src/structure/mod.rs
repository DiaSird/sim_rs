//! Finite-element analysis of the airframe.
//!
//! Skins, spars and ribs are shell elements; frames, floor beams and joints are beams. Windows
//! and doors are real openings, so the stress concentrates around them.

mod airframe;
mod element;
mod fem;
mod fuselage;
mod lifting;
mod shell_mesh;
mod worker;

pub use airframe::Airframe;
pub use element::{DOF, Elastic, Section, von_mises};
pub use fem::{Beam, Displacement, Model, Shell, Solver, StructureError};
pub use fuselage::{door_centers, window_centers};
pub use shell_mesh::{Role, ShellMesh};
pub use worker::{LoadChoice, Request, StressField, StressResult, StructureHandle};
