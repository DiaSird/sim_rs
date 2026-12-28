//! Settings, errors and interfaces shared by the flow solvers.

use super::{Cons, Freestream, Prim, Real};
use crate::embed::WallMotion;
use crate::grid::Grid;
use glam::Vec3;

#[derive(Clone, Debug, PartialEq)]
pub enum SimError {
    OutOfMemory {
        needed_bytes: usize,
    },
    /// The grid would need more memory than the program allows itself.
    TooLarge {
        needed_bytes: usize,
        limit_bytes: usize,
    },
    Diverged {
        step: u64,
        position: Vec3,
    },
}

impl std::fmt::Display for SimError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::OutOfMemory { needed_bytes } => {
                write!(
                    f,
                    "not enough memory: about {:.1} GB needed",
                    *needed_bytes as f64 / 1e9
                )
            }
            Self::TooLarge {
                needed_bytes,
                limit_bytes,
            } => write!(
                f,
                "the grid needs {:.1} GB, more than the limit of {:.1} GB",
                *needed_bytes as f64 / 1e9,
                *limit_bytes as f64 / 1e9
            ),
            Self::Diverged { step, position: p } => write!(
                f,
                "the solution diverged (step {step}, x={:.1} y={:.1} z={:.1} m)",
                p.x, p.y, p.z
            ),
        }
    }
}

impl std::error::Error for SimError {}

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Boundary {
    Farfield,
    Extrapolate,
    /// Mirror plane.
    Symmetry,
}

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum TimeStep {
    /// Every cell advances at its own limit. Fast route to a steady flow, not time accurate.
    Local,
    Global,
}

#[derive(Clone, Debug)]
pub struct FlowConfig {
    pub freestream: Freestream,
    /// Order: -x, +x, -y, +y, -z, +z.
    pub boundary: [Boundary; 6],
    pub time_step: TimeStep,
    pub cfl: f32,
    /// Steps taken with a dissipative scheme while the impulsive start settles.
    pub startup_steps: u32,
}

impl FlowConfig {
    pub fn aircraft(freestream: Freestream) -> Self {
        let boundary = [Boundary::Farfield; 6];
        Self {
            freestream,
            boundary,
            time_step: TimeStep::Local,
            cfl: 0.8,
            startup_steps: 200,
        }
    }

    /// Only the right half, with a mirror plane at y = 0.
    pub fn right_half(freestream: Freestream) -> Self {
        let mut config = Self::aircraft(freestream);
        config.boundary[2] = Boundary::Symmetry;
        config
    }
}

#[derive(Clone, Copy, Debug)]
pub struct StepInfo {
    pub step: u64,
    pub time: f32,
    /// Root mean square of the density time derivative over the fluid cells.
    pub density_residual: f32,
}

/// Which of the four cells around a face may be used.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Stencil {
    Full,
    /// A wall separates one or both outer cells from the inner pair.
    NearWall {
        left_open: bool,
        right_open: bool,
    },
    /// Start-up mode with extra dissipation.
    Robust,
}

/// A spatial discretisation, given as the flux between `s[1]` and `s[2]`.
pub trait Scheme: Send + Sync + 'static {
    fn face<R: Real>(s: &[Prim<R>; 4], axis: usize, stencil: Stencil) -> Cons<R>;
}

pub trait FluidSolver: Send + Sync {
    fn step(&mut self) -> Result<StepInfo, SimError>;
    fn set_freestream(&mut self, fs: Freestream);
    /// Follows a manoeuvre of the aircraft: a new free stream, and walls that turn and move.
    fn steer(&mut self, fs: Freestream, walls: Vec<WallMotion>);
    fn grid(&self) -> &Grid;
    fn prim(&self, cell: usize) -> Prim<f32>;
    /// Memory held for the flow, the embedding flags included.
    fn bytes(&self) -> usize;
    /// Breaks one cell to exercise the failure path.
    #[cfg(test)]
    fn corrupt(&mut self);
}
