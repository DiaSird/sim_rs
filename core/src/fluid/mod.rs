//! Compressible Euler solvers on the embedded Cartesian grid.

mod euler;
mod fdm;
mod field;
mod fvm;
mod gas;
mod kernel;
mod real;
mod solver;
mod surface;

pub use euler::{Euler, estimate_bytes};
pub use fdm::Fdm;
pub use field::Field;
pub use fvm::Fvm;
pub use gas::{
    Cons, Freestream, GAMMA, Hllc, NumericalFlux, Prim, Rusanov, exact_riemann, farfield, mirror,
};
pub use real::Real;
pub use solver::{
    Boundary, FlowConfig, FluidSolver, Scheme, SimError, Stencil, StepInfo, TimeStep,
};
pub use surface::{Forces, SurfaceSampler, SurfaceState, forces};
