//! Flight dynamics and control.
//!
//! The chain follows classical aircraft control theory. Stability derivatives are estimated
//! from the geometry, the six-degree-of-freedom equations of motion are trimmed and linearised,
//! and transfer functions of the linear model give the gains of the damper and autopilot loops.
//! The loops then fly the nonlinear model.
//!
//! Body axes: x forward, y to the right, z down. Angles are radians and units are SI.
//! Positive elevator lowers the nose, positive aileron rolls right, positive rudder yaws left.
//! Take-off and landing are not covered: there is no landing gear, flap or ground model.

mod aero;
mod atmosphere;
mod autopilot;
mod dynamics;
mod linear;
mod simulation;
mod transfer;

pub use aero::{AILERON_SPAN, AeroModel, Derivatives};
pub use atmosphere::{Air, atmosphere};
pub use autopilot::{Autopilot, Gains, Targets};
pub use dynamics::{Airframe, Controls, GRAVITY, State, Trim};
pub use linear::{Channel, LinearModel, Mode, ModeKind, StateSpace};
pub use simulation::{ControlMode, FlightSim, Leg, Sample};
pub use transfer::{Complex, Margins, TransferFunction};
