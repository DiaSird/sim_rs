//! Flight dynamics and control.
//!
//! The chain follows classical aircraft control theory. Stability derivatives are estimated
//! from the geometry, the six-degree-of-freedom equations of motion are trimmed and linearised,
//! and transfer functions of the linear model give the gains of the damper and autopilot loops.
//! The loops then fly the nonlinear model.
//!
//! Body axes: x forward, y to the right, z down. Angles are radians and units are SI.
//! Positive elevator lowers the nose, positive aileron rolls right, positive rudder yaws left.
//! The ground is flat, at sea level, and carries the runways at both ends of a flight.

mod aero;
mod atmosphere;
mod autopilot;
mod dynamics;
mod gear;
mod linear;
mod mission;
mod route;
mod simulation;
mod track;
mod transfer;

pub use aero::{AILERON_SPAN, AeroModel, Configuration, Derivatives};
pub use atmosphere::{Air, atmosphere};
pub use autopilot::{Autopilot, Gains, Guidance, Power, Targets, Vertical};
pub use dynamics::{Airframe, Controls, GRAVITY, State, Trim};
pub use gear::Gear;
pub use linear::{Channel, LinearModel, Mode, ModeKind, StateSpace};
pub use mission::{Advice, Mission, Phase, Plan, RUNWAY};
pub use route::{Map, Route, Runway, Strip};
pub use simulation::{ControlMode, Crash, FlightSim, Leg, Sample, Stick};
pub use track::{Fix, Place, Track};
pub use transfer::{Complex, Margins, TransferFunction};
