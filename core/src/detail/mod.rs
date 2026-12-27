//! Close-up simulations of the cabin and the engines.

mod cabin;
mod engine;
mod room;
mod worker;

pub use cabin::{
    CEILING, CUSHION_HEIGHT, Cabin, CabinField, SEAT_TOP, SeatPlan, half_width, seat_plan,
};
pub use engine::{Component, Engine, Section, State};
pub use room::{heated_cavity, heated_cavity_field};
pub use worker::CabinHandle;
