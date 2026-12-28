use crate::flight::{Controls, State, atmosphere};
use crate::fluid::Freestream;
use crate::geometry::Deflection;
use glam::Vec3;

/// The air flow that a flying aircraft meets.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Maneuver {
    pub flow: Freestream,
    pub deflection: Deflection,
    /// Rotation about the geometry axes, in radians per unit of solver time.
    pub rates: Vec3,
}

impl Maneuver {
    /// Conditions of a moment in flight, limited to what the flow solver handles well.
    pub fn new(state: &State, controls: &Controls) -> Self {
        let limited = |v: f64, lo: f64, hi: f64| v.clamp(lo, hi) as f32;
        let sound = atmosphere(state.altitude()).sound_speed;
        // Body axes point forward, right and down; the geometry uses aft, right and up.
        let [p, q, r] = state.rates().map(|rate| (rate / sound) as f32);
        Self {
            flow: Freestream {
                mach: limited(state.mach(), 0.2, 0.9),
                alpha_deg: limited(state.alpha().to_degrees(), -8.0, 16.0),
                // The air meets a slip to the right from the right.
                beta_deg: limited(-state.beta().to_degrees(), -12.0, 12.0),
            },
            deflection: controls.deflection(),
            rates: Vec3::new(-p, q, -r),
        }
    }
}
