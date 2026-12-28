use sim_core::fluid::Freestream;
use sim_core::sim::{Domain, Method, Quality, Quantity, SliceRequest};
use sim_core::structure::LoadChoice;

/// What the colors show.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ViewMode {
    Paint,
    Pressure,
    Speed,
    Temperature,
    Stress,
}

impl ViewMode {
    pub const ALL: [(Self, &'static str); 5] = [
        (Self::Paint, "mode.paint"),
        (Self::Pressure, "mode.pressure"),
        (Self::Speed, "mode.speed"),
        (Self::Temperature, "mode.temperature"),
        (Self::Stress, "mode.stress"),
    ];

    /// Flow quantity on slices, if the mode shows one.
    pub const fn quantity(self) -> Option<Quantity> {
        match self {
            Self::Pressure => Some(Quantity::Pressure),
            Self::Speed => Some(Quantity::Speed),
            Self::Temperature => Some(Quantity::Temperature),
            Self::Paint | Self::Stress => None,
        }
    }
}

/// Part that is opened for a closer look.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Focus {
    Aircraft,
    /// Cabin section at this distance from the nose.
    Cabin(f32),
    /// Engine on the right (1) or left (-1) side.
    Engine(f32),
}

/// Settings of the flow page.
#[derive(Clone, Debug, PartialEq)]
pub struct UiState {
    pub aircraft: usize,
    pub method: Method,
    pub domain: Domain,
    pub quality: Quality,
    pub flow: Freestream,
    /// Turns the scaled flow into physical units and sets loads and engine conditions.
    pub altitude_m: f32,
    pub running: bool,
    pub mode: ViewMode,
    pub focus: Focus,
    pub slice: SliceRequest,
    pub show_slice: bool,
    pub loads: LoadChoice,
    /// Factor by which displacements are enlarged.
    pub exaggeration: f32,
    pub throttle: f64,
    pub mesh: MeshChoice,
}

/// Computation grids to draw.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct MeshChoice {
    /// Edges of the finite elements of the skin.
    pub elements: bool,
    /// Spars, ribs and beams behind the skin.
    pub inner: bool,
    /// Grid of the flow solver on the slice plane.
    pub flow: bool,
    /// The stepped body of the flow solver.
    pub steps: bool,
}

impl Default for UiState {
    fn default() -> Self {
        Self {
            aircraft: 0,
            method: Method::Fdm,
            domain: Domain::Full,
            quality: Quality::Interactive,
            flow: Freestream {
                mach: 0.78,
                alpha_deg: 2.0,
                beta_deg: 0.0,
            },
            altitude_m: 10_668.0,
            running: false,
            mode: ViewMode::Paint,
            focus: Focus::Aircraft,
            slice: SliceRequest {
                axis: 1,
                position: 0.0,
                quantity: Quantity::Pressure,
            },
            show_slice: true,
            loads: LoadChoice {
                air: true,
                cabin_pressure: true,
            },
            exaggeration: 5.0,
            throttle: 0.9,
            mesh: MeshChoice::default(),
        }
    }
}

impl UiState {
    /// Whether the finite element model is drawn. The colors of the flow belong to another grid.
    pub fn shows_structure(&self) -> bool {
        let wanted = self.mesh.elements || self.mesh.inner;
        self.mode == ViewMode::Stress || (wanted && self.mode == ViewMode::Paint)
    }

    /// Whether the grid of the flow solver can be drawn over the present view.
    pub fn shows_flow_grid(&self) -> bool {
        self.focus == Focus::Aircraft && self.mode != ViewMode::Stress
    }

    /// Translation key of a hint about the current settings.
    pub fn advice(&self) -> Option<&'static str> {
        (self.method == Method::Fdm && self.flow.mach >= 0.7).then_some("advice.use_fvm")
    }

    /// Range of the color scale of the outer flow, in solver units.
    pub fn flow_range(&self) -> (f32, f32) {
        let m2 = self.flow.mach * self.flow.mach;
        match self.mode {
            ViewMode::Speed => (0.0, (1.6 * self.flow.mach).max(0.5)),
            // Up to the stagnation temperature, and about as far below the free stream.
            ViewMode::Temperature => (0.2_f32.mul_add(-m2, 1.0), 0.2_f32.mul_add(m2, 1.0)),
            ViewMode::Paint | ViewMode::Pressure | ViewMode::Stress => (-1.2, 1.0),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn defaults_follow_spec() {
        let s = UiState::default();
        assert_eq!((s.method, s.quality), (Method::Fdm, Quality::Interactive));
        assert_eq!((s.domain, s.mode), (Domain::Full, ViewMode::Paint));
    }

    #[test]
    fn fvm_is_recommended_for_transonic_fdm() {
        let advice = |method, mach| {
            let mut s = UiState {
                method,
                ..UiState::default()
            };
            s.flow.mach = mach;
            s.advice()
        };
        assert!(advice(Method::Fdm, 0.78).is_some());
        assert!(advice(Method::Fdm, 0.5).is_none());
        assert!(advice(Method::Fvm, 0.78).is_none());
    }
}
