//! Runs a simulation on its own thread and publishes snapshots for display.

mod maneuver;
mod worker;

#[cfg(test)]
mod tests;

use crate::aircraft::AircraftSpec;
use crate::fluid::{Forces, Freestream, SimError, SurfaceState};
use crate::geometry::SurfaceModel;
use crate::grid::Extent;
use glam::Vec3;
pub use maneuver::Maneuver;
use std::sync::mpsc::{Sender, channel};
use std::sync::{Arc, Mutex, PoisonError};
use std::thread::JoinHandle;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Method {
    Fdm,
    Fvm,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Quality {
    Interactive,
    High,
    /// Few cells close to the aircraft, for a flow that follows a flight in real time.
    Live,
}

impl Quality {
    pub const fn target_cells(self) -> usize {
        match self {
            Self::Interactive => 1_500_000,
            Self::High => 20_000_000,
            Self::Live => 400_000,
        }
    }

    pub const fn extent(self) -> Extent {
        match self {
            Self::Interactive | Self::High => Extent::FAR,
            Self::Live => Extent::NEAR,
        }
    }
}

/// Part of the space around the aircraft that is computed.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Domain {
    /// Both sides.
    Full,
    /// The right side with a symmetry plane, at the same spacing. The left side mirrors it, so
    /// sideslip is ignored.
    Half,
}

#[derive(Clone, PartialEq, Debug)]
pub struct SimConfig {
    pub aircraft: AircraftSpec,
    pub method: Method,
    pub domain: Domain,
    /// Cells of the full domain.
    pub cells: usize,
    pub extent: Extent,
    pub flow: Freestream,
}

impl SimConfig {
    /// The flow that the chosen domain can represent.
    fn allowed_flow(&self, flow: Freestream) -> Freestream {
        match self.domain {
            Domain::Full => flow,
            Domain::Half => Freestream {
                beta_deg: 0.0,
                ..flow
            },
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Quantity {
    /// Pressure coefficient.
    Pressure,
    /// Relative to the sound speed of the free stream.
    Speed,
    /// Relative to the free stream.
    Temperature,
}

#[derive(Clone, Copy, PartialEq, Debug)]
pub struct SliceRequest {
    pub axis: usize,
    pub position: f32,
    pub quantity: Quantity,
}

pub enum Command {
    /// Replaces the simulation. `id` is echoed in the snapshots that belong to it.
    Configure {
        id: u64,
        config: Box<SimConfig>,
    },
    /// Changes the flow without restarting.
    SetFlow(Freestream),
    /// Follows a flying aircraft. Meant to be sent often, so it does not publish a snapshot.
    Steer(Maneuver),
    SetSlice(SliceRequest),
    Run(bool),
    /// Restarts from a uniform flow.
    Reset,
    #[cfg(test)]
    Corrupt,
}

#[derive(Clone, PartialEq, Debug)]
pub enum Status {
    Building,
    Paused,
    Running,
    Failed(SimError),
}

/// Bits of [`Slice::cells`].
pub mod mark {
    /// The cell centre lies inside the body.
    pub const SOLID: u8 = 1;
    /// The surface runs between this cell and the next one along u.
    pub const WALL_U: u8 = 2;
    /// The surface runs between this cell and the next one along v.
    pub const WALL_V: u8 = 4;
}

/// Values on a plane through the grid. `values[iv * u.len() + iu]` belongs to `(u, v)`.
#[derive(Clone, Debug)]
pub struct Slice {
    pub axis: usize,
    pub position: f32,
    pub quantity: Quantity,
    pub u: Vec<f32>,
    pub v: Vec<f32>,
    /// Cell borders along both directions, one more than there are cells.
    pub u_faces: Vec<f32>,
    pub v_faces: Vec<f32>,
    /// NaN inside the body.
    pub values: Vec<f32>,
    /// Marks of every cell, in the order of `values`.
    pub cells: Vec<u8>,
}

#[derive(Clone, Debug)]
pub struct Snapshot {
    pub config_id: u64,
    pub status: Status,
    pub model: Option<Arc<SurfaceModel>>,
    /// Triangles of the model that touch the flow.
    pub exposed: Arc<Vec<Vec<bool>>>,
    /// Cell faces that act as walls. They form the stepped body that the solver sees.
    pub walls: Arc<Vec<[Vec3; 4]>>,
    /// Width of the smallest cells in m.
    pub spacing: f32,
    /// Cells along each axis.
    pub dims: [usize; 3],
    pub surface: SurfaceState,
    pub slice: Option<Slice>,
    pub step: u64,
    pub residual: f32,
    pub forces: Forces,
    pub steps_per_second: f32,
    pub cells: usize,
    pub bytes: usize,
}

type Shared = Arc<Mutex<Option<Arc<Snapshot>>>>;

/// Owns the solver thread. Dropping it stops the thread.
pub struct SimHandle {
    commands: Option<Sender<Command>>,
    latest: Shared,
    thread: Option<JoinHandle<()>>,
}

impl SimHandle {
    /// Starts the thread. `on_update` is called there after every new snapshot.
    pub fn spawn(on_update: impl Fn() + Send + 'static) -> Self {
        let (commands, inbox) = channel();
        let latest = Shared::default();
        let shared = Arc::clone(&latest);
        let thread =
            std::thread::spawn(move || worker::Worker::new(inbox, shared, on_update).run());
        Self {
            commands: Some(commands),
            latest,
            thread: Some(thread),
        }
    }

    pub fn send(&self, command: Command) {
        if let Some(commands) = &self.commands {
            // The thread only ends when this handle is dropped.
            let _ = commands.send(command);
        }
    }

    pub fn latest(&self) -> Option<Arc<Snapshot>> {
        self.latest
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone()
    }
}

impl Drop for SimHandle {
    fn drop(&mut self) {
        self.commands = None;
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}
