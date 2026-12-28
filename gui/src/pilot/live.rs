//! Lets the air flow and the structure follow a flight while it is flown.

use sim_core::aircraft::AircraftSpec;
use sim_core::flight::Sample;
use sim_core::fluid::SurfaceState;
use sim_core::geometry::{SurfaceModel, build_surface};
use sim_core::sim::{
    Command, Domain, Maneuver, Method, Quality, SimConfig, SimHandle, SliceRequest, Snapshot,
    Status,
};
use sim_core::structure::{LoadChoice, Request, StressField, StructureHandle};
use std::sync::Arc;
use std::time::{Duration, Instant};

/// Time between two updates of the flight condition in the flow solver.
const STEER: Duration = Duration::from_millis(50);
/// Flow steps before the structure is loaded with the flow.
const SETTLED: u64 = 200;
/// Flow steps before the flow counts as the one of steady flight.
const STEADY: u64 = 500;

/// Flow and stress to compare with.
pub struct Reference {
    pub surface: SurfaceState,
    pub stress: Vec<f32>,
}

pub struct Live {
    sim: SimHandle,
    structure: StructureHandle,
    /// Belongs to the present flight. Older results are ignored.
    id: u64,
    spec: Arc<AircraftSpec>,
    surface: Arc<SurfaceModel>,
    steered: Instant,
    /// Flow step of the last stress analysis asked for, and the result known at that time.
    asked: Option<(u64, usize)>,
    pub reference: Option<Reference>,
    /// Flow step from which the flow counts as settled.
    steady: u64,
}

fn address(field: Option<&Arc<StressField>>) -> usize {
    field.map_or(0, |f| Arc::as_ptr(f) as usize)
}

impl Live {
    pub fn new(spec: &AircraftSpec, repaint: impl Fn() + Clone + Send + 'static) -> Self {
        Self {
            sim: SimHandle::spawn(repaint.clone()),
            structure: StructureHandle::spawn(repaint),
            id: 0,
            spec: Arc::new(spec.clone()),
            surface: Arc::new(build_surface(spec)),
            steered: Instant::now(),
            asked: None,
            reference: None,
            steady: STEADY,
        }
    }

    /// Starts the flow again, for a new flight.
    pub fn restart(&mut self, spec: &AircraftSpec, now: &Sample, slice: SliceRequest) {
        if self.spec.id != spec.id {
            self.spec = Arc::new(spec.clone());
            self.surface = Arc::new(build_surface(spec));
        }
        self.id += 1;
        self.asked = None;
        self.reference = None;
        self.steady = STEADY;
        self.sim.send(Command::SetSlice(slice));
        self.sim.send(Command::Configure {
            id: self.id,
            config: Box::new(SimConfig {
                aircraft: spec.clone(),
                method: Method::Fvm,
                domain: Domain::Full,
                cells: Quality::Live.target_cells(),
                extent: Quality::Live.extent(),
                flow: Maneuver::new(&now.state, &now.controls).flow,
            }),
        });
        self.sim.send(Command::Run(true));
    }

    pub fn set_slice(&self, slice: SliceRequest) {
        self.sim.send(Command::SetSlice(slice));
    }

    /// Stops or continues the computation, which would slow down other pages.
    pub fn run(&self, on: bool) {
        self.sim.send(Command::Run(on));
    }

    pub fn flow(&self) -> Option<Arc<Snapshot>> {
        self.sim.latest().filter(|s| s.config_id == self.id)
    }

    pub fn stress(&self) -> Option<Arc<StressField>> {
        let result = self.structure.latest().filter(|r| r.id == self.id)?;
        result.outcome.ok()
    }

    /// Whether both the flow and the stress have settled.
    pub fn settled(&self) -> bool {
        self.stress().is_some() && self.flow().is_some_and(|f| f.step >= self.steady)
    }

    /// The flight has jumped to another condition, so the flow has to settle again.
    pub fn disturb(&mut self) {
        self.steady = self.flow().map_or(0, |f| f.step) + STEADY;
    }

    /// Passes the present flight condition on to the flow, and the latest flow to the structure.
    ///
    /// The first settled flow in `level` flight becomes the reference.
    pub fn follow(&mut self, now: &Sample, level: bool) {
        if self.steered.elapsed() >= STEER {
            self.steered = Instant::now();
            let maneuver = Maneuver::new(&now.state, &now.controls);
            self.sim.send(Command::Steer(maneuver));
        }
        let Some(flow) = self.flow() else { return };
        if matches!(flow.status, Status::Failed(_)) {
            self.sim.send(Command::Reset);
            self.sim.send(Command::Run(true));
            return;
        }
        let stress = self.stress();
        let known = address(stress.as_ref());
        let waiting = self.asked.is_some_and(|a| a.1 == known);
        let fresh = self.asked.is_none_or(|a| a.0 != flow.step);
        if flow.step >= SETTLED && !waiting && fresh {
            self.structure.send(Request {
                id: self.id,
                aircraft: Arc::clone(&self.spec),
                surface: Arc::clone(&self.surface),
                exposed: Arc::clone(&flow.exposed),
                state: flow.surface.clone(),
                mach: now.state.mach(),
                altitude: now.state.altitude(),
                loads: LoadChoice {
                    air: true,
                    cabin_pressure: true,
                },
            });
            self.asked = Some((flow.step, known));
        }
        if self.reference.is_none() && level && flow.step >= self.steady {
            self.set_reference();
        }
    }

    /// Later results are compared with the present ones.
    pub fn set_reference(&mut self) {
        if let (Some(flow), Some(stress)) = (self.flow(), self.stress()) {
            self.reference = Some(Reference {
                surface: flow.surface.clone(),
                stress: stress.stress.clone(),
            });
        }
    }
}
