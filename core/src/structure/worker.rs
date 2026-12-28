//! Runs the structural analysis on its own thread, so that neither the flow nor the display waits.

use super::airframe::Airframe;
use super::fem::StructureError;
use super::shell_mesh::ShellMesh;
use crate::aircraft::AircraftSpec;
use crate::flight::atmosphere;
use crate::fluid::SurfaceState;
use crate::geometry::SurfaceModel;
use glam::Vec3;
use std::sync::mpsc::{Receiver, Sender, channel};
use std::sync::{Arc, Mutex, PoisonError};
use std::thread::JoinHandle;

/// Loads to include.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct LoadChoice {
    pub air: bool,
    pub cabin_pressure: bool,
}

/// Everything one analysis needs.
#[derive(Clone)]
pub struct Request {
    /// Echoed in the result. A new id with a new aircraft rebuilds the structure.
    pub id: u64,
    pub aircraft: Arc<AircraftSpec>,
    pub surface: Arc<SurfaceModel>,
    /// Triangles of the surface that touch the flow.
    pub exposed: Arc<Vec<Vec<bool>>>,
    pub state: SurfaceState,
    pub mach: f64,
    pub altitude: f64,
    pub loads: LoadChoice,
}

/// The structure ready for display.
#[derive(Clone, Debug)]
pub struct StressField {
    pub triangles: Vec<[u32; 3]>,
    /// Part of the outer surface model per triangle.
    pub parts: Vec<u16>,
    pub nodes: Vec<Vec3>,
    pub displacement: Vec<Vec3>,
    /// Von Mises stress in MPa per triangle.
    pub stress: Vec<f32>,
    /// Shell elements of the spars and ribs behind the skin, and their stress in MPa.
    pub inner: Vec<[u32; 3]>,
    pub inner_stress: Vec<f32>,
    /// Beam elements: frames, floor beams and joints.
    pub beams: Vec<[u32; 2]>,
    /// Largest stress over the strength of the material.
    pub utilisation: f32,
    /// Lift over weight.
    pub load_factor: f32,
    /// Largest displacement in m.
    pub deflection: f32,
    /// Pressure in the cabin above the outside, in Pa.
    pub cabin_pressure: f32,
}

#[derive(Clone, Debug)]
pub struct StressResult {
    pub id: u64,
    pub outcome: Result<Arc<StressField>, StructureError>,
}

type Shared = Arc<Mutex<Option<StressResult>>>;

/// Owns the thread. Dropping it stops the thread after the current analysis.
pub struct StructureHandle {
    requests: Option<Sender<Request>>,
    latest: Shared,
    thread: Option<JoinHandle<()>>,
}

impl StructureHandle {
    /// `on_update` is called on the thread after every result.
    pub fn spawn(on_update: impl Fn() + Send + 'static) -> Self {
        let (requests, inbox) = channel();
        let latest = Shared::default();
        let shared = Arc::clone(&latest);
        let thread = std::thread::spawn(move || run(&inbox, &shared, on_update));
        Self {
            requests: Some(requests),
            latest,
            thread: Some(thread),
        }
    }

    /// Only the newest waiting request is analysed.
    pub fn send(&self, request: Request) {
        if let Some(requests) = &self.requests {
            let _ = requests.send(request);
        }
    }

    pub fn latest(&self) -> Option<StressResult> {
        self.latest
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .clone()
    }
}

impl Drop for StructureHandle {
    fn drop(&mut self) {
        self.requests = None;
        if let Some(thread) = self.thread.take() {
            let _ = thread.join();
        }
    }
}

fn run(inbox: &Receiver<Request>, latest: &Shared, on_update: impl Fn()) {
    let mut airframe: Option<(u64, Result<Airframe, StructureError>)> = None;
    while let Ok(mut request) = inbox.recv() {
        while let Ok(newer) = inbox.try_recv() {
            request = newer;
        }
        if airframe.as_ref().is_none_or(|a| a.0 != request.id) {
            // Free the old factors before computing new ones.
            drop(airframe.take());
            let built = Airframe::new(&request.aircraft, &request.surface, &request.exposed);
            airframe = Some((request.id, built));
        }
        let Some((id, built)) = &airframe else {
            continue;
        };
        let outcome = match built {
            Ok(a) => Ok(Arc::new(analyse(a, &request))),
            Err(e) => Err(*e),
        };
        *latest.lock().unwrap_or_else(PoisonError::into_inner) =
            Some(StressResult { id: *id, outcome });
        on_update();
    }
}

fn analyse(airframe: &Airframe, request: &Request) -> StressField {
    let air = atmosphere(request.altitude);
    let cabin = atmosphere(request.aircraft.structure.cabin_altitude.value);
    // Below its set altitude the cabin has outside pressure.
    let difference = (cabin.pressure - air.pressure).max(0.0);
    let mut load = if request.loads.air {
        let q = 0.7 * air.pressure * request.mach * request.mach;
        airframe.air_load(&request.state.cp, q)
    } else {
        vec![[0.0; super::DOF]; airframe.mesh().model.nodes.len()]
    };
    if request.loads.cabin_pressure {
        for (l, c) in load.iter_mut().zip(airframe.cabin_load(difference)) {
            for (l, c) in l.iter_mut().zip(c) {
                *l += c;
            }
        }
    }
    let load_factor = airframe.balance(&mut load);
    let u = airframe.solve(&load);
    let mesh: &ShellMesh = airframe.mesh();
    let all = mesh.model.stress(&u);
    let strength = |part: usize| {
        let part = request.surface.parts[part].part;
        request
            .aircraft
            .material(part)
            .map_or(300.0, |m| m.strength.value)
    };
    let mut field = StressField {
        triangles: Vec::new(),
        parts: Vec::new(),
        nodes: mesh.model.nodes.iter().map(glam::DVec3::as_vec3).collect(),
        displacement: u
            .iter()
            .map(|u| Vec3::new(u[0] as f32, u[1] as f32, u[2] as f32))
            .collect(),
        stress: Vec::new(),
        inner: Vec::new(),
        inner_stress: Vec::new(),
        beams: mesh.model.beams.iter().map(|b| b.nodes).collect(),
        utilisation: 0.0,
        load_factor: load_factor as f32,
        deflection: 0.0,
        cabin_pressure: difference as f32,
    };
    for ((shell, role), stress) in mesh.model.shells.iter().zip(&mesh.roles).zip(all) {
        let mpa = stress / 1e6;
        field.utilisation = field.utilisation.max((mpa / strength(role.part)) as f32);
        if role.internal {
            field.inner.push(shell.nodes);
            field.inner_stress.push(mpa as f32);
        } else {
            field.triangles.push(shell.nodes);
            field.parts.push(role.part as u16);
            field.stress.push(mpa as f32);
        }
    }
    field.deflection = field
        .displacement
        .iter()
        .map(|d| d.length())
        .fold(0.0, f32::max);
    field
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::aircraft::Catalog;
    use crate::geometry::build_surface;
    use std::time::{Duration, Instant};

    #[test]
    fn answers_the_newest_request() {
        let spec = Arc::new(Catalog::load(None).aircraft.swap_remove(0));
        let surface = Arc::new(build_surface(&spec));
        let per_triangle = |v: f32| -> Vec<Vec<f32>> {
            surface
                .parts
                .iter()
                .map(|p| vec![v; p.triangles.len()])
                .collect()
        };
        let exposed: Vec<_> = surface
            .parts
            .iter()
            .map(|p| vec![true; p.triangles.len()])
            .collect();
        let request = Request {
            id: 1,
            aircraft: Arc::clone(&spec),
            surface: Arc::clone(&surface),
            exposed: Arc::new(exposed),
            state: SurfaceState {
                cp: per_triangle(0.0),
                speed: per_triangle(0.78),
                temperature: per_triangle(1.0),
            },
            mach: 0.78,
            altitude: 10_668.0,
            loads: LoadChoice {
                air: true,
                cabin_pressure: true,
            },
        };
        let handle = StructureHandle::spawn(|| {});
        handle.send(Request {
            id: 7,
            ..request.clone()
        });
        handle.send(Request { id: 8, ..request });
        let start = Instant::now();
        let field = loop {
            if let Some(r) = handle.latest().filter(|r| r.id == 8) {
                break r.outcome.unwrap();
            }
            assert!(start.elapsed() < Duration::from_secs(60));
            std::thread::sleep(Duration::from_millis(5));
        };
        assert_eq!(field.triangles.len(), field.stress.len());
        assert_eq!(field.inner.len(), field.inner_stress.len());
        assert!(field.inner.len() > 1000 && field.beams.len() > 1000);
        assert!(
            (40e3..60e3).contains(&field.cabin_pressure),
            "{}",
            field.cabin_pressure
        );
        assert!(field.stress.iter().all(|s| s.is_finite()));
        assert!(
            (0.05..1.0).contains(&field.utilisation),
            "{}",
            field.utilisation
        );
    }
}
