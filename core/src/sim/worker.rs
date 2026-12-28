use super::{
    Command, Domain, Maneuver, Method, Quantity, Shared, SimConfig, Slice, SliceRequest, Snapshot,
    Status, mark,
};
use crate::embed::{Embedding, flag};
use crate::flight::AeroModel;
use crate::fluid::{
    Euler, Fdm, FlowConfig, FluidSolver, Forces, Fvm, SimError, SurfaceSampler, SurfaceState,
    estimate_bytes, forces,
};
use crate::geometry::{SurfaceModel, build_controlled, build_surface};
use crate::grid::{Grid, NG};
use glam::Vec3;
use std::collections::HashSet;
use std::sync::mpsc::{Receiver, TryRecvError};
use std::sync::{Arc, PoisonError};
use std::time::{Duration, Instant};

/// Memory the flow solver may use.
const MEMORY_LIMIT: usize = 4_000_000_000;
/// Shortest time between snapshots while running.
const PUBLISH_INTERVAL: Duration = Duration::from_millis(33);

struct Case {
    model: Arc<SurfaceModel>,
    grid: Arc<Grid>,
    embed: Arc<Embedding>,
    walls: Arc<Vec<[Vec3; 4]>>,
    /// Centre of gravity, about which the aircraft turns.
    center: Vec3,
    sampler: SurfaceSampler,
    solver: Box<dyn FluidSolver>,
}

pub(super) struct Worker<F> {
    inbox: Receiver<Command>,
    latest: Shared,
    on_update: F,
    id: u64,
    config: Option<SimConfig>,
    /// The configuration changed and `case` is out of date.
    stale: bool,
    case: Option<Case>,
    slice: SliceRequest,
    running: bool,
    error: Option<SimError>,
    step: u64,
    residual: f32,
    /// Start of the current speed measurement and the step count at that time.
    timer: (Instant, u64),
    steps_per_second: f32,
}

impl<F: Fn()> Worker<F> {
    pub fn new(inbox: Receiver<Command>, latest: Shared, on_update: F) -> Self {
        Self {
            inbox,
            latest,
            on_update,
            id: 0,
            config: None,
            stale: false,
            case: None,
            slice: SliceRequest {
                axis: 1,
                position: 0.0,
                quantity: Quantity::Pressure,
            },
            running: false,
            error: None,
            step: 0,
            residual: 0.0,
            timer: (Instant::now(), 0),
            steps_per_second: 0.0,
        }
    }

    /// Loops until the handle is dropped. A configuration that arrives while another is being
    /// built is read before anything is published, so outdated results are never shown.
    pub fn run(mut self) {
        let mut changed = false;
        let mut published = Instant::now();
        loop {
            let busy = self.stale || changed || (self.running && self.case.is_some());
            if !busy {
                match self.inbox.recv() {
                    Ok(c) => {
                        self.apply(c);
                        changed = true;
                    }
                    Err(_) => return,
                }
            }
            loop {
                match self.inbox.try_recv() {
                    Ok(c) => {
                        changed |= !matches!(c, Command::Steer(_));
                        self.apply(c);
                    }
                    Err(TryRecvError::Empty) => break,
                    Err(TryRecvError::Disconnected) => return,
                }
            }
            if self.stale {
                self.rebuild();
                changed = true;
                continue;
            }
            if self.running {
                self.advance();
            }
            if !self.running || changed || published.elapsed() >= PUBLISH_INTERVAL {
                self.publish();
                published = Instant::now();
                changed = false;
            }
        }
    }

    fn apply(&mut self, command: Command) {
        match command {
            Command::Configure { id, config } => {
                self.id = id;
                let mut config = *config;
                config.flow = config.allowed_flow(config.flow);
                self.config = Some(config);
                self.stale = true;
            }
            Command::SetFlow(flow) => {
                let Some(config) = &mut self.config else {
                    return;
                };
                config.flow = config.allowed_flow(flow);
                if let Some(case) = &mut self.case {
                    case.solver.set_freestream(config.flow);
                }
            }
            Command::Steer(maneuver) => self.steer(maneuver),
            Command::SetSlice(slice) => self.slice = slice,
            Command::Run(run) => {
                self.running = run && self.error.is_none();
                self.timer = (Instant::now(), self.step);
                self.steps_per_second = 0.0;
            }
            Command::Reset => self.restart(),
            #[cfg(test)]
            Command::Corrupt => {
                if let Some(case) = &mut self.case {
                    case.solver.corrupt();
                }
            }
        }
    }

    fn steer(&mut self, maneuver: Maneuver) {
        let Some(config) = &mut self.config else {
            return;
        };
        config.flow = config.allowed_flow(maneuver.flow);
        if let Some(case) = self.case.as_mut().filter(|_| !self.stale) {
            let controlled = build_controlled(&config.aircraft, &maneuver.deflection);
            let walls = case.embed.moving(&controlled, maneuver.rates, case.center);
            case.solver.steer(config.flow, walls);
        }
    }

    fn clear_progress(&mut self) {
        self.error = None;
        self.step = 0;
        self.residual = 0.0;
        self.steps_per_second = 0.0;
        self.timer = (Instant::now(), 0);
    }

    fn restart(&mut self) {
        self.clear_progress();
        let (Some(case), Some(config)) = (&mut self.case, &self.config) else {
            self.stale = self.config.is_some();
            return;
        };
        match new_solver(config, &case.grid, &case.embed) {
            Ok(solver) => case.solver = solver,
            Err(e) => self.fail(e),
        }
    }

    fn rebuild(&mut self) {
        self.stale = false;
        self.case = None;
        self.clear_progress();
        self.publish_as(Status::Building);
        let Some(config) = &self.config else { return };
        match build(config) {
            Ok(case) => self.case = Some(case),
            Err(e) => self.fail(e),
        }
        self.timer = (Instant::now(), 0);
    }

    fn fail(&mut self, error: SimError) {
        self.error = Some(error);
        self.running = false;
    }

    fn advance(&mut self) {
        let Some(case) = &mut self.case else { return };
        match case.solver.step() {
            Ok(info) => {
                self.step = info.step;
                self.residual = info.density_residual;
            }
            Err(e) => self.fail(e),
        }
        let elapsed = self.timer.0.elapsed().as_secs_f32();
        if elapsed >= 0.5 {
            self.steps_per_second = self.step.saturating_sub(self.timer.1) as f32 / elapsed;
            self.timer = (Instant::now(), self.step);
        }
    }

    fn publish(&self) {
        self.publish_as(match (&self.error, self.running) {
            (Some(e), _) => Status::Failed(e.clone()),
            (None, true) => Status::Running,
            (None, false) => Status::Paused,
        });
    }

    fn publish_as(&self, status: Status) {
        let mut snapshot = Snapshot {
            config_id: self.id,
            status,
            model: None,
            exposed: Arc::default(),
            walls: Arc::default(),
            spacing: 0.0,
            dims: [0; 3],
            surface: SurfaceState::default(),
            slice: None,
            step: self.step,
            residual: self.residual,
            forces: Forces::default(),
            steps_per_second: self.steps_per_second,
            cells: 0,
            bytes: 0,
        };
        if let (Some(case), Some(config)) = (&self.case, &self.config) {
            snapshot.surface = case.sampler.sample(&*case.solver, &config.flow);
            snapshot.forces = forces(
                &case.model,
                &case.sampler,
                &snapshot.surface.cp,
                &config.flow,
            );
            snapshot.slice = Some(cut(case, &self.slice, config));
            snapshot.model = Some(Arc::clone(&case.model));
            snapshot.exposed = Arc::clone(case.sampler.exposed());
            snapshot.walls = Arc::clone(&case.walls);
            snapshot.spacing = case.grid.spacing();
            snapshot.dims = case.grid.dims();
            snapshot.cells = case.grid.cells();
            snapshot.bytes = case.solver.bytes();
        }
        *self.latest.lock().unwrap_or_else(PoisonError::into_inner) = Some(Arc::new(snapshot));
        (self.on_update)();
    }
}

fn build(config: &SimConfig) -> Result<Case, SimError> {
    let needed_bytes = estimate_bytes(config.cells);
    if needed_bytes > MEMORY_LIMIT {
        return Err(SimError::TooLarge {
            needed_bytes,
            limit_bytes: MEMORY_LIMIT,
        });
    }
    let model = Arc::new(build_surface(&config.aircraft));
    let (lo, hi) = model.bounds();
    let whole = Grid::with_extent(lo, hi, model.length, config.cells, config.extent);
    let grid = Arc::new(match config.domain {
        Domain::Full => whole,
        Domain::Half => whole.right_half(),
    });
    let embed = Arc::new(Embedding::new(&grid, &model));
    let sampler = match config.domain {
        Domain::Full => SurfaceSampler::new(&model, &embed, grid.spacing()),
        Domain::Half => SurfaceSampler::mirrored(&model, &embed, grid.spacing()),
    };
    let solver = new_solver(config, &grid, &embed)?;
    let walls = Arc::new(wall_faces(&grid, &embed, config.domain == Domain::Half));
    let center = Vec3::X * AeroModel::new(&config.aircraft).center_x as f32;
    Ok(Case {
        walls,
        center,
        model,
        grid,
        embed,
        sampler,
        solver,
    })
}

fn new_solver(
    config: &SimConfig,
    grid: &Arc<Grid>,
    embed: &Arc<Embedding>,
) -> Result<Box<dyn FluidSolver>, SimError> {
    let (grid, embed, flow) = (
        Arc::clone(grid),
        Arc::clone(embed),
        match config.domain {
            Domain::Full => FlowConfig::aircraft(config.flow),
            Domain::Half => FlowConfig::right_half(config.flow),
        },
    );
    Ok(match config.method {
        Method::Fdm => Box::new(Euler::<Fdm>::new(grid, embed, flow)?),
        Method::Fvm => Box::new(Euler::<Fvm>::new(grid, embed, flow)?),
    })
}

/// The cell faces that separate the flow from the body, each once.
fn wall_faces(grid: &Grid, embed: &Embedding, half: bool) -> Vec<[Vec3; 4]> {
    let stride = grid.stride();
    let mut seen = HashSet::new();
    let mut faces = Vec::new();
    for w in &embed.walls {
        let (axis, cell) = (w.axis as usize, w.cell as usize);
        let lower = if w.plus { cell } else { cell - stride[axis] };
        if !seen.insert((lower, axis)) {
            continue;
        }
        let at = [
            cell % stride[1] - NG,
            cell % stride[2] / stride[1] - NG,
            cell / stride[2] - NG,
        ];
        let (b, c) = [(1, 2), (0, 2), (0, 1)][axis];
        let corner = |db: usize, dc: usize| {
            let mut p = Vec3::ZERO;
            p[axis] = grid.axis(axis).faces[at[axis] + usize::from(w.plus)];
            p[b] = grid.axis(b).faces[at[b] + db];
            p[c] = grid.axis(c).faces[at[c] + dc];
            p
        };
        let face = [corner(0, 0), corner(1, 0), corner(1, 1), corner(0, 1)];
        faces.push(face);
        if half {
            faces.push(face.map(|p| p.with_y(-p.y)));
        }
    }
    faces
}

/// Reads a plane of cells. In a half domain the other side is filled in by symmetry.
fn cut(case: &Case, request: &SliceRequest, config: &SimConfig) -> Slice {
    let grid = &case.grid;
    let axis = request.axis.min(2);
    let (b, c) = [(1, 2), (0, 2), (0, 1)][axis];
    let half = config.domain == Domain::Half;
    let mirrored = half && axis == 1 && request.position < 0.0;
    let wanted = if mirrored {
        -request.position
    } else {
        request.position
    };
    let at = grid.axis(axis).nearest(wanted);
    // Cell index and coordinate along one direction of the plane.
    let along = |a: usize| -> Vec<(usize, f32)> {
        let axis = grid.axis(a);
        let right = (0..axis.n()).map(|i| (i, axis.center(i)));
        if half && a == 1 {
            let left = (0..axis.n()).rev().map(|i| (i, -axis.center(i)));
            left.chain(right).collect()
        } else {
            right.collect()
        }
    };
    let (u, v) = (along(b), along(c));
    let flow = &config.flow;
    let index = |iu: usize, iv: usize| {
        let mut i = [at; 3];
        i[b] = iu;
        i[c] = iv;
        grid.index(i[0], i[1], i[2])
    };
    let mut values = Vec::with_capacity(u.len() * v.len());
    let mut cells = Vec::with_capacity(values.capacity());
    for (row, &(iv, _)) in v.iter().enumerate() {
        for (column, &(iu, _)) in u.iter().enumerate() {
            let cell = index(iu, iv);
            // A wall is stored with the lower of the two cells beside it. The two cells next to
            // a mirror plane are the same one, with no wall between them.
            let wall = |next: Option<&(usize, f32)>, now: usize, axis: usize| {
                next.is_some_and(|&(next, _)| {
                    let lower = if axis == b {
                        index(now.min(next), iv)
                    } else {
                        index(iu, now.min(next))
                    };
                    next != now && case.embed.flags[lower] & flag::wall(axis) != 0
                })
            };
            let mut marks = 0;
            for (bit, on) in [
                (mark::SOLID, case.embed.flags[cell] & flag::SOLID != 0),
                (mark::WALL_U, wall(u.get(column + 1), iu, b)),
                (mark::WALL_V, wall(v.get(row + 1), iv, c)),
            ] {
                marks |= if on { bit } else { 0 };
            }
            cells.push(marks);
            values.push(if case.embed.flags[cell] & flag::SOLID != 0 {
                f32::NAN
            } else {
                let s = case.solver.prim(cell);
                match request.quantity {
                    Quantity::Pressure => s.cp(flow),
                    Quantity::Speed => glam::Vec3::from(s.vel).length(),
                    Quantity::Temperature => s.temperature(),
                }
            });
        }
    }
    let center = grid.axis(axis).center(at);
    let borders = |a: usize| -> Vec<f32> {
        let faces = &grid.axis(a).faces;
        if half && a == 1 {
            let left = faces[1..].iter().rev().map(|y| -y);
            left.chain(faces.iter().copied()).collect()
        } else {
            faces.clone()
        }
    };
    let coordinates = |cells: Vec<(usize, f32)>| cells.into_iter().map(|(_, x)| x).collect();
    Slice {
        axis,
        position: if mirrored { -center } else { center },
        quantity: request.quantity,
        u: coordinates(u),
        v: coordinates(v),
        u_faces: borders(b),
        v_faces: borders(c),
        values,
        cells,
    }
}
