//! Measures the flow solvers on every aircraft and reports whether they stay stable.
//!
//! `cargo run --release -p sim_core --example bench -- [steps] [mach] [alpha] [beta]`

use sim_core::aircraft::Catalog;
use sim_core::embed::Embedding;
use sim_core::fluid::{
    Euler, Fdm, FlowConfig, FluidSolver, Freestream, Fvm, Scheme, SurfaceSampler, forces,
};
use sim_core::geometry::{SurfaceModel, build_surface};
use sim_core::grid::Grid;
use sim_core::sim::Quality;
use std::sync::Arc;
use std::time::Instant;

fn run<S: Scheme>(name: &str, model: &SurfaceModel, grid: Grid, flow: Freestream, steps: u32) {
    let embed = Arc::new(Embedding::new(&grid, model));
    let sampler = SurfaceSampler::new(model, &embed, grid.spacing());
    let cells = grid.cells();
    let solver = Euler::<S>::new(Arc::new(grid), embed, FlowConfig::aircraft(flow));
    let mut solver = match solver {
        Ok(s) => s,
        Err(e) => return println!("{name}: {e}"),
    };
    let start = Instant::now();
    let mut residual = 0.0;
    for _ in 0..steps {
        match solver.step() {
            Ok(info) => residual = info.density_residual,
            Err(e) => return println!("{name}: {e}"),
        }
    }
    let rate = f64::from(steps) / start.elapsed().as_secs_f64();
    let cp = sampler.sample(&solver, &flow).cp;
    let lift = forces(model, &sampler, &cp, &flow).cl;
    println!(
        "{name}: {:.2} M cells, {rate:.1} steps/s, {:.0} MB, residual {residual:.1e}, lift {lift:.3}",
        cells as f64 / 1e6,
        solver.bytes() as f64 / 1e6,
    );
}

fn main() {
    let numbers: Vec<f32> = std::env::args()
        .skip(1)
        .filter_map(|a| a.parse().ok())
        .collect();
    let number = |i: usize, default: f32| numbers.get(i).copied().unwrap_or(default);
    let steps = number(0, 100.0) as u32;
    let flow = Freestream {
        mach: number(1, 0.78),
        alpha_deg: number(2, 2.0),
        beta_deg: number(3, 0.0),
    };
    for spec in Catalog::load(None).aircraft {
        let model = build_surface(&spec);
        let (lo, hi) = model.bounds();
        let grid = Grid::around(lo, hi, model.length, Quality::Interactive.target_cells());
        run::<Fdm>(
            &format!("{} FDM", spec.id),
            &model,
            grid.clone(),
            flow,
            steps,
        );
        run::<Fvm>(&format!("{} FVM", spec.id), &model, grid, flow, steps);
    }
}
