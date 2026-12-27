#![allow(clippy::unwrap_used, reason = "a failed setup should fail the test")]

use glam::Vec3;
use sim_core::embed::Embedding;
use sim_core::fluid::*;
use sim_core::grid::{Axis, Grid};
use std::sync::Arc;

fn solver<S: Scheme>(grid: Grid, cfg: FlowConfig) -> Euler<S> {
    let embed = Embedding::empty(&grid);
    Euler::new(Arc::new(grid), Arc::new(embed), cfg).unwrap()
}

fn tube_config() -> FlowConfig {
    FlowConfig {
        freestream: Freestream {
            mach: 0.0,
            alpha_deg: 0.0,
            beta_deg: 0.0,
        },
        boundary: [Boundary::Extrapolate; 6],
        time_step: TimeStep::Global,
        cfl: 0.8,
        startup_steps: 0,
    }
}

/// `n` cells over [0, 1] along `axis` and 8 across.
fn tube(axis: usize, n: usize) -> Grid {
    let make = |a: usize| {
        if a == axis {
            Axis::uniform(0.0, 1.0, n)
        } else {
            Axis::uniform(0.0, 8.0 / n as f32, 8)
        }
    };
    Grid {
        x: make(0),
        y: make(1),
        z: make(2),
    }
}

fn advance_to<S: Scheme>(s: &mut Euler<S>, end: f32) {
    let mut t = 0.0;
    #[allow(
        clippy::while_float,
        reason = "the last step is capped to land on `end`"
    )]
    while t < end - 1e-6 {
        t = s.step_capped(end - t).unwrap().time;
    }
}

fn freestream_is_preserved<S: Scheme>() {
    let grid = Grid::around(Vec3::ZERO, Vec3::new(4.0, 2.0, 1.0), 4.0, 60_000);
    for startup_steps in [0, 50] {
        let fs = Freestream {
            mach: 0.78,
            alpha_deg: 3.0,
            beta_deg: 2.0,
        };
        let mut s = solver::<S>(
            grid.clone(),
            FlowConfig {
                startup_steps,
                ..FlowConfig::aircraft(fs)
            },
        );
        for _ in 0..50 {
            s.step().unwrap();
        }
        let want = fs.prim().to_cons();
        let [nx, ny, nz] = grid.dims();
        let mut worst = 0.0_f32;
        for (i, j, k) in (0..nx * ny * nz).map(|c| (c % nx, c / nx % ny, c / nx / ny)) {
            let got = s.prim(grid.index(i, j, k)).to_cons();
            worst = (0..5).fold(worst, |w, v| w.max((got[v] - want[v]).abs()));
        }
        assert!(worst < 2e-5, "startup {startup_steps}: {worst}");
    }
}

/// Mean absolute density error along the tube axis.
fn density_error<S: Scheme>(
    axis: usize,
    n: usize,
    end: f32,
    start: impl Fn(f32) -> Prim<f32>,
    exact: impl Fn(f32) -> f32,
) -> f32 {
    let grid = tube(axis, n);
    let mut s = solver::<S>(grid.clone(), tube_config());
    s.set_state(|p| start(p[axis]));
    advance_to(&mut s, end);
    (0..n)
        .map(|i| {
            let mut c = [4; 3];
            c[axis] = i;
            let rho = s.prim(grid.index(c[0], c[1], c[2])).rho;
            (rho - exact(grid.axis(axis).center(i))).abs()
        })
        .sum::<f32>()
        / n as f32
}

fn sod<S: Scheme>(axis: usize) -> f32 {
    let l = Prim {
        rho: 1.0,
        vel: [0.0; 3],
        p: 1.0,
    };
    let r = Prim {
        rho: 0.125,
        vel: [0.0; 3],
        p: 0.1,
    };
    density_error::<S>(
        axis,
        200,
        0.2,
        |x| if x < 0.5 { l } else { r },
        |x| exact_riemann(l, r, (x - 0.5) / 0.2).rho,
    )
}

/// Convergence order for a density bump carried by a uniform flow.
fn observed_order<S: Scheme>() -> f32 {
    let bump = |x: f32| 0.1_f32.mul_add((-((x - 0.35) / 0.06).powi(2) / 2.0).exp(), 1.0);
    let error = |n| {
        density_error::<S>(
            0,
            n,
            0.4,
            |x| Prim {
                rho: bump(x),
                vel: [0.5, 0.0, 0.0],
                p: 1.0 / GAMMA,
            },
            |x| bump(x - 0.2),
        )
    };
    let (coarse, fine): (f32, f32) = (error(64), error(128));
    println!("errors {coarse:e} {fine:e}");
    (coarse / fine).log2()
}

#[test]
fn fvm_freestream() {
    freestream_is_preserved::<Fvm>();
}

#[test]
fn fdm_freestream() {
    freestream_is_preserved::<Fdm>();
}

#[test]
fn fvm_sod_all_axes() {
    let e = [0, 1, 2].map(sod::<Fvm>);
    println!("{e:?}");
    assert!(e[0] < 0.010, "{e:?}");
    assert!(
        (e[0] - e[1]).abs() < 1e-4 && (e[0] - e[2]).abs() < 1e-4,
        "{e:?}"
    );
}

#[test]
fn fdm_sod_all_axes() {
    let e = [0, 1, 2].map(sod::<Fdm>);
    println!("{e:?}");
    assert!(e[0] < 0.020, "{e:?}");
    assert!(
        (e[0] - e[1]).abs() < 1e-4 && (e[0] - e[2]).abs() < 1e-4,
        "{e:?}"
    );
}

#[test]
fn schemes_reach_expected_order() {
    let (fvm, fdm) = (observed_order::<Fvm>(), observed_order::<Fdm>());
    println!("fvm {fvm} fdm {fdm}");
    assert!(fvm > 1.5, "{fvm}");
    assert!(fdm > 2.5, "{fdm}");
}

#[test]
fn result_does_not_depend_on_thread_count() {
    let run = |threads: usize| {
        let pool = rayon::ThreadPoolBuilder::new()
            .num_threads(threads)
            .build()
            .unwrap();
        pool.install(|| {
            let grid = Grid::around(Vec3::ZERO, Vec3::new(4.0, 2.0, 1.0), 4.0, 60_000);
            let fs = Freestream {
                mach: 0.5,
                alpha_deg: 2.0,
                beta_deg: 0.0,
            };
            let mut s = solver::<Fvm>(
                grid.clone(),
                FlowConfig {
                    startup_steps: 0,
                    ..FlowConfig::aircraft(fs)
                },
            );
            s.set_state(|p| {
                let mut q = fs.prim();
                q.p *= 0.2_f32.mul_add((-(p - Vec3::splat(1.0)).length_squared()).exp(), 1.0);
                q
            });
            let last = (0..20)
                .map(|_| s.step().unwrap().density_residual)
                .last()
                .unwrap();
            let bits: Vec<_> = (0..grid.x.n())
                .map(|i| {
                    s.prim(grid.index(i, 3, grid.z.n() / 2))
                        .to_cons()
                        .map(f32::to_bits)
                })
                .collect();
            (last.to_bits(), bits)
        })
    };
    assert!(run(1) == run(8));
}

#[test]
fn memory_budget() {
    let grid = Grid::around(
        Vec3::new(0.0, -17.2, 0.0),
        Vec3::new(39.5, 17.2, 12.0),
        39.5,
        1_500_000,
    );
    let (cells, padded) = (grid.cells(), grid.padded_len());
    let s = solver::<Fvm>(
        grid,
        FlowConfig::aircraft(Freestream {
            mach: 0.5,
            alpha_deg: 0.0,
            beta_deg: 0.0,
        }),
    );
    assert!(s.bytes() as f64 / padded as f64 <= 70.0);
    let ratio = estimate_bytes(cells) as f64 / s.bytes() as f64;
    assert!((0.95..1.05).contains(&ratio), "{ratio}");
}

#[test]
fn impossible_allocation_is_an_error() {
    assert!(matches!(
        Field::try_new(usize::MAX / 64),
        Err(SimError::OutOfMemory { .. })
    ));
}
