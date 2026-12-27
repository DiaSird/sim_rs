#![allow(clippy::unwrap_used, reason = "a failed setup should fail the test")]

use glam::{Vec3, vec3};
use sim_core::aircraft::{AircraftSpec, Catalog, Dim, LiftingSurface};
use sim_core::embed::Embedding;
use sim_core::fluid::*;
use sim_core::geometry::{Part, SurfaceModel, TriMesh, build_surface, build_wing};
use sim_core::grid::{Axis, Grid};
use std::sync::Arc;

struct Run {
    model: SurfaceModel,
    exposed: Vec<Vec<bool>>,
    cp: Vec<Vec<f32>>,
    forces: Forces,
    first_residual: f32,
    last_residual: f32,
}

fn run<S: Scheme>(model: SurfaceModel, grid: Grid, fs: Freestream, steps: u32) -> Run {
    let embed = Arc::new(Embedding::new(&grid, &model));
    let spacing = grid.spacing();
    let mut s =
        Euler::<S>::new(Arc::new(grid), Arc::clone(&embed), FlowConfig::aircraft(fs)).unwrap();
    let mut peak = 0.0_f32;
    let mut last_residual = 0.0;
    for _ in 0..steps {
        last_residual = s.step().unwrap().density_residual;
        peak = peak.max(last_residual);
    }
    let sampler = SurfaceSampler::new(&model, &embed, spacing);
    let cp = sampler.sample(&s, &fs).cp;
    let forces = forces(&model, &sampler, &cp, &fs);
    Run {
        exposed: sampler.exposed().to_vec(),
        model,
        cp,
        forces,
        first_residual: peak,
        last_residual,
    }
}

fn single(part: TriMesh, reference_area: f32) -> SurfaceModel {
    let (lo, hi) = part.bounds();
    SurfaceModel {
        length: hi.x - lo.x,
        parts: vec![part],
        reference_area,
    }
}

/// Area-weighted mean pressure over exposed triangles whose normal passes `side`.
fn mean_cp(r: &Run, part: usize, side: impl Fn(Vec3) -> bool) -> f32 {
    let mesh = &r.model.parts[part];
    let (mut sum, mut area) = (0.0, 0.0);
    for t in 0..mesh.triangles.len() {
        if r.exposed[part][t] && side(mesh.normal(t)) {
            let a = mesh.area_vector(t).length();
            sum = a.mul_add(r.cp[part][t], sum);
            area += a;
        }
    }
    sum / area
}

fn stagnation<S: Scheme>() {
    let model = single(TriMesh::sphere(Vec3::ZERO, 1.0, 48), std::f32::consts::PI);
    let grid = Grid::around(vec3(-1.0, -1.0, -1.0), vec3(1.0, 1.0, 1.0), 2.0, 100_000);
    let r = run::<S>(
        model,
        grid,
        Freestream {
            mach: 0.3,
            alpha_deg: 0.0,
            beta_deg: 0.0,
        },
        1500,
    );
    let max = r.cp[0].iter().copied().fold(f32::MIN, f32::max);
    println!("max cp {max}");
    assert!((0.85..1.15).contains(&max), "{max}");
}

#[test]
fn sphere_stagnation_pressure_fvm() {
    stagnation::<Fvm>();
}

#[test]
fn sphere_stagnation_pressure_fdm() {
    stagnation::<Fdm>();
}

fn plate<S: Scheme>() {
    let h = 0.1;
    let mesh = TriMesh::cuboid(vec3(-0.1 * h, -0.5, -0.5), vec3(0.1 * h, 0.5, 0.5));
    let grid = Grid {
        x: Axis::uniform(-2.0, 2.0, 40),
        y: Axis::uniform(-2.0, 2.0, 40),
        z: Axis::uniform(-2.0, 2.0, 40),
    };
    let r = run::<S>(
        single(mesh, 1.0),
        grid,
        Freestream {
            mach: 0.3,
            alpha_deg: 0.0,
            beta_deg: 0.0,
        },
        500,
    );
    let (front, back) = (
        mean_cp(&r, 0, |n| n.x < -0.9),
        mean_cp(&r, 0, |n| n.x > 0.9),
    );
    println!("front {front} back {back}");
    assert!(front > 0.5 && back < 0.0, "{front} {back}");
}

#[test]
fn thin_plate_separates_pressure_fvm() {
    plate::<Fvm>();
}

#[test]
fn thin_plate_separates_pressure_fdm() {
    plate::<Fdm>();
}

fn symmetric_wing() -> TriMesh {
    let d = |value: f64| Dim {
        value,
        source: "test".into(),
        estimated: false,
    };
    let s = LiftingSurface {
        root_x: d(0.0),
        root_z: d(0.0),
        semi_span: d(5.0),
        root_chord: d(1.0),
        tip_chord: d(1.0),
        kink: None,
        sweep_deg: d(0.0),
        dihedral_deg: d(0.0),
        root_tc: d(0.12),
        tip_tc: d(0.12),
        camber: d(0.0),
        root_incidence_deg: d(0.0),
        tip_incidence_deg: d(0.0),
    };
    build_wing(&s, Part::Wing)
}

fn lift<S: Scheme>() {
    let cl = [-4.0, 0.0, 4.0].map(|alpha_deg| {
        let right = symmetric_wing();
        let parts = vec![right.mirrored(), right];
        let model = SurfaceModel {
            parts,
            reference_area: 10.0,
            length: 1.0,
        };
        let (lo, hi) = model.bounds();
        // Symmetric about z = 0, so zero incidence must give zero lift.
        let grid = Grid::around(lo, hi, 2.0, 300_000);
        run::<S>(
            model,
            grid,
            Freestream {
                mach: 0.5,
                alpha_deg,
                beta_deg: 0.0,
            },
            2000,
        )
        .forces
        .cl
    });
    println!("cl {cl:?}");
    assert!(cl[0] < -0.1 && cl[2] > 0.1, "{cl:?}");
    assert!(cl[1].abs() < 0.01 && (cl[0] + cl[2]).abs() < 0.02, "{cl:?}");
}

#[test]
fn lift_follows_angle_of_attack_fvm() {
    lift::<Fvm>();
}

#[test]
fn lift_follows_angle_of_attack_fdm() {
    lift::<Fdm>();
}

fn cruise<S: Scheme>(spec: &AircraftSpec) -> Run {
    let model = build_surface(spec);
    let (lo, hi) = model.bounds();
    let grid = Grid::around(lo, hi, model.length, 300_000);
    let r = run::<S>(
        model,
        grid,
        Freestream {
            mach: 0.78,
            alpha_deg: 2.0,
            beta_deg: 0.0,
        },
        500,
    );
    println!(
        "{} {:?} residual {:e} -> {:e}",
        spec.id, r.forces, r.first_residual, r.last_residual
    );
    assert!(r.forces.cl > 0.0, "{} {:?}", spec.id, r.forces);
    assert!(
        r.last_residual <= r.first_residual / 10.0,
        "{} {} {}",
        spec.id,
        r.first_residual,
        r.last_residual
    );
    r
}

/// Every aircraft settles, lifts, and has lower pressure above the wing than below it.
fn cruise_all<S: Scheme>() {
    for spec in Catalog::load(None).aircraft {
        let r = cruise::<S>(&spec);
        let (upper, lower) = (
            mean_cp(&r, 1, |n| n.z > 0.5),
            mean_cp(&r, 1, |n| n.z < -0.5),
        );
        println!("  upper {upper} lower {lower}");
        assert!(lower - upper > 0.05, "{} {upper} {lower}", spec.id);
    }
}

#[test]
fn aircraft_run_at_cruise_fvm() {
    cruise_all::<Fvm>();
}

#[test]
fn aircraft_run_at_cruise_fdm() {
    cruise_all::<Fdm>();
}
