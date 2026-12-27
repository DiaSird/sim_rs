//! Compares the solvers with cases that have an exact or a published solution.

mod field;

use crate::detail::{heated_cavity, heated_cavity_field};
use crate::embed::Embedding;
use crate::fluid::{
    Boundary, Euler, Fdm, FlowConfig, FluidSolver, Freestream, Fvm, Prim, Scheme, SimError,
    SurfaceSampler, TimeStep, exact_riemann,
};
use crate::geometry::{SurfaceModel, TriMesh};
use crate::grid::{Axis, Grid};
use crate::sim::Method;
use crate::structure::{DOF, Elastic, Model, Shell, Solver, StructureError};
use glam::{DVec3, Vec3};
use std::f64::consts::{FRAC_PI_2, TAU};
use std::sync::Arc;

pub use field::Field;

#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub enum Case {
    /// Density in a shock tube against the exact solution.
    ShockTube,
    /// Pressure on a sphere against potential flow.
    Sphere,
    /// Stress beside a hole in a stretched plate against Kirsch's solution.
    Hole,
    /// Hoop stress of a cylinder under pressure against `p r / t`.
    Cylinder,
    /// Heat transfer in a heated cavity against published reference values.
    Cavity,
}

impl Case {
    pub const ALL: [Self; 5] = [
        Self::ShockTube,
        Self::Sphere,
        Self::Hole,
        Self::Cylinder,
        Self::Cavity,
    ];

    /// Whether the result depends on the flow method.
    pub const fn uses_flow_method(self) -> bool {
        matches!(self, Self::ShockTube | Self::Sphere)
    }
}

/// Two curves over the same horizontal axis, and the same case in space.
#[derive(Clone, Debug, PartialEq)]
pub struct Comparison {
    pub theory: Vec<[f64; 2]>,
    pub computed: Vec<[f64; 2]>,
    pub field: Field,
}

impl Comparison {
    /// Root-mean-square difference relative to the range of the theory, or to its size where
    /// the theory is constant.
    pub fn error(&self) -> f64 {
        let n = self.theory.len().max(1) as f64;
        let square: f64 = self
            .theory
            .iter()
            .zip(&self.computed)
            .map(|(a, b)| (a[1] - b[1]).powi(2))
            .sum();
        let (lo, hi) = self
            .theory
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| {
                (lo.min(p[1]), hi.max(p[1]))
            });
        let scale = if hi - lo > 0.05 * hi.abs() {
            hi - lo
        } else {
            hi.abs()
        };
        (square / n).sqrt() / scale
    }
}

#[derive(Clone, PartialEq, Debug)]
pub enum TheoryError {
    Flow(SimError),
    Structure(StructureError),
}

impl From<SimError> for TheoryError {
    fn from(e: SimError) -> Self {
        Self::Flow(e)
    }
}

impl From<StructureError> for TheoryError {
    fn from(e: StructureError) -> Self {
        Self::Structure(e)
    }
}

/// Runs a case. Takes between a moment and about half a minute.
pub fn compare(case: Case, method: Method) -> Result<Comparison, TheoryError> {
    Ok(match (case, method) {
        (Case::ShockTube, Method::Fdm) => shock_tube::<Fdm>()?,
        (Case::ShockTube, Method::Fvm) => shock_tube::<Fvm>()?,
        (Case::Sphere, Method::Fdm) => sphere::<Fdm>()?,
        (Case::Sphere, Method::Fvm) => sphere::<Fvm>()?,
        (Case::Hole, _) => hole()?,
        (Case::Cylinder, _) => cylinder()?,
        (Case::Cavity, _) => {
            // G. de Vahl Davis (1983), mean Nusselt number of the hot wall.
            let theory = vec![[3.0, 1.118], [4.0, 2.243], [5.0, 4.519]];
            let mut computed: Vec<_> = theory[..2]
                .iter()
                .map(|p| [p[0], heated_cavity(10.0_f64.powf(p[0]), 32)])
                .collect();
            let (nusselt, temperature) = heated_cavity_field(1e5, 32);
            computed.push([5.0, nusselt]);
            Comparison {
                theory,
                computed,
                field: Field::cavity(&temperature, 32),
            }
        }
    })
}

fn shock_tube<S: Scheme>() -> Result<Comparison, SimError> {
    const END: f32 = 0.2;
    /// Moments recorded for the picture over position and time.
    const ROWS: usize = 40;
    let state = |rho, p| Prim {
        rho,
        vel: [0.0; 3],
        p,
    };
    let (left, right) = (state(1.0, 1.0), state(0.125, 0.1));
    let grid = Grid {
        x: Axis::uniform(0.0, 1.0, 200),
        y: Axis::uniform(0.0, 0.02, 4),
        z: Axis::uniform(0.0, 0.02, 4),
    };
    let config = FlowConfig {
        freestream: Freestream {
            mach: 0.0,
            alpha_deg: 0.0,
            beta_deg: 0.0,
        },
        boundary: [Boundary::Extrapolate; 6],
        time_step: TimeStep::Global,
        cfl: 0.4,
        startup_steps: 0,
    };
    let embed = Embedding::empty(&grid);
    let axis = grid.x.clone();
    let index: Vec<usize> = (0..200).map(|i| grid.index(i, 1, 1)).collect();
    let mut s = Euler::<S>::new(Arc::new(grid), Arc::new(embed), config)?;
    s.set_state(|p| if p.x < 0.5 { left } else { right });
    let density = |s: &Euler<S>| index.iter().map(|&c| s.prim(c).rho).collect::<Vec<_>>();
    let mut rows = vec![density(&s)];
    let mut now = 0.0;
    for row in 1..=ROWS {
        let end = END * row as f32 / ROWS as f32;
        loop {
            now = s.step_capped(end - now)?.time;
            if end - now <= 1e-6 {
                break;
            }
        }
        rows.push(density(&s));
    }
    let field = Field::over_time(&rows, |x, t| {
        exact_riemann(left, right, (x - 0.5) / (t * END).max(1e-9)).rho
    });
    let points = || (0..200).map(|i| f64::from(axis.center(i)));
    Ok(Comparison {
        theory: points()
            .map(|x| {
                [
                    x,
                    f64::from(exact_riemann(left, right, (x as f32 - 0.5) / END).rho),
                ]
            })
            .collect(),
        computed: points()
            .zip(&index)
            .map(|(x, &c)| [x, f64::from(s.prim(c).rho)])
            .collect(),
        field,
    })
}

/// Pressure coefficient over the angle from the front stagnation point in degrees.
fn sphere<S: Scheme>() -> Result<Comparison, SimError> {
    const BANDS: usize = 18;
    let mesh = TriMesh::sphere(Vec3::ZERO, 1.0, 48);
    let grid = Grid::around(Vec3::NEG_ONE, Vec3::ONE, 2.0, 100_000);
    let model = SurfaceModel {
        parts: vec![mesh],
        reference_area: 1.0,
        length: 2.0,
    };
    let fs = Freestream {
        mach: 0.3,
        alpha_deg: 0.0,
        beta_deg: 0.0,
    };
    let embed = Arc::new(Embedding::new(&grid, &model));
    let sampler = SurfaceSampler::new(&model, &embed, grid.spacing());
    let mut s = Euler::<S>::new(Arc::new(grid), embed, FlowConfig::aircraft(fs))?;
    for _ in 0..800 {
        s.step()?;
    }
    let cp = &sampler.sample(&s, &fs).cp[0];
    let mut bands = [(0.0, 0.0); BANDS];
    let mesh = &model.parts[0];
    for (t, cp) in cp.iter().enumerate() {
        let angle = f64::from(-mesh.normal(t).x).clamp(-1.0, 1.0).acos();
        let band = ((angle / std::f64::consts::PI * BANDS as f64) as usize).min(BANDS - 1);
        let area = f64::from(mesh.area_vector(t).length());
        bands[band].0 = f64::mul_add(area, f64::from(*cp), bands[band].0);
        bands[band].1 += area;
    }
    let angle = |i: usize| (i as f64 + 0.5) * 180.0 / BANDS as f64;
    let theory: Vec<f64> = (0..mesh.triangles.len())
        .map(|t| {
            let cos = f64::from(mesh.normal(t).x);
            2.25_f64.mul_add(-cos.mul_add(-cos, 1.0), 1.0)
        })
        .collect();
    let computed: Vec<f64> = cp.iter().map(|&v| f64::from(v)).collect();
    let field = Field::from_triangles(
        mesh.vertices.clone(),
        mesh.triangles.clone(),
        &computed,
        &theory,
        0.0,
    );
    Ok(Comparison {
        field,
        theory: (0..BANDS)
            .map(|i| {
                [
                    angle(i),
                    2.25_f64.mul_add(-angle(i).to_radians().sin().powi(2), 1.0),
                ]
            })
            .collect(),
        computed: bands
            .iter()
            .enumerate()
            .map(|(i, b)| [angle(i), b.0 / b.1])
            .collect(),
    })
}

const STEEL: Elastic = Elastic { e: 200e9, nu: 0.3 };

fn add_cell(m: &mut Model, [a, b, c, d]: [u32; 4], thickness: f64, first: bool) {
    let cells = if first {
        [[a, b, c], [a, c, d]]
    } else {
        [[a, b, d], [b, c, d]]
    };
    m.shells.extend(cells.map(|nodes| Shell {
        nodes,
        material: STEEL,
        skin: thickness,
        bending: thickness,
    }));
}

/// Stress over the remote stress, along the line across the pull, over the distance from the
/// center in hole radii.
fn hole() -> Result<Comparison, StructureError> {
    const N: usize = 64;
    let (outer, t) = (12.0_f64, 0.1);
    let mut m = Model::default();
    for i in 0..=N {
        for j in 0..=N {
            let (s, c) = (FRAC_PI_2 * i as f64 / N as f64).sin_cos();
            let r = (outer / c.max(s)).powf(j as f64 / N as f64);
            m.nodes.push(DVec3::new(r * c, r * s, 0.0));
        }
    }
    let id = |i: usize, j: usize| (i * (N + 1) + j) as u32;
    for i in 0..N {
        for j in 0..N {
            let quad = [id(i, j), id(i + 1, j), id(i + 1, j + 1), id(i, j + 1)];
            add_cell(&mut m, quad, t, (i + j) % 2 == 0);
        }
    }
    for n in 0..m.nodes.len() as u32 {
        m.springs.extend([2, 3, 4, 5].map(|d| (n, d, 1e15)));
    }
    for j in 0..=N {
        m.springs.extend([(id(0, j), 1, 1e15), (id(N, j), 0, 1e15)]);
    }
    let mut load = vec![[0.0; DOF]; m.nodes.len()];
    for i in 0..N / 2 {
        let ends = [id(i, N) as usize, id(i + 1, N) as usize];
        let width = m.nodes[ends[1]].y - m.nodes[ends[0]].y;
        for e in ends {
            load[e][0] += width * t / 2.0;
        }
    }
    let stress = m.stress(&Solver::new(&m)?.solve(&load));
    // The two triangles of the cells next to the line x = 0 average to its middle.
    let row = (N - 1) * N;
    let mut theory = Vec::new();
    let mut computed = Vec::new();
    for j in 0..N {
        let cell = 2 * (row + j);
        let mean = stress[cell..cell + 2].iter().sum::<f64>() / 2.0;
        let corners = m.shells[cell..cell + 2].iter().flat_map(|s| s.nodes);
        let r = corners.map(|n| m.nodes[n as usize].length()).sum::<f64>() / 6.0;
        if r < 6.0 {
            theory.push([r, kirsch(r, FRAC_PI_2)]);
            computed.push([r, mean]);
        }
    }
    let field = Field::around_hole(&m, N + 1, &stress, kirsch);
    Ok(Comparison {
        theory,
        computed,
        field,
    })
}

/// Von Mises stress for a unit remote stress, at distance `r` and `angle` from the pull.
fn kirsch(r: f64, angle: f64) -> f64 {
    let q = 1.0 / (r * r);
    let (sin, cos) = (2.0 * angle).sin_cos();
    let radial = 0.5
        * (3.0 * q)
            .mul_add(q, 4.0_f64.mul_add(-q, 1.0))
            .mul_add(cos, 1.0 - q);
    let hoop = 0.5 * (3.0 * q).mul_add(q, 1.0).mul_add(-cos, 1.0 + q);
    let shear = -0.5 * (3.0 * q).mul_add(-q, 2.0_f64.mul_add(q, 1.0)) * sin;
    crate::structure::von_mises([radial, hoop, shear])
}

/// Hoop stress in MPa over the radius in m, for 55 kPa and a 2 mm skin.
fn cylinder() -> Result<Comparison, StructureError> {
    const N: usize = 48;
    const M: usize = 8;
    let (t, p) = (0.002, 55e3);
    let mut out = Comparison {
        theory: Vec::new(),
        computed: Vec::new(),
        field: Field::default(),
    };
    let mut across = 0.0;
    for radius in [1.0, 1.5, 2.0, 2.5, 3.0] {
        let mut m = Model::default();
        for i in 0..=M {
            for j in 0..N {
                let (s, c) = (TAU * j as f64 / N as f64).sin_cos();
                m.nodes
                    .push(DVec3::new(i as f64 * 0.25, radius * s, radius * c));
            }
        }
        let id = |i: usize, j: usize| (i * N + j % N) as u32;
        let mut load = vec![[0.0; DOF]; m.nodes.len()];
        for i in 0..M {
            for j in 0..N {
                let quad = [id(i, j), id(i + 1, j), id(i + 1, j + 1), id(i, j + 1)];
                add_cell(&mut m, quad, t, true);
                // A quarter of the push on the panel goes to each corner.
                let [a, b, _, d] = quad.map(|n| m.nodes[n as usize]);
                let mut push = (b - a).cross(d - a) * p / 4.0;
                if push.dot(a.with_x(0.0)) < 0.0 {
                    push = -push;
                }
                for n in quad {
                    for (l, f) in load[n as usize].iter_mut().zip(push.to_array()) {
                        *l += f;
                    }
                }
            }
        }
        let (top, bottom, side) = (id(0, 0), id(0, N / 2), id(0, N / 4));
        let supports = [
            (top, 0),
            (top, 1),
            (bottom, 0),
            (bottom, 1),
            (side, 0),
            (side, 2),
        ];
        m.springs.extend(supports.map(|(n, d)| (n, d, 1e15)));
        let stress = m.stress(&Solver::new(&m)?.solve(&load));
        let band = &stress[M / 2 * N * 2..(M / 2 + 1) * N * 2];
        let ideal = p * radius / t / 1e6;
        across += radius;
        out.field.append(&Field::shells(
            &m,
            Vec3::Y * across as f32,
            &stress,
            1e-6,
            ideal,
        ));
        across += radius + 0.5;
        out.theory.push([radius, ideal]);
        out.computed
            .push([radius, band.iter().sum::<f64>() / band.len() as f64 / 1e6]);
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn error(case: Case, method: Method) -> f64 {
        let c = compare(case, method).unwrap();
        assert_eq!(c.theory.len(), c.computed.len());
        let f = &c.field;
        let nodes = f.points.len();
        assert!(nodes > 500 && f.computed.len() == nodes);
        assert!(f.theory.as_ref().is_none_or(|t| t.len() == nodes));
        assert_eq!(f.theory.is_none(), case == Case::Cavity);
        assert!(f.computed.iter().all(|v| v.is_finite()));
        assert!(f.triangles.iter().flatten().all(|&n| (n as usize) < nodes));
        println!("{case:?} {method:?}: {:.1} %", 100.0 * c.error());
        c.error()
    }

    #[test]
    fn solvers_agree_with_theory() {
        for method in [Method::Fdm, Method::Fvm] {
            assert!(error(Case::ShockTube, method) < 0.03);
        }
        assert!(error(Case::Hole, Method::Fdm) < 0.03);
        assert!(error(Case::Cylinder, Method::Fdm) < 0.02);
        assert!(error(Case::Cavity, Method::Fdm) < 0.05);
    }

    #[test]
    fn sphere_pressure_follows_potential_flow() {
        for method in [Method::Fdm, Method::Fvm] {
            assert!(error(Case::Sphere, method) < 0.2);
        }
    }
}
