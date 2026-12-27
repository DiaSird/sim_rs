//! Assembly, factorisation and solution of a shell and beam model.

use super::element::{DOF, Elastic, Section, beam_stiffness, shell_stiffness, shell_stress};
use faer::Side;
use faer::linalg::solvers::Solve as _;
use faer::mat::MatMut;
use faer::sparse::linalg::solvers::Llt;
use faer::sparse::{SparseColMat, Triplet};
use glam::DVec3;
use rayon::prelude::*;

#[derive(Clone, Copy, Debug)]
pub struct Shell {
    pub nodes: [u32; 3],
    pub material: Elastic,
    /// Thickness that carries loads in the plane of the skin.
    pub skin: f64,
    /// Thickness that resists bending.
    pub bending: f64,
}

#[derive(Clone, Copy, Debug)]
pub struct Beam {
    pub nodes: [u32; 2],
    pub material: Elastic,
    pub section: Section,
}

#[derive(Clone, Debug, Default)]
pub struct Model {
    pub nodes: Vec<DVec3>,
    pub shells: Vec<Shell>,
    pub beams: Vec<Beam>,
    /// Node, direction and stiffness of springs to the ground.
    pub springs: Vec<(u32, usize, f64)>,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum StructureError {
    /// Some part of the model can move freely.
    Singular,
    OutOfMemory,
}

impl std::fmt::Display for StructureError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::Singular => "the structure is not held in place",
            Self::OutOfMemory => "not enough memory for the structure",
        })
    }
}

impl std::error::Error for StructureError {}

/// Displacements and rotations of every node.
pub type Displacement = Vec<[f64; DOF]>;

/// A model whose stiffness has been factorised once, so that each load case is cheap.
pub struct Solver {
    factor: Llt<usize, f64>,
    size: usize,
}

type Entry = Triplet<usize, usize, f64>;

fn scatter<const N: usize>(nodes: &[u32], k: &[[f64; N]; N]) -> Vec<Entry> {
    let index = |i: usize| nodes[i / DOF] as usize * DOF + i % DOF;
    let mut out = Vec::with_capacity(N * (N + 1) / 2);
    for (i, row) in k.iter().enumerate() {
        for (j, &value) in row.iter().enumerate() {
            if index(i) >= index(j) {
                out.push(Triplet::new(index(i), index(j), value));
            }
        }
    }
    out
}

impl Solver {
    pub fn new(model: &Model) -> Result<Self, StructureError> {
        let at = |n: u32| model.nodes[n as usize];
        let mut entries: Vec<Entry> = model
            .shells
            .par_iter()
            .flat_map_iter(|s| {
                let k = shell_stiffness(s.nodes.map(at), s.material, s.skin, s.bending);
                scatter(&s.nodes, &k)
            })
            .collect();
        entries.par_extend(model.beams.par_iter().flat_map_iter(|b| {
            scatter(
                &b.nodes,
                &beam_stiffness(b.nodes.map(at), b.material, b.section),
            )
        }));
        for &(node, direction, stiffness) in &model.springs {
            let i = node as usize * DOF + direction;
            entries.push(Triplet::new(i, i, stiffness));
        }
        let size = model.nodes.len() * DOF;
        let matrix = SparseColMat::<usize, f64>::try_new_from_triplets(size, size, &entries)
            .map_err(|_| StructureError::OutOfMemory)?;
        drop(entries);
        let factor = matrix
            .sp_cholesky(Side::Lower)
            .map_err(|_| StructureError::Singular)?;
        Ok(Self { factor, size })
    }

    /// Displacements under nodal forces and moments.
    pub fn solve(&self, load: &[[f64; DOF]]) -> Displacement {
        let mut x = load.concat();
        assert_eq!(x.len(), self.size);
        self.factor
            .solve_in_place(MatMut::from_column_major_slice_mut(&mut x, self.size, 1));
        x.as_chunks::<DOF>().0.to_vec()
    }
}

impl Model {
    /// Von Mises stress of every shell, in Pa.
    pub fn stress(&self, u: &Displacement) -> Vec<f64> {
        self.shells
            .par_iter()
            .map(|s| {
                let p = s.nodes.map(|n| self.nodes[n as usize]);
                let u = s.nodes.map(|n| u[n as usize]);
                shell_stress(p, u, s.material, s.bending)
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::{FRAC_PI_2, TAU};

    const STEEL: Elastic = Elastic { e: 200e9, nu: 0.3 };

    /// Adds two triangles per cell of an `nu` by `nv` grid of nodes.
    fn sheet(
        m: &mut Model,
        id: impl Fn(usize, usize) -> u32,
        nu: usize,
        nv: usize,
        t: f64,
        cross: bool,
    ) {
        for i in 0..nu {
            for j in 0..nv {
                let [a, b, c, d] = [id(i, j), id(i + 1, j), id(i + 1, j + 1), id(i, j + 1)];
                let cells = if !cross || (i + j) % 2 == 0 {
                    [[a, b, c], [a, c, d]]
                } else {
                    [[a, b, d], [b, c, d]]
                };
                for nodes in cells {
                    m.shells.push(Shell {
                        nodes,
                        material: STEEL,
                        skin: t,
                        bending: t,
                    });
                }
            }
        }
    }

    fn fix(m: &mut Model, node: u32, directions: &[usize]) {
        for &d in directions {
            m.springs.push((node, d, 1e15));
        }
    }

    #[test]
    fn clamped_square_plate_matches_series_solution() {
        const N: usize = 16;
        let (side, t, p) = (1.0, 0.01, 1000.0);
        let mut m = Model::default();
        for i in 0..=N {
            for j in 0..=N {
                m.nodes
                    .push(DVec3::new(i as f64, j as f64, 0.0) * side / N as f64);
            }
        }
        let id = |i: usize, j: usize| (i * (N + 1) + j) as u32;
        sheet(&mut m, id, N, N, t, true);
        for i in 0..=N {
            for j in 0..=N {
                if i == 0 || j == 0 || i == N || j == N {
                    fix(&mut m, id(i, j), &[0, 1, 2, 3, 4, 5]);
                }
            }
        }
        let load = vec![[0.0, 0.0, p / (N * N) as f64, 0.0, 0.0, 0.0]; m.nodes.len()];
        let u = Solver::new(&m).unwrap().solve(&load);
        let rigidity = STEEL.e * t.powi(3) / (12.0 * (1.0 - 0.09));
        let exact = 0.001_265 * p * side.powi(4) / rigidity;
        let center = u[id(N / 2, N / 2) as usize][2];
        assert!((center / exact - 1.0).abs() < 0.03, "{center} {exact}");
    }

    #[test]
    fn pressurised_cylinder_has_hoop_stress() {
        const N: usize = 48;
        const M: usize = 12;
        let (radius, length, t, p) = (2.0, 3.0, 0.002, 5e4);
        let mut m = Model::default();
        for i in 0..=M {
            for j in 0..N {
                let a = TAU * j as f64 / N as f64;
                m.nodes.push(DVec3::new(
                    length * i as f64 / M as f64,
                    radius * a.sin(),
                    radius * a.cos(),
                ));
            }
        }
        let id = |i: usize, j: usize| (i * N + j % N) as u32;
        // Equal diagonals give every node the same share of the pressure.
        sheet(&mut m, id, M, N, t, false);
        // Free to grow outwards, held against rigid motion only.
        for (n, d) in [
            (id(0, 0), 0),
            (id(0, 0), 1),
            (id(0, N / 2), 0),
            (id(0, N / 2), 1),
            (id(0, N / 4), 0),
            (id(0, N / 4), 2),
        ] {
            fix(&mut m, n, &[d]);
        }
        let mut load = vec![[0.0; DOF]; m.nodes.len()];
        for s in &m.shells {
            let q = s.nodes.map(|n| m.nodes[n as usize]);
            let mut f = (q[1] - q[0]).cross(q[2] - q[0]) / 6.0 * p;
            if f.dot((q[0] + q[1] + q[2]).with_x(0.0)) < 0.0 {
                f = -f;
            }
            for n in s.nodes {
                for (l, f) in load[n as usize].iter_mut().zip(f.to_array()) {
                    *l += f;
                }
            }
        }
        let stress = m.stress(&Solver::new(&m).unwrap().solve(&load));
        let exact = p * radius / t;
        for s in &stress[M / 2 * N * 2..(M / 2 + 1) * N * 2] {
            assert!((s / exact - 1.0).abs() < 0.05, "{s} {exact}");
        }
    }

    #[test]
    fn beam_cantilever_deflects_as_expected() {
        let direction = DVec3::new(1.0, 2.0, -0.5).normalize();
        let section = Section {
            area: 1e-3,
            inertia: 1e-6,
        };
        let mut m = Model {
            nodes: (0..=4).map(|i| direction * f64::from(i) * 0.5).collect(),
            ..Model::default()
        };
        for i in 0..4 {
            m.beams.push(Beam {
                nodes: [i, i + 1],
                material: STEEL,
                section,
            });
        }
        fix(&mut m, 0, &[0, 1, 2, 3, 4, 5]);
        let side = direction.any_orthonormal_vector();
        let mut load = vec![[0.0; DOF]; 5];
        load[4][..3].copy_from_slice(&(side * 100.0).to_array());
        let u = Solver::new(&m).unwrap().solve(&load)[4];
        let tip = DVec3::new(u[0], u[1], u[2]).dot(side);
        assert!(
            (tip / (100.0 * 8.0 / (3.0 * STEEL.e * 1e-6)) - 1.0).abs() < 1e-3,
            "{tip}"
        );
    }

    /// Peak stress over the remote stress for a hole of radius 1 in a quarter plate.
    fn hole_factor(n: usize) -> f64 {
        let (outer, t) = (12.0_f64, 0.1);
        let mut m = Model::default();
        for i in 0..=n {
            for j in 0..=n {
                let a = FRAC_PI_2 * i as f64 / n as f64;
                let (c, s) = (a.cos(), a.sin());
                let edge = outer / c.max(s);
                let r = edge.powf(j as f64 / n as f64);
                m.nodes.push(DVec3::new(r * c, r * s, 0.0));
            }
        }
        let id = |i: usize, j: usize| (i * (n + 1) + j) as u32;
        sheet(&mut m, id, n, n, t, true);
        for i in 0..m.nodes.len() as u32 {
            fix(&mut m, i, &[2, 3, 4, 5]);
        }
        for j in 0..=n {
            fix(&mut m, id(0, j), &[1]);
            fix(&mut m, id(n, j), &[0]);
        }
        // Unit tension along x on the edge x = outer.
        let mut load = vec![[0.0; DOF]; m.nodes.len()];
        for i in 0..n / 2 {
            let ends = [id(i, n) as usize, id(i + 1, n) as usize];
            let width = m.nodes[ends[1]].y - m.nodes[ends[0]].y;
            for e in ends {
                load[e][0] += width * t / 2.0;
            }
        }
        m.stress(&Solver::new(&m).unwrap().solve(&load))
            .into_iter()
            .fold(0.0, f64::max)
    }

    #[test]
    fn stress_at_a_hole_approaches_three() {
        let factors = [16, 32, 64].map(hole_factor);
        println!("{factors:?}");
        assert!(
            factors[0] < factors[1] && factors[1] < factors[2],
            "{factors:?}"
        );
        // A plate 12 times wider than the hole peaks slightly above the infinite one.
        assert!((2.85..3.1).contains(&factors[2]), "{factors:?}");
    }

    #[test]
    fn loose_model_is_reported() {
        let mut m = Model {
            nodes: vec![DVec3::ZERO, DVec3::X, DVec3::Y, DVec3::ONE],
            ..Model::default()
        };
        m.shells.push(Shell {
            nodes: [0, 1, 2],
            material: STEEL,
            skin: 0.01,
            bending: 0.01,
        });
        assert!(matches!(Solver::new(&m), Err(StructureError::Singular)));
    }
}
