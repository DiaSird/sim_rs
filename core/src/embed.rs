//! Finds where grid lines cross the body and records a wall for each fluid side.

use crate::geometry::{Moved, SurfaceModel, TriMesh};
use crate::grid::{Grid, NG};
use glam::Vec3;
use rayon::prelude::*;

pub mod flag {
    pub const SOLID: u8 = 1;
    /// The segment to the next cell along the axis crosses the surface.
    pub const WALL_X: u8 = 2;
    pub const WALL_Y: u8 = 4;
    pub const WALL_Z: u8 = 8;

    pub const fn wall(axis: usize) -> u8 {
        WALL_X << axis
    }
}

/// A wall seen from one fluid cell. A thin wing between two cells yields two of these,
/// one per side, so the flows above and below never mix.
#[derive(Clone, Copy, Debug)]
pub struct WallSide {
    pub cell: u32,
    pub axis: u8,
    /// The wall lies towards increasing coordinates.
    pub plus: bool,
    pub part: u16,
    pub tri: u32,
    pub normal: Vec3,
    pub point: Vec3,
    /// The cell is a gap between two surfaces that face each other.
    pub gap: bool,
}

/// How the wall of a [`WallSide`] stands and moves.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WallMotion {
    pub normal: Vec3,
    /// Speed of the wall along its normal, relative to the sound speed of the free stream.
    pub speed: f32,
}

pub struct Embedding {
    /// One entry per cell, ghosts included.
    pub flags: Vec<u8>,
    /// Sorted by cell, so layers of constant k are contiguous.
    pub walls: Vec<WallSide>,
    /// Walls of layer k are `walls[slab[k]..slab[k + 1]]`.
    pub slab: Vec<usize>,
}

struct Hit {
    line: u32,
    part: u16,
    tri: u32,
    t: f64,
}

/// A place where a line enters or leaves the union of all parts.
struct Crossing {
    t: f64,
    part: u16,
    tri: u32,
}

impl Embedding {
    pub fn empty(grid: &Grid) -> Self {
        Self {
            flags: vec![0; grid.padded_len()],
            walls: Vec::new(),
            slab: vec![0; grid.z.n() + 1],
        }
    }

    pub fn new(grid: &Grid, model: &SurfaceModel) -> Self {
        let mut out = Self::empty(grid);
        for axis in 0..3 {
            let (flags, walls) = trace_axis(grid, model, axis);
            for (cell, bit) in flags {
                out.flags[cell as usize] |= bit;
            }
            out.walls.extend(walls);
        }
        let flags = &out.flags;
        out.walls
            .retain(|w| flags[w.cell as usize] & flag::SOLID == 0);
        out.walls
            .par_sort_unstable_by_key(|w| (w.cell, w.axis, w.plus));
        for cell in out.walls.chunk_by_mut(|a, b| a.cell == b.cell) {
            // The two surfaces of a gap may be met along different axes, so compare how they face.
            let facing = |a: &WallSide, b: &WallSide| {
                (a.axis == b.axis && a.plus != b.plus) || a.normal.dot(b.normal) < -0.5
            };
            if (1..cell.len()).any(|i| cell[..i].iter().any(|a| facing(a, &cell[i]))) {
                for w in cell {
                    w.gap = true;
                }
            }
        }
        let plane = grid.stride()[2];
        out.slab = (0..=grid.z.n())
            .map(|k| {
                out.walls
                    .partition_point(|w| (w.cell as usize) < (k + NG) * plane)
            })
            .collect();
        out
    }
}

impl Embedding {
    /// The walls of a body at rest.
    pub fn still(&self) -> Vec<WallMotion> {
        let still = |w: &WallSide| WallMotion {
            normal: w.normal,
            speed: 0.0,
        };
        self.walls.iter().map(still).collect()
    }

    /// The walls with deflected control surfaces, while the body turns at `rates` about `center`.
    ///
    /// The cells keep their walls and only the direction of the surface changes. `controlled`
    /// belongs to the parts after the first, in the order of the surface model.
    pub fn moving(
        &self,
        controlled: &[(TriMesh, Moved)],
        rates: Vec3,
        center: Vec3,
    ) -> Vec<WallMotion> {
        let turned = |w: &WallSide| {
            let (mesh, moved) = controlled.get((w.part as usize).checked_sub(1)?)?;
            let corners = mesh.triangles[w.tri as usize];
            let all = corners.iter().all(|&v| moved[v as usize]);
            all.then(|| mesh.normal(w.tri as usize))
        };
        self.walls
            .par_iter()
            .map(|w| {
                let normal = turned(w).unwrap_or(w.normal);
                let speed = rates.cross(w.point - center).dot(normal);
                WallMotion { normal, speed }
            })
            .collect()
    }
}

/// The two axes across a line along `axis`.
fn across(axis: usize) -> (usize, usize) {
    [(1, 2), (0, 2), (0, 1)][axis]
}

type Marks = (Vec<(u32, u8)>, Vec<WallSide>);

fn trace_axis(grid: &Grid, model: &SurfaceModel, axis: usize) -> Marks {
    let (b, c) = across(axis);
    let nb = grid.axis(b).n();
    let mut hits: Vec<Hit> = Vec::new();
    for (part, mesh) in model.parts.iter().enumerate() {
        hits.par_extend(
            (0..mesh.triangles.len())
                .into_par_iter()
                .flat_map_iter(|tri| line_hits(grid, mesh, part, tri, axis)),
        );
    }
    hits.par_sort_unstable_by(|p, q| {
        p.line
            .cmp(&q.line)
            .then(p.t.total_cmp(&q.t))
            .then((p.part, p.tri).cmp(&(q.part, q.tri)))
    });
    let lines: Vec<&[Hit]> = hits.chunk_by(|p, q| p.line == q.line).collect();
    let stride = grid.stride();
    lines
        .into_par_iter()
        .fold(Marks::default, |mut marks, line| {
            let (ib, ic) = (line[0].line as usize % nb, line[0].line as usize / nb);
            let base = (ib + NG) * stride[b] + (ic + NG) * stride[c];
            let mut origin = Vec3::ZERO;
            origin[b] = grid.axis(b).center(ib);
            origin[c] = grid.axis(c).center(ic);
            trace_line(grid, model, axis, base, origin, line, &mut marks);
            marks
        })
        .reduce(Marks::default, |mut p, q| {
            p.0.extend(q.0);
            p.1.extend(q.1);
            p
        })
}

/// Intersections of one triangle with every cell-centre line along `axis`.
fn line_hits(grid: &Grid, mesh: &TriMesh, part: usize, tri: usize, axis: usize) -> Vec<Hit> {
    let (b, c) = across(axis);
    let v = mesh.corners(tri);
    let range = |a: usize| {
        let centers = &grid.axis(a).centers[NG..NG + grid.axis(a).n()];
        let lo = v.iter().map(|p| p[a]).fold(f32::INFINITY, f32::min);
        let hi = v.iter().map(|p| p[a]).fold(f32::NEG_INFINITY, f32::max);
        centers.partition_point(|&x| x < lo)..centers.partition_point(|&x| x <= hi)
    };
    let (rb, rc) = (range(b), range(c));
    let mut out = Vec::new();
    for ic in rc {
        for ib in rb.clone() {
            let p = [
                grid.axis(b).center(ib) as f64,
                grid.axis(c).center(ic) as f64,
            ];
            if let Some(t) = pierce(mesh, tri, axis, p) {
                let line = (ic * grid.axis(b).n() + ib) as u32;
                out.push(Hit {
                    line,
                    part: part as u16,
                    tri: tri as u32,
                    t,
                });
            }
        }
    }
    out
}

/// Where the line through `p` along `axis` meets the triangle.
///
/// Uses the even-odd rule with half-open edges, and evaluates each edge in vertex-number
/// order. A line through a shared edge therefore hits exactly one of the two triangles.
pub(crate) fn pierce(mesh: &TriMesh, tri: usize, axis: usize, p: [f64; 2]) -> Option<f64> {
    let (b, c) = across(axis);
    let ids = mesh.triangles[tri];
    let at = |i: u32| {
        let v = mesh.vertices[i as usize];
        [v[b] as f64, v[c] as f64, v[axis] as f64]
    };
    let mut inside = false;
    for e in 0..3 {
        let (i, j) = (ids[e].min(ids[(e + 1) % 3]), ids[e].max(ids[(e + 1) % 3]));
        let (u, v) = (at(i), at(j));
        if (u[1] > p[1]) != (v[1] > p[1])
            && p[0] < u[0] + (p[1] - u[1]) * (v[0] - u[0]) / (v[1] - u[1])
        {
            inside = !inside;
        }
    }
    if !inside {
        return None;
    }
    let [o, u, v] = ids.map(at);
    let (d1, d2) = ([u[0] - o[0], u[1] - o[1]], [v[0] - o[0], v[1] - o[1]]);
    let det = f64::mul_add(d1[1], -d2[0], d1[0] * d2[1]);
    let q = [p[0] - o[0], p[1] - o[1]];
    let w1 = (q[1].mul_add(-d2[0], q[0] * d2[1]) / det).clamp(0.0, 1.0);
    let w2 = (f64::mul_add(d1[1], -q[0], d1[0] * q[1]) / det).clamp(0.0, 1.0);
    Some(f64::mul_add(w2, v[2] - o[2], w1.mul_add(u[2] - o[2], o[2])))
}

fn trace_line(
    grid: &Grid,
    model: &SurfaceModel,
    axis: usize,
    base: usize,
    origin: Vec3,
    hits: &[Hit],
    marks: &mut Marks,
) {
    let mut inside = vec![false; model.parts.len()];
    let mut depth = 0_usize;
    let mut crossings: Vec<Crossing> = Vec::new();
    for h in hits {
        let was_inside = depth > 0;
        let part = &mut inside[h.part as usize];
        *part = !*part;
        depth = if *part { depth + 1 } else { depth - 1 };
        if was_inside != (depth > 0) {
            crossings.push(Crossing {
                t: h.t,
                part: h.part,
                tri: h.tri,
            });
        }
    }

    let centers = &grid.axis(axis).centers;
    let n = grid.axis(axis).n();
    let stride = grid.stride()[axis];
    let interior = NG..NG + n;
    let wall = |i: usize, plus: bool, c: &Crossing| WallSide {
        cell: (base + i * stride) as u32,
        axis: axis as u8,
        plus,
        part: c.part,
        tri: c.tri,
        normal: model.parts[c.part as usize].normal(c.tri as usize),
        point: {
            let mut p = origin;
            p[axis] = c.t as f32;
            p
        },
        gap: false,
    };
    // The ghost before the first cell counts too: a symmetry plane may lie inside a thin body.
    let mut next = crossings.partition_point(|c| c.t <= centers[NG - 1] as f64);
    for i in NG - 1..NG + n {
        let solid = next % 2 == 1;
        if solid {
            marks.0.push(((base + i * stride) as u32, flag::SOLID));
        }
        let first = next;
        while crossings
            .get(next)
            .is_some_and(|c| c.t <= centers[i + 1] as f64)
        {
            next += 1;
        }
        if next == first {
            continue;
        }
        marks.0.push(((base + i * stride) as u32, flag::wall(axis)));
        if !solid && interior.contains(&i) {
            marks.1.push(wall(i, true, &crossings[first]));
        }
        if next.is_multiple_of(2) && interior.contains(&(i + 1)) {
            marks.1.push(wall(i + 1, false, &crossings[next - 1]));
        }
    }
}

/// Whether `p` lies inside the closed mesh.
pub(crate) fn contains(mesh: &TriMesh, p: Vec3) -> bool {
    let q = [p.x as f64, p.y as f64];
    (0..mesh.triangles.len())
        .filter(|&t| pierce(mesh, t, 2, q).is_some_and(|z| z > p.z as f64))
        .count()
        % 2
        == 1
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::aircraft::Catalog;
    use crate::geometry::build_surface;
    use crate::grid::Axis;
    use glam::vec3;

    fn cube(min: f32, max: f32, n: usize) -> Grid {
        let a = Axis::uniform(min, max, n);
        Grid {
            x: a.clone(),
            y: a.clone(),
            z: a,
        }
    }

    fn model(parts: Vec<TriMesh>) -> SurfaceModel {
        SurfaceModel {
            parts,
            reference_area: 1.0,
            length: 1.0,
        }
    }

    fn solids(e: &Embedding) -> usize {
        e.flags.iter().filter(|&&f| f & flag::SOLID != 0).count()
    }

    #[test]
    fn sphere_solid_volume() {
        let e = Embedding::new(
            &cube(-2.0, 2.0, 80),
            &model(vec![TriMesh::sphere(Vec3::ZERO, 1.0, 64)]),
        );
        let v = solids(&e) as f64 * 0.05_f64.powi(3);
        assert!((v / 4.18879 - 1.0).abs() < 0.02, "{v}");
    }

    #[test]
    fn narrow_gap_is_marked() {
        let slab = |lo, hi| TriMesh::cuboid(vec3(-0.5, -0.5, lo), vec3(0.5, 0.5, hi));
        // Cells are 0.1 wide with one center at z = 0.05.
        let e = Embedding::new(
            &cube(-1.0, 1.0, 20),
            &model(vec![slab(-0.4, 0.01), slab(0.09, 0.4)]),
        );
        assert_eq!(e.walls.iter().filter(|w| w.gap).count(), 2 * 100);
        assert!(e.walls.iter().filter(|w| w.gap).all(|w| w.axis == 2));
    }

    /// In a slanted gap a cell can meet one surface along x and the other along z only.
    #[test]
    fn slanted_gap_is_marked() {
        let slab = |lo, hi| {
            let mut m = TriMesh::cuboid(vec3(-0.5, -0.5, lo), vec3(0.5, 0.5, hi));
            let turn = glam::Quat::from_rotation_y(0.6);
            m.vertices.iter_mut().for_each(|v| *v = turn * *v);
            m
        };
        let e = Embedding::new(
            &cube(-1.0, 1.0, 20),
            &model(vec![slab(-0.4, 0.0), slab(0.09, 0.4)]),
        );
        let between = |c: &&[WallSide]| c.iter().any(|w| w.part != c[0].part);
        let cells: Vec<_> = e
            .walls
            .chunk_by(|a, b| a.cell == b.cell)
            .filter(between)
            .collect();
        assert!(cells.iter().flat_map(|c| c.iter()).all(|w| w.gap));
        let crossed = |c: &&&[WallSide]| c.windows(2).all(|w| w[0].axis != w[1].axis);
        assert!(cells.iter().filter(crossed).count() > 0);
    }

    #[test]
    fn plate_thinner_than_cell_blocks_both_sides() {
        let plate = TriMesh::cuboid(vec3(-0.5, -0.5, -0.01), vec3(0.5, 0.5, 0.01));
        let e = Embedding::new(&cube(-1.0, 1.0, 20), &model(vec![plate]));
        assert_eq!(solids(&e), 0);
        let z: Vec<_> = e.walls.iter().filter(|w| w.axis == 2).collect();
        assert_eq!(z.len(), 2 * 100);
        for w in z {
            assert_eq!(w.normal.z, if w.plus { -1.0 } else { 1.0 });
        }
        assert_eq!(
            e.flags.iter().filter(|&&f| f & flag::WALL_Z != 0).count(),
            100
        );
    }

    #[test]
    fn overlapping_parts_have_no_internal_walls() {
        let a = TriMesh::cuboid(vec3(-0.61, -0.31, -0.31), vec3(0.11, 0.31, 0.31));
        let b = TriMesh::cuboid(vec3(-0.13, -0.31, -0.31), vec3(0.61, 0.31, 0.31));
        let e = Embedding::new(&cube(-1.0, 1.0, 20), &model(vec![a, b]));
        // Centres at 0.05 + 0.1 i: 12 along x, 6 along y and z.
        assert_eq!(solids(&e), 12 * 6 * 6);
        for w in &e.walls {
            let p = w.point.abs();
            let d = [p.x - 0.61, p.y - 0.31, p.z - 0.31];
            assert!(d.iter().any(|d| d.abs() < 1e-4), "{:?}", w);
        }
    }

    #[test]
    fn axes_agree_on_inside() {
        for a in Catalog::load(None).aircraft {
            let m = build_surface(&a);
            let (lo, hi) = m.bounds();
            let g = Grid::around(lo, hi, m.length, 1_500_000);
            let mut sets: Vec<Vec<u32>> = (0..3)
                .map(|axis| {
                    let marks = trace_axis(&g, &m, axis).0;
                    marks
                        .into_iter()
                        .filter(|m| m.1 == flag::SOLID)
                        .map(|m| m.0)
                        .collect()
                })
                .collect();
            for s in &mut sets {
                s.sort_unstable();
            }
            assert!(!sets[0].is_empty());
            assert!(sets[0] == sets[1] && sets[1] == sets[2], "{}", a.id);
        }
    }

    #[test]
    fn walls_belong_to_fluid_cells_and_their_slab() {
        let g = cube(-2.0, 2.0, 40);
        let e = Embedding::new(&g, &model(vec![TriMesh::sphere(Vec3::ZERO, 1.0, 32)]));
        assert_eq!(*e.slab.last().unwrap(), e.walls.len());
        for k in 0..g.z.n() {
            for w in &e.walls[e.slab[k]..e.slab[k + 1]] {
                assert_eq!(w.cell as usize / g.stride()[2] - NG, k);
                assert_eq!(e.flags[w.cell as usize] & flag::SOLID, 0);
            }
        }
    }
}
