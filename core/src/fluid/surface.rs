use super::{FluidSolver, Freestream, GAMMA, Prim};
use crate::embed::{Embedding, contains};
use crate::geometry::SurfaceModel;
use glam::{IVec3, Vec3};
use rayon::prelude::*;
use std::collections::HashMap;
use std::sync::Arc;

/// For every triangle of every part, the part and index of its mirror image.
type Twins = Vec<Vec<Option<(u32, u32)>>>;

/// Maps surface triangles to the fluid cells that touch them.
pub struct SurfaceSampler {
    /// For each part, the cells of triangle `t` are `cells[start[t]..start[t + 1]]`.
    parts: Vec<PartSamples>,
    exposed: Arc<Vec<Vec<bool>>>,
    /// For a half domain, the triangle on the right that stands in for each one on the left.
    twins: Option<Twins>,
}

struct PartSamples {
    start: Vec<u32>,
    /// Cell and weight; the weights of a triangle add up to one.
    cells: Vec<(u32, f32)>,
}

/// Flow at the skin, indexed by part and then by triangle.
#[derive(Clone, Debug, Default)]
pub struct SurfaceState {
    pub cp: Vec<Vec<f32>>,
    /// Relative to the sound speed of the free stream.
    pub speed: Vec<Vec<f32>>,
    /// Temperature an insulated skin would reach, relative to the free stream.
    pub temperature: Vec<Vec<f32>>,
}

/// Temperature of an insulated wall under a turbulent boundary layer, relative to the free
/// stream. The solver has no boundary layer, so friction heating enters through the usual
/// recovery factor.
fn recovery_temperature(s: &Prim<f32>) -> f32 {
    const RECOVERY: f32 = 0.89;
    let speed2: f32 = s.vel.iter().map(|v| v * v).sum();
    (RECOVERY * 0.5 * (GAMMA - 1.0)).mul_add(speed2, s.temperature())
}

impl SurfaceSampler {
    /// `spacing` is the width of the grid cells next to the body.
    pub fn new(model: &SurfaceModel, embed: &Embedding, spacing: f32) -> Self {
        let parts = (0..model.parts.len())
            .map(|p| PartSamples::new(model, embed, spacing, p))
            .collect();
        let bounds: Vec<_> = model.parts.iter().map(|m| m.bounds()).collect();
        let exposed = model
            .parts
            .iter()
            .enumerate()
            .map(|(p, mesh)| {
                (0..mesh.triangles.len())
                    .into_par_iter()
                    .map(|t| {
                        let c = mesh.centroid(t);
                        !model.parts.iter().enumerate().any(|(q, other)| {
                            let (lo, hi) = bounds[q];
                            q != p && c.cmpge(lo).all() && c.cmple(hi).all() && contains(other, c)
                        })
                    })
                    .collect()
            })
            .collect();
        Self {
            parts,
            exposed: Arc::new(exposed),
            twins: None,
        }
    }

    /// For a grid that covers only y > 0. `model` must be symmetric.
    pub fn mirrored(model: &SurfaceModel, embed: &Embedding, spacing: f32) -> Self {
        Self {
            twins: Some(find_twins(model)),
            ..Self::new(model, embed, spacing)
        }
    }

    /// Flow quantities on every triangle, part by part.
    pub fn sample(&self, solver: &dyn FluidSolver, fs: &Freestream) -> SurfaceState {
        let states: Vec<Vec<[f32; 3]>> = self
            .parts
            .iter()
            .map(|p| {
                p.start
                    .par_windows(2)
                    .map(|w| {
                        let cells = &p.cells[w[0] as usize..w[1] as usize];
                        if cells.is_empty() {
                            return [0.0, fs.mach, recovery_temperature(&fs.prim())];
                        }
                        let mut sum = [0.0; 3];
                        for &(cell, weight) in cells {
                            let s = solver.prim(cell as usize);
                            let cp = s.cp(fs);
                            sum[0] = f32::mul_add(weight, cp, sum[0]);
                            sum[1] = f32::mul_add(weight, Vec3::from(s.vel).length(), sum[1]);
                            sum[2] = f32::mul_add(weight, recovery_temperature(&s), sum[2]);
                        }
                        sum
                    })
                    .collect()
            })
            .collect();
        let pick = |i: usize| -> Vec<Vec<f32>> {
            let mut values: Vec<Vec<f32>> = states
                .iter()
                .map(|p| p.iter().map(|s| s[i]).collect())
                .collect();
            for (part, twins) in self.twins.iter().flatten().enumerate() {
                for (tri, twin) in twins.iter().enumerate() {
                    if let Some((p, t)) = *twin {
                        values[part][tri] = values[p as usize][t as usize];
                    }
                }
            }
            values
        };
        SurfaceState {
            cp: pick(0),
            speed: pick(1),
            temperature: pick(2),
        }
    }

    /// Triangles that are not buried inside another part.
    pub const fn exposed(&self) -> &Arc<Vec<Vec<bool>>> {
        &self.exposed
    }
}

/// Edge in metres of the search boxes for mirror images.
const TWIN_BIN: f32 = 1.0;

/// Pairs every triangle left of the symmetry plane with its mirror image.
fn find_twins(model: &SurfaceModel) -> Twins {
    // Loft diagonals are not mirrored, so half the triangles only have a close neighbor.
    let mut right: HashMap<IVec3, Vec<(Vec3, u32, u32)>> = HashMap::new();
    let cell = |p: Vec3| (p / TWIN_BIN).floor().as_ivec3();
    for (p, mesh) in model.parts.iter().enumerate() {
        for t in 0..mesh.triangles.len() {
            let c = mesh.centroid(t);
            if c.y >= 0.0 {
                right
                    .entry(cell(c))
                    .or_default()
                    .push((c, p as u32, t as u32));
            }
        }
    }
    model
        .parts
        .par_iter()
        .map(|mesh| {
            (0..mesh.triangles.len())
                .map(|t| {
                    let c = mesh.centroid(t);
                    if c.y >= 0.0 {
                        return None;
                    }
                    let image = c.with_y(-c.y);
                    let normal = mesh.normal(t);
                    let normal = normal.with_y(-normal.y);
                    let home = cell(image);
                    let mut best: Option<(f32, u32, u32)> = None;
                    for x in -1..=1 {
                        for y in -1..=1 {
                            for z in -1..=1 {
                                let near = right.get(&(home + IVec3::new(x, y, z)));
                                for &(q, p, r) in near.into_iter().flatten() {
                                    let other = &model.parts[p as usize];
                                    let d = q.distance_squared(image);
                                    if other.part == mesh.part
                                        && other.normal(r as usize).dot(normal) > 0.5
                                        && best.is_none_or(|b| d < b.0)
                                    {
                                        best = Some((d, p, r));
                                    }
                                }
                            }
                        }
                    }
                    best.map(|(_, p, r)| (p, r))
                })
                .collect()
        })
        .collect()
}

impl PartSamples {
    /// Every triangle averages the walls around it that face the same way, which keeps upper and
    /// lower sides apart. The average spans about a cell, because the stair-stepped wall makes
    /// neighboring cells scatter around the true value.
    fn new(model: &SurfaceModel, embed: &Embedding, spacing: f32, part: usize) -> Self {
        let mesh = &model.parts[part];
        let walls: Vec<_> = embed
            .walls
            .iter()
            .filter(|w| w.part as usize == part)
            .collect();
        let (lo, hi) = mesh.bounds();
        let bin = (1.5 * spacing).max((hi - lo).max_element() / 200.0);
        let key = |p: Vec3| ((p - lo) / bin).floor().as_ivec3();
        let mut bins: HashMap<IVec3, Vec<usize>> = HashMap::new();
        for (i, w) in walls.iter().enumerate() {
            bins.entry(key(w.point)).or_default().push(i);
        }
        let around = |tri: usize| -> Vec<(u32, f32)> {
            let (c, n) = (mesh.centroid(tri), mesh.normal(tri));
            let home = key(c);
            // Neighbors within `reach` bins as (squared distance, wall).
            let search = |reach: i32| {
                let mut found: Vec<(f32, usize)> = Vec::new();
                for x in -reach..=reach {
                    for y in -reach..=reach {
                        for z in -reach..=reach {
                            let bin = bins.get(&(home + IVec3::new(x, y, z)));
                            for &i in bin.into_iter().flatten() {
                                if walls[i].normal.dot(n) > 0.6 {
                                    found.push((walls[i].point.distance_squared(c), i));
                                }
                            }
                        }
                    }
                }
                found
            };
            let near: Vec<_> = search(1)
                .into_iter()
                .filter(|f| f.0 < bin * bin)
                .map(|(d, i)| {
                    let w = walls[i];
                    // Faces nearly parallel to the surface tell little about it.
                    let facing = w.normal[w.axis as usize].abs();
                    (w.cell, facing * (-2.0 * d / (bin * bin)).exp())
                })
                .collect();
            if near.iter().any(|w| w.1 > 0.0) {
                return near;
            }
            [1, 3, 8]
                .into_iter()
                .find_map(|r| search(r).into_iter().min_by(|a, b| a.0.total_cmp(&b.0)))
                .map(|(_, i)| (walls[i].cell, 1.0))
                .into_iter()
                .collect()
        };
        let lists: Vec<Vec<(u32, f32)>> = (0..mesh.triangles.len())
            .into_par_iter()
            .map(around)
            .collect();
        let mut start = vec![0];
        let mut cells = Vec::new();
        for list in lists {
            let total: f32 = list.iter().map(|w| w.1).sum();
            cells.extend(list.into_iter().map(|(c, w)| (c, w / total)));
            start.push(cells.len() as u32);
        }
        Self { start, cells }
    }
}

/// Force coefficients based on the reference area.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Forces {
    pub cl: f32,
    pub cd: f32,
}

/// Integrates the pressure over the exposed surface. Friction is not included.
pub fn forces(
    model: &SurfaceModel,
    sampler: &SurfaceSampler,
    cp: &[Vec<f32>],
    fs: &Freestream,
) -> Forces {
    let mut total = Vec3::ZERO;
    for ((mesh, cp), exposed) in model.parts.iter().zip(cp).zip(sampler.exposed.iter()) {
        for (t, (cp, exposed)) in cp.iter().zip(exposed).enumerate() {
            if *exposed {
                total -= *cp * mesh.area_vector(t);
            }
        }
    }
    let total = total / model.reference_area;
    let (sin, cos) = fs.alpha_deg.to_radians().sin_cos();
    Forces {
        cl: total.dot(Vec3::new(-sin, 0.0, cos)),
        cd: total.dot(fs.direction()),
    }
}
