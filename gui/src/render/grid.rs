//! Lines of the computation grids: finite elements, finite volumes and finite differences.

use super::diagram::ORANGE;
use super::mesh::{Mesh, Rgba, style};
use glam::Vec3;
use sim_core::sim::{Method, Slice, mark};
use sim_core::structure::StressField;
use std::collections::HashSet;

const CELL: Rgba = [186, 208, 236, 120];
const NODE: Rgba = [255, 236, 150, 230];
const STEP: Rgba = [168, 178, 192, 255];
const STEP_EDGE: Rgba = [30, 40, 56, 200];
const BEAM: Rgba = [120, 225, 170, 255];

/// The edges of the skin elements, each once. `keep` selects parts and `inside` selects places
/// along the fuselage.
pub fn elements(
    field: &StressField,
    scale: f32,
    clipped: bool,
    color: Rgba,
    keep: impl Fn(usize) -> bool,
    inside: impl Fn(f32) -> bool,
) -> Mesh {
    let chosen = field.triangles.iter().zip(&field.parts);
    let chosen = chosen.filter(|(_, part)| keep(usize::from(**part)));
    let mut mesh = Mesh::default();
    let mut seen = HashSet::new();
    for (t, _) in chosen {
        for (a, b) in [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
            let ends = [a, b].map(|n| place(field, scale, n));
            if ends.iter().all(|p| inside(p.x)) && seen.insert((a.min(b), a.max(b))) {
                mesh.line(ends, color, if clipped { style::CLIPPED } else { 0 });
            }
        }
    }
    mesh
}

fn place(field: &StressField, scale: f32, node: u32) -> Vec3 {
    let n = node as usize;
    field.nodes[n] + field.displacement[n] * scale
}

/// Spars and ribs as surfaces, and the edges of their elements together with all beams.
pub fn inner_structure(
    field: &StressField,
    scale: f32,
    color: impl Fn(f32) -> Rgba,
) -> (Mesh, Mesh) {
    let (mut faces, mut lines) = (Mesh::default(), Mesh::default());
    for (t, stress) in field.inner.iter().zip(&field.inner_stress) {
        let p = t.map(|n| place(field, scale, n));
        let n = (p[1] - p[0]).cross(p[2] - p[0]).normalize_or_zero();
        faces.triangle(p, [n; 3], [color(*stress); 3], style::LIT);
        for i in 0..3 {
            lines.line([p[i], p[(i + 1) % 3]], STEP_EDGE, 0);
        }
    }
    for beam in &field.beams {
        lines.line(beam.map(|n| place(field, scale, n)), BEAM, 0);
    }
    (faces, lines)
}

/// Turns coordinates within the plane of a slice into a place in space.
fn on_plane(slice: &Slice) -> impl Fn(f32, f32) -> Vec3 + '_ {
    let (b, c) = [(1, 2), (0, 2), (0, 1)][slice.axis];
    move |u, v| {
        let mut p = Vec3::splat(slice.position);
        (p[b], p[c]) = (u, v);
        p
    }
}

/// Joins neighbouring segments: calls `draw` with the first and last index of every run in which
/// `on` holds.
fn runs(n: usize, on: impl Fn(usize) -> bool, mut draw: impl FnMut(usize, usize)) {
    let mut start = None;
    for i in 0..=n {
        match (i < n && on(i), start) {
            (true, None) => start = Some(i),
            (false, Some(first)) => {
                draw(first, i);
                start = None;
            }
            _ => {}
        }
    }
}

/// The grid of the flow solver on the plane of a slice.
///
/// Finite volumes are shown as cells with their borders. Finite differences are shown as points
/// with the lines along which differences are taken. Orange marks the wall in both.
pub fn flow(slice: &Slice, method: Method) -> Mesh {
    match method {
        Method::Fvm => volumes(slice),
        Method::Fdm => points(slice),
    }
}

fn volumes(slice: &Slice) -> Mesh {
    let (nu, nv) = (slice.u.len(), slice.v.len());
    let at = on_plane(slice);
    let marks = |i: usize, j: usize| slice.cells[j * nu + i];
    let fluid = |i: usize, j: usize| marks(i, j) & mark::SOLID == 0;
    let (uf, vf) = (&slice.u_faces, &slice.v_faces);
    let mut mesh = Mesh::default();
    for (i, &u) in uf.iter().enumerate() {
        let beside = |j| (i > 0 && fluid(i - 1, j)) || (i < nu && fluid(i, j));
        let wall = |j| i > 0 && marks(i - 1, j) & mark::WALL_U != 0;
        let mut draw = |a: usize, b: usize, color| {
            mesh.line([at(u, vf[a]), at(u, vf[b])], color, 0);
        };
        runs(nv, |j| beside(j) && !wall(j), |a, b| draw(a, b, CELL));
        runs(nv, wall, |a, b| draw(a, b, ORANGE));
    }
    for (j, &v) in vf.iter().enumerate() {
        let beside = |i| (j > 0 && fluid(i, j - 1)) || (j < nv && fluid(i, j));
        let wall = |i| j > 0 && marks(i, j - 1) & mark::WALL_V != 0;
        let mut draw = |a: usize, b: usize, color| {
            mesh.line([at(uf[a], v), at(uf[b], v)], color, 0);
        };
        runs(nu, |i| beside(i) && !wall(i), |a, b| draw(a, b, CELL));
        runs(nu, wall, |a, b| draw(a, b, ORANGE));
    }
    mesh
}

fn points(slice: &Slice) -> Mesh {
    let (nu, nv) = (slice.u.len(), slice.v.len());
    let at = on_plane(slice);
    let marks = |i: usize, j: usize| slice.cells[j * nu + i];
    let fluid = |i: usize, j: usize| marks(i, j) & mark::SOLID == 0;
    let mut mesh = Mesh::default();
    for j in 0..nv {
        let on = |i| fluid(i, j) && fluid(i + 1, j) && marks(i, j) & mark::WALL_U == 0;
        runs(nu - 1, on, |a, b| {
            let ends = [at(slice.u[a], slice.v[j]), at(slice.u[b], slice.v[j])];
            mesh.line(ends, CELL, 0);
        });
    }
    for i in 0..nu {
        let on = |j| fluid(i, j) && fluid(i, j + 1) && marks(i, j) & mark::WALL_V == 0;
        runs(nv - 1, on, |a, b| {
            let ends = [at(slice.u[i], slice.v[a]), at(slice.u[i], slice.v[b])];
            mesh.line(ends, CELL, 0);
        });
    }
    for j in 0..nv {
        for i in (0..nu).filter(|&i| fluid(i, j)) {
            let near_wall = marks(i, j) & (mark::WALL_U | mark::WALL_V) != 0
                || (i > 0 && marks(i - 1, j) & mark::WALL_U != 0)
                || (j > 0 && marks(i, j - 1) & mark::WALL_V != 0);
            let color = if near_wall { ORANGE } else { NODE };
            let r = 0.13 * (slice.u_faces[i + 1] - slice.u_faces[i]);
            let s = 0.13 * (slice.v_faces[j + 1] - slice.v_faces[j]);
            let (u, v) = (slice.u[i], slice.v[j]);
            let corners = [at(u + r, v), at(u, v + s), at(u - r, v), at(u, v - s)];
            for k in 0..4 {
                mesh.line([corners[k], corners[(k + 1) % 4]], color, 0);
            }
        }
    }
    mesh
}

/// The stepped body that the flow solver sees, as surfaces and edges.
pub fn steps(walls: &[[Vec3; 4]]) -> (Mesh, Mesh) {
    let (mut faces, mut lines) = (Mesh::default(), Mesh::default());
    for face in walls {
        faces.quad(*face, [STEP; 4], style::LIT);
        for i in 0..4 {
            lines.line([face[i], face[(i + 1) % 4]], STEP_EDGE, 0);
        }
    }
    (faces, lines)
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::sim::Quantity;

    /// Four by three cells with one solid cell in the middle row.
    fn sample() -> Slice {
        let mut cells = vec![0; 12];
        cells[5] = mark::SOLID | mark::WALL_U | mark::WALL_V;
        cells[4] = mark::WALL_U;
        cells[1] = mark::WALL_V;
        Slice {
            axis: 1,
            position: 2.0,
            quantity: Quantity::Pressure,
            u: vec![0.5, 1.5, 2.5, 3.5],
            v: vec![0.5, 1.5, 2.5],
            u_faces: vec![0.0, 1.0, 2.0, 3.0, 4.0],
            v_faces: vec![0.0, 1.0, 2.0, 3.0],
            values: vec![0.0; 12],
            cells,
        }
    }

    fn length(mesh: &Mesh, color: Rgba) -> f32 {
        let pairs = mesh.vertices.chunks(2).zip(mesh.colors.chunks(2));
        pairs
            .filter(|(_, c)| c[0] == color)
            .map(|(v, _)| Vec3::from(v[0].position).distance(v[1].position.into()))
            .sum()
    }

    #[test]
    fn volumes_outline_every_cell_and_the_wall() {
        let mesh = flow(&sample(), Method::Fvm);
        assert!((length(&mesh, ORANGE) - 4.0).abs() < 1e-5);
        // Five lines of 3 m and four of 4 m, less the four sides of the solid cell.
        assert!((length(&mesh, CELL) - 27.0).abs() < 1e-5);
        assert!(mesh.vertices.iter().all(|v| v.position[1] == 2.0));
    }

    #[test]
    fn points_are_linked_only_through_the_air() {
        let mesh = flow(&sample(), Method::Fdm);
        // Nine horizontal and eight vertical links, less the four of the solid cell.
        assert!((length(&mesh, CELL) - 13.0).abs() < 1e-5);
        let marks = mesh.colors.iter().filter(|c| **c != CELL).count();
        assert_eq!(marks, 11 * 8);
        assert_eq!(mesh.colors.iter().filter(|c| **c == ORANGE).count(), 4 * 8);
    }
}
