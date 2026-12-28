//! Meshes for flow slices and for the stressed structure.

use super::mesh::{Mesh, Rgba, style};
use glam::Vec3;
use sim_core::sim::Slice;
use sim_core::structure::StressField;
use std::ops::Range;

/// The part of a slice inside `min..max`. It reaches one cell into the body, which hides the edge.
pub fn slice(slice: &Slice, (min, max): (Vec3, Vec3), color: impl Fn(f32) -> Rgba) -> Mesh {
    let (b, c) = [(1, 2), (0, 2), (0, 1)][slice.axis];
    let inside = |axis: &[f32], a: usize| -> Range<usize> {
        axis.partition_point(|&x| x < min[a])..axis.partition_point(|&x| x <= max[a])
    };
    let (iu, iv) = (inside(&slice.u, b), inside(&slice.v, c));
    let mut mesh = Mesh::default();
    for v in iv.start..iv.end.saturating_sub(1) {
        for u in iu.start..iu.end.saturating_sub(1) {
            let corners = [(u, v), (u + 1, v), (u + 1, v + 1), (u, v + 1)];
            let values = corners.map(|(u, v)| slice.values[v * slice.u.len() + u]);
            let known = || values.iter().filter(|v| v.is_finite());
            if known().next().is_none() {
                continue;
            }
            let mean = known().sum::<f32>() / known().count() as f32;
            let values = values.map(|v| if v.is_finite() { v } else { mean });
            let points = corners.map(|(u, v)| {
                let mut p = Vec3::splat(slice.position);
                p[b] = slice.u[u];
                p[c] = slice.v[v];
                p
            });
            mesh.quad(points, values.map(&color), style::UNLIT);
        }
    }
    mesh
}

/// The skin of the structure without deformation, with one color per part.
pub fn painted_structure(field: &StressField, color: impl Fn(usize) -> Rgba) -> Mesh {
    let mut mesh = Mesh::default();
    for (tri, part) in field.triangles.iter().zip(&field.parts) {
        let p = tri.map(|n| field.nodes[n as usize]);
        let n = (p[1] - p[0]).cross(p[2] - p[0]).normalize_or_zero();
        mesh.triangle(p, [n; 3], [color(usize::from(*part)); 3], style::LIT);
    }
    mesh
}

/// The structure with its displacement enlarged by `scale`. `keep` selects parts.
pub fn structure(
    field: &StressField,
    scale: f32,
    clipped: bool,
    keep: impl Fn(usize) -> bool,
    color: impl Fn(f32) -> Rgba,
) -> Mesh {
    let mut mesh = Mesh::default();
    let style = if clipped {
        style::LIT | style::CLIPPED
    } else {
        style::LIT
    };
    let place = |n: u32| field.nodes[n as usize] + field.displacement[n as usize] * scale;
    for ((tri, part), stress) in field.triangles.iter().zip(&field.parts).zip(&field.stress) {
        if keep(usize::from(*part)) {
            let p = tri.map(place);
            let n = (p[1] - p[0]).cross(p[2] - p[0]).normalize_or_zero();
            mesh.triangle(p, [n; 3], [color(*stress); 3], style);
        }
    }
    mesh
}
