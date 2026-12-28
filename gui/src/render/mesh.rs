//! Triangle lists for the renderer.

use bytemuck::{Pod, Zeroable};
use glam::Vec3;
use sim_core::geometry::SurfaceModel;
use std::collections::HashMap;

/// How a triangle is shaded; see `scene.wgsl`.
pub mod style {
    pub const LIT: u32 = 0;
    pub const UNLIT: u32 = 1;
    pub const FUSELAGE: u32 = 2;
    /// Added to a style to hide the part in front of the cutting plane.
    pub const CLIPPED: u32 = 16;
}

#[repr(C)]
#[derive(Clone, Copy, Debug, Pod, Zeroable)]
pub struct Vertex {
    pub position: [f32; 3],
    pub normal: [f32; 3],
    pub style: u32,
}

pub type Rgba = [u8; 4];

/// Independent triangles with a color per corner.
#[derive(Clone, Debug, Default)]
pub struct Mesh {
    pub vertices: Vec<Vertex>,
    pub colors: Vec<Rgba>,
}

impl Mesh {
    /// Cuts the mesh off at `from` and `to` along the fuselage, whose section changes little
    /// within a triangle.
    pub fn limit(&mut self, (from, to): (f32, f32)) {
        let mut out = Self::default();
        for (t, c) in self.vertices.chunks(3).zip(self.colors.chunks(3)) {
            let x = |v: &Vertex| v.position[0];
            if t.iter().all(|v| x(v) <= from) || t.iter().all(|v| x(v) >= to) {
                continue;
            }
            out.colors.extend_from_slice(c);
            out.vertices.extend(t.iter().map(|v| {
                let mut v = *v;
                v.position[0] = v.position[0].clamp(from, to);
                v
            }));
        }
        *self = out;
    }

    pub fn triangle(&mut self, p: [Vec3; 3], n: [Vec3; 3], colors: [Rgba; 3], style: u32) {
        for i in 0..3 {
            self.vertices.push(Vertex {
                position: p[i].into(),
                normal: n[i].into(),
                style,
            });
            self.colors.push(colors[i]);
        }
    }

    /// One line. Lines and triangles must not share a mesh.
    pub fn line(&mut self, ends: [Vec3; 2], color: Rgba, style: u32) {
        for p in ends {
            self.vertices.push(Vertex {
                position: p.into(),
                normal: [0.0, 0.0, 1.0],
                style: style | self::style::UNLIT,
            });
            self.colors.push(color);
        }
    }

    /// Appends another mesh of the same kind.
    pub fn extend(&mut self, other: &Self) {
        self.vertices.extend_from_slice(&other.vertices);
        self.colors.extend_from_slice(&other.colors);
    }

    /// Flat quad with corners in order around it.
    pub fn quad(&mut self, [a, b, c, d]: [Vec3; 4], colors: [Rgba; 4], style: u32) {
        let n = (c - a).cross(d - b).normalize_or_zero();
        self.triangle([a, b, c], [n; 3], [colors[0], colors[1], colors[2]], style);
        self.triangle([a, c, d], [n; 3], [colors[0], colors[2], colors[3]], style);
    }

    /// Box spanned by three edges from `corner`.
    pub fn cuboid(&mut self, corner: Vec3, [x, y, z]: [Vec3; 3], color: Rgba, style: u32) {
        let far = corner + x + y + z;
        for (u, v) in [(x, y), (y, z), (z, x)] {
            self.quad(
                [corner, corner + u, corner + u + v, corner + v],
                [color; 4],
                style,
            );
            self.quad([far, far - u, far - u - v, far - v], [color; 4], style);
        }
    }
}

/// The outer surface with shared corners joined where the surface is smooth.
pub struct SmoothBody {
    /// Triangles that meet smoothly at each corner, as `faces[start[i]..start[i + 1]]`.
    start: Vec<u32>,
    faces: Vec<u32>,
    pub mesh: Mesh,
    /// Part and triangle count, in drawing order.
    pub parts: Vec<usize>,
}

impl SmoothBody {
    /// `style` gives the shading of each part.
    pub fn new(model: &SurfaceModel, style: impl Fn(usize) -> u32) -> Self {
        const SAME_SURFACE: f32 = 0.6;
        let mut body = Self {
            start: vec![0],
            faces: Vec::new(),
            mesh: Mesh::default(),
            parts: Vec::new(),
        };
        let mut offset = 0;
        for (part, m) in model.parts.iter().enumerate() {
            let areas: Vec<Vec3> = (0..m.triangles.len()).map(|t| m.area_vector(t)).collect();
            let mut around: HashMap<u32, Vec<u32>> = HashMap::new();
            for (t, tri) in m.triangles.iter().enumerate() {
                for v in tri {
                    around.entry(*v).or_default().push(t as u32);
                }
            }
            for (t, tri) in m.triangles.iter().enumerate() {
                let own = areas[t].normalize_or_zero();
                for v in tri {
                    let mut sum = Vec3::ZERO;
                    for &f in &around[v] {
                        let a = areas[f as usize];
                        if a.normalize_or_zero().dot(own) > SAME_SURFACE || f as usize == t {
                            sum += a;
                            body.faces.push(offset + f);
                        }
                    }
                    body.start.push(body.faces.len() as u32);
                    body.mesh.vertices.push(Vertex {
                        position: m.vertices[*v as usize].into(),
                        normal: sum.normalize_or_zero().into(),
                        style: style(part),
                    });
                }
            }
            offset += m.triangles.len() as u32;
            body.parts.push(m.triangles.len());
        }
        body
    }

    /// One color per part.
    pub fn paint(&mut self, color: impl Fn(usize) -> Rgba) {
        self.mesh.colors.clear();
        for (part, n) in self.parts.iter().enumerate() {
            self.mesh
                .colors
                .extend(std::iter::repeat_n(color(part), 3 * n));
        }
    }

    /// Colors corners by the mean of the triangle values around them.
    pub fn shade(&mut self, values: &[Vec<f32>], color: impl Fn(f32) -> Rgba) {
        if let Some(colors) = self.colors(values, color) {
            self.mesh.colors = colors;
        }
    }

    /// Color of every corner, if there is a value for every triangle.
    pub fn colors(&self, values: &[Vec<f32>], color: impl Fn(f32) -> Rgba) -> Option<Vec<Rgba>> {
        let flat: Vec<f32> = values.iter().flatten().copied().collect();
        if flat.len() * 3 != self.mesh.vertices.len() {
            return None;
        }
        let colors = self
            .start
            .windows(2)
            .map(|w| {
                let faces = &self.faces[w[0] as usize..w[1] as usize];
                let sum: f32 = faces.iter().map(|&f| flat[f as usize]).sum();
                color(sum / faces.len() as f32)
            })
            .collect();
        Some(colors)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::aircraft::Catalog;
    use sim_core::geometry::build_surface;

    #[test]
    fn smooth_body_keeps_values_and_edges() {
        let model = build_surface(&Catalog::load(None).aircraft[0]);
        let mut body = SmoothBody::new(&model, |_| style::LIT);
        let values: Vec<_> = model
            .parts
            .iter()
            .map(|p| vec![0.25; p.triangles.len()])
            .collect();
        body.shade(&values, |v| [(v * 200.0) as u8, 0, 0, 255]);
        assert_eq!(body.mesh.colors.len(), body.mesh.vertices.len());
        assert!(body.mesh.colors.iter().all(|c| c[0] == 50));
        for v in &body.mesh.vertices {
            assert!((Vec3::from(v.normal).length() - 1.0).abs() < 1e-3 || v.normal == [0.0; 3]);
        }
    }
}
