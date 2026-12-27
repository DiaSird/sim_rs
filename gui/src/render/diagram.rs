//! Lines and surfaces for 3D diagrams.

use super::mesh::{Mesh, Rgba, style};
use glam::{Vec2, Vec3};

pub const ORANGE: Rgba = [240, 150, 60, 255];
const GRID: Rgba = [84, 104, 134, 255];

/// A line of the given radius with a square section.
pub fn tube(mesh: &mut Mesh, points: &[Vec3], radius: f32, color: impl Fn(usize) -> Rgba) {
    for (i, w) in points.windows(2).enumerate() {
        let along = (w[1] - w[0]).normalize_or_zero();
        if along == Vec3::ZERO {
            continue;
        }
        let helper = if along.z.abs() < 0.9 {
            Vec3::Z
        } else {
            Vec3::X
        };
        let side = along.cross(helper).normalize() * radius;
        let up = side.cross(along).normalize() * radius;
        let corners = [side + up, up - side, -side - up, side - up];
        for k in 0..4 {
            let (a, b) = (corners[k], corners[(k + 1) % 4]);
            let quad = [w[0] + a, w[1] + a, w[1] + b, w[0] + b];
            let (from, to) = (color(i), color(i + 1));
            mesh.quad(quad, [from, to, to, from], style::UNLIT);
        }
    }
}

/// A step of 1, 2 or 5 times a power of ten that divides `range` into about five parts.
pub fn nice_step(range: f32) -> f32 {
    let raw = range.max(1e-6) / 5.0;
    let decade = 10.0_f32.powf(raw.log10().floor());
    [1.0, 2.0, 5.0, 10.0]
        .into_iter()
        .map(|m| m * decade)
        .find(|s| *s >= 0.99 * raw)
        .unwrap_or(raw)
}

/// Lines at multiples of `step` between `min` and `max` on the plane z = 0, drawn by `place`.
pub fn floor(
    mesh: &mut Mesh,
    (min, max): (Vec2, Vec2),
    step: f32,
    radius: f32,
    place: impl Fn(Vec2) -> Vec3,
) {
    for axis in 0..2 {
        let (first, last) = ((min[axis] / step).ceil(), (max[axis] / step).floor());
        for i in first as i32..=last as i32 {
            let (mut a, mut b) = (min, max);
            a[axis] = i as f32 * step;
            b[axis] = a[axis];
            tube(mesh, &[place(a), place(b)], radius, |_| GRID);
        }
    }
}

/// A smoothly shaded surface with a color per point.
pub fn surface(mesh: &mut Mesh, points: &[Vec3], triangles: &[[u32; 3]], colors: &[Rgba]) {
    let mut normals = vec![Vec3::ZERO; points.len()];
    for t in triangles {
        let [a, b, c] = t.map(|n| points[n as usize]);
        let area = (b - a).cross(c - a);
        for n in t {
            normals[*n as usize] += area;
        }
    }
    for t in triangles {
        mesh.triangle(
            t.map(|n| points[n as usize]),
            t.map(|n| normals[n as usize].normalize_or_zero()),
            t.map(|n| colors[n as usize]),
            style::LIT,
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn steps_are_round_and_give_a_few_lines() {
        for (range, step) in [(5.0, 1.0), (7.0, 2.0), (145.0, 50.0), (0.04, 0.01)] {
            assert!((nice_step(range) / step - 1.0).abs() < 1e-4, "{range}");
        }
    }

    #[test]
    fn tube_skips_repeated_points() {
        let mut mesh = Mesh::default();
        tube(&mut mesh, &[Vec3::ZERO, Vec3::ZERO, Vec3::Z], 0.1, |_| GRID);
        assert_eq!(mesh.vertices.len(), 24);
        assert!(
            mesh.vertices
                .iter()
                .all(|v| Vec3::from(v.position).is_finite())
        );
    }
}
