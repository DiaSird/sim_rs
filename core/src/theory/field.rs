//! Theory cases in space, for display.

use crate::structure::Model;
use glam::{Vec2, Vec3};

/// A surface with a computed and, where one exists, a theoretical value at each point.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Field {
    pub points: Vec<Vec3>,
    pub triangles: Vec<[u32; 3]>,
    pub computed: Vec<f32>,
    pub theory: Option<Vec<f32>>,
    /// Height drawn per unit of the value. Zero keeps the true shape.
    pub relief: f32,
}

impl Field {
    /// Points in `rows` rows of `columns`, joined to a surface.
    fn grid(columns: usize, rows: usize, place: impl Fn(usize, usize) -> Vec3) -> Self {
        let id = |i: usize, j: usize| (j * columns + i) as u32;
        let mut field = Self::default();
        for j in 0..rows {
            for i in 0..columns {
                field.points.push(place(i, j));
                if i > 0 && j > 0 {
                    let [a, b, c, d] = [id(i - 1, j - 1), id(i, j - 1), id(i, j), id(i - 1, j)];
                    field.triangles.extend([[a, b, c], [a, c, d]]);
                }
            }
        }
        field
    }

    /// Averages values given per triangle to the points. Both sides are averaged alike, so
    /// that the averaging itself makes no difference between them.
    pub(super) fn from_triangles(
        points: Vec<Vec3>,
        triangles: Vec<[u32; 3]>,
        computed: &[f64],
        theory: &[f64],
        relief: f32,
    ) -> Self {
        let spread = |values: &[f64]| {
            let mut sums = vec![(0.0, 0.0); points.len()];
            for (t, v) in triangles.iter().zip(values) {
                let [a, b, c] = t.map(|n| points[n as usize]);
                let area = f64::from((b - a).cross(c - a).length());
                for n in t {
                    let s: &mut (f64, f64) = &mut sums[*n as usize];
                    s.0 = area.mul_add(*v, s.0);
                    s.1 += area;
                }
            }
            sums.iter()
                .map(|(sum, area)| (sum / area.max(1e-30)) as f32)
                .collect()
        };
        Self {
            computed: spread(computed),
            theory: Some(spread(theory)),
            points,
            triangles,
            relief,
        }
    }

    pub(super) fn append(&mut self, other: &Self) {
        let first = self.points.len() as u32;
        self.points.extend(&other.points);
        self.triangles
            .extend(other.triangles.iter().map(|t| t.map(|n| n + first)));
        self.computed.extend(&other.computed);
        if let Some(theory) = &other.theory {
            self.theory.get_or_insert_default().extend(theory);
        }
        self.relief = other.relief;
    }

    /// Shock tube with position along x and time along y, both from 0 to 1 in `theory`.
    pub(super) fn over_time(rows: &[Vec<f32>], theory: impl Fn(f32, f32) -> f32) -> Self {
        let (n, last) = (rows[0].len(), (rows.len() - 1) as f32);
        let at = |i: usize, j: usize| ((i as f32 + 0.5) / n as f32, j as f32 / last);
        let mut field = Self::grid(n, rows.len(), |i, j| {
            let (x, t) = at(i, j);
            Vec3::new(2.0 * x, 1.4 * t, 0.0)
        });
        field.computed = rows.concat();
        field.theory = Some(
            (0..rows.len())
                .flat_map(|j| (0..n).map(move |i| (i, j)))
                .map(|(i, j)| at(i, j))
                .map(|(x, t)| theory(x, t))
                .collect(),
        );
        field.relief = 0.7;
        field
    }

    /// Temperature in the heated cavity: hot wall at x = 0, height along y.
    pub(super) fn cavity(temperature: &[f64], n: usize) -> Self {
        let at = |i: usize| (i as f32 + 0.5) / n as f32;
        let mut field = Self::grid(n, n, |i, k| Vec3::new(at(i), at(k), 0.0));
        field.computed = temperature.iter().map(|&t| t as f32).collect();
        field.relief = 0.45;
        field
    }

    /// The plate near its hole, out to about four radii. The nodes come in rays of `ray` nodes
    /// that start at the hole. The computed quarter is mirrored to all four sides.
    pub(super) fn around_hole(
        m: &Model,
        ray: usize,
        stress: &[f64],
        theory: impl Fn(f64, f64) -> f64,
    ) -> Self {
        let reach = ray * 9 / 16;
        // Renumber the nodes in reach.
        let mut number = vec![u32::MAX; m.nodes.len()];
        let mut points = Vec::new();
        for (i, (n, node)) in number.iter_mut().zip(&m.nodes).enumerate() {
            if i % ray <= reach {
                *n = points.len() as u32;
                points.push(node.as_vec3());
            }
        }
        let mut triangles = Vec::new();
        let mut computed = Vec::new();
        let mut ideal = Vec::new();
        for (shell, s) in m.shells.iter().zip(stress) {
            let t = shell.nodes.map(|n| number[n as usize]);
            if t.contains(&u32::MAX) {
                continue;
            }
            let center = shell
                .nodes
                .map(|n| m.nodes[n as usize])
                .iter()
                .sum::<glam::DVec3>()
                / 3.0;
            triangles.push(t);
            computed.push(*s);
            ideal.push(theory(center.length(), center.y.atan2(center.x)));
        }
        let quarter = Self::from_triangles(points, triangles, &computed, &ideal, 0.6);
        let mut field = Self::default();
        for side in [(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)] {
            let mut part = quarter.clone();
            let flip = Vec2::from(side).extend(1.0);
            part.points.iter_mut().for_each(|p| *p *= flip);
            field.append(&part);
        }
        field
    }

    /// A shell model moved by `offset`, with one theoretical value for all of it.
    pub(super) fn shells(m: &Model, offset: Vec3, stress: &[f64], unit: f64, ideal: f64) -> Self {
        let computed: Vec<f64> = stress.iter().map(|s| s * unit).collect();
        Self::from_triangles(
            m.nodes.iter().map(|n| n.as_vec3() + offset).collect(),
            m.shells.iter().map(|s| s.nodes).collect(),
            &computed,
            &vec![ideal; stress.len()],
            0.0,
        )
    }
}
