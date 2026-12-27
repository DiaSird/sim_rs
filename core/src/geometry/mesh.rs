use glam::{DVec3, Vec3, vec3};
use std::collections::HashMap;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Part {
    Fuselage,
    Wing,
    HTail,
    VTail,
    Nacelle,
}

impl Part {
    pub const ALL: [Self; 5] = [
        Self::Fuselage,
        Self::Wing,
        Self::HTail,
        Self::VTail,
        Self::Nacelle,
    ];
}

/// A closed surface with outward-facing triangles.
#[derive(Clone, Debug)]
pub struct TriMesh {
    pub part: Part,
    pub vertices: Vec<Vec3>,
    pub triangles: Vec<[u32; 3]>,
}

impl TriMesh {
    /// Joins rings of equal, even length and closes both ends.
    ///
    /// Points `i` and `n - i` of a ring face each other. The end caps run through the
    /// midpoints of those pairs, so rings symmetric about a plane give caps that are
    /// split along it.
    pub fn loft(part: Part, rings: &[Vec<Vec3>]) -> Self {
        let n = rings[0].len();
        assert!(rings.len() >= 2 && n >= 4 && n.is_multiple_of(2));
        assert!(rings.iter().all(|r| r.len() == n));
        let mut mesh = Self {
            part,
            vertices: rings.concat(),
            triangles: Vec::new(),
        };
        let id = |ring: usize, i: usize| (ring * n + i % n) as u32;
        for r in 0..rings.len() - 1 {
            for i in 0..n {
                mesh.quad(id(r, i), id(r, i + 1), id(r + 1, i + 1), id(r + 1, i));
            }
        }
        for (r, flip) in [(0, true), (rings.len() - 1, false)] {
            mesh.cap(r * n, n, flip);
        }
        if mesh.volume() < 0.0 {
            mesh.triangles.iter_mut().for_each(|t| t.swap(1, 2));
        }
        mesh
    }

    fn quad(&mut self, a: u32, b: u32, c: u32, d: u32) {
        self.triangles.extend([[a, b, c], [a, c, d]]);
    }

    fn cap(&mut self, start: usize, n: usize, flip: bool) {
        let half = n / 2;
        let first_tri = self.triangles.len();
        let base = self.vertices.len();
        for i in 1..half {
            let mid = (self.vertices[start + i] + self.vertices[start + n - i]) / 2.0;
            self.vertices.push(mid);
        }
        let ring = |i: usize| (start + i % n) as u32;
        // The first and last midpoints are the ring points themselves.
        let mid = |i: usize| match i {
            0 => ring(0),
            i if i == half => ring(half),
            i => (base + i - 1) as u32,
        };
        for i in 0..half {
            for (a, b, c, d) in [
                (ring(i), ring(i + 1), mid(i + 1), mid(i)),
                (mid(i), mid(i + 1), ring(n - i - 1), ring(n - i)),
            ] {
                for t in [[a, b, c], [a, c, d]] {
                    if t[0] != t[1] && t[1] != t[2] && t[2] != t[0] {
                        self.triangles.push(t);
                    }
                }
            }
        }
        if flip {
            self.triangles[first_tri..]
                .iter_mut()
                .for_each(|t| t.swap(1, 2));
        }
    }

    pub fn sphere(center: Vec3, radius: f32, n: usize) -> Self {
        let rings: Vec<_> = (0..=n)
            .map(|i| {
                let a = std::f32::consts::PI * i as f32 / n as f32;
                ellipse(
                    center.with_x(radius.mul_add(-a.cos(), center.x)),
                    radius * a.sin().max(1e-3),
                    radius * a.sin().max(1e-3),
                    2 * n,
                )
            })
            .collect();
        Self::loft(Part::Fuselage, &rings)
    }

    pub fn cuboid(min: Vec3, max: Vec3) -> Self {
        let ring = |x: f32| {
            vec![
                vec3(x, max.y, max.z),
                vec3(x, max.y, min.z),
                vec3(x, min.y, min.z),
                vec3(x, min.y, max.z),
            ]
        };
        Self::loft(Part::Wing, &[ring(min.x), ring(max.x)])
    }

    /// The same shape on the other side of the plane y = 0.
    pub fn mirrored(&self) -> Self {
        Self {
            part: self.part,
            vertices: self.vertices.iter().map(|v| v.with_y(-v.y)).collect(),
            triangles: self.triangles.iter().map(|&[a, b, c]| [a, c, b]).collect(),
        }
    }

    pub fn corners(&self, tri: usize) -> [Vec3; 3] {
        self.triangles[tri].map(|i| self.vertices[i as usize])
    }

    pub fn centroid(&self, tri: usize) -> Vec3 {
        self.corners(tri).iter().sum::<Vec3>() / 3.0
    }

    /// Outward normal scaled by the triangle area.
    pub fn area_vector(&self, tri: usize) -> Vec3 {
        let [a, b, c] = self.corners(tri);
        (b - a).cross(c - a) / 2.0
    }

    pub fn normal(&self, tri: usize) -> Vec3 {
        self.area_vector(tri).normalize_or_zero()
    }

    /// Distance along `direction` from `origin` to the nearest triangle in front.
    pub fn hit(&self, origin: Vec3, direction: Vec3) -> Option<f32> {
        // Moller-Trumbore intersection.
        (0..self.triangles.len())
            .filter_map(|t| {
                let [a, b, c] = self.corners(t);
                let (u, v) = (b - a, c - a);
                let p = direction.cross(v);
                let det = u.dot(p);
                if det.abs() < 1e-12 {
                    return None;
                }
                let s = (origin - a) / det;
                let q = s.cross(u);
                let (x, y) = (s.dot(p), direction.dot(q));
                let distance = v.dot(q);
                (x >= 0.0 && y >= 0.0 && x + y <= 1.0 && distance > 0.0).then_some(distance)
            })
            .min_by(f32::total_cmp)
    }

    /// Signed volume, positive when the triangles face outwards.
    pub fn volume(&self) -> f64 {
        let v = |i: u32| -> DVec3 { self.vertices[i as usize].as_dvec3() };
        self.triangles
            .iter()
            .map(|&[a, b, c]| v(a).dot(v(b).cross(v(c))) / 6.0)
            .sum()
    }

    /// Every edge is used exactly once in each direction.
    pub fn is_closed(&self) -> bool {
        let mut edges: HashMap<(u32, u32), i32> = HashMap::new();
        for t in &self.triangles {
            for k in 0..3 {
                *edges.entry((t[k], t[(k + 1) % 3])).or_default() += 1;
            }
        }
        edges
            .iter()
            .all(|(&(a, b), &n)| n == 1 && edges.get(&(b, a)) == Some(&1))
    }

    pub fn bounds(&self) -> (Vec3, Vec3) {
        self.vertices
            .iter()
            .fold((Vec3::INFINITY, Vec3::NEG_INFINITY), |(lo, hi), &v| {
                (lo.min(v), hi.max(v))
            })
    }
}

/// Ellipse in a plane of constant x. Points 0 and n/2 lie exactly on the vertical axis
/// and points `i` and `n - i` mirror each other in y.
pub(super) fn ellipse(center: Vec3, ry: f32, rz: f32, n: usize) -> Vec<Vec3> {
    let half = n / 2;
    let side = |i: usize| {
        let a = std::f32::consts::PI * i as f32 / half as f32;
        let y = if i == 0 || i == half {
            0.0
        } else {
            ry * a.sin()
        };
        (y, rz * a.cos())
    };
    (0..n)
        .map(|i| {
            let (y, z) = if i <= half {
                side(i)
            } else {
                let (y, z) = side(n - i);
                (-y, z)
            };
            center + vec3(0.0, y, z)
        })
        .collect()
}

/// Unit-chord NACA 4-digit style section with a closed trailing edge.
///
/// Returns `2 * m` points of (x, z): the trailing edge, the upper side, the leading edge at
/// index `m`, then the lower side.
pub(super) fn airfoil(thickness: f64, camber: f64, m: usize) -> Vec<(f64, f64)> {
    let point = |i: usize, side: f64| {
        let x = (1.0 + (std::f64::consts::PI * i as f64 / m as f64).cos()) / 2.0;
        airfoil_point(thickness, camber, x, side)
    };
    (0..=m)
        .map(|i| point(i, 1.0))
        .chain((1..m).rev().map(|i| point(i, -1.0)))
        .collect()
}

/// Point at chord fraction `x` on the upper (`side` = 1) or lower (-1) surface.
pub(crate) fn airfoil_point(thickness: f64, camber: f64, x: f64, side: f64) -> (f64, f64) {
    let half = if x <= 0.0 || x >= 1.0 {
        0.0
    } else {
        let rest = [-0.1036, 0.2843, -0.3516, -0.1260];
        let polynomial = rest.iter().fold(0.0_f64, |sum, c| sum.mul_add(x, *c)) * x;
        5.0 * thickness * 0.2969_f64.mul_add(x.sqrt(), polynomial)
    };
    let p = 0.4;
    let line = if x < p {
        camber / (p * p) * x.mul_add(-x, 2.0 * p * x)
    } else {
        camber / ((1.0 - p) * (1.0 - p))
            * x.mul_add(-x, f64::mul_add(2.0 * p, x, 2.0_f64.mul_add(-p, 1.0)))
    };
    (x, side.mul_add(half, line))
}
