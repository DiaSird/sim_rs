//! Stiffness and stress of the flat shell triangle and the frame beam.
//!
//! The shell combines the constant-strain triangle for loads in its plane with the discrete
//! Kirchhoff triangle (Batoz, Bathe and Ho, 1980) for bending.

use glam::DVec3;

/// Unknowns per node: three displacements and three rotations.
pub const DOF: usize = 6;

/// In-plane stiffness matrix of an isotropic material: terms 11 (= 22), 12 and 33.
#[derive(Clone, Copy, Debug)]
pub struct Elastic {
    pub e: f64,
    pub nu: f64,
}

impl Elastic {
    fn plane_stress(self) -> [[f64; 3]; 3] {
        let c = self.e / self.nu.mul_add(-self.nu, 1.0);
        [
            [c, self.nu * c, 0.0],
            [self.nu * c, c, 0.0],
            [0.0, 0.0, 0.5 * self.e / (1.0 + self.nu)],
        ]
    }
}

/// Local axes and flat coordinates of a triangle.
#[derive(Clone, Copy, Debug)]
pub struct Frame {
    pub axes: [DVec3; 3],
    x: [f64; 3],
    y: [f64; 3],
    pub area: f64,
}

impl Frame {
    pub fn new(p: [DVec3; 3]) -> Self {
        let e1 = (p[1] - p[0]).normalize_or_zero();
        let cross = (p[1] - p[0]).cross(p[2] - p[0]);
        let e3 = cross.normalize_or_zero();
        let e2 = e3.cross(e1);
        Self {
            axes: [e1, e2, e3],
            x: p.map(|q| (q - p[0]).dot(e1)),
            y: p.map(|q| (q - p[0]).dot(e2)),
            area: cross.length() / 2.0,
        }
    }

    /// Strains per nodal displacement (u, v) for the constant-strain triangle.
    fn membrane(&self) -> [[f64; 6]; 3] {
        let (x, y) = (&self.x, &self.y);
        let inv = 0.5 / self.area;
        let mut b = [[0.0; 6]; 3];
        for i in 0..3 {
            let (j, k) = ((i + 1) % 3, (i + 2) % 3);
            let (dx, dy) = ((y[j] - y[k]) * inv, (x[k] - x[j]) * inv);
            b[0][2 * i] = dx;
            b[1][2 * i + 1] = dy;
            b[2][2 * i] = dy;
            b[2][2 * i + 1] = dx;
        }
        b
    }

    /// Curvatures per nodal (w, θx, θy) at the point with area coordinates (1-r-s, r, s).
    fn bending(&self, r: f64, s: f64) -> [[f64; 9]; 3] {
        let (x, y) = (&self.x, &self.y);
        // Side coefficients for sides 23, 31 and 12.
        let side = |i: usize, j: usize| {
            let (dx, dy) = (x[i] - x[j], y[i] - y[j]);
            let l2 = dx.mul_add(dx, dy * dy);
            [
                -dx / l2,
                0.75 * dx * dy / l2,
                (0.25 * dx).mul_add(dx, -0.5 * dy * dy) / l2,
                -dy / l2,
                (0.25 * dy).mul_add(dy, -0.5 * dx * dx) / l2,
            ]
        };
        let sides = [side(1, 2), side(2, 0), side(0, 1)];
        let l = 1.0 - r - s;
        // Derivatives with respect to r and s: three corner functions, then sides 23, 31, 12.
        let dn = [
            [4.0_f64.mul_add(-l, 1.0), 4.0_f64.mul_add(-l, 1.0)],
            [4.0_f64.mul_add(r, -1.0), 0.0],
            [0.0, 4.0_f64.mul_add(s, -1.0)],
        ];
        let dm = [
            [4.0 * s, 4.0 * r],
            [-4.0 * s, 4.0 * (l - s)],
            [4.0 * (l - r), -4.0 * r],
        ];
        // Rotation functions Hx and Hy, differentiated by r and s.
        let mut h = [[[0.0; 2]; 9]; 2];
        for n in 0..3 {
            // Sides that end and start at this corner.
            let (p, q) = ((n + 2) % 3, (n + 1) % 3);
            let ([ap, bp, cp, dp, ep], [aq, bq, cq, dq, eq]) = (sides[p], sides[q]);
            for d in 0..2 {
                let (np, nq, corner) = (dm[p][d], dm[q][d], dn[n][d]);
                h[0][3 * n][d] = 1.5 * ap.mul_add(np, -aq * nq);
                h[0][3 * n + 1][d] = bq.mul_add(nq, bp * np);
                h[0][3 * n + 2][d] = cq.mul_add(-nq, cp.mul_add(-np, corner));
                h[1][3 * n][d] = 1.5 * dp.mul_add(np, -dq * nq);
                h[1][3 * n + 1][d] = eq.mul_add(nq, ep.mul_add(np, -corner));
                h[1][3 * n + 2][d] = -h[0][3 * n + 1][d];
            }
        }
        let inv = 0.5 / self.area;
        let (rx, ry) = ((y[2] - y[0]) * inv, (x[0] - x[2]) * inv);
        let (sx, sy) = ((y[0] - y[1]) * inv, (x[1] - x[0]) * inv);
        let mut b = [[0.0; 9]; 3];
        for i in 0..9 {
            let dx = |f: [f64; 2]| f[0].mul_add(rx, f[1] * sx);
            let dy = |f: [f64; 2]| f[0].mul_add(ry, f[1] * sy);
            b[0][i] = dx(h[0][i]);
            b[1][i] = dy(h[1][i]);
            b[2][i] = dy(h[0][i]) + dx(h[1][i]);
        }
        b
    }
}

/// Adds `scale * Bᵀ D B` for the unknowns listed in `map`.
fn accumulate<const N: usize>(
    k: &mut [[f64; 18]; 18],
    b: &[[f64; N]; 3],
    d: &[[f64; 3]; 3],
    scale: f64,
    map: [usize; N],
) {
    let db: [[f64; N]; 3] = std::array::from_fn(|i| {
        std::array::from_fn(|j| (0..3).map(|m| d[i][m] * b[m][j]).sum::<f64>() * scale)
    });
    for i in 0..N {
        for j in 0..N {
            k[map[i]][map[j]] += (0..3).map(|m| b[m][i] * db[m][j]).sum::<f64>();
        }
    }
}

const MEMBRANE: [usize; 6] = [0, 1, 6, 7, 12, 13];
const BENDING: [usize; 9] = [2, 3, 4, 8, 9, 10, 14, 15, 16];

/// Shell stiffness in global axes. `bending` is the thickness that resists bending, which is
/// larger than the skin where stringers support it.
pub fn shell_stiffness(p: [DVec3; 3], m: Elastic, skin: f64, bending: f64) -> [[f64; 18]; 18] {
    let f = Frame::new(p);
    let mut k = [[0.0; 18]; 18];
    if f.area <= 0.0 {
        return k;
    }
    let d = m.plane_stress();
    accumulate(&mut k, &f.membrane(), &d, f.area * skin, MEMBRANE);
    let flexural = f.area / 3.0 * bending.powi(3) / 12.0;
    for (r, s) in [(0.5, 0.0), (0.5, 0.5), (0.0, 0.5)] {
        accumulate(&mut k, &f.bending(r, s), &d, flexural, BENDING);
    }
    // The element has no stiffness against rotation about its normal. A small one keeps flat
    // regions solvable and is balanced, so turning the element as a whole costs nothing.
    let drill = 1e-3 * m.e * skin * f.area;
    for i in 0..3 {
        for j in 0..3 {
            k[6 * i + 5][6 * j + 5] += if i == j { drill } else { -0.5 * drill };
        }
    }
    rotate(&k, f.axes)
}

/// Turns a stiffness made of 3-by-3 blocks from local to global axes.
#[allow(
    clippy::needless_range_loop,
    reason = "indices read like the matrix product"
)]
fn rotate<const N: usize>(k: &[[f64; N]; N], axes: [DVec3; 3]) -> [[f64; N]; N] {
    let t = axes.map(|a| a.to_array());
    let mut half = [[0.0; N]; N];
    for i in 0..N {
        for j in 0..N {
            let (b, c) = (j / 3, j % 3);
            half[i][j] = (0..3).map(|m| k[i][3 * b + m] * t[m][c]).sum();
        }
    }
    let mut out = [[0.0; N]; N];
    for i in 0..N {
        let (b, c) = (i / 3, i % 3);
        for j in 0..N {
            out[i][j] = (0..3).map(|m| t[m][c] * half[3 * b + m][j]).sum();
        }
    }
    out
}

/// Stress in the skin: the larger von Mises stress of the two faces, in Pa.
pub fn shell_stress(p: [DVec3; 3], u: [[f64; DOF]; 3], m: Elastic, bending: f64) -> f64 {
    let f = Frame::new(p);
    if f.area <= 0.0 {
        return 0.0;
    }
    let mut local = [0.0; 18];
    for (n, u) in u.iter().enumerate() {
        let (shift, turn) = (DVec3::new(u[0], u[1], u[2]), DVec3::new(u[3], u[4], u[5]));
        for (i, a) in f.axes.iter().enumerate() {
            local[6 * n + i] = shift.dot(*a);
            local[6 * n + 3 + i] = turn.dot(*a);
        }
    }
    let apply =
        |b: &[f64], map: &[usize]| -> f64 { b.iter().zip(map).map(|(b, &i)| b * local[i]).sum() };
    let strain = f.membrane().map(|b| apply(&b, &MEMBRANE));
    let curvature = f.bending(1.0 / 3.0, 1.0 / 3.0).map(|b| apply(&b, &BENDING));
    let d = m.plane_stress();
    [-0.5, 0.5]
        .map(|z| {
            let e: [f64; 3] =
                std::array::from_fn(|i| (z * bending).mul_add(curvature[i], strain[i]));
            let s = d.map(|row| row.iter().zip(e).map(|(d, e)| d * e).sum::<f64>());
            von_mises(s)
        })
        .into_iter()
        .fold(0.0, f64::max)
}

/// Equivalent stress of a plane state (x, y, shear).
pub fn von_mises([x, y, t]: [f64; 3]) -> f64 {
    (3.0 * t)
        .mul_add(t, x.mul_add(x, y.mul_add(y, -x * y)))
        .max(0.0)
        .sqrt()
}

/// Cross-section of a beam.
#[derive(Clone, Copy, Debug)]
pub struct Section {
    /// m²
    pub area: f64,
    /// m⁴, in both directions.
    pub inertia: f64,
}

/// Beam stiffness in global axes.
pub fn beam_stiffness(p: [DVec3; 2], m: Elastic, s: Section) -> [[f64; 12]; 12] {
    let span = p[1] - p[0];
    let l = span.length();
    let mut k = [[0.0; 12]; 12];
    if l <= 0.0 {
        return k;
    }
    let e1 = span / l;
    let e2 = e1.any_orthonormal_vector();
    let mut pair = |i: usize, j: usize, v: f64| {
        k[i][i] += v;
        k[j][j] += v;
        k[i][j] -= v;
        k[j][i] -= v;
    };
    pair(0, 6, m.e * s.area / l);
    pair(3, 9, m.e / (2.0 * (1.0 + m.nu)) * 2.0 * s.inertia / l);
    let ei = m.e * s.inertia;
    for (w, turn, sign) in [(1, 5, 1.0), (2, 4, -1.0)] {
        let index = [w, turn, w + 6, turn + 6];
        let (a, b) = (12.0 * ei / l.powi(3), sign * 6.0 * ei / (l * l));
        let (c, d) = (4.0 * ei / l, 2.0 * ei / l);
        let block = [[a, b, -a, b], [b, c, -b, d], [-a, -b, a, -b], [b, d, -b, c]];
        for (i, row) in block.iter().enumerate() {
            for (j, v) in row.iter().enumerate() {
                k[index[i]][index[j]] += v;
            }
        }
    }
    rotate(&k, [e1, e2, e1.cross(e2)])
}
