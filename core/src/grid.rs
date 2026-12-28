//! Tensor-product Cartesian grid: uniform around the body, stretched outside.

use glam::Vec3;

/// Ghost layers on every side.
pub const NG: usize = 2;

/// How far the grid reaches and how quickly its cells grow outside the body.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Extent {
    /// Distance from the body to the outer boundary, in body lengths.
    pub reach: f32,
    /// Width of a cell relative to its inner neighbour.
    pub growth: f32,
}

impl Extent {
    /// Keeps the outer boundary out of the result.
    pub const FAR: Self = Self {
        reach: 5.0,
        growth: 1.15,
    };
    /// Spends the cells on the body, for flows that have to answer quickly.
    pub const NEAR: Self = Self {
        reach: 1.5,
        growth: 1.3,
    };
}

#[derive(Clone, Debug)]
pub struct Axis {
    /// The `n + 1` faces of the interior cells.
    pub faces: Vec<f32>,
    /// Cell centres, ghosts included.
    pub centers: Vec<f32>,
    /// Reciprocal cell widths, ghosts included.
    pub inv_width: Vec<f32>,
}

impl Axis {
    pub fn from_faces(faces: Vec<f32>) -> Self {
        let n = faces.len() - 1;
        assert!(n >= NG, "an axis needs at least {NG} cells");
        let width = |i: usize| faces[i + 1] - faces[i];
        let mut centers = Vec::with_capacity(n + 2 * NG);
        let mut inv_width = Vec::with_capacity(n + 2 * NG);
        // Ghost cells mirror the interior ones.
        for g in (0..NG).rev() {
            centers.push(2.0_f32.mul_add(faces[0], -(faces[g] + width(g) / 2.0)));
            inv_width.push(1.0 / width(g));
        }
        for pair in faces.windows(2) {
            centers.push(f32::midpoint(pair[0], pair[1]));
            inv_width.push(1.0 / (pair[1] - pair[0]));
        }
        for g in 0..NG {
            let i = n - 1 - g;
            centers.push(2.0_f32.mul_add(faces[n], -(faces[i] + width(i) / 2.0)));
            inv_width.push(1.0 / width(i));
        }
        Self {
            faces,
            centers,
            inv_width,
        }
    }

    pub fn uniform(min: f32, max: f32, n: usize) -> Self {
        Self::from_faces(
            (0..=n)
                .map(|i| min + (max - min) * i as f32 / n as f32)
                .collect(),
        )
    }

    pub fn n(&self) -> usize {
        self.faces.len() - 1
    }

    /// Centre of interior cell `i`.
    pub fn center(&self, i: usize) -> f32 {
        self.centers[i + NG]
    }

    /// Interior cell whose centre is closest to `x`.
    pub fn nearest(&self, x: f32) -> usize {
        let i = self.faces.partition_point(|&f| f <= x);
        i.saturating_sub(1).min(self.n() - 1)
    }

    fn stretched(min: f32, max: f32, h: f32, reach: f32, growth: f32) -> Self {
        let n = ((max - min) / h).ceil().max(4.0) as usize;
        let start = (n as f32).mul_add(-h, min + max) / 2.0;
        let outer = |origin: f32, sign: f32| {
            // The widths form a geometric series, which gives the number of cells directly.
            let count = (reach / h)
                .mul_add((growth - 1.0) / growth, 1.0)
                .log(growth);
            let mut x = 0.0;
            (1..=count.ceil() as i32)
                .map(|i| {
                    x = h.mul_add(growth.powi(i), x);
                    sign.mul_add(x, origin)
                })
                .collect::<Vec<_>>()
        };
        let mut faces = outer(start, -1.0);
        faces.reverse();
        faces.extend((0..=n).map(|i| (i as f32).mul_add(h, start)));
        faces.extend(outer((n as f32).mul_add(h, start), 1.0));
        Self::from_faces(faces)
    }
}

#[derive(Clone, Debug)]
pub struct Grid {
    pub x: Axis,
    pub y: Axis,
    pub z: Axis,
}

impl Grid {
    /// Grid around the box `min..max` with at most `target_cells` cells.
    pub fn around(min: Vec3, max: Vec3, length: f32, target_cells: usize) -> Self {
        Self::with_extent(min, max, length, target_cells, Extent::FAR)
    }

    /// Like [`Grid::around`], with a chosen outer boundary.
    pub fn with_extent(
        min: Vec3,
        max: Vec3,
        length: f32,
        target_cells: usize,
        extent: Extent,
    ) -> Self {
        let build = |h: f32| {
            let pad = 2.0 * h;
            let reach = extent.reach * length;
            Self {
                x: Axis::stretched(min.x - pad, max.x + pad, h, reach, extent.growth),
                y: Axis::stretched(min.y - pad, max.y + pad, h, reach, extent.growth),
                z: Axis::stretched(min.z - pad, max.z + pad, h, reach, extent.growth),
            }
        };
        // `hi` always satisfies the limit; bisect in log space.
        let mut hi = length;
        while build(hi).cells() > target_cells && hi < length * 1e3 {
            hi *= 2.0;
        }
        let mut lo = hi * 1e-5;
        for _ in 0..40 {
            let h = (lo * hi).sqrt();
            let estimate = (max.x - min.x) as f64 * (max.y - min.y) as f64 * (max.z - min.z) as f64
                / (h as f64).powi(3);
            // Skip building axes that are far too fine.
            if estimate > target_cells as f64 || build(h).cells() > target_cells {
                lo = h;
            } else {
                hi = h;
            }
        }
        build(hi)
    }

    /// The part with y > 0, with a face at y = 0 and the same spacing next to the body.
    pub fn right_half(&self) -> Self {
        let middle = self.y.n() / 2;
        let offset = self.y.faces[middle];
        let faces = self.y.faces[middle..].iter().map(|f| f - offset).collect();
        Self {
            y: Axis::from_faces(faces),
            ..self.clone()
        }
    }

    /// Width of the smallest cells.
    pub fn spacing(&self) -> f32 {
        let widest = self.x.inv_width.iter().copied().fold(0.0, f32::max);
        1.0 / widest
    }

    pub fn axis(&self, axis: usize) -> &Axis {
        [&self.x, &self.y, &self.z][axis]
    }

    pub fn dims(&self) -> [usize; 3] {
        [self.x.n(), self.y.n(), self.z.n()]
    }

    pub fn cells(&self) -> usize {
        self.dims().iter().product()
    }

    pub fn stride(&self) -> [usize; 3] {
        let [nx, ny, _] = self.dims();
        [1, nx + 2 * NG, (nx + 2 * NG) * (ny + 2 * NG)]
    }

    /// Array index of an interior cell.
    pub fn index(&self, i: usize, j: usize, k: usize) -> usize {
        let s = self.stride();
        (i + NG) + (j + NG) * s[1] + (k + NG) * s[2]
    }

    /// Centre of any cell, ghosts included, from its array index.
    pub fn position(&self, cell: usize) -> Vec3 {
        let s = self.stride();
        Vec3::new(
            self.x.centers[cell % s[1]],
            self.y.centers[cell % s[2] / s[1]],
            self.z.centers[cell / s[2]],
        )
    }

    pub fn padded_len(&self) -> usize {
        self.stride()[2] * (self.z.n() + 2 * NG)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::vec3;

    fn sample(target: usize) -> Grid {
        Grid::around(vec3(0., -17.2, -3.), vec3(39.5, 17.2, 9.), 39.5, target)
    }

    #[test]
    fn cell_count_is_close_to_target() {
        for target in [1_500_000, 20_000_000] {
            let r = sample(target).cells() as f64 / target as f64;
            assert!((0.9..=1.0).contains(&r), "{r}");
        }
    }

    #[test]
    fn stretching_is_bounded_and_monotonic() {
        let g = sample(1_500_000);
        for a in 0..3 {
            let f = &g.axis(a).faces;
            let w: Vec<_> = f.windows(2).map(|p| p[1] - p[0]).collect();
            assert!(w.iter().all(|&w| w > 0.0));
            for p in w.windows(2) {
                let r = p[1] / p[0];
                assert!((1.0 / 1.16..=1.16).contains(&r), "{r}");
            }
        }
    }

    #[test]
    fn outer_boundary_is_far_on_every_side() {
        let g = sample(1_500_000);
        let reach = 5.0 * 39.5;
        assert!(g.y.faces[0] <= -17.2 - reach);
        assert!(g.x.faces[0] <= -reach && *g.x.faces.last().unwrap() >= 39.5 + reach);
        assert!(*g.y.faces.last().unwrap() >= 17.2 + reach);
        assert!(g.z.faces[0] <= -3.0 - reach && *g.z.faces.last().unwrap() >= 9.0 + reach);
    }
}
