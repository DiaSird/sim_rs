//! Evaluates the rate of change of the flow, one block of layers at a time.

use super::{Cons, Field, Prim, Real, Scheme, Stencil};
use crate::embed::{Embedding, WallMotion, WallSide, flag};
use crate::grid::{Grid, NG};
use glam::Vec3;
use wide::f32x8;

/// Face fluxes reused between neighbouring rows and layers.
#[derive(Default)]
pub(super) struct Buffers {
    x: [Vec<f32>; 5],
    y: [[Vec<f32>; 5]; 2],
    z: [[Vec<f32>; 5]; 2],
}

impl Buffers {
    fn resize(&mut self, nx: usize, ny: usize) {
        let set = |b: &mut [Vec<f32>; 5], n: usize| b.iter_mut().for_each(|v| v.resize(n, 0.0));
        set(&mut self.x, nx + 1);
        self.y.iter_mut().for_each(|b| set(b, nx));
        self.z.iter_mut().for_each(|b| set(b, nx * ny));
    }
}

pub(super) struct Context<'a> {
    pub grid: &'a Grid,
    pub embed: &'a Embedding,
    pub u: &'a Field,
    pub robust: bool,
}

impl Context<'_> {
    /// Writes the rate of change for a block of layers. Faces on a wall contribute nothing.
    pub fn block<S: Scheme>(
        &self,
        layers: std::ops::Range<usize>,
        out: &mut [&mut [f32]; 5],
        buf: &mut Buffers,
    ) {
        let g = self.grid;
        let [nx, ny, _] = g.dims();
        let plane = g.stride()[2];
        let origin = (layers.start + NG) * plane;
        buf.resize(nx, ny);
        let (mut low, mut high) = (0, 1);
        for j in 0..ny {
            let cell = g.index(0, j, layers.start) - plane;
            self.row::<S>(cell, nx, 2, &mut buf.z[low], j * nx);
        }
        for k in layers {
            let inv_z = g.z.inv_width[k + NG];
            let (mut south, mut north) = (0, 1);
            self.row::<S>(
                g.index(0, 0, k) - g.stride()[1],
                nx,
                1,
                &mut buf.y[south],
                0,
            );
            for j in 0..ny {
                let inv_y = g.y.inv_width[j + NG];
                let cell = g.index(0, j, k);
                self.row::<S>(cell - 1, nx + 1, 0, &mut buf.x, 0);
                self.row::<S>(cell, nx, 1, &mut buf.y[north], 0);
                self.row::<S>(cell, nx, 2, &mut buf.z[high], j * nx);
                let inv_x = &g.x.inv_width[NG..NG + nx];
                let flags = &self.embed.flags[cell..cell + nx];
                let has_solid = flags.iter().fold(0, |a, f| a | f) & flag::SOLID != 0;
                for v in 0..5 {
                    let x = &buf.x[v][..nx + 1];
                    let (y0, y1) = (&buf.y[south][v][..nx], &buf.y[north][v][..nx]);
                    let z0 = &buf.z[low][v][j * nx..][..nx];
                    let z1 = &buf.z[high][v][j * nx..][..nx];
                    let r = &mut out[v][cell - origin..][..nx];
                    for i in 0..nx {
                        r[i] = -(z1[i] - z0[i]).mul_add(
                            inv_z,
                            f32::mul_add(y1[i] - y0[i], inv_y, (x[i + 1] - x[i]) * inv_x[i]),
                        );
                    }
                    if has_solid {
                        for (r, f) in r.iter_mut().zip(flags) {
                            if f & flag::SOLID != 0 {
                                *r = 0.0;
                            }
                        }
                    }
                }
                std::mem::swap(&mut south, &mut north);
            }
            std::mem::swap(&mut low, &mut high);
        }
    }

    /// Fluxes on the upper faces of `n` consecutive cells.
    #[inline(always)]
    fn row<S: Scheme>(
        &self,
        first: usize,
        n: usize,
        axis: usize,
        out: &mut [Vec<f32>; 5],
        at: usize,
    ) {
        let stride = self.grid.stride()[axis];
        let wall = flag::wall(axis);
        let mut i = 0;
        while i < n {
            let cell = first + i;
            if i + 8 <= n {
                let links = |c: usize| {
                    let mut f = [0; 8];
                    f.copy_from_slice(&self.embed.flags[c..c + 8]);
                    u64::from_ne_bytes(f)
                };
                let any = links(cell - stride) | links(cell) | links(cell + stride);
                if any & (u64::from(wall) * 0x0101_0101_0101_0101) == 0 {
                    let stencil = if self.robust {
                        Stencil::Robust
                    } else {
                        Stencil::Full
                    };
                    let f = self.face::<S, f32x8>(cell, stride, axis, stencil);
                    for (o, f) in out.iter_mut().zip(f) {
                        f.store(&mut o[at + i..]);
                    }
                    i += 8;
                    continue;
                }
            }
            for i in i..(i + 8).min(n) {
                let cell = first + i;
                let open = |c: usize| self.embed.flags[c] & wall == 0;
                let f = if !open(cell) {
                    [0.0; 5]
                } else {
                    let (left_open, right_open) = (open(cell - stride), open(cell + stride));
                    let stencil = if self.robust {
                        Stencil::Robust
                    } else if left_open && right_open {
                        Stencil::Full
                    } else {
                        Stencil::NearWall {
                            left_open,
                            right_open,
                        }
                    };
                    self.face::<S, f32>(cell, stride, axis, stencil)
                };
                for (o, f) in out.iter_mut().zip(f) {
                    o[at + i] = f;
                }
            }
            i += 8;
        }
    }

    #[inline(always)]
    fn face<S: Scheme, R: Real>(
        &self,
        cell: usize,
        stride: usize,
        axis: usize,
        stencil: Stencil,
    ) -> Cons<R> {
        let s = std::array::from_fn(|m| self.u.prim::<R>(cell + m * stride - stride));
        S::face(&s, axis, stencil)
    }

    /// Contribution of a slip wall, solved from the fluid side only.
    ///
    /// The wall takes the pressure of the cell and lets gas slide along the true surface. Along
    /// an oblique one it therefore crosses the stair-stepped faces, in through some and out
    /// through others. A deflected control surface keeps its steps and only turns the direction
    /// in which the gas slides.
    pub fn wall_rate(&self, w: &WallSide, motion: &WallMotion) -> Cons<f32> {
        let axis = w.axis as usize;
        let cell = w.cell as usize;
        let mut wall: Prim<f32> = self.u.prim(cell);
        let velocity = Vec3::from(wall.vel);
        wall.vel = if w.gap {
            // In a gap one cell wide, the flow through the steps of the two surfaces would not
            // balance and would feed itself. Close the steps there.
            [0.0; 3]
        } else {
            (velocity - (velocity.dot(motion.normal) - motion.speed) * motion.normal).into()
        };
        let index = cell / self.grid.stride()[axis]
            % [
                self.grid.stride()[1],
                self.grid.stride()[2] / self.grid.stride()[1],
                usize::MAX,
            ][axis];
        let inv = self.grid.axis(axis).inv_width[index];
        let scale = if w.plus { -inv } else { inv };
        wall.flux(axis).map(|f| f * scale)
    }
}
