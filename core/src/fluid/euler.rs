//! Explicit time integration of the Euler equations.

use super::field::try_zeroed;
use super::kernel::{Buffers, Context};
use super::{
    Boundary, Cons, Field, FlowConfig, FluidSolver, Freestream, Prim, Scheme, SimError, StepInfo,
    TimeStep, farfield,
};
use crate::embed::{Embedding, WallMotion, flag};
use crate::grid::{Grid, NG};
use glam::Vec3;
use rayon::prelude::*;
use std::marker::PhantomData;
use std::sync::Arc;

/// Three conserved fields, the time step and one flag byte.
const BYTES_PER_CELL: usize = 3 * 5 * 4 + 4 + 1;

/// Approximate memory for a grid of `cells` cells, ghost layers of a roughly cubic grid included.
pub fn estimate_bytes(cells: usize) -> usize {
    let side = 2.0_f64.mul_add(NG as f64, (cells as f64).cbrt());
    (side.powi(3) * BYTES_PER_CELL as f64) as usize
}

pub struct Euler<S: Scheme> {
    grid: Arc<Grid>,
    embed: Arc<Embedding>,
    /// One entry per wall of `embed`.
    walls: Vec<WallMotion>,
    cfg: FlowConfig,
    u: Field,
    start: Field,
    rate: Field,
    dt: Vec<f32>,
    step: u64,
    time: f32,
    fluid_cells: usize,
    scheme: PhantomData<S>,
}

/// Layers of constant k handled by one task.
const BLOCK: usize = 4;

/// Splits the interior layers of five arrays into blocks for parallel writing.
fn blocks<'a>(
    f: &'a mut Field,
    plane: usize,
    layers: usize,
) -> impl IndexedParallelIterator<Item = [&'a mut [f32]; 5]> {
    let range = NG * plane..(NG + layers) * plane;
    let [a, b, c, d, e] = &mut f.0;
    let split = |v: &'a mut Vec<f32>| v[range.clone()].par_chunks_mut(BLOCK * plane);
    (split(a), split(b), split(c), split(d), split(e))
        .into_par_iter()
        .map(Into::into)
}

impl<S: Scheme> Euler<S> {
    pub fn new(grid: Arc<Grid>, embed: Arc<Embedding>, cfg: FlowConfig) -> Result<Self, SimError> {
        let len = grid.padded_len();
        let needed_bytes = len.saturating_mul(BYTES_PER_CELL);
        let field = || Field::try_new(len).map_err(|_| SimError::OutOfMemory { needed_bytes });
        let solid = embed
            .flags
            .par_iter()
            .filter(|&&f| f & flag::SOLID != 0)
            .count();
        let mut solver = Self {
            u: field()?,
            start: field()?,
            rate: field()?,
            dt: try_zeroed(len, needed_bytes)?,
            step: 0,
            time: 0.0,
            fluid_cells: grid.cells() - solid,
            scheme: PhantomData,
            walls: embed.still(),
            grid,
            embed,
            cfg,
        };
        let uniform = solver.cfg.freestream.prim().to_cons();
        for (array, value) in solver.u.0.iter_mut().zip(uniform) {
            array.par_iter_mut().for_each(|v| *v = value);
        }
        Ok(solver)
    }

    /// Sets every cell from its position.
    pub fn set_state(&mut self, f: impl Fn(Vec3) -> Prim<f32>) {
        for cell in 0..self.grid.padded_len() {
            self.u.set(cell, f(self.grid.position(cell)).to_cons());
        }
    }

    /// Advances one step of at most `max_dt` time units.
    pub fn step_capped(&mut self, max_dt: f32) -> Result<StepInfo, SimError> {
        let dt = self.update_time_step(max_dt);
        for (to, from) in self.start.0.iter_mut().zip(&self.u.0) {
            to.par_iter_mut().zip(from).for_each(|(a, b)| *a = *b);
        }
        let mut density_residual = 0.0;
        // Strong-stability-preserving third-order Runge-Kutta.
        for (stage, keep) in [0.0, 0.75, 1.0 / 3.0].into_iter().enumerate() {
            self.fill_ghosts();
            self.compute_rate();
            if stage == 0 {
                density_residual = self.density_residual();
            }
            self.advance(keep);
        }
        self.step += 1;
        self.time += dt;
        self.check()?;
        Ok(StepInfo {
            step: self.step,
            time: self.time,
            density_residual,
        })
    }

    /// Fills the per-cell time steps and returns the smallest over the fluid.
    fn update_time_step(&mut self, max_dt: f32) -> f32 {
        let (grid, flags, u, cfl) = (&*self.grid, &self.embed.flags, &self.u, self.cfg.cfl);
        let [nx, ny, nz] = grid.dims();
        let plane = grid.stride()[2];
        let smallest = self.dt[NG * plane..(NG + nz) * plane]
            .par_chunks_mut(plane)
            .enumerate()
            .map(|(k, dt)| {
                let mut smallest = f32::INFINITY;
                for j in 0..ny {
                    for i in 0..nx {
                        let cell = grid.index(i, j, k);
                        let s: Prim<f32> = u.prim(cell);
                        let a = s.sound_speed();
                        let rate = (s.vel[2].abs() + a).mul_add(
                            grid.z.inv_width[k + NG],
                            (s.vel[1].abs() + a).mul_add(
                                grid.y.inv_width[j + NG],
                                (s.vel[0].abs() + a) * grid.x.inv_width[i + NG],
                            ),
                        );
                        let value = (cfl / rate).min(max_dt);
                        dt[cell - (k + NG) * plane] = value;
                        if flags[cell] & flag::SOLID == 0 {
                            smallest = smallest.min(value);
                        }
                    }
                }
                smallest
            })
            .reduce(|| f32::INFINITY, f32::min);
        if self.cfg.time_step == TimeStep::Global {
            self.dt.par_iter_mut().for_each(|v| *v = smallest);
        }
        smallest
    }

    fn ghost(&self, side: usize, inside: Prim<f32>) -> Prim<f32> {
        let axis = side / 2;
        match self.cfg.boundary[side] {
            Boundary::Farfield => farfield(inside, axis, side % 2 == 1, &self.cfg.freestream),
            Boundary::Extrapolate => inside,
            Boundary::Symmetry => {
                let mut s = inside;
                s.vel[axis] = -s.vel[axis];
                s
            }
        }
    }

    fn fill_ghosts(&mut self) {
        let dims = self.grid.dims();
        let stride = self.grid.stride();
        for side in 0..6 {
            let axis = side / 2;
            let (b, c) = [(1, 2), (0, 2), (0, 1)][axis];
            let n = dims[axis];
            let (nearest, ghosts) = if side % 2 == 0 {
                (NG, 0..NG)
            } else {
                (NG + n - 1, NG + n..2 * NG + n)
            };
            let base = |m: usize| (m % dims[b] + NG) * stride[b] + (m / dims[b] + NG) * stride[c];
            // Behind a symmetry plane each layer mirrors its own cell; elsewhere both ghost
            // layers repeat the state at the boundary.
            let mirrored = self.cfg.boundary[side] == Boundary::Symmetry;
            for layer in 0..if mirrored { NG } else { 1 } {
                let (source, targets) = if mirrored {
                    let ghost = ghosts.start + layer;
                    let plane = if side % 2 == 0 { 2 * NG } else { 2 * (NG + n) };
                    (plane - 1 - ghost, ghost..ghost + 1)
                } else {
                    (nearest, ghosts.clone())
                };
                let values: Vec<Cons<f32>> = (0..dims[b] * dims[c])
                    .into_par_iter()
                    .with_min_len(256)
                    .map(|m| {
                        let inside = self.u.prim(base(m) + source * stride[axis]);
                        self.ghost(side, inside).to_cons()
                    })
                    .collect();
                self.u.0.par_iter_mut().enumerate().for_each(|(v, array)| {
                    for (m, u) in values.iter().enumerate() {
                        for g in targets.clone() {
                            array[base(m) + g * stride[axis]] = u[v];
                        }
                    }
                });
            }
        }
    }

    fn compute_rate(&mut self) {
        let robust = self.step < self.cfg.startup_steps as u64;
        let nz = self.grid.z.n();
        let plane = self.grid.stride()[2];
        let ctx = Context {
            grid: &self.grid,
            embed: &self.embed,
            u: &self.u,
            robust,
        };
        let walls = &self.walls;
        blocks(&mut self.rate, plane, nz).enumerate().for_each_init(
            Buffers::default,
            |buf, (b, mut out)| {
                let first = b * BLOCK;
                let layers = first..(first + BLOCK).min(nz);
                ctx.block::<S>(layers.clone(), &mut out, buf);
                let range = ctx.embed.slab[layers.start]..ctx.embed.slab[layers.end];
                for (w, motion) in ctx.embed.walls[range.clone()].iter().zip(&walls[range]) {
                    let at = w.cell as usize - (first + NG) * plane;
                    let rate = ctx.wall_rate(w, motion);
                    for (array, r) in out.iter_mut().zip(rate) {
                        array[at] += r;
                    }
                }
            },
        );
    }

    fn advance(&mut self, keep: f32) {
        let plane = self.grid.stride()[2];
        let nz = self.grid.z.n();
        let blend = 1.0 - keep;
        let (start, rate, dt) = (&self.start, &self.rate, &self.dt);
        blocks(&mut self.u, plane, nz)
            .enumerate()
            .for_each(|(b, u)| {
                let offset = (b * BLOCK + NG) * plane;
                for (v, u) in u.into_iter().enumerate() {
                    let range = offset..offset + u.len();
                    let inputs = start.0[v][range.clone()]
                        .iter()
                        .zip(&rate.0[v][range.clone()])
                        .zip(&dt[range]);
                    for (u, ((s, r), dt)) in u.iter_mut().zip(inputs) {
                        *u = blend.mul_add(*u + dt * r, keep * s);
                    }
                }
            });
    }

    fn density_residual(&self) -> f32 {
        let plane = self.grid.stride()[2];
        // Ghost and solid cells keep a rate of zero.
        let sums: Vec<f64> = self.rate.0[0]
            .par_chunks(plane)
            .map(|c| c.iter().map(|&r| (r as f64).powi(2)).sum())
            .collect();
        (sums.iter().sum::<f64>() / self.fluid_cells.max(1) as f64).sqrt() as f32
    }

    /// Fails if any fluid cell has left the physical range.
    fn check(&self) -> Result<(), SimError> {
        let [nx, ny, nz] = self.grid.dims();
        let bad = (0..nz).into_par_iter().find_map_first(|k| {
            (0..ny).find_map(|j| {
                let row = self.grid.index(0, j, k);
                (row..row + nx).find(|&cell| {
                    let s: Prim<f32> = self.u.prim(cell);
                    let ok = s.rho > 0.0 && s.p > 0.0 && s.rho.is_finite() && s.p.is_finite();
                    !ok && self.embed.flags[cell] & flag::SOLID == 0
                })
            })
        });
        match bad {
            Some(cell) => Err(SimError::Diverged {
                step: self.step,
                position: self.grid.position(cell),
            }),
            None => Ok(()),
        }
    }
}

impl<S: Scheme> FluidSolver for Euler<S> {
    fn step(&mut self) -> Result<StepInfo, SimError> {
        self.step_capped(f32::INFINITY)
    }

    fn set_freestream(&mut self, fs: Freestream) {
        self.cfg.freestream = fs;
    }

    fn steer(&mut self, fs: Freestream, walls: Vec<WallMotion>) {
        let change =
            fs.mach * fs.direction() - self.cfg.freestream.mach * self.cfg.freestream.direction();
        self.cfg.freestream = fs;
        if walls.len() == self.embed.walls.len() {
            self.walls = walls;
        }
        // Seen from the aircraft, all the air changes its velocity at once.
        let [rho, x, y, z, energy] = &mut self.u.0;
        let momentum = (x, y, z).into_par_iter();
        (rho, momentum, energy)
            .into_par_iter()
            .with_min_len(1 << 14)
            .for_each(|(rho, (x, y, z), energy)| {
                let old = Vec3::new(*x, *y, *z);
                let new = old + *rho * change;
                *energy += (new.length_squared() - old.length_squared()) / (2.0 * *rho);
                (*x, *y, *z) = new.into();
            });
    }

    fn grid(&self) -> &Grid {
        &self.grid
    }

    fn prim(&self, cell: usize) -> Prim<f32> {
        self.u.prim(cell)
    }

    fn bytes(&self) -> usize {
        let fields: usize = [&self.u, &self.start, &self.rate]
            .map(Field::bytes)
            .iter()
            .sum();
        fields + self.dt.capacity() * 4 + self.embed.flags.capacity()
    }

    #[cfg(test)]
    fn corrupt(&mut self) {
        self.u.set(self.grid.index(0, 0, 0), [f32::NAN; 5]);
    }
}
