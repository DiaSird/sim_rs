//! Slow, buoyant air flow in a two-dimensional section (Boussinesq approximation).
//!
//! Finite differences on a staggered grid: `u` and `w` live on cell faces, pressure and
//! temperature at cell centers. The energy equation is solved together with the flow.

use glam::{DVec2, dvec2};

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Cell {
    Air,
    /// Insulated solid.
    Solid,
    /// Solid that releases heat into the air, in W per m² of its surface.
    Heater(f64),
    /// Solid that exchanges heat with the air: conductance in W/(m²·K) and temperature in K.
    Wall(f64, f64),
    /// Solid that blows air in: velocity in m/s and temperature in K.
    Inlet(DVec2, f64),
    /// Opening at ambient pressure.
    Outlet,
}

#[derive(Clone, Copy, Debug)]
pub struct Fluid {
    /// m²/s, including turbulence.
    pub viscosity: f64,
    /// m²/s, including turbulence.
    pub diffusivity: f64,
    /// Density times specific heat, J/(m³·K).
    pub heat_capacity: f64,
    /// Gravity times thermal expansion, m/(s²·K).
    pub buoyancy: f64,
    /// Temperature in K without buoyancy.
    pub reference: f64,
}

pub struct Room {
    pub nx: usize,
    pub nz: usize,
    /// Cell size in metres.
    pub h: f64,
    pub cells: Vec<Cell>,
    pub fluid: Fluid,
    /// `(nx + 1) * nz` horizontal and `nx * (nz + 1)` vertical face velocities.
    u: Vec<f64>,
    w: Vec<f64>,
    p: Vec<f64>,
    pub temperature: Vec<f64>,
    pub time: f64,
}

/// Mixes central and upwind values so that no oscillations appear when flow dominates diffusion.
fn carried(speed: f64, behind: f64, ahead: f64, diffusion: f64, h: f64) -> f64 {
    let blend = (1.0 - 2.0 * diffusion / (speed.abs() * h).max(1e-12)).max(0.0);
    let central = 0.5 * (behind + ahead);
    let upwind = if speed > 0.0 { behind } else { ahead };
    speed * blend.mul_add(upwind - central, central)
}

impl Room {
    /// The border cells must not be air, so that every air cell has four neighbors.
    pub fn new(nx: usize, nz: usize, h: f64, cells: Vec<Cell>, fluid: Fluid) -> Self {
        assert_eq!(cells.len(), nx * nz);
        let border =
            |i: usize| i.is_multiple_of(nx) || i % nx == nx - 1 || i < nx || i >= nx * (nz - 1);
        assert!((0..cells.len()).all(|i| !border(i) || cells[i] != Cell::Air));
        let mut room = Self {
            nx,
            nz,
            h,
            temperature: vec![fluid.reference; nx * nz],
            p: vec![0.0; nx * nz],
            u: vec![0.0; (nx + 1) * nz],
            w: vec![0.0; nx * (nz + 1)],
            cells,
            fluid,
            time: 0.0,
        };
        room.apply_inlets();
        room
    }

    fn is_air(&self, c: usize) -> bool {
        matches!(self.cells[c], Cell::Air)
    }

    fn is_open(&self, c: usize) -> bool {
        matches!(self.cells[c], Cell::Air | Cell::Outlet)
    }

    /// Faces next to an inlet take its velocity.
    fn apply_inlets(&mut self) {
        let nx = self.nx;
        for (c, cell) in self.cells.iter().enumerate() {
            if let Cell::Inlet(v, _) = *cell {
                let (i, k) = (c % nx, c / nx);
                if i > 0 && matches!(self.cells[c - 1], Cell::Air) {
                    self.u[k * (nx + 1) + i] = v.x;
                }
                if i + 1 < nx && matches!(self.cells[c + 1], Cell::Air) {
                    self.u[k * (nx + 1) + i + 1] = v.x;
                }
                if k > 0 && matches!(self.cells[c - nx], Cell::Air) {
                    self.w[c] = v.y;
                }
                if k + 1 < self.nz && matches!(self.cells[c + nx], Cell::Air) {
                    self.w[c + nx] = v.y;
                }
            }
        }
    }

    /// Longest stable time step.
    pub fn stable_step(&self) -> f64 {
        let fastest = self
            .u
            .iter()
            .chain(&self.w)
            .fold(0.05_f64, |m, v| m.max(v.abs()));
        let diffusion = self.fluid.viscosity.max(self.fluid.diffusivity);
        (0.2 * self.h * self.h / diffusion).min(0.4 * self.h / fastest)
    }

    pub fn step(&mut self) {
        let dt = self.stable_step();
        self.move_air(dt);
        self.project(dt);
        self.carry_heat(dt);
        self.time += dt;
    }

    /// Steps until `end` seconds have been simulated.
    #[allow(clippy::while_float, reason = "every step adds a positive time")]
    pub fn run_until(&mut self, end: f64) {
        while self.time < end {
            self.step();
        }
    }

    /// Advection, friction and buoyancy.
    fn move_air(&mut self, dt: f64) {
        let (nx, nz, h, nu) = (self.nx, self.nz, self.h, self.fluid.viscosity);
        let (u, w) = (self.u.clone(), self.w.clone());
        let at_u = |i: usize, k: usize| u[k * (nx + 1) + i];
        let at_w = |i: usize, k: usize| w[k * nx + i];

        for k in 1..nz - 1 {
            for i in 1..nx {
                let (left, right) = (k * nx + i - 1, k * nx + i);
                if !self.moves(left, right) {
                    continue;
                }
                let c = at_u(i, k);

                // Beside a solid wall the air sticks, half a cell away.
                let beside = |side: usize, v: f64| {
                    let (a, b) = if side == 0 {
                        (left - nx, right - nx)
                    } else {
                        (left + nx, right + nx)
                    };
                    if self.is_open(a) || self.is_open(b) {
                        v
                    } else {
                        -c
                    }
                };

                let (e, l) = (at_u(i + 1, k), at_u(i - 1, k));
                let (n, s) = (beside(1, at_u(i, k + 1)), beside(0, at_u(i, k - 1)));

                let (wn, ws) = (
                    0.5 * (at_w(i - 1, k + 1) + at_w(i, k + 1)),
                    0.5 * (at_w(i - 1, k) + at_w(i, k)),
                );

                let flux = carried(0.5 * (c + e), c, e, nu, h)
                    - carried(0.5 * (c + l), l, c, nu, h)
                    + carried(wn, c, n, nu, h)
                    - carried(ws, s, c, nu, h);

                let friction = nu * 4.0_f64.mul_add(-c, e + l + n + s) / (h * h);
                self.u[k * (nx + 1) + i] = dt.mul_add(friction - flux / h, c);
            }
        }

        for k in 1..nz {
            for i in 1..nx - 1 {
                let (below, above) = ((k - 1) * nx + i, k * nx + i);
                if !self.moves(below, above) {
                    continue;
                }
                let c = at_w(i, k);

                let beside = |side: usize, v: f64| {
                    let (a, b) = if side == 0 {
                        (below - 1, above - 1)
                    } else {
                        (below + 1, above + 1)
                    };
                    if self.is_open(a) || self.is_open(b) {
                        v
                    } else {
                        -c
                    }
                };

                let up = if k < nz {
                    w[(k + 1).min(nz) * nx + i]
                } else {
                    c
                };
                let down = at_w(i, k - 1);

                let (e, l) = (beside(1, at_w(i + 1, k)), beside(0, at_w(i - 1, k)));
                let (ue, ul) = (
                    0.5 * (at_u(i + 1, k - 1) + at_u(i + 1, k)),
                    0.5 * (at_u(i, k - 1) + at_u(i, k)),
                );

                let flux = carried(0.5 * (c + up), c, up, nu, h)
                    - carried(0.5 * (c + down), down, c, nu, h)
                    + carried(ue, c, e, nu, h)
                    - carried(ul, l, c, nu, h);

                let friction = nu * 4.0_f64.mul_add(-c, up + down + e + l) / (h * h);
                let warm = 0.5_f64.mul_add(
                    self.temperature[below] + self.temperature[above],
                    -self.fluid.reference,
                );

                self.w[k * nx + i] =
                    dt.mul_add(self.fluid.buoyancy.mul_add(warm, friction - flux / h), c);
            }
        }
    }

    /// Whether air can cross the face between two cells freely.
    fn moves(&self, a: usize, b: usize) -> bool {
        self.is_open(a) && self.is_open(b) && (self.is_air(a) || self.is_air(b))
    }

    /// Makes the velocity free of sources with a pressure correction.
    fn project(&mut self, dt: f64) {
        const RELAX: f64 = 1.8;
        const SWEEPS: usize = 60;

        let (nx, nz, h) = (self.nx, self.nz, self.h);
        let scale = h * h / dt;
        let source: Vec<f64> = (0..nx * nz)
            .map(|c| {
                if self.is_air(c) {
                    self.divergence(c) * scale
                } else {
                    0.0
                }
            })
            .collect();
        let mut p = std::mem::take(&mut self.p);

        for sweep in 0..SWEEPS {
            let mut largest = 0.0_f64;
            for color in 0..2 {
                for k in 1..nz - 1 {
                    for i in (1 + (k + color) % 2..nx - 1).step_by(2) {
                        let c = k * nx + i;
                        if !self.is_air(c) {
                            continue;
                        }
                        let (mut sum, mut count) = (0.0, 0.0);
                        for n in [c - 1, c + 1, c - nx, c + nx] {
                            if self.is_open(n) {
                                count += 1.0;
                                // Outlets keep a pressure of zero.
                                sum += if self.is_air(n) { p[n] } else { 0.0 };
                            }
                        }
                        if count > 0.0 {
                            let change = (sum - source[c]) / count - p[c];
                            p[c] = RELAX.mul_add(change, p[c]);
                            largest = largest.max(change.abs());
                        }
                    }
                }
            }
            if sweep > 4 && largest < 1e-7 {
                break;
            }
        }
        let value = |c: usize| {
            if matches!(self.cells[c], Cell::Air) {
                p[c]
            } else {
                0.0
            }
        };
        for k in 1..nz - 1 {
            for i in 1..nx {
                let (a, b) = (k * nx + i - 1, k * nx + i);
                if self.moves(a, b) {
                    self.u[k * (nx + 1) + i] =
                        (dt / h).mul_add(-(value(b) - value(a)), self.u[k * (nx + 1) + i]);
                }
            }
        }
        for k in 1..nz {
            for i in 1..nx - 1 {
                let (a, b) = ((k - 1) * nx + i, k * nx + i);
                if self.moves(a, b) {
                    self.w[k * nx + i] =
                        (dt / h).mul_add(-(value(b) - value(a)), self.w[k * nx + i]);
                }
            }
        }
        self.p = p;
    }

    /// Net outflow of a cell in 1/s.
    pub fn divergence(&self, c: usize) -> f64 {
        let (i, k) = (c % self.nx, c / self.nx);
        let row = k * (self.nx + 1);
        (self.u[row + i + 1] - self.u[row + i] + self.w[c + self.nx] - self.w[c]) / self.h
    }

    fn carry_heat(&mut self, dt: f64) {
        let (nx, h, a) = (self.nx, self.h, self.fluid.diffusivity);
        let old = self.temperature.clone();
        for c in 0..old.len() {
            if !self.is_air(c) {
                continue;
            }
            let (i, k) = (c % nx, c / nx);
            let row = k * (nx + 1);
            let t = old[c];
            // Neighbor and the speed towards it.
            let sides = [
                (c - 1, -self.u[row + i]),
                (c + 1, self.u[row + i + 1]),
                (c - nx, -self.w[c]),
                (c + nx, self.w[c + nx]),
            ];
            let mut gain = 0.0;
            for (n, out) in sides {
                gain += match self.cells[n] {
                    Cell::Air => f64::mul_add(a / h, old[n] - t, -carried(out, t, old[n], a, h)),
                    Cell::Solid => 0.0,
                    Cell::Heater(q) => q / self.fluid.heat_capacity,
                    Cell::Wall(conductance, wall) => {
                        // The half cell of air next to the wall resists as well.
                        let film = 2.0 * a / h;
                        let through = conductance / self.fluid.heat_capacity;
                        film * through / (film + through) * (wall - t)
                    }
                    Cell::Inlet(_, supply) => -out * if out < 0.0 { supply } else { t },
                    Cell::Outlet => -out * t,
                };
            }
            self.temperature[c] = (dt / h).mul_add(gain, t);
        }
    }

    /// Air speed at a cell center.
    pub fn speed(&self, c: usize) -> f64 {
        self.velocity(c).length()
    }

    pub fn velocity(&self, c: usize) -> DVec2 {
        let (i, k) = (c % self.nx, c / self.nx);
        let row = k * (self.nx + 1);
        dvec2(
            f64::midpoint(self.u[row + i], self.u[row + i + 1]),
            f64::midpoint(self.w[c], self.w[c + self.nx]),
        )
    }
}

/// Square cavity with a hot left and a cold right wall, a standard benchmark. Returns the
/// steady mean Nusselt number of the hot wall for `n` cells per side at Prandtl number 0.71.
pub fn heated_cavity(rayleigh: f64, n: usize) -> f64 {
    heated_cavity_field(rayleigh, n).0
}

/// Like [`heated_cavity`], with the temperatures of the `n * n` cells, row by row from below.
/// The hot wall is at 1 and the cold one at 0.
pub fn heated_cavity_field(rayleigh: f64, n: usize) -> (f64, Vec<f64>) {
    let size = n + 2;
    let h = 1.0 / n as f64;
    let cells = (0..size * size)
        .map(|c| {
            let (i, k) = (c % size, c / size);
            match (i, k) {
                (0, _) => Cell::Wall(1e12, 1.0),
                (i, _) if i == size - 1 => Cell::Wall(1e12, 0.0),
                (_, 0) => Cell::Solid,
                (_, k) if k == size - 1 => Cell::Solid,
                _ => Cell::Air,
            }
        })
        .collect();
    let fluid = Fluid {
        viscosity: 0.71,
        diffusivity: 1.0,
        heat_capacity: 1.0,
        buoyancy: rayleigh * 0.71,
        reference: 0.5,
    };
    let mut room = Room::new(size, size, h, cells, fluid);
    let nusselt = |r: &Room| {
        (1..=n)
            .map(|k| 2.0 * (1.0 - r.temperature[k * size + 1]))
            .sum::<f64>()
    };
    let mut last = 0.0;
    for _ in 0..60 {
        let end = room.time + 0.01;
        room.run_until(end);
        let now = nusselt(&room);
        if (now - last).abs() < 1e-5 * now {
            break;
        }
        last = now;
    }
    let inner = (1..=n).flat_map(|k| (1..=n).map(move |i| k * size + i));
    let temperature = inner.map(|c| room.temperature[c]).collect();
    (nusselt(&room), temperature)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Reference values of de Vahl Davis (1983).
    #[test]
    fn heated_cavity_matches_the_benchmark() {
        for (rayleigh, expected) in [(1e3, 1.118), (1e4, 2.243)] {
            let nu = heated_cavity(rayleigh, 32);
            println!("Ra {rayleigh:e}: {nu:.3} against {expected}");
            assert!((nu / expected - 1.0).abs() < 0.03, "{nu}");
        }
    }
}
