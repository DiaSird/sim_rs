//! Air speed and temperature in a cross-section of the passenger cabin.

use super::room::{Cell, Fluid, Room};
use crate::aircraft::AircraftSpec;
use crate::flight::atmosphere;
use glam::dvec2;

/// Sensible heat of a seated person in W.
const PERSON: f64 = 75.0;
/// Fresh and recirculated air per person in m³/s.
const SUPPLY_PER_PERSON: f64 = 0.0094;
/// Insulation between the skin and the lining.
const INSULATION_THICKNESS: f64 = 0.09;
const INSULATION_CONDUCTIVITY: f64 = 0.036;
/// Distance from the skin to the lining.
const LINING: f64 = 0.12;
/// The jets keep the air turbulent, which mixes far more than molecules do. Assumed value.
const EDDY_VISCOSITY: f64 = 6e-4;
const SLOT: f64 = 0.06;

/// Size of a seat in metres.
pub const CUSHION_HEIGHT: f64 = 0.45;
pub const SEAT_TOP: f64 = 1.15;
pub const CEILING: f64 = 2.15;

/// Widths across the cabin, from left to right.
#[derive(Clone, Debug, PartialEq)]
pub struct SeatPlan {
    /// Center of every seat.
    pub seats: Vec<f64>,
    pub seat_width: f64,
}

/// Half the width between the linings at height `z` above the fuselage center.
pub fn half_width(spec: &AircraftSpec, z: f64) -> f64 {
    let f = &spec.fuselage;
    let (a, b) = (f.width.value / 2.0 - LINING, f.height.value / 2.0 - LINING);
    a * (z / b).mul_add(-(z / b), 1.0).max(0.0).sqrt()
}

pub fn seat_plan(spec: &AircraftSpec) -> SeatPlan {
    let c = &spec.cabin;
    let blocks = &c.seats;
    let across = f64::from(blocks.iter().sum::<u32>());
    let aisles = (blocks.len() - 1) as f64;
    let inner = 2.0_f64.mul_add(half_width(spec, c.floor_z.value + 0.55), -0.06);
    let seat_width = (0.5_f64.mul_add(-aisles, inner) / across).min(0.47);
    let aisle = if aisles > 0.0 {
        seat_width.mul_add(-across, inner) / aisles
    } else {
        0.0
    };
    let mut y = -inner / 2.0;
    let mut seats = Vec::new();
    for &n in blocks {
        for _ in 0..n {
            seats.push(y + seat_width / 2.0);
            y += seat_width;
        }
        y += aisle;
    }
    SeatPlan { seats, seat_width }
}

/// Values on the section, row by row from the lower left. NaN marks solids.
#[derive(Clone, Debug)]
pub struct CabinField {
    pub nx: usize,
    pub nz: usize,
    pub h: f64,
    /// Lower left corner: distance from the center line and height.
    pub origin: [f64; 2],
    /// m/s
    pub speed: Vec<f32>,
    /// K
    pub temperature: Vec<f32>,
    /// Simulated seconds.
    pub time: f64,
    /// Mean air temperature in K around each seat.
    pub at_seats: Vec<f32>,
    /// Air speed in m/s around each seat.
    pub speed_at_seats: Vec<f32>,
}

pub struct Cabin {
    room: Room,
    origin: [f64; 2],
    plan: SeatPlan,
    floor: f64,
}

impl Cabin {
    /// `skin` is the temperature of the outer skin in K.
    pub fn new(spec: &AircraftSpec, skin: f64, h: f64) -> Self {
        let c = &spec.cabin;
        let plan = seat_plan(spec);
        let floor = c.floor_z.value;
        let widest = half_width(spec, 0.0_f64.max(floor));
        let nx = 2 * ((widest / h).ceil() as usize + 1);
        let top = (floor + CEILING).min(spec.fuselage.height.value / 2.0 - LINING);
        let nz = ((top - floor) / h).ceil() as usize + 2;
        let origin = [-(nx as f64) / 2.0 * h, floor - h];

        let persons = plan.seats.len() as f64;
        let pitch = c.row_pitch.value;
        let supply = persons * SUPPLY_PER_PERSON / pitch;
        let slot = (SLOT / h).round().max(1.0) * h;
        let jet = supply / (2.0 * slot);
        let conductance = 1.0
            / (INSULATION_THICKNESS / INSULATION_CONDUCTIVITY
                + spec.structure.fuselage_skin.value
                    / spec
                        .material(crate::geometry::Part::Fuselage)
                        .map_or(100.0, |m| m.thermal_conductivity.value));
        let bin = |y: f64, z: f64| {
            let edge = half_width(spec, z);
            z > floor + 1.62 && z < floor + 2.0 && y.abs() > edge - 0.5
        };
        let center = |i: usize, k: usize| {
            (
                h.mul_add(i as f64 + 0.5, origin[0]),
                h.mul_add(k as f64 + 0.5, origin[1]),
            )
        };
        let person = |y: f64, z: f64| {
            plan.seats.iter().any(|s| {
                (y - s).abs() < 0.4 * plan.seat_width
                    && (floor + 0.32..floor + SEAT_TOP).contains(&z)
            })
        };
        let mut cells = Vec::with_capacity(nx * nz);
        for k in 0..nz {
            for i in 0..nx {
                let (y, z) = center(i, k);
                let edge = half_width(spec, z) - h;
                let beside_wall = y.abs() > edge;
                cells.push(if k == 0 {
                    Cell::Solid
                } else if beside_wall && (floor..floor + 0.12).contains(&z) {
                    Cell::Outlet
                } else if beside_wall {
                    Cell::Wall(conductance, skin)
                } else if k == nz - 1 {
                    // Slots beside the aisle blow towards the bins.
                    let aside = y.abs() - (edge - 0.62);
                    if (0.0..slot).contains(&aside) {
                        Cell::Inlet(
                            dvec2(0.35 * jet * y.signum(), -jet),
                            c.supply_temperature.value,
                        )
                    } else {
                        Cell::Solid
                    }
                } else if bin(y, z) {
                    Cell::Solid
                } else if person(y, z) {
                    Cell::Heater(0.0)
                } else {
                    Cell::Air
                });
            }
        }
        // Spread the heat of all persons over the faces that touch air.
        let touching = (0..cells.len())
            .filter(|&n| matches!(cells[n], Cell::Air))
            .flat_map(|n| [n - 1, n + 1, n - nx, n + nx])
            .filter(|&n| matches!(cells[n], Cell::Heater(_)))
            .count();
        let flux = persons * PERSON / pitch / (touching.max(1) as f64 * h);
        for cell in &mut cells {
            if let Cell::Heater(q) = cell {
                *q = flux;
            }
        }
        let air = atmosphere(spec.structure.cabin_altitude.value);
        let reference = 295.0;
        let density = air.pressure / (287.0 * reference);
        let fluid = Fluid {
            viscosity: EDDY_VISCOSITY,
            diffusivity: EDDY_VISCOSITY / 0.9,
            heat_capacity: density * 1005.0,
            buoyancy: 9.81 / reference,
            reference,
        };
        Self {
            room: Room::new(nx, nz, h, cells, fluid),
            origin,
            plan,
            floor,
        }
    }

    /// Simulates about `seconds`.
    pub fn advance(&mut self, seconds: f64) {
        let end = self.room.time + seconds;
        self.room.run_until(end);
    }

    pub fn field(&self) -> CabinField {
        let r = &self.room;
        let pick = |f: &dyn Fn(usize) -> f64| -> Vec<f32> {
            (0..r.cells.len())
                .map(|c| {
                    if r.cells[c] == Cell::Air {
                        f(c) as f32
                    } else {
                        f32::NAN
                    }
                })
                .collect()
        };
        let speed = pick(&|c| r.speed(c));
        let temperature = pick(&|c| r.temperature[c]);
        let around = |values: &[f32]| -> Vec<f32> {
            self.plan
                .seats
                .iter()
                .map(|s| {
                    let (mut sum, mut n) = (0.0, 0.0);
                    for (c, v) in values.iter().enumerate().filter(|(_, v)| v.is_finite()) {
                        let y = r.h.mul_add((c % r.nx) as f64 + 0.5, self.origin[0]);
                        let z = r.h.mul_add((c / r.nx) as f64 + 0.5, self.origin[1]);
                        if (y - s).abs() < 0.5 * self.plan.seat_width
                            && (self.floor..self.floor + SEAT_TOP + 0.2).contains(&z)
                        {
                            sum += v;
                            n += 1.0;
                        }
                    }
                    sum / n
                })
                .collect()
        };
        CabinField {
            nx: r.nx,
            nz: r.nz,
            h: r.h,
            origin: self.origin,
            at_seats: around(&temperature),
            speed_at_seats: around(&speed),
            speed,
            temperature,
            time: r.time,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::aircraft::Catalog;

    #[test]
    fn seats_fit_between_the_walls() {
        for spec in Catalog::load(None).aircraft {
            let plan = seat_plan(&spec);
            let edge = half_width(&spec, spec.cabin.floor_z.value + 0.5);
            assert_eq!(
                plan.seats.len() as u32,
                spec.cabin.seats.iter().sum::<u32>()
            );
            assert!(plan.seat_width > 0.38, "{} {}", spec.id, plan.seat_width);
            assert!(
                plan.seats
                    .iter()
                    .all(|s| s.abs() + plan.seat_width / 2.0 < edge)
            );
            let widest = plan
                .seats
                .windows(2)
                .map(|w| w[1] - w[0])
                .fold(0.0, f64::max);
            assert!(widest - plan.seat_width > 0.4, "{} aisle {widest}", spec.id);
        }
    }

    #[test]
    fn cabin_reaches_a_comfortable_steady_state() {
        for spec in Catalog::load(None).aircraft {
            let mut cabin = Cabin::new(&spec, 240.0, 0.05);
            cabin.advance(400.0);
            let f = cabin.field();
            let air =
                |v: &[f32]| -> Vec<f32> { v.iter().copied().filter(|v| v.is_finite()).collect() };
            let (t, s) = (air(&f.temperature), air(&f.speed));
            let mean = t.iter().sum::<f32>() / t.len() as f32;
            let fastest = s.iter().copied().fold(0.0, f32::max);
            println!(
                "{}: mean {:.1} °C, fastest {fastest:.2} m/s, seats {:.1?}",
                spec.id,
                mean - 273.15,
                f.at_seats
            );
            // Heat balance: supply air warms by 75 W per person over 9.4 l/s, about 8 K.
            assert!((287.0..300.0).contains(&mean), "{mean}");
            assert!((0.2..2.0).contains(&fastest), "{fastest}");
        }
    }
}
