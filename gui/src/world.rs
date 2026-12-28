//! Land, sea and runways below a flight.

use crate::render::mesh::{Mesh, Rgba, style};
use glam::{DVec2, DVec3, Vec3};
use sim_core::flight::{Mission, Place, RUNWAY, Route, Runway, State};
use std::f64::consts::TAU;

const FIELD: Rgba = [54, 84, 60, 255];
const SEA: Rgba = [32, 66, 104, 255];
const COAST: Rgba = [150, 176, 150, 170];
const FIELD_LINE: Rgba = [110, 142, 122, 110];
const ASPHALT: Rgba = [62, 66, 74, 255];
const PAINT: Rgba = [226, 230, 234, 255];
const ROCK: Rgba = [84, 92, 98, 255];
const SNOW: Rgba = [230, 236, 242, 255];
const GATE: Rgba = [240, 110, 205, 210];
/// Colors of the sky at the horizon and further up, with their heights in m.
const SKY: [(f64, Rgba); 4] = [
    (-60_000.0, [128, 156, 184, 255]),
    (4000.0, [128, 156, 184, 255]),
    (40_000.0, [72, 112, 160, 255]),
    (160_000.0, [30, 62, 112, 255]),
];
/// Distance to the edge of the ground in m.
const HORIZON: f64 = 150_000.0;
/// The runway of a flight straight to the north starts this far behind the aircraft, in m.
const RUN_UP: f64 = 60.0;
/// Latitude and longitude of Mount Fuji, and its profile as distances and heights in m.
const FUJI: [f64; 2] = [35.3606, 138.7274];
const PROFILE: [[f64; 2]; 6] = [
    [250.0, 3700.0],
    [1800.0, 2850.0],
    [3600.0, 2050.0],
    [6500.0, 1300.0],
    [11_000.0, 650.0],
    [18_000.0, 0.0],
];
/// Distance between the gates that show the way, in m, and their number.
const GATES: (f64, usize) = (1500.0, 12);

/// Islands on the flat map of a flight.
pub struct Scenery {
    pub coast: Vec<Vec<DVec2>>,
    land: Vec<[DVec2; 3]>,
    fuji: DVec2,
}

#[derive(Default)]
pub struct World {
    pub runways: Vec<Runway>,
    /// Without it the ground is land everywhere.
    pub scenery: Option<Scenery>,
}

fn cross(a: DVec2, b: DVec2, c: DVec2) -> f64 {
    (b - a).perp_dot(c - a)
}

/// Splits a polygon into triangles by cutting off its corners one by one.
fn triangles(polygon: &[DVec2]) -> Vec<[DVec2; 3]> {
    let mut rest = polygon.to_vec();
    let area: f64 = (0..rest.len())
        .map(|i| rest[i].perp_dot(rest[(i + 1) % rest.len()]))
        .sum();
    if area < 0.0 {
        rest.reverse();
    }
    let mut found = Vec::with_capacity(rest.len());
    while rest.len() > 3 {
        let n = rest.len();
        let corner = |i: usize| [rest[(i + n - 1) % n], rest[i], rest[(i + 1) % n]];
        let free = |i: &usize| {
            let [a, b, c] = corner(*i);
            cross(a, b, c) > 0.0
                && !rest.iter().any(|&p| {
                    p != a
                        && p != b
                        && p != c
                        && cross(a, b, p) >= 0.0
                        && cross(b, c, p) >= 0.0
                        && cross(c, a, p) >= 0.0
                })
        };
        // A simplified coast can cross itself. Then any corner goes, without a triangle.
        let ear = (0..n).find(free);
        if let Some(i) = ear {
            found.push(corner(i));
        }
        rest.remove(ear.unwrap_or(0));
    }
    if let [a, b, c] = rest[..] {
        found.push([a, b, c]);
    }
    found
}

impl World {
    /// Two runways on a flight straight to the north.
    pub fn straight(distance: Option<f64>) -> Self {
        let runway = |north| Runway {
            start: Place {
                position: DVec2::new(0.0, north),
                heading: 0.0,
            },
            length: RUNWAY.0,
            width: RUNWAY.1,
        };
        Self {
            runways: std::iter::once(-RUN_UP)
                .chain(distance)
                .map(runway)
                .collect(),
            scenery: None,
        }
    }

    pub fn japan(route: &Route) -> Self {
        let map = route.map();
        let coast: Vec<Vec<DVec2>> = include_str!("../assets/japan.txt")
            .lines()
            .filter(|l| !l.starts_with('#'))
            .map(|line| {
                line.split(';')
                    .filter_map(|p| {
                        let (lon, lat) = p.split_once(' ')?;
                        let (lon, lat): (f64, f64) = (lon.parse().ok()?, lat.parse().ok()?);
                        Some(map.place(lat / 100.0, lon / 100.0))
                    })
                    .collect()
            })
            .collect();
        Self {
            runways: route.runways().to_vec(),
            scenery: Some(Scenery {
                land: coast.iter().flat_map(|c| triangles(c)).collect(),
                coast,
                fuji: map.place(FUJI[0], FUJI[1]),
            }),
        }
    }

    /// Ground around the aircraft. `place` takes metres east, north and up from the aircraft.
    ///
    /// The layers lie a little apart, and further when seen from high up, or the depth of the
    /// picture could not tell them from each other.
    pub fn ground(&self, state: &State, place: impl Fn(Vec3) -> Vec3) -> (Mesh, Mesh) {
        let (mut solid, mut lines) = (Mesh::default(), Mesh::default());
        let here = DVec3::new(state.east(), state.north(), state.altitude());
        let height = here.z;
        let at = |p: DVec2, z: f64| place((p.extend(z) - here).as_vec3());
        let level = |low: f64| -0.005_f64.mul_add(height.max(0.0), 0.6) * low;
        let base = here.truncate();
        let [sea, land, field] = [6.0, 1.0, 0.5].map(level);
        let square = [[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]];
        let (color, z) = self.scenery.as_ref().map_or((FIELD, land), |_| (SEA, sea));
        sky(&mut solid, |p, z| at(base + p, height + z));
        let corners = square.map(|c| at(base + DVec2::from(c) * HORIZON, z));
        solid.quad(corners, [color; 4], style::UNLIT);
        if let Some(scenery) = &self.scenery {
            for t in &scenery.land {
                let near = |f: fn(f64, f64) -> f64| t[0].map_with(t[1], f).map_with(t[2], f);
                let (lo, hi) = (near(f64::min) - base, near(f64::max) - base);
                if lo.max_element() < HORIZON && hi.min_element() > -HORIZON {
                    let corners = t.map(|p| at(p, land));
                    solid.triangle(corners, [Vec3::Z; 3], [FIELD; 3], style::UNLIT);
                }
            }
            for ring in &scenery.coast {
                for (a, b) in ring.iter().zip(ring.iter().cycle().skip(1)) {
                    if a.distance(base) < HORIZON {
                        lines.line([at(*a, land), at(*b, land)], COAST, 0);
                    }
                }
            }
            if scenery.fuji.distance(base) < HORIZON {
                mountain(&mut solid, |p, z| at(scenery.fuji + p, z + land));
            }
        }
        for runway in &self.runways {
            if runway.start.position.distance(base) < 60_000.0 {
                draw_runway(&mut solid, runway, here, field, self.scenery.is_some(), &at);
            }
        }
        let step = if height < 400.0 {
            100.0
        } else if height < 3000.0 {
            500.0
        } else {
            2000.0
        };
        let reach = 40.0 * step;
        // The lines stay on the ground while the aircraft moves over them.
        let first = (base / step).floor() * step;
        for i in -40..=40 {
            let v = f64::from(i) * step;
            for [a, b] in [
                [DVec2::new(v, -reach), DVec2::new(v, reach)],
                [DVec2::new(-reach, v), DVec2::new(reach, v)],
            ] {
                lines.line([at(first + a, land), at(first + b, land)], FIELD_LINE, 0);
            }
        }
        (solid, lines)
    }
}

/// Small helper for bounds of triangles.
trait MapWith {
    fn map_with(self, other: Self, f: fn(f64, f64) -> f64) -> Self;
}

impl MapWith for DVec2 {
    fn map_with(self, other: Self, f: fn(f64, f64) -> f64) -> Self {
        Self::new(f(self.x, other.x), f(self.y, other.y))
    }
}

/// A wall far behind the edge of the ground.
fn sky(solid: &mut Mesh, at: impl Fn(DVec2, f64) -> Vec3) {
    const SIDES: u32 = 24;
    let way = |i: u32| {
        let (s, c) = (f64::from(i) * TAU / f64::from(SIDES)).sin_cos();
        DVec2::new(s, c) * 1.5 * HORIZON
    };
    for pair in SKY.windows(2) {
        let [(low, a), (high, b)] = [pair[0], pair[1]];
        for i in 0..SIDES {
            let (p, q) = (way(i), way(i + 1));
            let corners = [at(p, low), at(q, low), at(q, high), at(p, high)];
            solid.quad(corners, [a, a, b, b], style::UNLIT);
        }
    }
}

fn mountain(solid: &mut Mesh, at: impl Fn(DVec2, f64) -> Vec3) {
    const SIDES: u32 = 32;
    let ring = |[r, h]: [f64; 2], i: u32| {
        let (s, c) = (f64::from(i) * TAU / f64::from(SIDES)).sin_cos();
        at(DVec2::new(s, c) * r, h)
    };
    for pair in PROFILE.windows(2) {
        let color = |[_, h]: [f64; 2]| {
            if h > 2400.0 {
                SNOW
            } else if h > 1000.0 {
                ROCK
            } else {
                FIELD
            }
        };
        for i in 0..SIDES {
            let corners = [
                ring(pair[1], i + 1),
                ring(pair[1], i),
                ring(pair[0], i),
                ring(pair[0], i + 1),
            ];
            let (low, high) = (color(pair[1]), color(pair[0]));
            solid.quad(corners, [low, low, high, high], style::LIT);
        }
    }
}

fn draw_runway(
    solid: &mut Mesh,
    runway: &Runway,
    here: DVec3,
    field: f64,
    ground: bool,
    at: &impl Fn(DVec2, f64) -> Vec3,
) {
    let (length, width) = (runway.length, runway.width);
    // Rectangle by its lower left corner and size, across and along the runway.
    let mut flat = |[x, y]: [f64; 2], [w, l]: [f64; 2], z: f64, color| {
        let corners = [[x, y], [x + w, y], [x + w, y + l], [x, y + l]]
            .map(|[x, y]| at(runway.start.moved(y, x).position, z));
        solid.quad(corners, [color; 4], style::UNLIT);
    };
    if ground {
        // Some runways lie on reclaimed land that the simplified coast leaves out.
        flat([-450.0, -400.0], [900.0, length + 800.0], field, FIELD);
    }
    flat([-0.5 * width, 0.0], [width, length], 0.0, ASPHALT);
    let mut mark = |x: f64, y: f64, size: [f64; 2]| flat([x, y], size, 0.15, PAINT);
    for side in [-0.48, 0.46] {
        mark(side * width, 0.0, [0.02 * width, length]);
    }
    for i in 0..(length / 60.0 - 1.0) as usize {
        mark(-0.45, (i as f64).mul_add(60.0, 50.0), [0.9, 30.0]);
    }
    for i in 0..8 {
        let x = (f64::from(i) - 3.75) * 0.11 * width;
        for y in [6.0, length - 36.0] {
            mark(x, y, [0.05 * width, 30.0]);
        }
    }
    // Touchdown aim point.
    for x in [-9.0, 5.0] {
        mark(x, 300.0, [4.0, 45.0]);
    }
    // Lights beside the aim point: two white and two red ones on the right approach path.
    let first = runway.start.moved(300.0, (-0.5_f64).mul_add(width, -12.0));
    let away = here.truncate().distance(first.position);
    let angle = here.z.atan2(away).to_degrees();
    let size = away.mul_add(0.0012, 1.2).min(14.0);
    for (i, limit) in [3.5, 3.17, 2.83, 2.5].into_iter().enumerate() {
        let color = if angle > limit {
            PAINT
        } else {
            [235, 50, 40, 255]
        };
        let left = first.moved(0.0, -(i as f64) * 2.2 * size);
        let corner = at(left.position, 0.5);
        let edges = [
            at(left.moved(0.0, -size).position, 0.5) - corner,
            at(left.moved(size, 0.0).position, 0.5) - corner,
            at(left.position, 0.5 + size) - corner,
        ];
        solid.cuboid(corner, edges, color, style::UNLIT);
    }
}

/// Frames in the air that lead along the flight plan.
pub fn gates(mission: &Mission, state: &State, place: impl Fn(Vec3) -> Vec3) -> Mesh {
    let mut lines = Mesh::default();
    let here = DVec3::new(state.east(), state.north(), state.altitude());
    let track = &mission.plan.track;
    let along = track.fix(here.truncate()).along;
    let first = (along / GATES.0).floor() + 1.0;
    for i in 0..GATES.1 {
        let s = (first + i as f64) * GATES.0;
        if s > track.distance - 200.0 {
            break;
        }
        // A climb of five percent is within reach of every aircraft here.
        let height = mission
            .path_height(s)
            .min(0.05_f64.mul_add(s - along, here.z).max(150.0));
        let center = track.at(s);
        let (w, h) = (110.0, 45.0);
        let corner = |x: f64, z: f64| {
            let p = center.moved(0.0, x * w).position;
            place((p.extend(z.mul_add(h, height)) - here).as_vec3())
        };
        let ring = [[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]].map(|[x, z]| corner(x, z));
        for k in 0..4 {
            lines.line([ring[k], ring[(k + 1) % 4]], GATE, 0);
        }
    }
    lines
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::aircraft::Catalog;
    use sim_core::flight::FlightSim;

    fn inside(p: DVec2, ring: &[DVec2]) -> bool {
        let mut inside = false;
        for (a, b) in ring.iter().zip(ring.iter().cycle().skip(1)) {
            if (a.y > p.y) != (b.y > p.y) && p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x {
                inside = !inside;
            }
        }
        inside
    }

    #[test]
    fn land_covers_the_islands() {
        for route in &Route::ALL {
            let world = World::japan(route);
            let scenery = world.scenery.as_ref().unwrap();
            assert_eq!(scenery.coast.len(), 34);
            for ring in &scenery.coast {
                let area: f64 = ring
                    .iter()
                    .zip(ring.iter().cycle().skip(1))
                    .map(|(a, b)| a.perp_dot(*b) / 2.0)
                    .sum();
                let filled: f64 = triangles(ring)
                    .iter()
                    .map(|[a, b, c]| cross(*a, *b, *c) / 2.0)
                    .sum();
                assert!((filled / area.abs() - 1.0).abs() < 0.02, "{filled} {area}");
            }
            let on_land = |p| scenery.coast.iter().any(|r| inside(p, r));
            assert!(on_land(scenery.fuji));
            // Halfway between Okinawa and Kyushu, for one.
            assert!(!on_land(route.map().place(30.0, 135.0)));
        }
    }

    #[test]
    fn ground_and_gates_are_finite_along_a_flight() {
        let spec = &Catalog::load(None).aircraft[0];
        let route = &Route::ALL[1];
        let world = World::japan(route);
        let sim = FlightSim::on_runway(spec, route.plan()).unwrap();
        let mission = sim.mission().unwrap();
        let mut state = sim.sample().state;
        for share in [0.0, 0.5, 0.97] {
            let place = mission.plan.track.at(share * mission.plan.track.distance);
            state.0[9] = place.position.y;
            state.0[10] = place.position.x;
            let (solid, lines) = world.ground(&state, |p| p);
            let gates = gates(mission, &state, |p| p);
            for mesh in [&solid, &lines, &gates] {
                assert!(!mesh.vertices.is_empty());
                let finite = |v: &[f32; 3]| v.iter().all(|c| c.is_finite());
                assert!(mesh.vertices.iter().all(|v| finite(&v.position)));
            }
        }
    }
}
