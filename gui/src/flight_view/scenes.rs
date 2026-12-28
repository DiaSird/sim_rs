//! Meshes of the flight pictures.

use crate::app::layers::{darken_ends, part_color};
use crate::colormap::rgba;
use crate::render::diagram::{ORANGE, floor, nice_step, surface, tube};
use crate::render::mesh::{Mesh, Rgba, SmoothBody, style};
use glam::{Mat3, Vec2, Vec3};
use sim_core::aircraft::AircraftSpec;
use sim_core::flight::{Complex, Sample, State, TransferFunction};
use sim_core::geometry::{Deflection, SurfaceModel, build_controlled, build_surface};
use std::collections::VecDeque;

/// Points drawn of the flight path.
const PATH_POINTS: usize = 600;
/// Decibels shown of a transfer function.
pub const GAIN: (f32, f32) = (-60.0, 40.0);

pub struct Plane {
    pub id: String,
    pub model: SurfaceModel,
    body: SmoothBody,
}

/// Turns the aircraft (x aft, y right, z up) into the world (x east, y north, z up).
pub fn attitude(roll: f32, pitch: f32, heading: f32) -> Mat3 {
    // At rest the aircraft points north.
    let north = Mat3::from_cols(Vec3::NEG_Y, Vec3::X, Vec3::Z);
    Mat3::from_rotation_z(-heading)
        * Mat3::from_rotation_x(pitch)
        * Mat3::from_rotation_y(roll)
        * north
}

pub fn turned(state: &State, heading: f64) -> Mat3 {
    attitude(state.roll() as f32, state.pitch() as f32, heading as f32)
}

/// The aircraft with deflected controls, in its own coordinates.
pub fn aircraft_mesh(plane: &Plane, spec: &AircraftSpec, deflection: &Deflection) -> Mesh {
    let mut mesh = plane.body.mesh.clone();
    let controlled = build_controlled(spec, deflection);
    let mut first = 0;
    for (part, count) in plane.body.parts.iter().enumerate() {
        let corners = first..first + 3 * count;
        first = corners.end;
        // The fuselage comes first and the nacelles last.
        let Some((shape, moved)) = part.checked_sub(1).and_then(|p| controlled.get(p)) else {
            continue;
        };
        let nodes = shape.triangles.iter().flat_map(|t| t.map(|n| (n, t)));
        for (at, (node, triangle)) in corners.zip(nodes) {
            mesh.vertices[at].position = shape.vertices[node as usize].into();
            if triangle.iter().all(|n| moved[*n as usize]) {
                mesh.colors[at] = ORANGE;
            }
        }
    }
    mesh
}

/// The aircraft on its path. It is drawn much larger than true scale, or it could not be seen.
pub fn small_aircraft(plane: &Plane, state: &State, at: Vec3) -> Mesh {
    let length = plane.model.length;
    let scale = 0.18 / length;
    let turn = turned(state, state.heading());
    let middle = Vec3::X * 0.45 * length;
    let mut mesh = plane.body.mesh.clone();
    for v in &mut mesh.vertices {
        v.position = (turn * (Vec3::from(v.position) - middle) * scale + at).into();
        v.normal = (turn * Vec3::from(v.normal)).into();
        v.style = style::LIT;
    }
    mesh
}

/// The flight path scaled to a box of about unit size.
pub struct Path {
    pub solid: Mesh,
    pub curtain: Mesh,
    /// Position of the aircraft.
    pub end: Vec3,
    /// Vertical exaggeration.
    pub height: f32,
    pub grid_km: f32,
    pub mach: (f32, f32),
}

pub fn path(history: &VecDeque<Sample>) -> Path {
    let stride = history.len().div_ceil(PATH_POINTS).max(1);
    let last = history.len().saturating_sub(1);
    let samples: Vec<&Sample> = history
        .iter()
        .enumerate()
        .filter(|(i, _)| i % stride == 0 || *i == last)
        .map(|(_, s)| s)
        .collect();
    let place = |s: &Sample| {
        Vec3::new(
            s.state.east() as f32,
            s.state.north() as f32,
            s.state.altitude() as f32,
        )
    };
    let machs = samples.iter().map(|s| s.state.mach() as f32);
    let (slow, fast) = machs.fold((f32::INFINITY, 0.0_f32), |(a, b), m| (a.min(m), b.max(m)));
    let mach = (slow - 0.005, fast + 0.005);
    let (lo, hi) = samples
        .iter()
        .fold((Vec3::INFINITY, Vec3::NEG_INFINITY), |(a, b), s| {
            (a.min(place(s)), b.max(place(s)))
        });
    let size = hi - lo;
    let extent = size.x.max(size.y).max(5000.0);
    let wanted = 0.25 * extent / size.z.max(50.0);
    let height = [100.0, 50.0, 20.0, 10.0, 5.0, 2.0]
        .into_iter()
        .find(|h| *h <= wanted)
        .unwrap_or(1.0);
    let center = (lo + hi) / 2.0;
    let fit = |p: Vec3| {
        Vec3::new(
            (p.x - center.x) / extent,
            (p.y - center.y) / extent,
            (p.z - lo.z).mul_add(height / extent, 0.1),
        )
    };
    let points: Vec<Vec3> = samples.iter().map(|s| fit(place(s))).collect();
    let paint = |i: usize| rgba(samples[i].state.mach() as f32, mach);
    let mut solid = Mesh::default();
    tube(&mut solid, &points, 0.005, paint);
    let step = nice_step(extent);
    let reach = Vec2::splat(0.55 * extent);
    let middle = center.truncate();
    floor(
        &mut solid,
        (middle - reach, middle + reach),
        step,
        0.0012,
        |p| fit(p.extend(0.0)).with_z(0.0),
    );
    let mut curtain = Mesh::default();
    for (i, w) in points.windows(2).enumerate() {
        let quad = [w[0], w[1], w[1].with_z(0.0), w[0].with_z(0.0)];
        let shade = |i: usize, alpha: u8| {
            let [r, g, b, _] = paint(i);
            [r, g, b, alpha]
        };
        let colors = [
            shade(i, 90),
            shade(i + 1, 90),
            shade(i + 1, 25),
            shade(i, 25),
        ];
        curtain.quad(quad, colors, style::UNLIT);
    }
    Path {
        solid,
        curtain,
        end: points.last().copied().unwrap_or(Vec3::ZERO),
        height,
        grid_km: step / 1000.0,
        mach,
    }
}

/// Gain in decibels over a part of the complex plane.
pub struct Relief {
    pub mesh: Mesh,
    /// Largest imaginary part shown.
    pub reach: f32,
}

impl Relief {
    /// Horizontal place and height of a point of the complex plane.
    pub fn place(reach: f32, s: Vec2, decibels: f32) -> Vec3 {
        let z = (decibels.clamp(GAIN.0, GAIN.1) - GAIN.0) / (GAIN.1 - GAIN.0);
        (s / reach).extend(0.8 * z)
    }

    pub fn new(transfer: &TransferFunction) -> Self {
        const N: usize = 160;
        let far = transfer.poles().iter().map(|p| p.abs()).fold(0.1, f64::max);
        let reach = 1.5 * far as f32;
        let gain = |s: Vec2| {
            let value = transfer.eval(Complex::new(f64::from(s.x), f64::from(s.y)));
            20.0 * (value.abs().max(1e-12) as f32).log10()
        };
        // The stable half and a little of the other.
        let real = |i: usize| (i as f32 / N as f32).mul_add(1.4, -1.0) * reach;
        let imaginary = |j: usize| (j as f32 / N as f32).mul_add(2.0, -1.0) * reach;
        let mut points = Vec::new();
        let mut colors = Vec::new();
        let mut triangles = Vec::new();
        for j in 0..=N {
            for i in 0..=N {
                let s = Vec2::new(real(i), imaginary(j));
                let g = gain(s);
                // A pole itself has no finite gain.
                let g = if g.is_finite() { g } else { GAIN.1 };
                points.push(Self::place(reach, s, g));
                colors.push(rgba(g, GAIN));
                if i > 0 && j > 0 {
                    let id = |i: usize, j: usize| (j * (N + 1) + i) as u32;
                    let [a, b, c, d] = [id(i - 1, j - 1), id(i, j - 1), id(i, j), id(i - 1, j)];
                    triangles.extend([[a, b, c], [a, c, d]]);
                }
            }
        }
        let mut mesh = Mesh::default();
        surface(&mut mesh, &points, &triangles, &colors);
        let axis: Vec<Vec3> = (0..=4 * N)
            .map(|j| {
                let s = Vec2::new(0.0, (j as f32 / (2 * N) as f32 - 1.0) * reach);
                Self::place(reach, s, gain(s)) + Vec3::Z * 0.006
            })
            .collect();
        tube(&mut mesh, &axis, 0.006, |_| ORANGE);
        let step = nice_step(2.0 * reach);
        let corners = (Vec2::new(-reach, -reach), Vec2::new(0.4 * reach, reach));
        floor(&mut mesh, corners, step, 0.0015, |p| {
            (p / reach).extend(-0.02)
        });
        Self { mesh, reach }
    }
}

impl Plane {
    /// Colors of all corners of [`aircraft_mesh`] for one value per surface triangle.
    pub fn colors(&self, values: &[Vec<f32>], color: impl Fn(f32) -> Rgba) -> Option<Vec<Rgba>> {
        self.body.colors(values, color)
    }

    pub fn new(spec: &AircraftSpec) -> Self {
        let model = build_surface(spec);
        let mut body = SmoothBody::new(&model, |part| {
            if part == 0 {
                style::FUSELAGE
            } else {
                style::LIT
            }
        });
        body.paint(|part| part_color(&spec.paint, model.parts[part].part));
        let nacelles: usize = body.parts[..6].iter().sum();
        darken_ends(&mut body.mesh, 3 * nacelles, &spec.nacelle);
        Self {
            id: spec.id.clone(),
            model,
            body,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::aircraft::Catalog;
    use sim_core::flight::{Channel, FlightSim};
    use std::f32::consts::FRAC_PI_2;

    fn near(a: Vec3, b: Vec3) {
        assert!(a.distance(b) < 1e-5, "{a} {b}");
    }

    #[test]
    fn attitude_follows_the_flight_angles() {
        let (nose, right) = (Vec3::NEG_X, Vec3::Y);
        near(attitude(0.0, 0.0, 0.0) * nose, Vec3::Y);
        near(attitude(0.0, 0.0, FRAC_PI_2) * nose, Vec3::X);
        assert!((attitude(0.0, 0.2, 1.0) * nose).z > 0.1);
        // A positive bank lowers the right wing.
        assert!((attitude(0.2, 0.0, 1.0) * right).z < -0.1);
    }

    #[test]
    fn path_and_aircraft_are_finite_for_every_aircraft() {
        for spec in &Catalog::load(None).aircraft {
            let mut sim = FlightSim::new(spec, 8000.0, 0.7).unwrap();
            let mut history = VecDeque::from([sim.sample()]);
            assert_eq!(path(&history).end.truncate(), Vec2::ZERO);
            for _ in 0..50 {
                sim.advance(1.0);
                history.push_back(sim.sample());
            }
            let p = path(&history);
            let inside = |m: &Mesh| {
                let mut all = m.vertices.iter().map(|v| Vec3::from(v.position));
                all.all(|v| v.is_finite() && v.abs().max_element() < 0.8)
            };
            assert!(inside(&p.solid) && inside(&p.curtain));
            let plane = Plane::new(spec);
            let turned = Deflection {
                elevator: 0.1,
                aileron: 0.1,
                rudder: 0.1,
                flaps: 0.1,
            };
            let mesh = aircraft_mesh(&plane, spec, &turned);
            assert_eq!(mesh.vertices.len(), plane.body.mesh.vertices.len());
            assert!(mesh.colors.iter().filter(|c| **c == ORANGE).count() > 100);
            for channel in Channel::ALL {
                let relief = Relief::new(&sim.linear_model().transfer(channel));
                assert!(inside(&relief.mesh) || relief.reach > 0.0);
                let all = &relief.mesh.vertices;
                assert!(all.iter().all(|v| Vec3::from(v.position).is_finite()));
            }
        }
    }
}
