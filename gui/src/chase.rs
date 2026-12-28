//! The aircraft seen from behind, above the ground and its runways.

use crate::app::layers::paint_look;
use crate::camera::OrbitCamera;
use crate::flight_view::scenes::turned;
use crate::render::mesh::{Mesh, Rgba, style};
use crate::render::viewport::{Projection, Scene, Viewport};
use crate::render::{Layer, Look, light};
use eframe::egui;
use glam::{Mat3, Mat4, Vec2, Vec3};
use sim_core::aircraft::AircraftSpec;
use sim_core::flight::{Airframe, RUNWAY, Sample, State};
use std::f32::consts::FRAC_PI_2;

const FIELD: Rgba = [40, 62, 50, 255];
const FIELD_LINE: Rgba = [92, 124, 104, 150];
const ASPHALT: Rgba = [62, 66, 74, 255];
const PAINT: Rgba = [226, 230, 234, 255];
const TYRE: Rgba = [30, 32, 36, 255];
const STRUT: Rgba = [176, 182, 190, 255];
/// Distance to the edge of the ground in m.
const HORIZON: f32 = 45_000.0;
/// The first runway starts this far behind the aircraft, in m.
const RUN_UP: f64 = 60.0;

/// What the picture shows besides the aircraft itself.
pub struct Extras {
    pub slice: Mesh,
    pub lines: Mesh,
    /// Distance from the start to the threshold of the destination, in m.
    pub destination: Option<f64>,
}

/// Wheels and struts in the coordinates of the aircraft.
fn landing_gear(plane: &Airframe, extension: f32) -> Mesh {
    let mut mesh = Mesh::default();
    if extension < 0.02 {
        return mesh;
    }
    let cg = Vec3::X * plane.aero.center_x as f32;
    let length = plane.gear.standing_height() as f32;
    for (i, wheel) in plane.gear.wheels().into_iter().enumerate() {
        let r = if i == 0 { 0.4 } else { 0.55 };
        // The legs come out of the body.
        let hub = cg + wheel.as_vec3() + Vec3::Z * ((1.0 - extension).mul_add(0.75 * length, r));
        for side in [-1.0, 1.0] {
            let middle = hub + Vec3::Y * side * 0.8 * r;
            let points: Vec<Vec3> = (0..12)
                .map(|k| {
                    let (s, c) = (k as f32 * std::f32::consts::TAU / 12.0).sin_cos();
                    middle + Vec3::new(c, 0.0, s) * r
                })
                .collect();
            let across = Vec3::Y * 0.3 * r;
            for k in 0..12 {
                let (a, b) = (points[k], points[(k + 1) % 12]);
                let tread = [a - across, b - across, b + across, a + across];
                mesh.quad(tread, [TYRE; 4], style::LIT);
                for face in [-across, across] {
                    let flat = [middle + face, a + face, b + face];
                    mesh.triangle(flat, [Vec3::Y * side; 3], [TYRE; 3], style::LIT);
                }
            }
        }
        let (w, top) = (0.28 * r, 0.6 * length * extension);
        let edges = [Vec3::X * 2.0 * w, Vec3::Y * 2.0 * w, Vec3::Z * top];
        mesh.cuboid(hub - Vec3::new(w, w, 0.0), edges, STRUT, style::LIT);
    }
    mesh
}

/// Ground around the aircraft. `place` takes metres east, north and up from the aircraft.
fn ground(state: &State, destination: Option<f64>, place: impl Fn(Vec3) -> Vec3) -> (Mesh, Mesh) {
    let (mut solid, mut lines) = (Mesh::default(), Mesh::default());
    let height = state.altitude() as f32;
    let mut flat = |min: Vec2, max: Vec2, lift: f32, color| {
        let z = lift - height;
        let corners = [
            Vec3::new(min.x, min.y, z),
            Vec3::new(max.x, min.y, z),
            Vec3::new(max.x, max.y, z),
            Vec3::new(min.x, max.y, z),
        ];
        solid.quad(corners.map(&place), [color; 4], style::UNLIT);
    };
    flat(Vec2::splat(-HORIZON), Vec2::splat(HORIZON), -0.3, FIELD);
    let east = -state.east() as f32;
    let (length, width) = (RUNWAY.0 as f32, RUNWAY.1 as f32);
    for start in std::iter::once(-RUN_UP).chain(destination) {
        let from = (start - state.north()) as f32;
        if from.abs() > HORIZON {
            continue;
        }
        let half = Vec2::new(width / 2.0, 0.0);
        let near = Vec2::new(east, from);
        let far = near + Vec2::Y * length;
        flat(near - half, far + half, 0.0, ASPHALT);
        let mut mark = |x: f32, y: f32, size: Vec2| {
            let corner = near + Vec2::new(x, y);
            flat(corner, corner + size, 0.15, PAINT);
        };
        for side in [-0.48_f32, 0.46] {
            mark(side * width, 0.0, Vec2::new(0.02 * width, length));
        }
        for i in 0..(length / 60.0) as usize {
            mark(-0.45, (i as f32).mul_add(60.0, 50.0), Vec2::new(0.9, 30.0));
        }
        for i in 0..8 {
            let x = (i as f32 - 3.75) * 0.11 * width;
            for y in [6.0, length - 36.0] {
                mark(x, y, Vec2::new(0.05 * width, 30.0));
            }
        }
        // Touchdown aim point.
        for x in [-9.0, 5.0] {
            mark(x, 300.0, Vec2::new(4.0, 45.0));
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
    let place_line = |a: Vec2, b: Vec2| [a, b].map(|p| place(p.extend(-0.3 - height)));
    // The lines stay on the ground while the aircraft moves over them.
    let offset = |x: f64| -(x.rem_euclid(f64::from(step))) as f32;
    let (ox, oy) = (offset(state.east()), offset(state.north()));
    for i in -40..=40 {
        let at = i as f32 * step;
        let along = [Vec2::new(at + ox, -reach), Vec2::new(at + ox, reach)];
        let across = [Vec2::new(-reach, at + oy), Vec2::new(reach, at + oy)];
        for [a, b] in [along, across] {
            lines.line(place_line(a, b), FIELD_LINE, 0);
        }
    }
    (solid, lines)
}

/// Draws the scene. `body` is in the coordinates of the aircraft.
#[expect(
    clippy::too_many_arguments,
    reason = "everything the picture depends on"
)]
pub fn show(
    view: &mut Viewport,
    ui: &mut egui::Ui,
    spec: &AircraftSpec,
    plane: &Airframe,
    mut body: Mesh,
    now: &Sample,
    extras: Extras,
    height: f32,
) -> Option<Projection> {
    let length = spec.fuselage.length.value as f32;
    let gear = now.controls.configuration.gear as f32;
    body.extend(&landing_gear(plane, gear));
    view.set(Layer::Body, &body);
    // The camera keeps its place behind the aircraft, so the ground turns instead.
    let center = Vec3::X * plane.aero.center_x as f32;
    let motion = Mat4::from_mat3(turned(&now.state, 0.0)) * Mat4::from_translation(-center);
    let back = motion.inverse();
    let heading = Mat3::from_rotation_z(now.state.heading() as f32);
    let (solid, mut lines) = ground(&now.state, extras.destination, |p| {
        back.transform_point3(heading * p)
    });
    view.set(Layer::Interior, &solid);
    view.set(Layer::Slice, &extras.slice);
    lines.extend(&extras.lines);
    view.set(Layer::Lines, &lines);
    let scene = Scene {
        height,
        start: &|aspect| {
            let half = Vec3::new(0.5, 0.5, 0.2) * length;
            OrbitCamera::frame_from(-half, half, [-FRAC_PI_2 - 0.4, 0.24], aspect)
        },
        motion,
        look: Look {
            light: light(true),
            ..paint_look(spec)
        },
        wheel: true,
    };
    view.show(ui, &scene)
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::aircraft::Catalog;
    use sim_core::flight::{FlightSim, Plan};

    #[test]
    fn wheels_stand_on_the_runway() {
        for spec in &Catalog::load(None).aircraft {
            let plan = Plan {
                altitude: 5000.0,
                mach: 0.6,
                distance: 300_000.0,
            };
            let sim = FlightSim::on_runway(spec, plan).unwrap();
            let gear = landing_gear(&sim.plane, 1.0);
            let lowest = gear
                .vertices
                .iter()
                .map(|v| v.position[2])
                .fold(f32::INFINITY, f32::min);
            let state = sim.sample().state;
            assert!((lowest + state.altitude() as f32).abs() < 0.05, "{lowest}");
            assert!(landing_gear(&sim.plane, 0.0).vertices.is_empty());
            let (solid, lines) = ground(&state, Some(300_000.0), |p| p);
            let highest = solid
                .vertices
                .iter()
                .map(|v| v.position[2])
                .fold(f32::NEG_INFINITY, f32::max);
            assert!((highest + state.altitude() as f32 - 0.15).abs() < 1e-3);
            assert_eq!(lines.vertices.len() % 2, 0);
        }
    }
}
