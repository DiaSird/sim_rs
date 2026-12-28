//! The aircraft seen from behind, above the ground and its runways.

use crate::app::layers::paint_look;
use crate::camera::OrbitCamera;
use crate::flight_view::scenes::turned;
use crate::render::mesh::{Mesh, Rgba, style};
use crate::render::viewport::{Projection, Scene, Viewport};
use crate::render::{Layer, Look, light};
use crate::world::{World, gates};
use eframe::egui;
use glam::{Mat3, Mat4, Vec3};
use sim_core::aircraft::AircraftSpec;
use sim_core::flight::{Airframe, Mission, Sample};
use std::f32::consts::FRAC_PI_2;

const TYRE: Rgba = [30, 32, 36, 255];
const STRUT: Rgba = [176, 182, 190, 255];
/// What the picture shows besides the aircraft itself.
pub struct Extras<'a> {
    pub slice: Mesh,
    pub lines: Mesh,
    pub world: &'a World,
    /// Shows the way of this flight.
    pub mission: Option<&'a Mission>,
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
    extras: Extras<'_>,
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
    let place = |p| back.transform_point3(heading * p);
    let (solid, mut lines) = extras.world.ground(&now.state, place);
    if let Some(mission) = extras.mission {
        lines.extend(&gates(mission, &now.state, place));
    }
    view.set(Layer::Interior, &solid);
    view.set(Layer::Slice, &extras.slice);
    lines.extend(&extras.lines);
    view.set(Layer::Lines, &lines);
    let scene = Scene {
        height,
        start: &|aspect| {
            let half = Vec3::new(0.5, 0.5, 0.2) * length;
            let mut camera = OrbitCamera::frame_from(-half, half, [-FRAC_PI_2, 0.14], aspect);
            camera.depth = [0.1, 8000.0];
            // The aircraft in the lower half leaves the way ahead free.
            camera.target.z = 0.16_f32.mul_add(length, camera.target.z);
            camera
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
    use sim_core::flight::{FlightSim, Plan, Track};

    #[test]
    fn wheels_stand_on_the_runway() {
        for spec in &Catalog::load(None).aircraft {
            let plan = Plan {
                altitude: 5000.0,
                mach: 0.6,
                track: Track::straight(300_000.0),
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
            let (solid, lines) = World::straight(Some(300_000.0)).ground(&state, |p| p);
            let paved = |v: &&crate::render::mesh::Vertex| {
                (v.position[2] + state.altitude() as f32).abs() < 1e-3
            };
            assert!(solid.vertices.iter().any(|v| paved(&v)));
            assert_eq!(lines.vertices.len() % 2, 0);
        }
    }
}
