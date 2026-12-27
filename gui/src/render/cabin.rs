//! Seats, floor and the simulated air section inside the fuselage.

use super::mesh::{Mesh, Rgba, style};
use glam::{Vec3, vec3};
use sim_core::aircraft::AircraftSpec;
use sim_core::detail::{CUSHION_HEIGHT, CabinField, SEAT_TOP, half_width, seat_plan};

const FABRIC: Rgba = [44, 82, 140, 255];
const HEADREST: Rgba = [225, 230, 236, 255];
const FLOOR: Rgba = [96, 102, 112, 255];

/// Rows shown behind the section.
const ROWS: i32 = 8;

/// Length of cabin that is shown behind the section at `x`.
pub fn extent(spec: &AircraftSpec, x: f32) -> (f32, f32) {
    let c = &spec.cabin;
    let (first, last) = (c.first_row_x.value - 0.6, c.last_row_x.value + 0.6);
    let reach = (f64::from(ROWS) * c.row_pitch.value).min(last - first);
    let from = f64::from(x).clamp(first, last - reach);
    (from as f32, (from + reach) as f32)
}

/// Seats and floor. `color` replaces the fabric of seat `i` in a row.
pub fn furniture(spec: &AircraftSpec, x: f32, color: impl Fn(usize) -> Option<Rgba>) -> Mesh {
    let mut mesh = Mesh::default();
    let c = &spec.cabin;
    let plan = seat_plan(spec);
    let (from, to) = extent(spec, x);
    let floor = c.floor_z.value as f32;
    let half = half_width(spec, c.floor_z.value) as f32;
    let slab = [
        vec3(to - from, 0.0, 0.0),
        vec3(0.0, 2.0 * half, 0.0),
        vec3(0.0, 0.0, 0.05),
    ];
    mesh.cuboid(vec3(from, -half, floor - 0.05), slab, FLOOR, style::LIT);
    let width = 0.92 * plan.seat_width as f32;
    let rows = ((c.last_row_x.value - c.first_row_x.value) / c.row_pitch.value) as i32;
    for row in 0..=rows {
        let front = c
            .row_pitch
            .value
            .mul_add(f64::from(row), c.first_row_x.value) as f32;
        if front - 0.3 < from || front + 0.4 > to {
            continue;
        }
        for (i, y) in plan.seats.iter().enumerate() {
            let fabric = color(i);
            let (seat, head) = (fabric.unwrap_or(FABRIC), fabric.unwrap_or(HEADREST));
            let y = *y as f32 - width / 2.0;
            let across = Vec3::Y * width;
            let (cushion, top) = (floor + CUSHION_HEIGHT as f32, floor + SEAT_TOP as f32);
            // Passengers face forward, towards negative x.
            mesh.cuboid(
                vec3(front - 0.22, y, cushion - 0.12),
                [Vec3::X * 0.46, across, Vec3::Z * 0.12],
                seat,
                style::LIT,
            );
            let lean = vec3(0.12, 0.0, top - 0.2 - cushion);
            mesh.cuboid(
                vec3(front + 0.18, y, cushion),
                [Vec3::X * 0.08, across, lean],
                seat,
                style::LIT,
            );
            mesh.cuboid(
                vec3(front + 0.29, 0.2_f32.mul_add(width, y), top - 0.2),
                [Vec3::X * 0.07, across * 0.6, Vec3::Z * 0.2],
                head,
                style::LIT,
            );
            for side in [0.12_f32, 0.8] {
                let leg = vec3(front - 0.1, side.mul_add(width, y), floor);
                let edges = [
                    Vec3::X * 0.25,
                    Vec3::Y * 0.03,
                    Vec3::Z * (CUSHION_HEIGHT as f32 - 0.12),
                ];
                mesh.cuboid(leg, edges, [120, 126, 135, 255], style::LIT);
            }
        }
    }
    mesh
}

/// The simulated section at `x`. Solids leave a gap.
pub fn section(field: &CabinField, x: f32, values: &[f32], color: impl Fn(f32) -> Rgba) -> Mesh {
    let mut mesh = Mesh::default();
    let h = field.h as f32;
    let [y0, z0] = field.origin.map(|v| v as f32);
    for k in 0..field.nz {
        for i in 0..field.nx {
            let v = values[k * field.nx + i];
            if v.is_finite() {
                let (y, z) = (h.mul_add(i as f32, y0), h.mul_add(k as f32, z0));
                let corners = [
                    vec3(x, y, z),
                    vec3(x, y + h, z),
                    vec3(x, y + h, z + h),
                    vec3(x, y, z + h),
                ];
                mesh.quad(corners, [color(v); 4], style::UNLIT);
            }
        }
    }
    mesh
}
