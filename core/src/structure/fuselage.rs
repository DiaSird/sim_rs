//! Fuselage shell with frames, floor beams, windows and doors.

use super::element::Section;
use super::shell_mesh::{Role, ShellMesh, Skin, Target, fill};
use crate::aircraft::AircraftSpec;
use crate::geometry::{Part, fuselage_section};
use glam::DVec3;
use std::collections::HashMap;
use std::f64::consts::{PI, TAU};

/// Bending thickness over skin thickness, standing in for the stringers.
const STIFFENING: f64 = 4.0;
/// Extra skin around openings.
const WINDOW_BELT: f64 = 1.5;
const DOOR_FRAME: f64 = 2.0;

/// What the rest of the airframe needs to know about the fuselage.
pub struct Fuselage {
    pub skin_nodes: Vec<u32>,
    /// Floor nodes along the cabin, which carry the payload.
    pub floor: Vec<u32>,
    /// Ring that closes the pressurised part, and the area it closes.
    pub bulkhead: (Vec<u32>, f64),
}

/// Rows of the cabin windows.
pub fn window_centers(spec: &AircraftSpec) -> Vec<f64> {
    let c = &spec.cabin;
    let (first, last, pitch) = (
        c.first_row_x.value,
        c.last_row_x.value,
        c.window_pitch.value,
    );
    let n = ((last - first) / pitch) as usize;
    (0..=n).map(|i| pitch.mul_add(i as f64, first)).collect()
}

/// Centers of the front and rear doors.
pub fn door_centers(spec: &AircraftSpec) -> [f64; 2] {
    let c = &spec.cabin;
    [
        1.4_f64.mul_add(-c.door_width.value, c.first_row_x.value),
        1.4_f64.mul_add(c.door_width.value, c.last_row_x.value),
    ]
}

struct Layout {
    x: Vec<f64>,
    /// Angles from the top to the bottom.
    angles: Vec<f64>,
    /// First cell and number of cells along and around, for each opening.
    openings: Vec<Opening>,
    floor: usize,
}

struct Opening {
    along: std::ops::Range<usize>,
    around: std::ops::Range<usize>,
    /// Cut the corners of small openings, which are rounded in reality.
    rounded: bool,
}

fn layout(spec: &AircraftSpec) -> Layout {
    let (f, c) = (&spec.fuselage, &spec.cabin);
    let half = f.height.value / 2.0;
    let angle = |z: f64| (z / half).clamp(-1.0, 1.0).acos();
    let (low, high) = (
        0.5_f64.mul_add(-c.window_height.value, c.window_z.value),
        0.5_f64.mul_add(c.window_height.value, c.window_z.value),
    );
    let belt: Vec<f64> = (0..=3)
        .map(|i| angle(f64::from(i).mul_add((low - high) / 3.0, high)))
        .collect();
    let floor = angle(c.floor_z.value);
    let top = angle(c.floor_z.value + c.door_height.value);
    let mut keys = vec![0.0, PI, floor, top];
    keys.extend(&belt);
    let angles = fill(keys, 0.24);

    let windows = window_centers(spec);
    let doors = door_centers(spec);
    let (w, d) = (c.window_width.value / 2.0, c.door_width.value / 2.0);
    let mut x: Vec<f64> = (0..10)
        .map(|i| f.nose_length.value * (1.0 - (PI / 2.0 * f64::from(i) / 10.0).cos()))
        .filter(|&x| x < doors[0] - d - 0.15)
        .collect();
    for &p in &windows {
        x.extend([p - w, p, p + w, 0.5_f64.mul_add(c.window_pitch.value, p)]);
    }
    let aft = doors[1] + d;
    x.retain(|&v| v < doors[1] - d - 0.1);
    x.extend(doors.iter().flat_map(|p| [p - d, p + d]));
    x.extend([aft + 0.6, f.length.value]);
    // `fill` merges keys closer than an eighth of the step, so window edges stay apart.
    let x = fill(x, if f.length.value > 45.0 { 0.55 } else { 0.42 });

    let index = |list: &[f64], v: f64| {
        list.iter()
            .enumerate()
            .min_by(|a, b| (a.1 - v).abs().total_cmp(&(b.1 - v).abs()))
            .map_or(0, |(i, _)| i)
    };
    let mut openings: Vec<Opening> = windows
        .iter()
        .filter(|&&p| p + w < doors[1] - d - 0.1 && p - w > doors[0] + d + 0.1)
        .map(|&p| Opening {
            along: index(&x, p - w)..index(&x, p + w),
            around: index(&angles, belt[0])..index(&angles, belt[3]),
            rounded: true,
        })
        .collect();
    openings.extend(doors.iter().map(|p| Opening {
        along: index(&x, p - d)..index(&x, p + d),
        around: index(&angles, top)..index(&angles, floor),
        rounded: false,
    }));
    let floor = index(&angles, floor);
    Layout {
        x,
        angles,
        openings,
        floor,
    }
}

/// Triangles of the cell whose corners are `a` (front top), `b` (rear top), `c` (rear bottom)
/// and `d` (front bottom). The first triangle holds the corner that `corner` selects.
const fn split([a, b, c, d]: [u32; 4], corner: usize) -> [[u32; 3]; 2] {
    match corner {
        0 => [[a, b, d], [b, c, d]],
        1 => [[a, b, c], [a, c, d]],
        2 => [[b, c, d], [a, b, d]],
        _ => [[a, c, d], [a, b, c]],
    }
}

pub fn build(mesh: &mut ShellMesh, spec: &AircraftSpec) -> Fuselage {
    let f = &spec.fuselage;
    let skin = Skin::of(spec, Part::Fuselage);
    let base = spec.structure.fuselage_skin.value;
    let role = Role {
        part: 0,
        internal: false,
    };
    let Layout {
        x,
        angles,
        openings,
        floor,
    } = layout(spec);
    let half = angles.len() - 1;
    let ring = 2 * half;
    let center = |x: f64| DVec3::new(x, 0.0, fuselage_section(f, x).0);
    let position = |i: usize, j: usize| {
        let (rise, scale) = fuselage_section(f, x[i]);
        let a = if j <= half {
            angles[j]
        } else {
            TAU - angles[ring - j]
        };
        DVec3::new(
            x[i],
            0.5 * f.width.value * scale * a.sin(),
            (0.5 * f.height.value * scale).mul_add(a.cos(), rise),
        )
    };

    // Openings per cell on the right side; the left side mirrors it.
    let mut cut: HashMap<(usize, usize), (usize, Option<usize>)> = HashMap::new();
    let mut thicker: HashMap<(usize, usize), f64> = HashMap::new();
    for (h, o) in openings.iter().enumerate() {
        for i in o.along.start.saturating_sub(1)..o.along.end + 1 {
            for j in o.around.start.saturating_sub(1)..o.around.end + 1 {
                thicker.insert((i, j), if o.rounded { WINDOW_BELT } else { DOOR_FRAME });
            }
        }
        for i in o.along.clone() {
            for j in o.around.clone() {
                let (front, rear) = (i == o.along.start, i + 1 == o.along.end);
                let (top, bottom) = (j == o.around.start, j + 1 == o.around.end);
                let corner = match (front, rear, top, bottom) {
                    (true, false, true, false) => Some(0),
                    (false, true, true, false) => Some(1),
                    (false, true, false, true) => Some(2),
                    (true, false, false, true) => Some(3),
                    _ => None,
                };
                cut.insert((i, j), (h, corner.filter(|_| o.rounded)));
            }
        }
    }

    // Nodes strictly inside an opening carry nothing and are left out.
    let inside_opening = |i: usize, j: usize| {
        openings
            .iter()
            .any(|o| i > o.along.start && i < o.along.end && j > o.around.start && j < o.around.end)
    };
    let mut ids = vec![[u32::MAX; 2]; x.len() * (half + 1)];
    let mut skin_nodes = Vec::new();
    for i in 0..x.len() {
        for j in 0..=half {
            if inside_opening(i, j) {
                continue;
            }
            let right = mesh.node(position(i, j));
            let left = if j == 0 || j == half {
                right
            } else {
                mesh.node(position(i, ring - j))
            };
            ids[i * (half + 1) + j] = [right, left];
            skin_nodes.extend(if left == right {
                vec![right]
            } else {
                vec![right, left]
            });
        }
    }
    let id = |i: usize, j: usize, side: usize| ids[i * (half + 1) + j][side];

    let bulkhead_x = 0.6_f64.mul_add(
        1.0,
        0.5_f64.mul_add(spec.cabin.door_width.value, door_centers(spec)[1]),
    );
    let bulkhead = x
        .partition_point(|&v| v < bulkhead_x - 1e-6)
        .min(x.len() - 1);
    let first_rim = mesh.rims.len();
    mesh.rims.resize(first_rim + 2 * openings.len(), Vec::new());
    for i in 0..x.len() - 1 {
        for j in 0..half {
            for side in 0..2 {
                let mirror = |j: usize| if side == 0 { j } else { (ring - j) % ring };
                let corners = [(i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1)];
                let points = corners.map(|(i, j)| position(i, mirror(j)));
                let nodes = corners.map(|(i, j)| id(i, j, side));
                let thickness = base * thicker.get(&(i, j)).copied().unwrap_or(1.0);
                let opening = cut.get(&(i, j)).copied();
                let corner = match opening {
                    Some((_, Some(c))) => c,
                    // Equal diagonals give every node the same share of the pressure.
                    _ => 1,
                };
                let shapes = split([0, 1, 2, 3], corner);
                for (k, t) in shapes.into_iter().enumerate() {
                    let solid = opening.is_none_or(|(_, c)| c.is_some() && k == 0);
                    let tri = t.map(|n| nodes[n as usize]);
                    let target = match opening {
                        Some((h, _)) if !solid => {
                            let rim = first_rim + 2 * h + side;
                            for n in tri {
                                if n != u32::MAX && !mesh.rims[rim].contains(&n) {
                                    mesh.rims[rim].push(n);
                                }
                            }
                            Target::Rim(rim as u32)
                        }
                        _ => {
                            mesh.shell(tri, skin, thickness, STIFFENING * thickness, role);
                            Target::Nodes(tri)
                        }
                    };
                    let p = t.map(|n| points[n as usize]);
                    mesh.patch(p, center(p[0].x), 0, target, i < bulkhead);
                }
            }
        }
    }

    // Both ends close with a fan of triangles.
    for (i, pressurised) in [(0, true), (x.len() - 1, false)] {
        let inward = if i == 0 { 1.0 } else { -1.0 };
        let hub = mesh.node(center(x[i]));
        for j in 0..half {
            for side in 0..2 {
                let tri = [id(i, j, side), id(i, j + 1, side), hub];
                mesh.shell(tri, skin, 3.0 * base, 12.0 * base, role);
                let p = tri.map(|n| mesh.at(n));
                let behind = center(x[i]) + DVec3::X * inward;
                mesh.patch(p, behind, 0, Target::Nodes(tri), pressurised);
            }
        }
    }

    add_frames(mesh, spec, skin, &x, half, &id);
    let cabin = spec.cabin.first_row_x.value..spec.cabin.last_row_x.value;
    let floor_nodes = (0..x.len())
        .filter(|&i| cabin.contains(&x[i]))
        .flat_map(|i| [id(i, floor, 0), id(i, floor, 1)])
        .collect();
    let beam = Section {
        area: 0.002,
        inertia: 4e-6,
    };
    for (i, &x) in x.iter().enumerate().take(bulkhead) {
        let pair = [id(i, floor, 0), id(i, floor, 1)];
        if x > f.nose_length.value * 0.4 {
            mesh.beam(pair, skin, beam);
        }
    }
    let scale = fuselage_section(f, x[bulkhead]).1;
    let area = PI / 4.0 * f.width.value * f.height.value * scale * scale;
    let mut closing: Vec<u32> = (0..=half)
        .flat_map(|j| [id(bulkhead, j, 0), id(bulkhead, j, 1)])
        .collect();
    closing.sort_unstable();
    closing.dedup();
    Fuselage {
        skin_nodes,
        floor: floor_nodes,
        bulkhead: (closing, area),
    }
}

/// Rings between the windows and at every station outside the cabin.
fn add_frames(
    mesh: &mut ShellMesh,
    spec: &AircraftSpec,
    skin: Skin,
    x: &[f64],
    half: usize,
    id: &impl Fn(usize, usize, usize) -> u32,
) {
    let section = Section {
        area: spec.structure.frame_area.value,
        inertia: spec.structure.frame_inertia.value,
    };
    let half_width = 0.55 * spec.cabin.window_width.value;
    let windows = window_centers(spec);
    let doors = door_centers(spec);
    let blocked = |x: f64| {
        windows.iter().any(|w| (x - w).abs() < half_width)
            || doors
                .iter()
                .any(|d| (x - d).abs() < 0.49 * spec.cabin.door_width.value)
    };
    for i in (1..x.len()).filter(|&i| !blocked(x[i])) {
        for j in 0..half {
            for side in 0..2 {
                mesh.beam([id(i, j, side), id(i, j + 1, side)], skin, section);
            }
        }
    }
}
