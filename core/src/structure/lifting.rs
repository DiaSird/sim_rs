//! Wings and tails: skins, two spars and ribs.

use super::shell_mesh::{Role, ShellMesh, Skin, Target, fill};
use crate::aircraft::{AircraftSpec, LiftingSurface};
use crate::geometry::{airfoil_point, wing_point};
use glam::DVec3;

/// Chord fractions of the skin nodes. The box lies between the spars.
const CHORD: [f64; 12] = [
    0.0, 0.03, 0.08, 0.15, 0.24, 0.33, 0.42, 0.51, 0.6, 0.72, 0.86, 1.0,
];
pub const FRONT_SPAR: usize = 3;
pub const REAR_SPAR: usize = 8;
const LAST: usize = CHORD.len() - 1;
/// Skin of the leading and trailing edges relative to the box.
const EDGE_SKIN: f64 = 0.35;
/// Bending thickness over skin thickness, standing in for the stringers.
const STIFFENING: f64 = 2.5;

/// Thicknesses of one surface in metres.
#[derive(Clone, Copy)]
pub struct Gauge {
    pub root: f64,
    pub tip: f64,
    pub web: f64,
}

/// Nodes of one side: `nodes[station][0]` is the upper and `[1]` the lower skin.
pub struct Panel {
    pub etas: Vec<f64>,
    pub nodes: Vec<[[u32; CHORD.len()]; 2]>,
}

impl Panel {
    /// Station closest to `eta`.
    pub fn station(&self, eta: f64) -> usize {
        let distance = |i: &usize| (self.etas[*i] - eta).abs();
        (0..self.etas.len())
            .min_by(|a, b| distance(a).total_cmp(&distance(b)))
            .unwrap_or(0)
    }

    /// Upper and lower nodes of the box at a station.
    pub fn box_nodes(&self, station: usize) -> Vec<u32> {
        self.nodes[station]
            .iter()
            .flat_map(|side| side[FRONT_SPAR..=REAR_SPAR].to_vec())
            .collect()
    }
}

/// Builds one side. `mirrored` puts it at negative y; `root` joins it to the other side.
pub fn build(
    mesh: &mut ShellMesh,
    s: &LiftingSurface,
    (skin, gauge): (Skin, Gauge),
    (part, mirrored): (usize, bool),
    keys: &[f64],
    root: Option<&Panel>,
) -> Panel {
    let mut stations = vec![0.0, 1.0];
    stations.extend(keys.iter().copied().filter(|e| (0.02..0.98).contains(e)));
    stations.extend(s.kink.iter().map(|k| k.eta.value));
    let etas = fill(stations, 1.0 / 36.0);
    let point = |eta: f64, i: usize, side: usize| {
        let sign = if side == 0 { 1.0 } else { -1.0 };
        let (x, z) = airfoil_point(s.thickness_ratio(eta), s.camber.value, CHORD[i], sign);
        let p = wing_point(s, eta, x, z);
        if mirrored {
            DVec3::new(p.x, -p.y, p.z)
        } else {
            p
        }
    };
    let mut nodes = Vec::with_capacity(etas.len());
    for (k, &eta) in etas.iter().enumerate() {
        if let Some(shared) = root.filter(|_| k == 0) {
            nodes.push(shared.nodes[0]);
            continue;
        }
        let upper: [u32; CHORD.len()] = std::array::from_fn(|i| mesh.node(point(eta, i, 0)));
        let mut lower = upper;
        for (i, n) in lower.iter_mut().enumerate().take(LAST).skip(1) {
            *n = mesh.node(point(eta, i, 1));
        }
        nodes.push([upper, lower]);
    }
    let outer = Role {
        part,
        internal: false,
    };
    let web = Role {
        part,
        internal: true,
    };
    for k in 0..etas.len() - 1 {
        let eta = f64::midpoint(etas[k], etas[k + 1]);
        let box_skin = (gauge.tip - gauge.root).mul_add(eta, gauge.root);
        let middle = {
            let (x, z) = airfoil_point(s.thickness_ratio(eta), s.camber.value, 0.4, 0.0);
            let p = wing_point(s, eta, x, z);
            if mirrored {
                DVec3::new(p.x, -p.y, p.z)
            } else {
                p
            }
        };
        for i in 0..LAST {
            let t = if (FRONT_SPAR..REAR_SPAR).contains(&i) {
                box_skin
            } else {
                (EDGE_SKIN * box_skin).max(0.0012)
            };
            for side in 0..2 {
                let quad = [
                    nodes[k][side][i],
                    nodes[k + 1][side][i],
                    nodes[k + 1][side][i + 1],
                    nodes[k][side][i + 1],
                ];
                for tri in halves(quad, true) {
                    mesh.shell(tri, skin, t, STIFFENING * t, outer);
                    let p = tri.map(|n| mesh.at(n));
                    // The mean line lies between both skins, but not at the edges of a cambered
                    // section; measuring from the local mid-surface would need its normal.
                    let inside = DVec3::new((p[0].x + p[1].x + p[2].x) / 3.0, middle.y, middle.z);
                    let vertical = s.dihedral_deg.value.abs() == 90.0;
                    let inside = if vertical {
                        inside.with_y(0.0).with_z((p[0].z + p[1].z + p[2].z) / 3.0)
                    } else {
                        inside
                    };
                    mesh.patch(p, inside, part, Target::Nodes(tri), false);
                }
            }
        }
        for i in [FRONT_SPAR, REAR_SPAR] {
            let quad = [
                nodes[k][0][i],
                nodes[k + 1][0][i],
                nodes[k + 1][1][i],
                nodes[k][1][i],
            ];
            for tri in halves(quad, k % 2 == 0) {
                mesh.shell(tri, skin, gauge.web, STIFFENING * gauge.web, web);
            }
        }
    }
    // Ribs at every second station and at the ends.
    for (k, [upper, lower]) in nodes.iter().enumerate() {
        if (k % 2 == 1 && k + 1 != nodes.len()) || (k == 0 && root.is_some()) {
            continue;
        }
        let t = (0.5 * gauge.web).max(0.0012);
        for i in 0..LAST {
            for tri in halves([upper[i], upper[i + 1], lower[i + 1], lower[i]], i % 2 == 0) {
                if tri[0] != tri[1] && tri[1] != tri[2] && tri[2] != tri[0] {
                    mesh.shell(tri, skin, t, STIFFENING * t, web);
                }
            }
        }
    }
    Panel { etas, nodes }
}

const fn halves([a, b, c, d]: [u32; 4], first: bool) -> [[u32; 3]; 2] {
    if first {
        [[a, b, c], [a, c, d]]
    } else {
        [[a, b, d], [b, c, d]]
    }
}

/// Fraction of the span at which a surface leaves the fuselage.
pub fn side_of_body(spec: &AircraftSpec, s: &LiftingSurface) -> f64 {
    let f = &spec.fuselage;
    (0..200)
        .map(|i| f64::from(i) / 200.0)
        .find(|&eta| {
            let p = wing_point(s, eta, 0.4, 0.0);
            let (rise, scale) = crate::geometry::fuselage_section(f, p.x);
            let (y, z) = (
                p.y / (0.5 * f.width.value * scale),
                (p.z - rise) / (0.5 * f.height.value * scale),
            );
            y.mul_add(y, z * z) > 0.95
        })
        .unwrap_or(0.1)
        .max(0.03)
}
