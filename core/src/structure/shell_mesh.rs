//! Growing description of the airframe while its parts are being built.

use super::element::{Elastic, Section};
use super::fem::{Beam, Model, Shell};
use crate::aircraft::AircraftSpec;
use crate::geometry::Part;
use glam::DVec3;

/// Where the load of a skin panel goes.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Target {
    Nodes([u32; 3]),
    /// The rim of a window or door, which carries the load of the pane.
    Rim(u32),
}

/// A piece of outer surface that the air pushes on.
#[derive(Clone, Copy, Debug)]
pub struct Patch {
    pub center: DVec3,
    /// Outward normal scaled by the area.
    pub area: DVec3,
    /// Index into the parts of the outer surface model.
    pub part: usize,
    pub target: Target,
    /// Cabin pressure acts on the inside.
    pub pressurised: bool,
}

/// What a shell element belongs to.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Role {
    /// Index into the parts of the outer surface model.
    pub part: usize,
    /// Spars and ribs, hidden behind the skin.
    pub internal: bool,
}

#[derive(Clone, Copy, Debug)]
pub struct Skin {
    pub elastic: Elastic,
    pub density: f64,
}

impl Skin {
    /// Properties of the material of `part`, falling back to aluminium.
    pub fn of(spec: &AircraftSpec, part: Part) -> Self {
        let m = spec.material(part);
        let pick = |f: fn(&crate::material::Material) -> f64, d: f64| m.map_or(d, f);
        Self {
            elastic: Elastic {
                e: 1e9 * pick(|m| m.youngs_modulus.value, 72.0),
                nu: pick(|m| m.poisson_ratio.value, 0.33),
            },
            density: pick(|m| m.density.value, 2800.0),
        }
    }
}

#[derive(Clone, Debug, Default)]
pub struct ShellMesh {
    pub model: Model,
    /// One entry per shell.
    pub roles: Vec<Role>,
    pub patches: Vec<Patch>,
    /// Nodes around each opening.
    pub rims: Vec<Vec<u32>>,
    /// kg per node.
    pub mass: Vec<f64>,
}

impl ShellMesh {
    pub fn node(&mut self, p: DVec3) -> u32 {
        self.model.nodes.push(p);
        self.mass.push(0.0);
        (self.model.nodes.len() - 1) as u32
    }

    pub fn at(&self, n: u32) -> DVec3 {
        self.model.nodes[n as usize]
    }

    pub fn shell(&mut self, nodes: [u32; 3], skin: Skin, thickness: f64, bending: f64, role: Role) {
        let [a, b, c] = nodes.map(|n| self.at(n));
        let area = (b - a).cross(c - a).length() / 2.0;
        if area < 1e-9 {
            return;
        }
        for n in nodes {
            self.mass[n as usize] += skin.density * area * thickness / 3.0;
        }
        self.model.shells.push(Shell {
            nodes,
            material: skin.elastic,
            skin: thickness,
            bending,
        });
        self.roles.push(role);
    }

    pub fn beam(&mut self, nodes: [u32; 2], skin: Skin, section: Section) {
        let length = self.at(nodes[0]).distance(self.at(nodes[1]));
        for n in nodes {
            self.mass[n as usize] += skin.density * section.area * length / 2.0;
        }
        self.model.beams.push(Beam {
            nodes,
            material: skin.elastic,
            section,
        });
    }

    /// Adds a load patch whose normal points away from `inside`.
    pub fn patch(
        &mut self,
        corners: [DVec3; 3],
        inside: DVec3,
        part: usize,
        target: Target,
        pressurised: bool,
    ) {
        let [a, b, c] = corners;
        let center = (a + b + c) / 3.0;
        let mut area = (b - a).cross(c - a) / 2.0;
        if area.dot(center - inside) < 0.0 {
            area = -area;
        }
        self.patches.push(Patch {
            center,
            area,
            part,
            target,
            pressurised,
        });
    }

    /// Node of `candidates` closest to `p`.
    pub fn nearest(&self, candidates: &[u32], p: DVec3) -> Option<u32> {
        candidates.iter().copied().min_by(|&a, &b| {
            let d = |n: u32| self.at(n).distance_squared(p);
            d(a).total_cmp(&d(b))
        })
    }
}

/// Fills the gaps between sorted key positions with steps of at most `step`.
pub fn fill(mut keys: Vec<f64>, step: f64) -> Vec<f64> {
    keys.sort_by(f64::total_cmp);
    keys.dedup_by(|a, b| (*a - *b).abs() < 0.12 * step);
    let mut out = vec![keys[0]];
    for pair in keys.windows(2) {
        let n = ((pair[1] - pair[0]) / step).ceil().max(1.0) as usize;
        out.extend((1..=n).map(|i| (pair[1] - pair[0]).mul_add(i as f64 / n as f64, pair[0])));
    }
    out
}
