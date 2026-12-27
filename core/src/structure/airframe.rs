//! The complete airframe: geometry, joints, masses and loads.

use super::element::{DOF, Section};
use super::fem::{Displacement, Solver, StructureError};
use super::fuselage;
use super::lifting::{self, FRONT_SPAR, Gauge, Panel, REAR_SPAR};
use super::shell_mesh::{Role, ShellMesh, Skin, Target};
use crate::aircraft::AircraftSpec;
use crate::flight::GRAVITY;
use crate::geometry::{Part, SurfaceModel, cowl_section, fuselage_section};
use glam::{DMat3, DVec3};
use rayon::prelude::*;
use std::f64::consts::TAU;

/// Share of the mass above the structure and engines that is fuel in the wings.
const FUEL_SHARE: f64 = 0.3;

/// A factorised airframe. Loads can be applied to it repeatedly.
pub struct Airframe {
    mesh: ShellMesh,
    solver: Solver,
    bulkhead: (Vec<u32>, f64),
    /// Triangle of the outer surface model whose pressure acts on each patch.
    source: Vec<Option<(u32, u32)>>,
    total_mass: f64,
    center: DVec3,
    inverse_inertia: DMat3,
}

impl Airframe {
    pub fn new(
        spec: &AircraftSpec,
        surface: &SurfaceModel,
        exposed: &[Vec<bool>],
    ) -> Result<Self, StructureError> {
        let mut mesh = ShellMesh::default();
        let body = fuselage::build(&mut mesh, spec);
        let wings = add_wings(&mut mesh, spec, &body.skin_nodes);
        add_tail(&mut mesh, spec, &body.skin_nodes);
        for (part, wing) in [(6, &wings[0]), (7, &wings[1])] {
            add_nacelle(&mut mesh, spec, part, wing);
        }
        add_payload(&mut mesh, spec, &body.floor, &wings);
        // The loads balance themselves, so these supports only stop rigid motion.
        let root = wings[0].nodes[0][1];
        let side = wings[0].nodes[wings[0].station(0.1)][1][FRONT_SPAR];
        for (n, d) in [
            (FRONT_SPAR, 0),
            (FRONT_SPAR, 1),
            (FRONT_SPAR, 2),
            (REAR_SPAR, 1),
            (REAR_SPAR, 2),
        ] {
            mesh.model.springs.push((root[n], d, 1e9));
        }
        mesh.model.springs.push((side, 2, 1e9));

        let source = find_sources(&mesh, spec, surface, exposed);
        let total_mass: f64 = mesh.mass.iter().sum();
        let points = || mesh.model.nodes.iter().zip(&mesh.mass);
        let center = points().map(|(p, m)| *p * *m).sum::<DVec3>() / total_mass;
        let inertia = points().fold(DMat3::ZERO, |sum, (p, m)| {
            let r = *p - center;
            let outer = DMat3::from_cols(r * r.x, r * r.y, r * r.z);
            sum + (DMat3::IDENTITY * r.length_squared() - outer) * *m
        });
        let solver = Solver::new(&mesh.model)?;
        Ok(Self {
            solver,
            bulkhead: body.bulkhead,
            source,
            total_mass,
            center,
            inverse_inertia: inertia.inverse(),
            mesh,
        })
    }

    pub const fn mesh(&self) -> &ShellMesh {
        &self.mesh
    }

    pub const fn total_mass(&self) -> f64 {
        self.total_mass
    }

    fn push(&self, load: &mut [[f64; DOF]], target: Target, force: DVec3) {
        let nodes: &[u32] = match &target {
            Target::Nodes(n) => n,
            Target::Rim(r) => &self.mesh.rims[*r as usize],
        };
        let share = force / nodes.len().max(1) as f64;
        for &n in nodes {
            for (l, f) in load[n as usize].iter_mut().zip(share.to_array()) {
                *l += f;
            }
        }
    }

    /// Air loads from pressure coefficients on the outer surface. `q` is the dynamic pressure.
    pub fn air_load(&self, cp: &[Vec<f32>], q: f64) -> Vec<[f64; DOF]> {
        let mut load = vec![[0.0; DOF]; self.mesh.model.nodes.len()];
        for (patch, source) in self.mesh.patches.iter().zip(&self.source) {
            if let Some((part, tri)) = *source {
                let cp = f64::from(cp[part as usize][tri as usize]);
                self.push(&mut load, patch.target, patch.area * (-cp * q));
            }
        }
        load
    }

    /// Load from cabin air at `difference` Pa above the outside.
    pub fn cabin_load(&self, difference: f64) -> Vec<[f64; DOF]> {
        let mut load = vec![[0.0; DOF]; self.mesh.model.nodes.len()];
        for patch in self.mesh.patches.iter().filter(|p| p.pressurised) {
            self.push(&mut load, patch.target, patch.area * difference);
        }
        let (ring, area) = &self.bulkhead;
        let force = area * difference / ring.len() as f64;
        for &n in ring {
            load[n as usize][0] += force;
        }
        load
    }

    /// Lets the airframe accelerate under `load`, which adds inertia forces that balance it.
    /// Returns the load factor: the upward acceleration in g that an accelerometer would show.
    pub fn balance(&self, load: &mut [[f64; DOF]]) -> f64 {
        let nodes = &self.mesh.model.nodes;
        let (mut force, mut moment) = (DVec3::ZERO, DVec3::ZERO);
        for (p, l) in nodes.iter().zip(load.iter()) {
            let f = DVec3::new(l[0], l[1], l[2]);
            force += f;
            moment += (*p - self.center).cross(f);
        }
        let linear = force / self.total_mass;
        let angular = self.inverse_inertia * moment;
        for ((p, m), l) in nodes.iter().zip(&self.mesh.mass).zip(load.iter_mut()) {
            let f = -*m * (linear + angular.cross(*p - self.center));
            for (l, f) in l.iter_mut().zip(f.to_array()) {
                *l += f;
            }
        }
        linear.z / GRAVITY
    }

    pub fn solve(&self, load: &[[f64; DOF]]) -> Displacement {
        self.solver.solve(load)
    }
}

/// Stiff links from a wing or tail box to the nearest fuselage nodes.
fn join(mesh: &mut ShellMesh, nodes: &[u32], skin_nodes: &[u32], skin: Skin) {
    let section = Section {
        area: 0.004,
        inertia: 5e-6,
    };
    for &n in nodes {
        if let Some(b) = mesh.nearest(skin_nodes, mesh.at(n)) {
            let light = Skin {
                density: 0.0,
                ..skin
            };
            mesh.beam([n, b], light, section);
        }
    }
}

fn add_wings(mesh: &mut ShellMesh, spec: &AircraftSpec, body: &[u32]) -> [Panel; 2] {
    let s = &spec.structure;
    let skin = Skin::of(spec, Part::Wing);
    let gauge = Gauge {
        root: s.wing_skin_root.value,
        tip: s.wing_skin_tip.value,
        web: s.wing_web.value,
    };
    let side = lifting::side_of_body(spec, &spec.wing);
    let keys = [side, spec.nacelle.y.value / spec.wing.semi_span.value];
    let right = lifting::build(mesh, &spec.wing, (skin, gauge), (1, false), &keys, None);
    let left = lifting::build(
        mesh,
        &spec.wing,
        (skin, gauge),
        (2, true),
        &keys,
        Some(&right),
    );
    for wing in [&right, &left] {
        join(mesh, &wing.box_nodes(wing.station(side)), body, skin);
    }
    [right, left]
}

fn add_tail(mesh: &mut ShellMesh, spec: &AircraftSpec, body: &[u32]) {
    let t = spec.structure.tail_skin.value;
    let gauge = Gauge {
        root: t,
        tip: 0.6 * t,
        web: t,
    };
    let skin = Skin::of(spec, Part::HTail);
    let side = lifting::side_of_body(spec, &spec.htail);
    let right = lifting::build(mesh, &spec.htail, (skin, gauge), (3, false), &[side], None);
    let left = lifting::build(
        mesh,
        &spec.htail,
        (skin, gauge),
        (4, true),
        &[side],
        Some(&right),
    );
    for tail in [&right, &left] {
        join(mesh, &tail.box_nodes(tail.station(side)), body, skin);
    }
    let skin = Skin::of(spec, Part::VTail);
    let side = lifting::side_of_body(spec, &spec.vtail);
    let fin = lifting::build(mesh, &spec.vtail, (skin, gauge), (5, false), &[side], None);
    join(mesh, &fin.box_nodes(fin.station(side)), body, skin);
}

/// Cowl shell hanging from the wing, with the mass of the engine.
fn add_nacelle(mesh: &mut ShellMesh, spec: &AircraftSpec, part: usize, wing: &Panel) {
    const RINGS: usize = 14;
    const AROUND: usize = 24;
    let n = &spec.nacelle;
    let skin = Skin::of(spec, Part::Nacelle);
    let t = spec.structure.cowl_skin.value;
    let y = if part == 6 { n.y.value } else { -n.y.value };
    let role = Role {
        part,
        internal: false,
    };
    let mut rings: Vec<Vec<u32>> = Vec::new();
    let mut centers = Vec::new();
    for i in 0..=RINGS {
        let (x, r) = cowl_section(n, i as f64 / RINGS as f64);
        let c = DVec3::new(x, y, n.z.value);
        centers.push(c);
        rings.push(
            (0..AROUND)
                .map(|j| {
                    let (sin, cos) = (TAU * j as f64 / AROUND as f64).sin_cos();
                    mesh.node(c + DVec3::new(0.0, r * sin, r * cos))
                })
                .collect(),
        );
    }
    for i in 0..RINGS {
        for j in 0..AROUND {
            let next = (j + 1) % AROUND;
            let [a, b, c, d] = [
                rings[i][j],
                rings[i + 1][j],
                rings[i + 1][next],
                rings[i][next],
            ];
            for tri in [[a, b, c], [a, c, d]] {
                mesh.shell(tri, skin, t, 3.0 * t, role);
                // The ends are open in reality, so the pressure there does not act on the cowl.
                if (1..RINGS - 1).contains(&i) {
                    let p = tri.map(|n| mesh.at(n));
                    mesh.patch(
                        p,
                        centers[i].with_x(p[0].x),
                        part,
                        Target::Nodes(tri),
                        false,
                    );
                }
            }
        }
    }
    let frame = Section {
        area: 3e-4,
        inertia: 5e-7,
    };
    for ring in &rings {
        for j in 0..AROUND {
            mesh.beam([ring[j], ring[(j + 1) % AROUND]], skin, frame);
        }
    }
    let station = wing.station(n.y.value / spec.wing.semi_span.value);
    let pylon = Section {
        area: 0.01,
        inertia: 5e-5,
    };
    for (i, spar) in [
        (RINGS / 2, FRONT_SPAR),
        (RINGS / 2 + 3, FRONT_SPAR),
        (RINGS - 3, REAR_SPAR),
    ] {
        for side in &wing.nodes[station] {
            mesh.beam([rings[i][0], side[spar]], skin, pylon);
        }
        // Mounts spread the engine around the ring.
        for j in 0..AROUND {
            mesh.mass[rings[i][j] as usize] += spec.engine.mass.value / (3 * AROUND) as f64;
        }
    }
}

/// Spreads what is missing from the aircraft mass over the cabin floor and the wing tanks.
fn add_payload(mesh: &mut ShellMesh, spec: &AircraftSpec, floor: &[u32], wings: &[Panel; 2]) {
    let rest = (spec.flight.mass.value - mesh.mass.iter().sum::<f64>()).max(0.0);
    let cabin = rest * (1.0 - FUEL_SHARE) / floor.len().max(1) as f64;
    for &n in floor {
        mesh.mass[n as usize] += cabin;
    }
    let mut tank: Vec<(u32, f64)> = Vec::new();
    for wing in wings {
        for (k, &eta) in wing.etas.iter().enumerate().filter(|(_, e)| **e < 0.8) {
            let chord = spec.wing.chord(eta);
            let volume = chord * chord * spec.wing.thickness_ratio(eta);
            tank.extend(wing.box_nodes(k).into_iter().map(|n| (n, volume)));
        }
    }
    let total: f64 = tank.iter().map(|t| t.1).sum();
    for (n, v) in tank {
        mesh.mass[n as usize] += rest * FUEL_SHARE * v / total;
    }
}

/// Finds the closest exposed surface triangle that faces the same way as each patch. Patches
/// inside the fuselage get none.
fn find_sources(
    mesh: &ShellMesh,
    spec: &AircraftSpec,
    surface: &SurfaceModel,
    exposed: &[Vec<bool>],
) -> Vec<Option<(u32, u32)>> {
    let f = &spec.fuselage;
    let buried = |p: DVec3| {
        let (rise, scale) = fuselage_section(f, p.x);
        let (y, z) = (
            p.y / (0.5 * f.width.value * scale),
            (p.z - rise) / (0.5 * f.height.value * scale),
        );
        (0.0..f.length.value).contains(&p.x) && y.mul_add(y, z * z) < 0.98
    };
    let candidates: Vec<Vec<(u32, DVec3, DVec3)>> = surface
        .parts
        .iter()
        .zip(exposed)
        .map(|(m, seen)| {
            (0..m.triangles.len())
                .filter(|&t| seen[t])
                .map(|t| (t as u32, m.centroid(t).as_dvec3(), m.normal(t).as_dvec3()))
                .collect()
        })
        .collect();
    mesh.patches
        .par_iter()
        .map(|p| {
            if p.part != 0 && buried(p.center) {
                return None;
            }
            let normal = p.area.normalize_or_zero();
            candidates[p.part]
                .iter()
                .filter(|c| c.2.dot(normal) > 0.3)
                .min_by(|a, b| {
                    let d = |c: &(u32, DVec3, DVec3)| c.1.distance_squared(p.center);
                    d(a).total_cmp(&d(b))
                })
                .map(|c| (p.part as u32, c.0))
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::aircraft::Catalog;
    use crate::geometry::build_surface;

    fn airframe(i: usize) -> (AircraftSpec, SurfaceModel, Airframe) {
        let spec = Catalog::load(None).aircraft.swap_remove(i);
        let surface = build_surface(&spec);
        let exposed: Vec<_> = surface
            .parts
            .iter()
            .map(|p| vec![true; p.triangles.len()])
            .collect();
        let start = std::time::Instant::now();
        let frame = Airframe::new(&spec, &surface, &exposed).unwrap();
        println!(
            "{}: {} nodes, {} shells, built in {:.1} s, {:.0} kg",
            spec.id,
            frame.mesh.model.nodes.len(),
            frame.mesh.model.shells.len(),
            start.elapsed().as_secs_f64(),
            frame.total_mass
        );
        (spec, surface, frame)
    }

    /// Mean and largest stress in MPa of the skin panels selected by `pick`.
    fn stress_of(a: &Airframe, stress: &[f64], pick: impl Fn(DVec3, Role) -> bool) -> (f64, f64) {
        let mut picked = Vec::new();
        for ((s, role), v) in a.mesh.model.shells.iter().zip(&a.mesh.roles).zip(stress) {
            let c = s.nodes.iter().map(|&n| a.mesh.at(n)).sum::<DVec3>() / 3.0;
            if !role.internal && pick(c, *role) {
                picked.push(v / 1e6);
            }
        }
        assert!(!picked.is_empty());
        (
            picked.iter().sum::<f64>() / picked.len() as f64,
            picked.iter().copied().fold(0.0, f64::max),
        )
    }

    #[test]
    fn cabin_pressure_gives_hoop_stress_and_window_concentration() {
        for i in 0..3 {
            let (spec, _, a) = airframe(i);
            let p = 55e3;
            let mut load = a.cabin_load(p);
            let total: DVec3 = load.iter().map(|l| DVec3::new(l[0], l[1], l[2])).sum();
            // Pressure in a closed vessel has no resultant.
            assert!(total.length() < 0.02 * p * 12.0, "{total}");
            a.balance(&mut load);
            let u = a.solve(&load);
            let stress = a.mesh.model.stress(&u);
            let (f, c) = (&spec.fuselage, &spec.cabin);
            let hoop = p * f.width.value / 2.0 / spec.structure.fuselage_skin.value / 1e6;
            let ahead_of_wing = c.first_row_x.value + 1.0..spec.wing.root_x.value - 1.0;
            let (crown, _) = stress_of(&a, &stress, |q, r| {
                r.part == 0 && ahead_of_wing.contains(&q.x) && q.z > 0.9 * f.height.value / 2.0
            });
            let near = |q: DVec3| (q.z - c.window_z.value).abs() < 0.8 * c.window_height.value;
            let (belt, peak) = stress_of(&a, &stress, |q, r| {
                r.part == 0 && ahead_of_wing.contains(&q.x) && near(q)
            });
            println!("hoop {hoop:.0} crown {crown:.0} belt {belt:.0} peak {peak:.0} MPa");
            // Von Mises stress of a closed cylinder is 0.87 times its hoop stress; frames share.
            assert!((0.6..1.0).contains(&(crown / hoop)), "{crown} {hoop}");
            assert!(peak > 1.2 * belt, "{belt} {peak}");
        }
    }

    #[test]
    fn lift_bends_the_wing_up() {
        let (spec, surface, a) = airframe(0);
        let q = 10e3;
        // Uniform lift: suction above, pressure below.
        let cp: Vec<Vec<f32>> = surface
            .parts
            .iter()
            .map(|m| {
                (0..m.triangles.len())
                    .map(|t| {
                        if m.part == Part::Wing {
                            -0.25 * m.normal(t).z.signum()
                        } else {
                            0.0
                        }
                    })
                    .collect()
            })
            .collect();
        let mut load = a.air_load(&cp, q);
        let factor = a.balance(&mut load);
        let u = a.solve(&load);
        let tip = a
            .mesh
            .model
            .nodes
            .iter()
            .zip(&u)
            .max_by(|p, q| p.0.y.total_cmp(&q.0.y))
            .unwrap()
            .1[2];
        let other = a
            .mesh
            .model
            .nodes
            .iter()
            .zip(&u)
            .min_by(|p, q| p.0.y.total_cmp(&q.0.y))
            .unwrap()
            .1[2];
        let stress = a.mesh.model.stress(&u);
        let half = spec.wing.semi_span.value;
        let (root, _) = stress_of(&a, &stress, |p, r| {
            r.part == 1 && (0.15..0.35).contains(&(p.y / half))
        });
        let (outer, _) = stress_of(&a, &stress, |p, r| r.part == 1 && p.y > 0.9 * half);
        println!("n {factor:.2}, tip {tip:.2} m, root {root:.0} MPa, outer {outer:.0} MPa");
        let lift = 0.5 * q * 2.0 * spec.wing.planform_area();
        assert!(
            (factor * a.total_mass * GRAVITY / lift - 0.9).abs() < 0.15,
            "{factor}"
        );
        assert!((0.1..3.0).contains(&tip), "{tip}");
        assert!((tip - other).abs() < 0.05 * tip, "{tip} {other}");
        assert!(root > 3.0 * outer);
    }
}
