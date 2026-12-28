use super::mesh::{Part, TriMesh, airfoil, ellipse};
use crate::aircraft::{AircraftSpec, Fuselage, LiftingSurface, Nacelle};
use crate::flight::AILERON_SPAN;
use glam::{DVec3, Vec3, vec3};

/// Separate closed parts that may overlap; the flow sees their union.
///
/// Wings, horizontal tails and nacelles are one part per side.
#[derive(Clone, Debug)]
pub struct SurfaceModel {
    pub parts: Vec<TriMesh>,
    pub reference_area: f32,
    pub length: f32,
}

impl SurfaceModel {
    pub fn bounds(&self) -> (Vec3, Vec3) {
        self.parts
            .iter()
            .map(TriMesh::bounds)
            .fold((Vec3::INFINITY, Vec3::NEG_INFINITY), |a, b| {
                (a.0.min(b.0), a.1.max(b.1))
            })
    }
}

/// Builds the whole aircraft: fuselage, right wing, left wing, right and left horizontal
/// tail, vertical tail, right and left nacelle, in that order.
pub fn build_surface(spec: &AircraftSpec) -> SurfaceModel {
    let mut parts = vec![build_fuselage(&spec.fuselage)];
    for right in [
        build_wing(&spec.wing, Part::Wing),
        build_wing(&spec.htail, Part::HTail),
    ] {
        let left = right.mirrored();
        parts.extend([right, left]);
    }
    parts.push(build_wing(&spec.vtail, Part::VTail));
    let right = build_nacelle(&spec.nacelle);
    let left = right.mirrored();
    parts.extend([right, left]);
    SurfaceModel {
        parts,
        reference_area: spec.reference_area.value as f32,
        length: spec.fuselage.length.value as f32,
    }
}

const RING: usize = 48;

fn build_fuselage(f: &Fuselage) -> TriMesh {
    let (length, nose, tail) = (f.length.value, f.nose_length.value, f.tail_length.value);
    let mut stations: Vec<f64> = Vec::new();
    // Cosine spacing resolves the blunt nose.
    stations.extend(
        (0..20).map(|i| nose * (1.0 - (std::f64::consts::FRAC_PI_2 * i as f64 / 20.0).cos())),
    );
    let middle = length - nose - tail;
    stations.extend((0..20).map(|i| nose + middle * i as f64 / 20.0));
    stations.extend((0..=24).map(|i| length - tail + tail * i as f64 / 24.0));
    let rings: Vec<_> = stations
        .into_iter()
        .map(|x| {
            let (rise, scale) = fuselage_section(f, x);
            let center = vec3(x as f32, 0.0, rise as f32);
            let radius = |d: f64| (d / 2.0 * scale) as f32;
            ellipse(center, radius(f.width.value), radius(f.height.value), RING)
        })
        .collect();
    TriMesh::loft(Part::Fuselage, &rings)
}

/// Builds one side of a lifting surface. Dihedral of 90 degrees gives a vertical tail.
pub fn build_wing(s: &LiftingSurface, part: Part) -> TriMesh {
    build_hinged(s, part, &[]).0
}

/// A control surface that covers part of the span behind its hinge line.
#[derive(Clone, Copy)]
struct Hinge {
    /// Span fractions of its ends.
    span: (f64, f64),
    /// Deflection in radians. Positive turns the trailing edge towards the lower side.
    angle: f64,
}

/// Chord fraction of every hinge line.
const HINGE: f64 = 0.72;
/// Span fractions covered by the flaps.
const FLAP_SPAN: (f64, f64) = (0.12, 0.68);

/// A lifting surface and, for each vertex, whether it belongs to the control surface.
fn build_hinged(s: &LiftingSurface, part: Part, hinges: &[Hinge]) -> (TriMesh, Vec<bool>) {
    const CHORDWISE: usize = 32;
    const SPANWISE: usize = 40;
    let mut etas: Vec<f64> = (0..=SPANWISE).map(|i| i as f64 / SPANWISE as f64).collect();
    if let Some(k) = &s.kink {
        etas.push(k.eta.value);
        etas.sort_by(f64::total_cmp);
        etas.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
    }
    let mut moved = Vec::new();
    let rings: Vec<_> = etas
        .into_iter()
        .map(|eta| {
            airfoil(s.thickness_ratio(eta), s.camber.value, CHORDWISE)
                .into_iter()
                .map(|(x, z)| {
                    let turned = hinges
                        .iter()
                        .find(|h| x > HINGE && (h.span.0..=h.span.1).contains(&eta))
                        .map(|h| {
                            let (sin, cos) = h.angle.sin_cos();
                            let dx = x - HINGE;
                            (
                                z.mul_add(sin, dx.mul_add(cos, HINGE)),
                                z.mul_add(cos, -dx * sin),
                            )
                        });
                    moved.push(turned.is_some());
                    let (x, z) = turned.unwrap_or((x, z));
                    wing_point(s, eta, x, z).as_vec3()
                })
                .collect()
        })
        .collect();
    let mesh = TriMesh::loft(part, &rings);
    // The vertices added for the end caps stay in place.
    moved.resize(mesh.vertices.len(), false);
    (mesh, moved)
}

/// Marks the vertices of a part that belong to a control surface.
pub type Moved = Vec<bool>;

/// Angles of the control surfaces in radians, with the signs of the flight model.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Deflection {
    pub elevator: f64,
    pub aileron: f64,
    pub rudder: f64,
    /// Positive lowers the trailing edge.
    pub flaps: f64,
}

/// Wings and tails with deflected control surfaces.
///
/// The parts keep the order of [`build_surface`], without the fuselage and the nacelles, and
/// their triangles keep their numbers.
pub fn build_controlled(spec: &AircraftSpec, d: &Deflection) -> Vec<(TriMesh, Moved)> {
    let whole = |angle| {
        [Hinge {
            span: (0.05, 0.95),
            angle,
        }]
    };
    let wing = |aileron| {
        let hinges = [(AILERON_SPAN, aileron), (FLAP_SPAN, d.flaps)];
        let hinges = hinges.map(|(span, angle)| Hinge { span, angle });
        build_hinged(&spec.wing, Part::Wing, &hinges)
    };
    let tail = || build_hinged(&spec.htail, Part::HTail, &whole(d.elevator));
    let left = |(mesh, moved): (TriMesh, Moved)| (mesh.mirrored(), moved);
    vec![
        // A positive aileron lowers the right wing, so its trailing edge goes up.
        wing(-d.aileron),
        left(wing(d.aileron)),
        tail(),
        left(tail()),
        // A positive rudder turns the nose to the left, so its trailing edge goes left.
        build_hinged(&spec.vtail, Part::VTail, &whole(-d.rudder)),
    ]
}

/// Place on a lifting surface: `eta` from root to tip, then chord fractions along and across.
pub(crate) fn wing_point(s: &LiftingSurface, eta: f64, along: f64, across: f64) -> DVec3 {
    let (sin_d, cos_d) = if s.dihedral_deg.value.abs() == 90.0 {
        (s.dihedral_deg.value.signum(), 0.0)
    } else {
        s.dihedral_deg.value.to_radians().sin_cos()
    };
    let chord = s.chord(eta);
    // `semi_span` is the projected span, except for a vertical tail.
    let span = eta * s.semi_span.value;
    let (y, z) = if cos_d == 0.0 {
        (0.0, span * sin_d)
    } else {
        (span, span * sin_d / cos_d)
    };
    let quarter_x = span.mul_add(
        s.sweep_deg.value.to_radians().tan(),
        s.root_x.value + s.root_chord.value / 4.0,
    );
    let (root, tip) = (s.root_incidence_deg.value, s.tip_incidence_deg.value);
    let (si, ci) = (tip - root).mul_add(eta, root).to_radians().sin_cos();
    let (dx, dn) = ((along - 0.25) * chord, across * chord);
    let (dx, dn) = (dn.mul_add(si, dx * ci), dx.mul_add(-si, dn * ci));
    // Sections of an ordinary wing stay in planes of constant y.
    let (dy, dz) = if cos_d == 0.0 {
        (-dn * sin_d, 0.0)
    } else {
        (0.0, dn)
    };
    DVec3::new(quarter_x + dx, y + dy, s.root_z.value + z + dz)
}

/// Center height and size of the fuselage section at `x`, relative to the widest one.
pub(crate) fn fuselage_section(f: &Fuselage, x: f64) -> (f64, f64) {
    let (length, nose, tail) = (f.length.value, f.nose_length.value, f.tail_length.value);
    let forward = ((nose - x) / nose).max(0.0);
    let aft = ((x - (length - tail)) / tail).clamp(0.0, 1.0);
    let scale = forward.mul_add(-forward, 1.0).max(0.0).sqrt().max(0.02)
        * 0.95_f64.mul_add(-aft.powf(1.6), 1.0);
    (f.tail_rise.value * aft.powf(1.5), scale)
}

/// Position along the axis and radius of the cowl at `t` from 0 to 1.
pub(crate) fn cowl_section(n: &Nacelle, t: f64) -> (f64, f64) {
    let bulge = (1.0 - 2.0_f64.mul_add(t, -1.0).powi(4))
        .max(0.0)
        .sqrt()
        .max(0.3);
    (
        t.mul_add(n.length.value, n.x.value),
        n.diameter.value / 2.0 * bulge,
    )
}

/// A solid, rounded body. Flow through the engine is not modelled.
fn build_nacelle(n: &Nacelle) -> TriMesh {
    const SECTIONS: usize = 32;
    let rings: Vec<_> = (0..=SECTIONS)
        .map(|i| {
            let t = (1.0 - (std::f64::consts::PI * i as f64 / SECTIONS as f64).cos()) / 2.0;
            let (x, r) = cowl_section(n, t);
            let center = vec3(x as f32, n.y.value as f32, n.z.value as f32);
            ellipse(center, r as f32, r as f32, RING)
        })
        .collect();
    TriMesh::loft(Part::Nacelle, &rings)
}
