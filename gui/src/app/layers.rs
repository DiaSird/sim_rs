//! What the layers of the 3D view contain, and which part a click hits.

use super::Craft;
use super::state::{Focus, UiState, ViewMode};
use crate::colormap::rgba;
use crate::render::mesh::{Mesh, Rgba};
use crate::render::{Look, cabin, engine, field};
use bytemuck::Zeroable as _;
use glam::{Vec3, Vec4};
use sim_core::aircraft::{AircraftSpec, Paint};
use sim_core::detail::{CabinField, Engine, Section};
use sim_core::geometry::Part;
use sim_core::sim::Snapshot;
use sim_core::structure::door_centers;
use std::sync::Arc;

pub const FUSELAGE: usize = 0;

pub fn color(text: &str) -> [f32; 3] {
    Paint::rgb(text).unwrap_or([0.8; 3])
}

pub fn bytes(c: [f32; 3]) -> Rgba {
    let [r, g, b] = c.map(|v| (v * 255.0).round() as u8);
    [r, g, b, 255]
}

pub fn part_color(paint: &Paint, part: Part) -> Rgba {
    bytes(color(match part {
        Part::Fuselage => &paint.fuselage,
        Part::Wing | Part::HTail => &paint.wing,
        Part::VTail => &paint.tail,
        Part::Nacelle => &paint.nacelle,
    }))
}

/// Shader input that places the painted windows, doors and stripes of the fuselage.
pub fn paint_look(spec: &AircraftSpec) -> Look {
    let (f, c) = (&spec.fuselage, &spec.cabin);
    let v = |x: f64, y: f64, z: f64, w: f64| Vec4::new(x as f32, y as f32, z as f32, w as f32);
    let solid = |text: &str| Vec3::from(color(text)).extend(1.0);
    let doors = door_centers(spec);
    Look {
        belly: solid(&spec.paint.belly),
        stripe: solid(&spec.paint.stripe),
        body: v(
            f.length.value,
            f.nose_length.value,
            f.height.value / 2.0,
            f.width.value / 2.0,
        ),
        windows: v(
            c.first_row_x.value,
            c.last_row_x.value,
            c.window_pitch.value,
            c.window_z.value,
        ),
        openings: v(
            c.window_width.value,
            c.window_height.value,
            c.floor_z.value,
            c.door_height.value,
        ),
        doors: v(doors[0], doors[1], c.door_width.value, 0.0),
        ..Look::zeroed()
    }
}

/// Color range of the stress in MPa. A few hot elements may exceed it.
pub fn stress_range(stress: &[f32]) -> (f32, f32) {
    let mut sorted = stress.to_vec();
    sorted.sort_by(f32::total_cmp);
    let top = sorted
        .get(sorted.len() * 995 / 1000)
        .copied()
        .unwrap_or(1.0);
    // Round up to two digits, so that the scale does not flicker while the flow develops.
    let unit = 10.0_f32.powf(top.max(1.0).log10().floor() - 1.0) * 5.0;
    (0.0, (top.max(1.0) / unit).ceil() * unit)
}

/// Range of cabin values without the few extreme ones in corners where the air stands still.
pub fn typical_range(values: &[f32]) -> (f32, f32) {
    let mut sorted: Vec<f32> = values.iter().copied().filter(|v| v.is_finite()).collect();
    sorted.sort_by(f32::total_cmp);
    let n = sorted.len();
    value_range(sorted.into_iter().skip(n / 50).take(n - n / 25), 0.1)
}

/// Range of the finite values, at least `least` wide.
pub fn value_range(values: impl Iterator<Item = f32>, least: f32) -> (f32, f32) {
    let (lo, hi) = values
        .filter(|v| v.is_finite())
        .fold((f32::INFINITY, f32::NEG_INFINITY), |(lo, hi), v| {
            (lo.min(v), hi.max(v))
        });
    if lo > hi {
        return (0.0, least);
    }
    (lo, hi.max(lo + least))
}

/// Value of an engine section that belongs to a mode, and its fraction `t` of the way through.
pub fn engine_value(mode: ViewMode, s: &Section, t: f32) -> f32 {
    let mix = |a: f64, b: f64| f64::from(t).mul_add(b - a, a) as f32;
    match mode {
        ViewMode::Paint => 0.0,
        ViewMode::Pressure => mix(s.inlet.pressure, s.exit.pressure) / 1000.0,
        ViewMode::Speed => mix(s.inlet.velocity, s.exit.velocity),
        ViewMode::Temperature => mix(s.inlet.temperature, s.exit.temperature) - 273.15,
        ViewMode::Stress => (s.stress / 1e6) as f32,
    }
}

pub fn engine_range(mode: ViewMode, engine: &Engine) -> (f32, f32) {
    let ends = |s: &Section| [engine_value(mode, s, 0.0), engine_value(mode, s, 1.0)];
    value_range(engine.sections.iter().flat_map(ends), 1.0)
}

pub(super) fn engine_of(craft: &Craft, state: &UiState) -> Engine {
    let mach = f64::from(state.flow.mach);
    Engine::new(
        &craft.spec,
        mach,
        f64::from(state.altitude_m),
        state.throttle,
    )
}

/// Values on the cabin section for a mode: speed in m/s or temperature in °C.
pub fn cabin_values(mode: ViewMode, f: &CabinField) -> Option<(Vec<f32>, Vec<f32>)> {
    let celsius = |v: &[f32]| v.iter().map(|t| t - 273.15).collect();
    match mode {
        ViewMode::Speed => Some((f.speed.clone(), f.speed_at_seats.clone())),
        ViewMode::Temperature => Some((celsius(&f.temperature), celsius(&f.at_seats))),
        ViewMode::Paint | ViewMode::Pressure | ViewMode::Stress => None,
    }
}

/// Nearest part along a ray, and where it is hit.
pub(super) fn pick(craft: &Craft, eye: Vec3, ray: Vec3) -> Option<(usize, Vec3)> {
    let hits = craft.surface.parts.iter().enumerate();
    let (part, distance) = hits
        .filter_map(|(i, m)| Some((i, m.hit(eye, ray)?)))
        .min_by(|a, b| a.1.total_cmp(&b.1))?;
    Some((part, eye + ray * distance))
}

/// Paints the closed ends of a nacelle as intake and nozzle, with a bare metal lip.
pub fn darken_ends(mesh: &mut Mesh, from: usize, n: &sim_core::aircraft::Nacelle) {
    let (x0, length) = (n.x.value as f32, n.length.value as f32);
    for (v, c) in mesh.vertices[from..].iter().zip(&mut mesh.colors[from..]) {
        let t = (v.position[0] - x0) / length;
        if v.normal[0].abs() > 0.97 {
            *c = [28, 32, 38, 255];
        } else if t < 0.05 {
            *c = [186, 192, 200, 255];
        }
    }
}

pub(super) fn interior(craft: &Craft, state: &UiState, field: Option<&CabinField>) -> Mesh {
    match state.focus {
        Focus::Aircraft => Mesh::default(),
        Focus::Cabin(x) => {
            let values = field.and_then(|f| cabin_values(state.mode, f));
            cabin::furniture(&craft.spec, x, |seat| {
                let (all, seats) = values.as_ref()?;
                let range = typical_range(all);
                seats.get(seat).map(|v| rgba(*v, range))
            })
        }
        Focus::Engine(side) => {
            let n = &craft.spec.nacelle;
            let front = Vec3::new(n.x.value as f32, side * n.y.value as f32, n.z.value as f32);
            let e = engine_of(craft, state);
            let range = engine_range(state.mode, &e);
            engine::cutaway(&e, front, n.length.value as f32, |s, t| {
                if state.mode == ViewMode::Paint {
                    engine::metal(s.component)
                } else {
                    rgba(engine_value(state.mode, s, t), range)
                }
            })
        }
    }
}

pub(super) fn overlay(
    craft: &Craft,
    state: &UiState,
    snapshot: Option<&Arc<Snapshot>>,
    cabin_field: Option<&CabinField>,
) -> Mesh {
    let see_through = |alpha: u8, range| {
        move |v: f32| {
            let [r, g, b, _] = rgba(v, range);
            [r, g, b, alpha]
        }
    };
    match state.focus {
        Focus::Aircraft => {
            // The slice lags behind until the solver answers with the new quantity.
            let slice = snapshot
                .and_then(|s| s.slice.as_ref())
                .filter(|s| state.show_slice && Some(s.quantity) == state.mode.quantity());
            let Some(slice) = slice else {
                return Mesh::default();
            };
            let (lo, hi) = craft.surface.bounds();
            let margin = Vec3::splat(0.3 * craft.surface.length);
            field::slice(
                slice,
                (lo - margin, hi + margin),
                see_through(120, state.flow_range()),
            )
        }
        Focus::Cabin(x) => cabin_field
            .and_then(|f| Some((f, cabin_values(state.mode, f)?.0)))
            .map_or_else(Mesh::default, |(f, values)| {
                let range = typical_range(&values);
                cabin::section(
                    f,
                    cabin::extent(&craft.spec, x).0,
                    &values,
                    see_through(200, range),
                )
            }),
        Focus::Engine(_) => Mesh::default(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::aircraft::Catalog;
    use sim_core::geometry::build_surface;

    #[test]
    fn clicks_find_fuselage_and_engines() {
        for spec in Catalog::load(None).aircraft {
            let craft = Craft {
                id: 1,
                surface: Arc::new(build_surface(&spec)),
                spec: Arc::new(spec),
            };
            let n = &craft.spec.nacelle;
            let middle = (n.x.value + n.length.value / 2.0) as f32;
            for side in [1.0, -1.0] {
                let below = Vec3::new(middle, side * n.y.value as f32, -50.0);
                let (part, point) = pick(&craft, below, Vec3::Z).unwrap();
                assert_eq!(craft.surface.parts[part].part, Part::Nacelle);
                assert_eq!(point.y.signum(), side);
            }
            let ahead_of_wing = Vec3::new(craft.spec.cabin.first_row_x.value as f32, 0.0, 60.0);
            assert_eq!(
                pick(&craft, ahead_of_wing, Vec3::NEG_Z).unwrap().0,
                FUSELAGE
            );
            assert!(pick(&craft, ahead_of_wing, Vec3::Z).is_none());
        }
    }

    #[test]
    fn stress_scale_ignores_single_peaks() {
        let mut stress = vec![50.0; 1000];
        stress[3] = 5000.0;
        let (lo, hi) = stress_range(&stress);
        assert!(lo == 0.0 && (50.0..60.0).contains(&hi), "{hi}");
    }
}
