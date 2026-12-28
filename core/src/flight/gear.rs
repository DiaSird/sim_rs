//! Landing gear and contact with the ground, which is flat at altitude zero.

use super::{AeroModel, Controls, State};
use crate::aircraft::AircraftSpec;
use crate::flight::dynamics::GRAVITY;
use crate::geometry::fuselage_section;
use glam::DVec3;

/// Compression of the struts under the weight of the aircraft, in m.
const STATIC_COMPRESSION: f64 = 0.25;
/// Share of the weight on the nose wheel.
const NOSE_SHARE: f64 = 0.07;
const ROLLING_FRICTION: f64 = 0.015;
const BRAKE_FRICTION: f64 = 0.35;
const SIDE_FRICTION: f64 = 0.8;
/// Nose wheel angle per rudder deflection.
const STEERING: f64 = 0.2;
/// Below this extension the wheels do not carry.
const LOCKED: f64 = 0.99;

#[derive(Clone, Copy, Debug)]
struct Wheel {
    /// Lowest point with the strut extended, in body axes from the centre of gravity.
    at: DVec3,
    stiffness: f64,
    damping: f64,
    steered: bool,
}

/// Nose wheel, right and left main wheels, and the parts of the body that must not touch down.
#[derive(Clone, Debug)]
pub struct Gear {
    wheels: [Wheel; 3],
    body: Vec<DVec3>,
}

/// Force and moment on the centre of gravity in body axes.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct Load {
    pub force: [f64; 3],
    pub moment: [f64; 3],
}

/// Turns body axes into forward, right and down along the horizon.
fn level(state: &State, v: DVec3) -> DVec3 {
    let (sp, cp) = state.roll().sin_cos();
    let (st, ct) = state.pitch().sin_cos();
    let down = v.y.mul_add(sp, v.z * cp);
    DVec3::new(
        v.x.mul_add(ct, down * st),
        v.y.mul_add(cp, -v.z * sp),
        down.mul_add(ct, -v.x * st),
    )
}

/// The inverse of [`level`].
fn body(state: &State, v: DVec3) -> DVec3 {
    let (sp, cp) = state.roll().sin_cos();
    let (st, ct) = state.pitch().sin_cos();
    let down = v.x.mul_add(st, v.z * ct);
    DVec3::new(
        v.x.mul_add(ct, -v.z * st),
        v.y.mul_add(cp, down * sp),
        down.mul_add(cp, -v.y * sp),
    )
}

impl Gear {
    /// Places the gear from the dimensions of the aircraft: long enough to keep the engines off
    /// the ground, with the main wheels a little behind the centre of gravity.
    pub(super) fn new(spec: &AircraftSpec, aero: &AeroModel, mass: f64) -> Self {
        let (f, n, w) = (&spec.fuselage, &spec.nacelle, &spec.wing);
        let cg = aero.center_x;
        let engine = n.diameter.value.mul_add(0.5, -n.z.value);
        let leg = 0.5_f64
            .mul_add(f.height.value, 1.2)
            .max(engine + 0.5 + STATIC_COMPRESSION);
        let ahead = 0.11_f64.mul_add(-f.length.value, cg);
        let behind = ahead * NOSE_SHARE / (1.0 - NOSE_SHARE);
        let track = 0.6 * n.y.value;
        let wheel = |x, y, share: f64, steered| {
            let stiffness = share * mass * GRAVITY / STATIC_COMPRESSION;
            Wheel {
                at: DVec3::new(x, y, leg),
                stiffness,
                damping: 1.2 * (stiffness * share * mass).sqrt(),
                steered,
            }
        };
        let main = (1.0 - NOSE_SHARE) / 2.0;
        let mut points: Vec<DVec3> = (0..=20)
            .map(|i| {
                let x = f64::from(i) / 20.0 * f.length.value;
                let (rise, scale) = fuselage_section(f, x);
                let bottom = (0.5 * f.height.value).mul_add(scale, -rise);
                DVec3::new(cg - x, 0.0, bottom)
            })
            .collect();
        let span = w.semi_span.value;
        let tip = span.mul_add(w.dihedral_deg.value.to_radians().tan(), w.root_z.value);
        let back = span.mul_add(w.sweep_deg.value.to_radians().tan(), w.root_x.value);
        for side in [1.0, -1.0] {
            points.push(DVec3::new(cg - back, side * span, -tip));
            let middle = 0.5_f64.mul_add(n.length.value, n.x.value);
            points.push(DVec3::new(cg - middle, side * n.y.value, engine));
        }
        Self {
            wheels: [
                wheel(ahead, 0.0, NOSE_SHARE, true),
                wheel(-behind, track, main, false),
                wheel(-behind, -track, main, false),
            ],
            body: points,
        }
    }

    /// Wheel positions at rest in geometry axes from the centre of gravity: aft, right and up.
    pub fn wheels(&self) -> [DVec3; 3] {
        self.wheels
            .map(|w| DVec3::new(-w.at.x, w.at.y, STATIC_COMPRESSION - w.at.z))
    }

    /// Height of the centre of gravity above the ground when the aircraft stands.
    pub fn standing_height(&self) -> f64 {
        self.wheels[0].at.z - STATIC_COMPRESSION
    }

    /// Height of the lowest point of the body, without the wheels.
    pub fn clearance(&self, state: &State) -> f64 {
        let depth = self.body.iter().map(|p| level(state, *p).z);
        state.altitude() - depth.fold(f64::NEG_INFINITY, f64::max)
    }

    /// Whether any main wheel touches the ground.
    pub fn touches(&self, state: &State, controls: &Controls) -> bool {
        controls.configuration.gear >= LOCKED
            && self.wheels[1..]
                .iter()
                .any(|w| level(state, w.at).z > state.altitude())
    }

    pub(super) fn load(&self, state: &State, controls: &Controls) -> Load {
        let shape = &controls.configuration;
        if shape.gear < LOCKED || state.altitude() > 3.0 * self.wheels[0].at.z {
            return Load::default();
        }
        let velocity = DVec3::new(state.0[0], state.0[1], state.0[2]);
        let rates = DVec3::from(state.rates());
        let (mut force, mut moment) = (DVec3::ZERO, DVec3::ZERO);
        for w in &self.wheels {
            let compression = level(state, w.at).z - state.altitude();
            if compression <= 0.0 {
                continue;
            }
            let v = level(state, velocity + rates.cross(w.at));
            let normal = w.stiffness.mul_add(compression, w.damping * v.z).max(0.0);
            // A positive rudder turns the aircraft to the left.
            let turn = if w.steered {
                -STEERING * controls.rudder
            } else {
                0.0
            };
            let (sin, cos) = turn.sin_cos();
            let along = v.x.mul_add(cos, v.y * sin);
            let across = v.y.mul_add(cos, -v.x * sin);
            let braked = if w.steered { 0.0 } else { shape.brakes };
            let friction = braked.mul_add(BRAKE_FRICTION, ROLLING_FRICTION);
            // Smooth near standstill, where friction would otherwise change its sign abruptly.
            let drag = -normal * friction * (along / 0.5).tanh();
            let side = -normal * SIDE_FRICTION * (6.0 * across / along.abs().max(3.0)).tanh();
            let push = DVec3::new(
                drag.mul_add(cos, -side * sin),
                drag.mul_add(sin, side * cos),
                -normal,
            );
            let push = body(state, push);
            force += push;
            moment += w.at.cross(push);
        }
        Load {
            force: force.into(),
            moment: moment.into(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::aircraft::Catalog;
    use crate::flight::{Airframe, Configuration};

    #[test]
    fn parked_aircraft_stands_still_and_level() {
        for spec in Catalog::load(None).aircraft {
            let plane = Airframe::new(&spec);
            let controls = Controls {
                configuration: Configuration {
                    gear: 1.0,
                    brakes: 1.0,
                    ..Configuration::default()
                },
                ..Controls::default()
            };
            let mut state = State([0.0; 12]);
            state.0[11] = plane.gear.standing_height() + 0.1;
            for _ in 0..2000 {
                state = plane.step(&state, &controls, 0.01);
            }
            let height = plane.gear.standing_height();
            assert!((state.altitude() - height).abs() < 0.03, "{state:?}");
            assert!(state.pitch().abs() < 0.01 && state.airspeed() < 0.05);
            assert!(plane.gear.touches(&state, &controls));
            let clear = plane.gear.clearance(&state);
            assert!((0.3..2.0).contains(&clear), "{} {clear}", spec.id);
            assert!((plane.load_factor(&state, &controls) - 1.0).abs() < 0.01);
        }
    }

    #[test]
    fn axes_convert_back_and_forth() {
        let mut state = State([0.0; 12]);
        (state.0[6], state.0[7]) = (0.3, -0.2);
        let v = DVec3::new(1.0, 2.0, 3.0);
        assert!((body(&state, level(&state, v)) - v).length() < 1e-12);
        // A positive bank lowers the right side.
        assert!(level(&state, DVec3::Y).z > 0.0);
    }
}
