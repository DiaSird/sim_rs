use super::gear::Gear;
use super::{AeroModel, Configuration, atmosphere};
use crate::aircraft::AircraftSpec;
use crate::geometry::Deflection;

pub const GRAVITY: f64 = 9.80665;

/// Position of each quantity in a [`State`].
pub(super) mod at {
    pub const U: usize = 0;
    pub const V: usize = 1;
    pub const W: usize = 2;
    pub const P: usize = 3;
    pub const Q: usize = 4;
    pub const R: usize = 5;
    pub const PHI: usize = 6;
    pub const THETA: usize = 7;
    pub const PSI: usize = 8;
    pub const NORTH: usize = 9;
    pub const EAST: usize = 10;
    pub const ALTITUDE: usize = 11;
}

/// Body velocities u, v, w; body rates p, q, r; roll, pitch and heading; north, east, altitude.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct State(pub [f64; 12]);

impl State {
    pub fn airspeed(&self) -> f64 {
        self.0[..3].iter().map(|v| v * v).sum::<f64>().sqrt()
    }

    /// Angle of attack.
    pub fn alpha(&self) -> f64 {
        self.0[at::W].atan2(self.0[at::U])
    }

    /// Sideslip.
    pub fn beta(&self) -> f64 {
        (self.0[at::V] / self.airspeed().max(1e-9))
            .clamp(-1.0, 1.0)
            .asin()
    }

    pub const fn roll(&self) -> f64 {
        self.0[at::PHI]
    }

    pub const fn pitch(&self) -> f64 {
        self.0[at::THETA]
    }

    /// Heading in 0..2π, clockwise from north.
    pub fn heading(&self) -> f64 {
        self.0[at::PSI].rem_euclid(std::f64::consts::TAU)
    }

    pub const fn altitude(&self) -> f64 {
        self.0[at::ALTITUDE]
    }

    pub const fn north(&self) -> f64 {
        self.0[at::NORTH]
    }

    pub const fn east(&self) -> f64 {
        self.0[at::EAST]
    }

    /// Roll, pitch and yaw rates.
    pub const fn rates(&self) -> [f64; 3] {
        [self.0[at::P], self.0[at::Q], self.0[at::R]]
    }

    pub fn climb_rate(&self) -> f64 {
        let [u, v, w] = [self.0[at::U], self.0[at::V], self.0[at::W]];
        let (sp, cp) = self.roll().sin_cos();
        let (st, ct) = self.pitch().sin_cos();
        u.mul_add(st, -ct * v.mul_add(sp, w * cp))
    }

    pub fn mach(&self) -> f64 {
        self.airspeed() / atmosphere(self.altitude()).sound_speed
    }
}

/// Trailing edge angle of fully extended flaps in radians.
const FLAP_ANGLE: f64 = 35.0_f64.to_radians();

/// Surface deflections in radians and total thrust in newtons.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Controls {
    pub elevator: f64,
    pub aileron: f64,
    pub rudder: f64,
    pub thrust: f64,
    pub configuration: Configuration,
}

impl Controls {
    /// Angles of the surfaces for the shape of the aircraft.
    pub fn deflection(&self) -> Deflection {
        Deflection {
            elevator: self.elevator,
            aileron: self.aileron,
            rudder: self.rudder,
            flaps: FLAP_ANGLE * self.configuration.flaps,
        }
    }
}

/// A steady, level flight condition.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Trim {
    pub state: State,
    pub controls: Controls,
}

/// Rigid aircraft with its aerodynamics, mass and engines.
#[derive(Clone, Debug)]
pub struct Airframe {
    pub aero: AeroModel,
    pub mass: f64,
    /// Moments of inertia about the body x, y and z axes, in kg·m².
    pub inertia: [f64; 3],
    pub gear: Gear,
    /// Sea-level static thrust in newtons.
    max_thrust: f64,
}

impl Airframe {
    /// Moments of inertia use radii of gyration typical of jet transports.
    pub fn new(spec: &AircraftSpec) -> Self {
        let aero = AeroModel::new(spec);
        let mass = spec.flight.mass.value;
        let (half_span, half_length) = (aero.span / 2.0, aero.length / 2.0);
        let inertia = [
            0.25 * half_span,
            0.38 * half_length,
            0.23 * (half_span + half_length),
        ]
        .map(|radius| mass * radius * radius);
        Self {
            gear: Gear::new(spec, &aero, mass),
            aero,
            mass,
            inertia,
            max_thrust: 1000.0 * spec.flight.max_thrust.value,
        }
    }

    /// Thrust available at altitude. Falls with air density.
    pub fn max_thrust(&self, altitude: f64) -> f64 {
        self.max_thrust * (atmosphere(altitude).density / 1.225).powf(0.8)
    }

    /// Time derivative of the state from the nonlinear equations of motion.
    pub fn derivative(&self, state: &State, controls: &Controls) -> State {
        let [u, v, w, p, q, r, phi, theta, psi, ..] = state.0;
        let air = atmosphere(state.altitude());
        let speed = state.airspeed().max(1.0);
        let (alpha, beta) = (state.alpha(), state.beta());
        let d = self.aero.derivatives(speed / air.sound_speed);
        let pressure_area = 0.5 * air.density * speed * speed * self.aero.wing_area;
        let (chord, span) = (self.aero.chord, self.aero.span);
        let q_hat = q * chord / (2.0 * speed);
        let [p_hat, r_hat] = [p, r].map(|rate| rate * span / (2.0 * speed));
        let Controls {
            elevator,
            aileron,
            rudder,
            thrust,
            configuration,
        } = *controls;

        let lift = sum([
            (1.0, d.lift_0 + configuration.lift()),
            (d.lift_alpha, alpha),
            (d.lift_q, q_hat),
            (d.lift_elevator, elevator),
        ]);
        let (lift, drag) = configuration.lift_and_drag(lift, &d);
        let side = sum([
            (d.side_beta, beta),
            (d.side_r, r_hat),
            (d.side_rudder, rudder),
        ]);
        let roll = sum([
            (d.roll_beta_lift.mul_add(lift, d.roll_beta), beta),
            (d.roll_p, p_hat),
            (d.roll_r_lift * lift, r_hat),
            (d.roll_aileron, aileron),
            (d.roll_rudder, rudder),
        ]);
        let pitch = sum([
            (1.0, d.pitch_0 + configuration.moment()),
            (d.pitch_alpha, alpha),
            (d.pitch_q, q_hat),
            (d.pitch_elevator, elevator),
        ]);
        let yaw = sum([
            (d.yaw_beta, beta),
            (d.yaw_p_lift * lift, p_hat),
            (d.yaw_r, r_hat),
            (d.yaw_aileron_lift * lift, aileron),
            (d.yaw_rudder, rudder),
        ]);

        let (sa, ca) = alpha.sin_cos();
        let (sp, cp) = phi.sin_cos();
        let (st, ct) = theta.sin_cos();
        let (ss, cs) = psi.sin_cos();
        let force = |coefficient: f64| pressure_area * coefficient / self.mass;
        let ax = GRAVITY.mul_add(
            -st,
            force(lift.mul_add(sa, -drag * ca)) + thrust / self.mass,
        );
        let ay = (GRAVITY * ct).mul_add(sp, force(side));
        let az = (GRAVITY * ct).mul_add(cp, -force(lift.mul_add(ca, drag * sa)));
        let ground = self.gear.load(state, controls);
        let [gx, gy, gz] = ground.force.map(|f| f / self.mass);
        let [gl, gm, gn] = ground.moment;
        let [ix, iy, iz] = self.inertia;
        let forward = v.mul_add(sp, w * cp);
        let right = v.mul_add(cp, -w * sp);
        let level = u.mul_add(ct, forward * st);
        State([
            r.mul_add(v, -q * w) + ax + gx,
            p.mul_add(w, -r * u) + ay + gy,
            q.mul_add(u, -p * v) + az + gz,
            pressure_area.mul_add(span * roll, (iy - iz).mul_add(q * r, gl)) / ix,
            pressure_area.mul_add(chord * pitch, (iz - ix).mul_add(r * p, gm)) / iy,
            pressure_area.mul_add(span * yaw, (ix - iy).mul_add(p * q, gn)) / iz,
            q.mul_add(sp, r * cp).mul_add(st / ct, p),
            q.mul_add(cp, -r * sp),
            q.mul_add(sp, r * cp) / ct,
            level.mul_add(cs, -right * ss),
            level.mul_add(ss, right * cs),
            state.climb_rate(),
        ])
    }

    /// Upward force without gravity over the weight, as an accelerometer shows it.
    pub fn load_factor(&self, state: &State, controls: &Controls) -> f64 {
        let [u, v, _, p, q, ..] = state.0;
        let rate = self.derivative(state, controls).0[at::W];
        let gravity = GRAVITY * state.pitch().cos() * state.roll().cos();
        (gravity - (rate - q.mul_add(u, -p * v))) / GRAVITY
    }

    /// Change of the elevator that keeps the aircraft pitching at `rate`.
    pub fn elevator_for_rate(&self, state: &State, rate: f64) -> f64 {
        let air = atmosphere(state.altitude());
        let speed = state.airspeed().max(30.0);
        let d = self.aero.derivatives(speed / air.sound_speed);
        // Turning the flight path takes lift, and lift takes incidence.
        let pressure_area = 0.5 * air.density * speed * speed * self.aero.wing_area;
        let alpha = self.mass * speed * rate / (pressure_area * d.lift_alpha);
        let damping = d.pitch_q * rate * self.aero.chord / (2.0 * speed);
        (-d.pitch_alpha.mul_add(alpha, damping) / d.pitch_elevator).clamp(-0.2, 0.2)
    }

    /// Aileron that balances the damping of a steady roll at `rate`.
    pub fn aileron_for_rate(&self, state: &State, rate: f64) -> f64 {
        let air = atmosphere(state.altitude());
        let speed = state.airspeed().max(30.0);
        let d = self.aero.derivatives(speed / air.sound_speed);
        -d.roll_p * rate * self.aero.span / (2.0 * speed * d.roll_aileron)
    }

    /// Speed at sea level at which the wing just carries the weight, in m/s.
    pub fn stall_speed(&self, flaps: f64) -> f64 {
        let shape = Configuration {
            flaps,
            ..Configuration::default()
        };
        let area = 0.5 * 1.225 * self.aero.wing_area * shape.max_lift();
        (self.mass * GRAVITY / area).sqrt()
    }

    /// Finds the angle of attack, elevator and thrust for steady level flight without flaps.
    ///
    /// Returns `None` if the engines are too weak or the wing would come close to its stall.
    pub fn trim(&self, altitude: f64, mach: f64) -> Option<Trim> {
        self.trim_with(altitude, mach, Configuration::default())
    }

    /// Like [`Airframe::trim`], with flaps and landing gear as given.
    pub fn trim_with(&self, altitude: f64, mach: f64, shape: Configuration) -> Option<Trim> {
        let air = atmosphere(altitude);
        let speed = mach * air.sound_speed;
        let d = self.aero.derivatives(mach);
        let pressure_area = 0.5 * air.density * speed * speed * self.aero.wing_area;
        let weight = self.mass * GRAVITY;
        let (mut alpha, mut elevator, mut thrust) = (0.0_f64, 0.0_f64, 0.0_f64);
        let mut lift = 0.0;
        for _ in 0..100 {
            lift = thrust.mul_add(-alpha.sin(), weight) / pressure_area;
            alpha = d
                .lift_elevator
                .mul_add(-elevator, lift - d.lift_0 - shape.lift())
                / d.lift_alpha;
            elevator = -d.pitch_alpha.mul_add(alpha, d.pitch_0 + shape.moment()) / d.pitch_elevator;
            thrust = pressure_area * shape.lift_and_drag(lift, &d).1 / alpha.cos();
        }
        let possible =
            lift < shape.linear_limit() && thrust <= self.max_thrust(altitude) && alpha.is_finite();
        possible.then(|| {
            let mut x = [0.0; 12];
            x[at::U] = speed * alpha.cos();
            x[at::W] = speed * alpha.sin();
            x[at::THETA] = alpha;
            x[at::ALTITUDE] = altitude;
            Trim {
                state: State(x),
                controls: Controls {
                    elevator,
                    thrust,
                    configuration: shape,
                    ..Controls::default()
                },
            }
        })
    }

    /// Advances the state with the classical fourth-order Runge-Kutta method.
    pub fn step(&self, state: &State, controls: &Controls, dt: f64) -> State {
        let shifted =
            |k: &State, h: f64| State(std::array::from_fn(|i| k.0[i].mul_add(h, state.0[i])));
        let k1 = self.derivative(state, controls);
        let k2 = self.derivative(&shifted(&k1, dt / 2.0), controls);
        let k3 = self.derivative(&shifted(&k2, dt / 2.0), controls);
        let k4 = self.derivative(&shifted(&k3, dt), controls);
        State(std::array::from_fn(|i| {
            let slope = 2.0_f64.mul_add(k2.0[i] + k3.0[i], k1.0[i] + k4.0[i]);
            slope.mul_add(dt / 6.0, state.0[i])
        }))
    }
}

/// Sum of products.
fn sum<const N: usize>(terms: [(f64, f64); N]) -> f64 {
    terms.iter().map(|(a, b)| a * b).sum()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::aircraft::Catalog;

    #[test]
    fn trimmed_flight_stays_level() {
        for spec in Catalog::load(None).aircraft {
            let plane = Airframe::new(&spec);
            for (altitude, mach) in [(3000.0, 0.45), (10_668.0, 0.78)] {
                let trim = plane.trim(altitude, mach).unwrap();
                let rate = plane.derivative(&trim.state, &trim.controls);
                assert!(
                    rate.0[..9].iter().all(|r| r.abs() < 1e-9),
                    "{} {rate:?}",
                    spec.id
                );
                assert!(rate.0[at::ALTITUDE].abs() < 1e-9);
                assert!(trim.controls.elevator.abs() < 0.2, "{} {trim:?}", spec.id);
            }
        }
    }

    #[test]
    fn impossible_flight_has_no_trim() {
        let plane = Airframe::new(&Catalog::load(None).aircraft[0]);
        assert!(plane.trim(12_000.0, 0.25).is_none());
    }
}
