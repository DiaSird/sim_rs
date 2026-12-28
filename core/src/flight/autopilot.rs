use super::{
    Airframe, Channel, Configuration, Controls, LinearModel, State, TransferFunction, Trim,
    atmosphere,
};
use std::f64::consts::{PI, TAU};

/// Time constant of the surface actuators in seconds.
pub(super) const ACTUATOR_LAG: f64 = 0.05;
/// Time constant of the yaw-rate washout. It keeps the damper out of steady turns.
const WASHOUT: f64 = 3.0;
const MAX_BANK: f64 = 25.0_f64.to_radians();
const MAX_CLIMB: f64 = 10.0;
const MAX_ACCELERATION: f64 = 0.8;

/// What the autopilot should hold.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Targets {
    /// m
    pub altitude: f64,
    /// Radians clockwise from north.
    pub heading: f64,
    pub mach: f64,
}

/// How the autopilot moves the nose.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Vertical {
    /// Hold this climb rate in m/s.
    Climb(f64),
    /// Hold this pitch attitude in radians.
    Pitch(f64),
}

/// How the autopilot sets the engines.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Power {
    /// Hold this airspeed in m/s.
    Speed(f64),
    /// Share of the available thrust.
    Fixed(f64),
}

/// Attitude and power that the inner loops should hold.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Guidance {
    pub vertical: Vertical,
    pub bank: f64,
    pub power: Power,
}

/// Feedback gains designed from the linear model.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Gains {
    /// Elevator per pitch error, per integrated pitch error and per pitch rate.
    pub pitch: f64,
    pub pitch_integral: f64,
    pub pitch_rate: f64,
    /// Aileron per bank error and per roll rate.
    pub roll: f64,
    pub roll_rate: f64,
    /// Rudder per washed-out yaw rate.
    pub yaw_rate: f64,
    /// Rudder per aileron that cancels the adverse yaw. Without it the sideslip at low speed
    /// would hold up the wing that the ailerons should lower.
    pub coordination: f64,
}

impl Gains {
    /// Places the poles of the short-period, roll and Dutch-roll approximations.
    ///
    /// Each approximation is of second order, `s² + 2ζω s + ω²`, so a rate gain sets the damping
    /// and an attitude gain sets the frequency.
    pub fn design(model: &LinearModel) -> Self {
        const PITCH_DAMPING: f64 = 0.8;
        const ROLL_FREQUENCY: f64 = 0.9;
        const ROLL_DAMPING: f64 = 0.9;
        const DUTCH_ROLL_DAMPING: f64 = 0.5;
        let (lon, lat) = (&model.longitudinal, &model.lateral);

        // Short period: states w and q.
        let (zw, zq) = (lon.a[1][1], lon.a[1][2]);
        let (mw, mq) = (lon.a[2][1], lon.a[2][2]);
        let me = lon.b[2][0];
        let short = zw.mul_add(mq, -zq * mw).max(0.01).sqrt();
        let missing = 2.0_f64.mul_add(PITCH_DAMPING * short, zw + mq).max(0.0);
        // Elevator effectiveness is negative, and so are the gains.
        let pitch_rate = -missing / me.abs();
        let pitch = -0.6 * short * short / me.abs();

        // Roll: p' = Lp p + La aileron.
        let (lp, la) = (lat.a[1][1], lat.b[1][0]);
        let roll = ROLL_FREQUENCY * ROLL_FREQUENCY / la;
        let roll_rate = 2.0_f64.mul_add(ROLL_DAMPING * ROLL_FREQUENCY, lp).max(0.0) / la;

        // Dutch roll: states v and r.
        let (yv, yr) = (lat.a[0][0], lat.a[0][2]);
        let (nv, nr) = (lat.a[2][0], lat.a[2][2]);
        let nd = lat.b[2][1];
        let dutch = yv.mul_add(nr, -yr * nv).max(0.01).sqrt();
        let missing = 2.0_f64
            .mul_add(DUTCH_ROLL_DAMPING * dutch, yv + nr)
            .max(0.0);
        let yaw_rate = missing / nd.abs();
        Self {
            pitch,
            pitch_integral: 0.25 * short * pitch,
            pitch_rate,
            roll,
            roll_rate,
            yaw_rate,
            coordination: -lat.b[2][0] / nd,
        }
    }

    /// Open loop of the pitch-attitude hold, broken at the elevator, with the actuator lag.
    pub fn pitch_loop(&self, model: &LinearModel) -> TransferFunction {
        // Positive elevator pitches down, hence the sign.
        let g = model.transfer(Channel::ElevatorToPitch);
        let controller = TransferFunction::new(
            vec![self.pitch_rate, self.pitch, self.pitch_integral],
            vec![1.0, 0.0],
        );
        g.series(&controller)
            .series(&TransferFunction::lag(1.0, ACTUATOR_LAG))
    }

    /// Open loop of the bank-angle hold, broken at the aileron, with the actuator lag.
    pub fn roll_loop(&self, model: &LinearModel) -> TransferFunction {
        let g = model.transfer(Channel::AileronToRoll);
        let controller = TransferFunction::new(vec![self.roll_rate, self.roll], vec![1.0]);
        g.series(&controller)
            .series(&TransferFunction::lag(1.0, ACTUATOR_LAG))
    }
}

/// Attitude loops with dampers inside, altitude, heading and speed loops outside.
#[derive(Clone, Debug)]
pub struct Autopilot {
    pub gains: Gains,
    trim: Trim,
    /// Pitch attitude and thrust learned by the integrators.
    pitch_bias: f64,
    thrust_bias: f64,
    elevator_bias: f64,
    slow_yaw_rate: f64,
}

impl Autopilot {
    pub fn new(plane: &Airframe, trim: Trim) -> Self {
        Self {
            gains: Gains::design(&LinearModel::new(plane, &trim)),
            trim,
            pitch_bias: trim.state.pitch(),
            thrust_bias: trim.controls.thrust,
            elevator_bias: trim.controls.elevator,
            slow_yaw_rate: 0.0,
        }
    }

    /// Redesigns the gains for new flight conditions without disturbing the integrators.
    pub fn reschedule(&mut self, plane: &Airframe, state: &State, shape: Configuration) {
        let shape = Configuration {
            spoilers: 0.0,
            brakes: 0.0,
            ..shape
        };
        if let Some(trim) = plane.trim_with(state.altitude(), state.mach(), shape) {
            self.gains = Gains::design(&LinearModel::new(plane, &trim));
            self.trim = trim;
        }
    }

    /// Bank that turns towards a heading, as in a coordinated turn.
    pub fn bank_towards(x: &State, heading: f64) -> f64 {
        Self::bank_along(x, heading, 0.0)
    }

    /// Bank that follows a curve with the direction `heading` and its change per metre.
    pub fn bank_along(x: &State, heading: f64, curvature: f64) -> f64 {
        let error = (heading - x.heading() + PI).rem_euclid(TAU) - PI;
        let rate = 0.08_f64.mul_add(error, x.airspeed() * curvature);
        (rate * x.airspeed() / super::dynamics::GRAVITY)
            .atan()
            .clamp(-MAX_BANK, MAX_BANK)
    }

    /// The flight condition that the gains belong to.
    pub const fn trim(&self) -> &Trim {
        &self.trim
    }

    /// Elevator that holds the trimmed attitude without any feedback.
    pub const fn neutral_elevator(&self) -> f64 {
        self.trim.controls.elevator
    }

    /// Forgets what the integrators have learned, as on the ground.
    pub fn restart(&mut self, x: &State) {
        self.pitch_bias = x.pitch();
        self.elevator_bias = self.trim.controls.elevator;
        self.thrust_bias = self.trim.controls.thrust;
        self.slow_yaw_rate = 0.0;
    }

    /// Commands for the actuators and engines that lead to the targets.
    pub fn command(&mut self, plane: &Airframe, x: &State, to: &Targets, dt: f64) -> Controls {
        // An altitude error asks for a climb rate, and a heading error for bank.
        let climb = (0.08 * (to.altitude - x.altitude())).clamp(-MAX_CLIMB, MAX_CLIMB);
        let guidance = Guidance {
            vertical: Vertical::Climb(climb),
            bank: Self::bank_towards(x, to.heading),
            power: Power::Speed(to.mach * atmosphere(x.altitude()).sound_speed),
        };
        self.fly(plane, x, &guidance, dt)
    }

    /// Commands for the actuators and engines that hold an attitude and the power.
    pub fn fly(&mut self, plane: &Airframe, x: &State, to: &Guidance, dt: f64) -> Controls {
        let g = &self.gains;
        let speed = x.airspeed().max(1.0);
        let [p, q, r] = x.rates();

        let pitch = match to.vertical {
            // The error of the flight path asks for pitch attitude.
            Vertical::Climb(climb) => {
                let path_error = (climb - x.climb_rate()) / speed;
                self.pitch_bias = (0.15 * path_error)
                    .mul_add(dt, self.pitch_bias)
                    .clamp(-0.25, 0.35);
                0.6_f64.mul_add(path_error, self.pitch_bias)
            }
            Vertical::Pitch(pitch) => {
                // Ready to take over the present attitude.
                self.pitch_bias = x.pitch();
                pitch
            }
        }
        .clamp(-0.25, 0.35);
        let pitch_error = pitch - x.pitch();
        self.elevator_bias = (g.pitch_integral * pitch_error)
            .mul_add(dt, self.elevator_bias)
            .clamp(-0.3, 0.3);
        // In a turn part of the pitch rate belongs to the turn and must not be damped.
        let turn_q = super::dynamics::GRAVITY / speed * x.roll().tan() * x.roll().sin();
        let elevator = g.pitch_rate.mul_add(
            -(q - turn_q),
            g.pitch.mul_add(pitch_error, self.elevator_bias),
        );

        let aileron = g.roll.mul_add(to.bank - x.roll(), -g.roll_rate * p);

        self.slow_yaw_rate += (r - self.slow_yaw_rate) * dt / WASHOUT;
        let rudder = g
            .yaw_rate
            .mul_add(r - self.slow_yaw_rate, g.coordination * aileron);

        let limit = plane.max_thrust(x.altitude());
        let wanted_speed = match to.power {
            Power::Speed(v) => v,
            Power::Fixed(share) => {
                let thrust = share * limit;
                // The speed hold starts from level flight. From full thrust it would overshoot.
                self.thrust_bias = self.trim.controls.thrust;
                return Controls {
                    elevator,
                    aileron,
                    rudder,
                    thrust,
                    ..Controls::default()
                };
            }
        };
        // Speed error asks for acceleration; climbing costs thrust as well.
        let speed_error = wanted_speed - speed;
        let push = (0.1 * speed_error).clamp(-MAX_ACCELERATION, MAX_ACCELERATION)
            + super::dynamics::GRAVITY * x.climb_rate() / speed;
        let wanted = plane.mass.mul_add(push, self.thrust_bias);
        let thrust = wanted.clamp(0.03 * limit, limit);
        // Stop integrating at the limits, or the target speed would be overshot.
        if (wanted - thrust).abs() < 1.0 {
            self.thrust_bias = (0.004 * plane.mass * speed_error).mul_add(dt, self.thrust_bias);
        }
        Controls {
            elevator,
            aileron,
            rudder,
            thrust,
            ..Controls::default()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::aircraft::Catalog;

    #[test]
    fn attitude_loops_have_healthy_margins() {
        for spec in Catalog::load(None).aircraft {
            let plane = Airframe::new(&spec);
            for (altitude, mach) in [(3000.0, 0.45), (10_668.0, 0.78)] {
                let model = LinearModel::new(&plane, &plane.trim(altitude, mach).unwrap());
                let gains = Gains::design(&model);
                for (name, open) in [
                    ("pitch", gains.pitch_loop(&model)),
                    ("roll", gains.roll_loop(&model)),
                ] {
                    let m = open.margins();
                    println!("{} {altitude} {name} {m:?}", spec.id);
                    assert!(open.feedback().is_stable(), "{} {name}", spec.id);
                    assert!(
                        m.gain_db > 6.0 && m.phase_deg > 40.0,
                        "{} {name} {m:?}",
                        spec.id
                    );
                }
            }
        }
    }
}
