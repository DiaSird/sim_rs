use super::{Airframe, Channel, Controls, LinearModel, State, TransferFunction, Trim, atmosphere};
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
    pub fn reschedule(&mut self, plane: &Airframe, state: &State) {
        if let Some(trim) = plane.trim(state.altitude(), state.mach()) {
            self.gains = Gains::design(&LinearModel::new(plane, &trim));
            self.trim = trim;
        }
    }

    /// Commands for the actuators and engines.
    pub fn command(&mut self, plane: &Airframe, x: &State, to: &Targets, dt: f64) -> Controls {
        let g = &self.gains;
        let speed = x.airspeed();
        let [p, q, r] = x.rates();

        // Altitude error asks for a climb rate, whose error asks for pitch attitude.
        let climb = (0.08 * (to.altitude - x.altitude())).clamp(-MAX_CLIMB, MAX_CLIMB);
        let path_error = (climb - x.climb_rate()) / speed;
        self.pitch_bias = (0.15 * path_error)
            .mul_add(dt, self.pitch_bias)
            .clamp(-0.25, 0.35);
        let pitch = 0.6_f64
            .mul_add(path_error, self.pitch_bias)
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

        // Heading error asks for bank, as in a coordinated turn.
        let heading_error = (to.heading - x.heading() + PI).rem_euclid(TAU) - PI;
        let bank = (0.08 * heading_error * speed / super::dynamics::GRAVITY)
            .atan()
            .clamp(-MAX_BANK, MAX_BANK);
        let aileron = g.roll.mul_add(bank - x.roll(), -g.roll_rate * p);

        self.slow_yaw_rate += (r - self.slow_yaw_rate) * dt / WASHOUT;
        let rudder = g.yaw_rate * (r - self.slow_yaw_rate);

        // Speed error asks for acceleration; climbing costs thrust as well.
        let speed_error = to
            .mach
            .mul_add(atmosphere(x.altitude()).sound_speed, -speed);
        let push = (0.1 * speed_error).clamp(-MAX_ACCELERATION, MAX_ACCELERATION)
            + super::dynamics::GRAVITY * x.climb_rate() / speed;
        let limit = plane.max_thrust(x.altitude());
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
