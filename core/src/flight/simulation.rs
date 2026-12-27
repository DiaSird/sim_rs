use super::autopilot::ACTUATOR_LAG;
use super::{Airframe, Autopilot, Controls, LinearModel, State, Targets, Trim};
use crate::aircraft::AircraftSpec;

/// Integration step in seconds.
const STEP: f64 = 0.01;
/// Seconds between gain updates.
const RESCHEDULE: f64 = 5.0;
/// Time constant of the engines in seconds.
const ENGINE_LAG: f64 = 2.0;
/// Largest deflections of elevator, aileron and rudder in radians.
const LIMITS: [f64; 3] = [0.35, 0.35, 0.44];

/// One section of a flight plan. The next leg starts after `duration` seconds.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Leg {
    pub targets: Targets,
    pub duration: f64,
}

/// Who moves the control surfaces.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ControlMode {
    /// Deflections from trim, with no feedback at all.
    Manual(Controls),
    Autopilot(Targets),
}

/// Recorded values at one moment.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    pub time: f64,
    pub state: State,
    pub controls: Controls,
}

/// Flies the nonlinear model with actuators, engines and a control law.
#[derive(Clone, Debug)]
pub struct FlightSim {
    pub plane: Airframe,
    pub mode: ControlMode,
    trim: Trim,
    state: State,
    /// Actual positions, behind the commands by the actuator and engine lags.
    controls: Controls,
    autopilot: Autopilot,
    plan: Vec<Leg>,
    /// Time at which the current leg ends.
    leg_end: f64,
    steps: u64,
}

impl FlightSim {
    /// Starts in level flight heading north. Returns `None` if the aircraft cannot fly there.
    pub fn new(spec: &AircraftSpec, altitude: f64, mach: f64) -> Option<Self> {
        let plane = Airframe::new(spec);
        let trim = plane.trim(altitude, mach)?;
        Some(Self {
            mode: ControlMode::Autopilot(Targets {
                altitude,
                heading: 0.0,
                mach,
            }),
            autopilot: Autopilot::new(&plane, trim),
            state: trim.state,
            controls: trim.controls,
            trim,
            plane,
            plan: Vec::new(),
            leg_end: 0.0,
            steps: 0,
        })
    }

    /// Replaces the flight plan and engages the autopilot on its first leg.
    pub fn set_plan(&mut self, plan: &[Leg]) {
        self.plan = plan.iter().rev().copied().collect();
        self.next_leg();
    }

    fn next_leg(&mut self) {
        if let Some(leg) = self.plan.pop() {
            self.mode = ControlMode::Autopilot(leg.targets);
            self.leg_end = self.time() + leg.duration;
        }
    }

    pub fn time(&self) -> f64 {
        self.steps as f64 * STEP
    }

    pub fn sample(&self) -> Sample {
        Sample {
            time: self.time(),
            state: self.state,
            controls: self.controls,
        }
    }

    /// Linear model about the starting condition.
    pub fn linear_model(&self) -> LinearModel {
        LinearModel::new(&self.plane, &self.trim)
    }

    pub const fn autopilot(&self) -> &Autopilot {
        &self.autopilot
    }

    /// Advances by `seconds`, rounded to whole integration steps.
    pub fn advance(&mut self, seconds: f64) {
        for _ in 0..(seconds / STEP).round() as u64 {
            self.step();
        }
    }

    fn step(&mut self) {
        if !self.plan.is_empty() && self.time() >= self.leg_end {
            self.next_leg();
        }
        let command = match self.mode {
            ControlMode::Autopilot(targets) => {
                if self.steps.is_multiple_of((RESCHEDULE / STEP) as u64) {
                    self.autopilot.reschedule(&self.plane, &self.state);
                }
                self.autopilot
                    .command(&self.plane, &self.state, &targets, STEP)
            }
            ControlMode::Manual(offset) => Controls {
                elevator: self.trim.controls.elevator + offset.elevator,
                aileron: offset.aileron,
                rudder: offset.rudder,
                thrust: self.trim.controls.thrust + offset.thrust,
            },
        };
        let follow = |now: f64, to: f64, lag: f64| (to - now).mul_add(STEP / lag, now);
        let c = &mut self.controls;
        let limited = |to: f64, limit: f64| to.clamp(-limit, limit);
        c.elevator = follow(
            c.elevator,
            limited(command.elevator, LIMITS[0]),
            ACTUATOR_LAG,
        );
        c.aileron = follow(c.aileron, limited(command.aileron, LIMITS[1]), ACTUATOR_LAG);
        c.rudder = follow(c.rudder, limited(command.rudder, LIMITS[2]), ACTUATOR_LAG);
        let most = self.plane.max_thrust(self.state.altitude());
        c.thrust = follow(c.thrust, command.thrust.clamp(0.0, most), ENGINE_LAG);
        self.state = self.plane.step(&self.state, &self.controls, STEP);
        self.steps += 1;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::aircraft::Catalog;
    use std::f64::consts::PI;

    fn fly(sim: &mut FlightSim, seconds: usize) -> Vec<Sample> {
        (0..seconds)
            .map(|_| {
                sim.advance(1.0);
                sim.sample()
            })
            .collect()
    }

    #[test]
    fn autopilot_flies_climb_turn_and_speed_change() {
        for spec in Catalog::load(None).aircraft {
            let mut sim = FlightSim::new(&spec, 8000.0, 0.70).unwrap();
            let east = std::f64::consts::FRAC_PI_2;
            let leg = |altitude, heading, mach, duration| Leg {
                targets: Targets {
                    altitude,
                    heading,
                    mach,
                },
                duration,
            };
            sim.set_plan(&[
                leg(9000.0, 0.0, 0.70, 300.0),
                leg(9000.0, east, 0.70, 300.0),
                leg(9000.0, east, 0.78, 400.0),
            ]);
            let log = fly(&mut sim, 1000);

            let climbed = log[299].state;
            assert!(
                (climbed.altitude() - 9000.0).abs() < 10.0,
                "{} {climbed:?}",
                spec.id
            );
            let top = log[..300]
                .iter()
                .map(|s| s.state.altitude())
                .fold(0.0, f64::max);
            assert!(top < 9050.0, "{} overshoot to {top}", spec.id);

            let turned = log[599].state;
            assert!(
                (turned.heading() - east).abs() < 0.01,
                "{} {turned:?}",
                spec.id
            );
            for s in &log[300..600] {
                assert!(
                    (s.state.altitude() - 9000.0).abs() < 40.0,
                    "{} {s:?}",
                    spec.id
                );
                let off = (s.state.heading() - east + PI).rem_euclid(2.0 * PI) - PI;
                assert!(s.state.roll() < 0.48 && off < 0.05, "{} {s:?}", spec.id);
                assert!(s.state.beta().abs() < 0.05, "{} {s:?}", spec.id);
            }

            let last = log[999].state;
            assert!(
                (last.mach() - 0.78).abs() < 0.003,
                "{} mach {}",
                spec.id,
                last.mach()
            );
            assert!((last.altitude() - 9000.0).abs() < 10.0);
        }
    }

    #[test]
    fn manual_surfaces_act_in_the_documented_directions() {
        let spec = &Catalog::load(None).aircraft[0];
        let respond = |offset: Controls| {
            let mut sim = FlightSim::new(spec, 10_000.0, 0.75).unwrap();
            sim.mode = ControlMode::Manual(offset);
            let start = sim.sample().state;
            sim.advance(1.5);
            (start, sim.sample().state)
        };
        let none = Controls::default();
        let (a, b) = respond(Controls {
            elevator: 0.02,
            ..none
        });
        assert!(b.pitch() < a.pitch());
        let (_, b) = respond(Controls {
            aileron: 0.05,
            ..none
        });
        assert!(b.roll() > 0.0);
        let (_, b) = respond(Controls {
            rudder: 0.05,
            ..none
        });
        assert!(b.rates()[2] < 0.0);
    }

    #[test]
    fn yaw_damper_calms_the_dutch_roll() {
        let spec = &Catalog::load(None).aircraft[0];
        let swing = |damped: bool| {
            let mut sim = FlightSim::new(spec, 10_668.0, 0.78).unwrap();
            let targets = Targets {
                altitude: 10_668.0,
                heading: 0.0,
                mach: 0.78,
            };
            sim.state.0[1] = 10.0;
            sim.mode = if damped {
                ControlMode::Autopilot(targets)
            } else {
                ControlMode::Manual(Controls::default())
            };
            let log = fly(&mut sim, 15);
            log[10..]
                .iter()
                .map(|s| s.state.beta().abs())
                .fold(0.0, f64::max)
        };
        let (with, without) = (swing(true), swing(false));
        assert!(with < 0.5 * without, "{with} {without}");
    }

    #[test]
    fn unreachable_altitude_is_refused() {
        assert!(FlightSim::new(&Catalog::load(None).aircraft[0], 15_000.0, 0.3).is_none());
    }
}
