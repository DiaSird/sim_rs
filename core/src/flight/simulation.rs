use super::autopilot::ACTUATOR_LAG;
use super::dynamics::at;
use super::{
    Airframe, Autopilot, Configuration, Controls, Guidance, LinearModel, Mission, Phase, Plan,
    Power, State, Targets, Trim, Vertical, atmosphere,
};
use crate::aircraft::AircraftSpec;

/// Integration step in seconds.
const STEP: f64 = 0.01;
/// Seconds between gain updates.
const RESCHEDULE: f64 = 5.0;
/// Time constant of the engines in seconds.
const ENGINE_LAG: f64 = 2.0;
/// Largest deflections of elevator, aileron and rudder in radians.
const LIMITS: [f64; 3] = [0.35, 0.35, 0.44];
/// Seconds that flaps, landing gear, spoilers and brakes need for their whole travel.
const TRAVEL: [f64; 4] = [25.0, 8.0, 1.5, 1.0];
/// Sink rate in m/s that breaks the landing gear.
const BREAKING_SINK: f64 = 5.0;
/// Pitch and roll rate in rad/s that an assisted pilot asks for with the full stick.
const STICK_RATE: [f64; 2] = [0.05, 0.3];
/// No gains are designed this close to the ground, in m.
const LOW: f64 = 30.0;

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
    /// The whole flight from take-off to landing.
    Mission(Mission),
    Pilot(Stick),
}

/// What a pilot does with the controls.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Stick {
    /// From -1 to 1. Positive raises the nose.
    pub pitch: f64,
    /// From -1 to 1. Positive rolls to the right.
    pub roll: f64,
    /// From -1 to 1. Positive turns the nose to the right.
    pub yaw: f64,
    /// Share of the available thrust.
    pub throttle: f64,
    pub configuration: Configuration,
    /// The stick asks for a rate and the control law holds the attitude reached. Otherwise it
    /// moves the surfaces directly.
    pub assisted: bool,
    /// The flight plan sets thrust, flaps, landing gear and brakes.
    pub copilot: bool,
}

/// Rudder per full pedal and per yaw rate while an assisted pilot rolls on the ground.
const GROUND_STEERING: [f64; 2] = [0.35, 1.5];
/// Elevator for the full stick, and the pitch attitude at which it fades out on the ground.
const GROUND_ELEVATOR: [f64; 2] = [0.18, 0.16];

/// Why a flight ended early.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Crash {
    /// Touched down faster than the landing gear can bear.
    HardLanding,
    /// Something other than the wheels touched the ground.
    BodyContact,
}

/// Recorded values at one moment.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sample {
    pub time: f64,
    pub state: State,
    pub controls: Controls,
    /// Lift over weight, as an accelerometer shows it.
    pub load_factor: f64,
}

/// Flies the nonlinear model with actuators, engines and a control law.
#[derive(Clone, Debug)]
pub struct FlightSim {
    pub plane: Airframe,
    pub mode: ControlMode,
    /// Progress of a flight between runways, whoever flies.
    mission: Option<Mission>,
    trim: Trim,
    state: State,
    /// Actual positions, behind the commands by the actuator and engine lags.
    controls: Controls,
    autopilot: Autopilot,
    plan: Vec<Leg>,
    /// Time at which the current leg ends.
    leg_end: f64,
    steps: u64,
    /// Pitch and bank that an assisted pilot has asked for.
    held: Option<[f64; 2]>,
    crash: Option<Crash>,
    /// Sink rate in m/s at the last touchdown.
    touchdown: Option<f64>,
    on_ground: bool,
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
            mission: None,
            autopilot: Autopilot::new(&plane, trim),
            state: trim.state,
            controls: trim.controls,
            trim,
            plane,
            plan: Vec::new(),
            leg_end: 0.0,
            steps: 0,
            held: None,
            crash: None,
            touchdown: None,
            on_ground: false,
        })
    }

    /// Starts at rest on the runway, ready to fly the plan by itself.
    ///
    /// Returns `None` if the aircraft cannot fly at the speeds that the plan needs.
    pub fn on_runway(spec: &AircraftSpec, plan: Plan) -> Option<Self> {
        let plane = Airframe::new(spec);
        plane.trim(plan.altitude, plan.mach)?;
        let shape = Mission::start_configuration();
        // Gains and the linear model belong to the first climb.
        let speed = 1.2 * Mission::rotation_speed(&plane);
        let mach = speed / atmosphere(100.0).sound_speed;
        let trim = plane.trim_with(100.0, mach, shape)?;
        let mut state = State([0.0; 12]);
        let start = plan.track.at(0.0);
        state.0[at::ALTITUDE] = plane.gear.standing_height();
        state.0[at::EAST] = start.position.x;
        state.0[at::NORTH] = start.position.y;
        state.0[at::PSI] = start.heading;
        let mission = Mission::new(plan);
        Some(Self {
            mode: ControlMode::Mission(mission),
            mission: Some(mission),
            autopilot: Autopilot::new(&plane, trim),
            state,
            controls: Controls {
                configuration: shape,
                ..Controls::default()
            },
            trim,
            plane,
            plan: Vec::new(),
            leg_end: 0.0,
            steps: 0,
            held: None,
            crash: None,
            touchdown: None,
            on_ground: true,
        })
    }

    /// The flight from runway to runway, if the plan or a pilot is flying one.
    pub const fn mission(&self) -> Option<&Mission> {
        match &self.mode {
            ControlMode::Mission(_) | ControlMode::Pilot(_) => self.mission.as_ref(),
            _ => None,
        }
    }

    pub fn phase(&self) -> Option<Phase> {
        self.mission().map(|m| m.phase)
    }

    /// Lets the flight plan fly on from the present state. Returns whether it can, which is not
    /// the case in the air beyond the threshold of the destination.
    pub fn engage(&mut self) -> bool {
        let Some(mut mission) = self.mission else {
            return false;
        };
        if matches!(self.mode, ControlMode::Mission(_)) {
            return true;
        }
        let passed = mission.advice(&self.plane, &self.state).to_go < 0.0;
        if passed && !self.on_ground {
            return false;
        }
        mission.resume(&self.state);
        self.autopilot.restart(&self.state);
        self.mode = ControlMode::Mission(mission);
        true
    }

    /// Whether a main wheel touches the ground.
    pub const fn on_ground(&self) -> bool {
        self.on_ground
    }

    /// Linear model about the condition for which the gains were last designed.
    pub fn present_model(&self) -> LinearModel {
        LinearModel::new(&self.plane, self.autopilot.trim())
    }

    pub const fn crash(&self) -> Option<Crash> {
        self.crash
    }

    /// Sink rate in m/s at the last touchdown.
    pub const fn touchdown(&self) -> Option<f64> {
        self.touchdown
    }

    /// Share of the available thrust that is set now.
    pub fn throttle(&self) -> f64 {
        self.controls.thrust / self.plane.max_thrust(self.state.altitude())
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
            load_factor: self.plane.load_factor(&self.state, &self.controls),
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

    /// Commands of a pilot. With assistance the inner loops of the autopilot hold the attitude.
    fn pilot(&mut self, stick: &Stick) -> Controls {
        let x = &self.state;
        let limit = |v: f64| v.clamp(-1.0, 1.0);
        let (pitch, roll, yaw) = (limit(stick.pitch), limit(stick.roll), limit(stick.yaw));
        let copilot = self.mission.filter(|_| stick.copilot);
        let power = copilot.map_or_else(
            || Power::Fixed(limit(stick.throttle)),
            |m| m.power(&self.plane, x),
        );
        let mut controls = if stick.assisted && self.on_ground {
            self.autopilot.restart(x);
            self.held = None;
            let guidance = Guidance {
                vertical: Vertical::Pitch(x.pitch()),
                bank: 0.0,
                power,
            };
            let mut controls = self.autopilot.fly(&self.plane, x, &guidance, STEP);
            // The tail must not strike the runway.
            let room = ((GROUND_ELEVATOR[1] - x.pitch()) / 0.05).clamp(0.0, 1.0);
            let pull = if pitch > 0.0 { pitch * room } else { pitch };
            controls.elevator =
                GROUND_ELEVATOR[0].mul_add(-pull, self.autopilot.neutral_elevator());
            let turn = limit(0.5_f64.mul_add(roll, yaw));
            controls.rudder = GROUND_STEERING[1].mul_add(x.rates()[2], -GROUND_STEERING[0] * turn);
            controls
        } else if stick.assisted {
            let [held_pitch, held_bank] = self.held.unwrap_or_else(|| [x.pitch(), x.roll()]);
            // The target stays near the attitude, or it would run away while the wing stalls.
            let held_pitch = (STICK_RATE[0] * pitch)
                .mul_add(STEP, held_pitch)
                .clamp(x.pitch() - 0.08, x.pitch() + 0.08)
                .clamp(-0.25, 0.35);
            let old_bank = held_bank;
            let held_bank = (STICK_RATE[1] * roll)
                .mul_add(STEP, held_bank)
                .clamp(-0.8, 0.8);
            let roll_rate = (held_bank - old_bank) / STEP;
            self.held = Some([held_pitch, held_bank]);
            let guidance = Guidance {
                vertical: Vertical::Pitch(held_pitch),
                bank: held_bank,
                power,
            };
            let mut controls = self.autopilot.fly(&self.plane, x, &guidance, STEP);
            controls.elevator += self.plane.elevator_for_rate(x, STICK_RATE[0] * pitch);
            // Without this the bank would trail the stick by about two seconds.
            let g = &self.autopilot.gains;
            let more = g
                .roll_rate
                .mul_add(roll_rate, self.plane.aileron_for_rate(x, roll_rate));
            controls.aileron += more;
            controls.rudder = g.coordination.mul_add(more, controls.rudder);
            controls
        } else {
            self.held = None;
            let guidance = Guidance {
                vertical: Vertical::Pitch(x.pitch()),
                bank: 0.0,
                power,
            };
            let thrust = self.autopilot.fly(&self.plane, x, &guidance, STEP).thrust;
            Controls {
                elevator: 0.12_f64.mul_add(-pitch, self.trim.controls.elevator),
                aileron: 0.2 * roll,
                thrust,
                ..Controls::default()
            }
        };
        if !(stick.assisted && self.on_ground) {
            controls.rudder = 0.15_f64.mul_add(-yaw, controls.rudder);
        }
        controls.configuration = stick.configuration;
        if let Some(mission) = copilot {
            let shape = mission.configuration(&self.plane, x);
            controls.configuration = Configuration {
                spoilers: shape.spoilers.max(stick.configuration.spoilers),
                brakes: shape.brakes.max(stick.configuration.brakes),
                ..shape
            };
        }
        controls
    }

    fn step(&mut self) {
        if self.crash.is_some() {
            return;
        }
        if !self.plan.is_empty() && self.time() >= self.leg_end {
            self.next_leg();
        }
        let shape = self.controls.configuration;
        if self.steps.is_multiple_of((RESCHEDULE / STEP) as u64)
            && !matches!(self.mode, ControlMode::Manual(_))
            && self.state.altitude() > LOW
        {
            self.autopilot.reschedule(&self.plane, &self.state, shape);
        }
        if !matches!(self.mode, ControlMode::Pilot(_)) {
            self.held = None;
        }
        let command = match self.mode {
            ControlMode::Autopilot(targets) => Controls {
                configuration: shape,
                ..self
                    .autopilot
                    .command(&self.plane, &self.state, &targets, STEP)
            },
            ControlMode::Mission(mut mission) => {
                let command = mission.command(
                    &self.plane,
                    &mut self.autopilot,
                    &self.state,
                    &self.controls,
                    STEP,
                );
                self.mode = ControlMode::Mission(mission);
                self.mission = Some(mission);
                command
            }
            ControlMode::Pilot(stick) => {
                if let Some(mission) = &mut self.mission {
                    mission.update_phase(&self.plane, &self.state, &self.controls);
                }
                self.pilot(&stick)
            }
            ControlMode::Manual(offset) => Controls {
                elevator: self.trim.controls.elevator + offset.elevator,
                aileron: offset.aileron,
                rudder: offset.rudder,
                thrust: self.trim.controls.thrust + offset.thrust,
                configuration: offset.configuration,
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
        let (shape, to) = (&mut c.configuration, &command.configuration);
        for ((now, to), travel) in [
            (&mut shape.flaps, to.flaps),
            (&mut shape.gear, to.gear),
            (&mut shape.spoilers, to.spoilers),
            (&mut shape.brakes, to.brakes),
        ]
        .into_iter()
        .zip(TRAVEL)
        {
            let most = STEP / travel;
            *now += (to.clamp(0.0, 1.0) - *now).clamp(-most, most);
        }
        let sink = -self.state.climb_rate();
        self.state = self.plane.step(&self.state, &self.controls, STEP);
        self.steps += 1;
        self.watch_ground(sink);
    }
}

impl FlightSim {
    /// Notes a touchdown and ends the flight if something breaks.
    fn watch_ground(&mut self, sink: f64) {
        let touches = self.plane.gear.touches(&self.state, &self.controls);
        if touches && !self.on_ground {
            // Small hops after the first contact do not count.
            if self.touchdown.is_none() || sink > 1.0 {
                self.touchdown = Some(sink);
            }
            if sink > BREAKING_SINK {
                self.crash = Some(Crash::HardLanding);
            }
        }
        self.on_ground = touches;
        if self.state.altitude() < 100.0 && self.plane.gear.clearance(&self.state) < 0.0 {
            self.crash = Some(Crash::BodyContact);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::aircraft::Catalog;
    use crate::flight::{Route, Track};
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
    fn mission_flies_from_runway_to_runway() {
        for spec in Catalog::load(None).aircraft {
            for (altitude, mach, extra) in [(8000.0, 0.7, 40_000.0), (3000.0, 0.5, 0.0)] {
                let plan = Plan {
                    altitude,
                    mach,
                    track: Track::straight(Plan::shortest(altitude) + extra),
                };
                let mut sim = FlightSim::on_runway(&spec, plan).unwrap();
                let mut phases = vec![Phase::TakeoffRoll];
                let (mut top, mut airborne) = (0.0_f64, None);
                while sim.phase() != Some(Phase::Stopped) && sim.time() < 5000.0 {
                    sim.advance(0.5);
                    let s = sim.sample();
                    let phase = sim.phase().unwrap();
                    if phases.last() != Some(&phase) {
                        println!(
                            "{} {phase:?} t {:.0} x {:.0} h {:.0} v {:.1} climb {:.1} pitch {:.1}",
                            spec.id,
                            s.time,
                            s.state.north(),
                            s.state.altitude(),
                            s.state.airspeed(),
                            s.state.climb_rate(),
                            s.state.pitch().to_degrees()
                        );
                        phases.push(phase);
                    }
                    if airborne.is_none() && s.state.altitude() > 20.0 {
                        airborne = Some(s.state.north());
                    }
                    top = top.max(s.state.altitude());
                    assert!(s.state.0.iter().all(|v| v.is_finite()));
                    assert_eq!(sim.crash(), None, "{} {phase:?} {s:?}", spec.id);
                    // The landing gear pushes hard for a moment at touchdown.
                    let most = if phase == Phase::Rollout { 3.0 } else { 1.8 };
                    assert!((0.4..most).contains(&s.load_factor), "{phase:?} {s:?}");
                }
                let end = sim.sample().state;
                let along = end.north() - plan.track.distance;
                let sink = sim.touchdown().unwrap();
                println!(
                    "touchdown {sink:.2} m/s, stop at {along:.0} m, {:.2} m",
                    end.east()
                );
                let whole = extra > 0.0;
                assert!(!whole || phases == Phase::ALL, "{phases:?}");
                assert!((altitude - 700.0..altitude + 60.0).contains(&top), "{top}");
                assert!(airborne.unwrap() < 2700.0, "{airborne:?}");
                assert!((0.0..2.5).contains(&sink), "{sink}");
                assert!((400.0..super::super::RUNWAY.0).contains(&along), "{along}");
                assert!(end.east().abs() < 5.0);
            }
        }
    }

    #[test]
    fn flights_between_airports_stay_on_their_track() {
        for spec in Catalog::load(None).aircraft {
            for route in Route::ALL {
                let plan = route.plan();
                let mut sim = FlightSim::on_runway(&spec, plan).unwrap();
                let (mut top, mut cruise, mut along) = (0.0_f64, 0.0, 0.0);
                while sim.phase() != Some(Phase::Stopped) && sim.time() < 9000.0 {
                    sim.advance(0.5);
                    let s = sim.sample();
                    let advice = sim.mission().unwrap().advice(&sim.plane, &s.state);
                    let where_ = (&spec.id, route.id, sim.phase(), s.time);
                    assert_eq!(sim.crash(), None, "{where_:?}");
                    assert!(advice.fix.offset.abs() < 400.0, "{where_:?} {advice:?}");
                    assert!(advice.fix.along >= along - 1.0, "{where_:?}");
                    along = advice.fix.along;
                    top = top.max(s.state.altitude());
                    if sim.phase() == Some(Phase::Cruise) {
                        cruise += 0.5;
                    }
                    if sim.phase() >= Some(Phase::Flare) {
                        assert!(advice.fix.offset.abs() < 8.0, "{where_:?} {advice:?}");
                    }
                }
                let stop = along - plan.track.distance;
                println!(
                    "{} {} {:.0} km, {:.0} min, cruise {:.0} min, top {top:.0} m, stop {stop:.0} m, {:.1} m/s",
                    spec.id,
                    route.id,
                    plan.track.distance / 1000.0,
                    sim.time() / 60.0,
                    cruise / 60.0,
                    sim.touchdown().unwrap()
                );
                assert_eq!(sim.phase(), Some(Phase::Stopped));
                assert!(
                    (400.0..route.runways()[1].length - 200.0).contains(&stop),
                    "{stop}"
                );
                assert!(
                    cruise > 60.0 && (top - route.altitude).abs() < 60.0,
                    "{top} {cruise}"
                );
            }
        }
    }

    /// A simple pilot, who looks only at the instruments and moves only the stick.
    #[test]
    fn a_pilot_can_fly_the_whole_way_by_hand() {
        for spec in Catalog::load(None).aircraft {
            let plan = Plan {
                altitude: 3000.0,
                mach: 0.5,
                track: Track::straight(Plan::shortest(3000.0)),
            };
            let mut sim = FlightSim::on_runway(&spec, plan).unwrap();
            while sim.phase() != Some(Phase::Stopped) && sim.time() < 3000.0 {
                let x = sim.sample().state;
                let mission = *sim.mission().unwrap();
                let advice = mission.advice(&sim.plane, &x);
                let height = x.altitude() - sim.plane.gear.standing_height();
                let climb = match mission.phase {
                    Phase::Flare => -0.5 - height / 5.0,
                    Phase::Descent | Phase::Approach => {
                        0.1_f64.mul_add(advice.altitude - x.altitude(), -0.0524 * x.airspeed())
                    }
                    _ => 0.08 * (advice.altitude - x.altitude()),
                };
                let path = (climb.clamp(-14.0, 9.0) - x.climb_rate()) / x.airspeed().max(60.0);
                let pitch = match mission.phase {
                    Phase::TakeoffRoll | Phase::Rollout => 0.0,
                    Phase::Rotation => 0.6,
                    _ => (8.0 * path).clamp(-0.7, 0.7),
                };
                sim.mode = ControlMode::Pilot(Stick {
                    pitch,
                    roll: (2.0 * (advice.bank - x.roll())).clamp(-1.0, 1.0),
                    assisted: true,
                    copilot: true,
                    ..Stick::default()
                });
                sim.advance(0.05);
                let place = (&spec.id, mission.phase, sim.time(), x);
                assert_eq!(sim.crash(), None, "{place:?}");
            }
            println!("{} touchdown {:?}", spec.id, sim.touchdown());
            assert_eq!(sim.phase(), Some(Phase::Stopped), "{}", spec.id);
        }
    }

    #[test]
    fn autopilot_takes_over_in_flight_and_hands_back() {
        let spec = &Catalog::load(None).aircraft[0];
        let mut sim = FlightSim::on_runway(spec, Route::ALL[1].plan()).unwrap();
        while sim.phase() != Some(Phase::Climb) || sim.sample().state.altitude() < 2000.0 {
            sim.advance(1.0);
        }
        let stick = Stick {
            roll: 0.5,
            throttle: 0.7,
            assisted: true,
            ..Stick::default()
        };
        sim.mode = ControlMode::Pilot(stick);
        sim.advance(3.0);
        sim.mode = ControlMode::Pilot(Stick { roll: 0.0, ..stick });
        sim.advance(30.0);
        let advice = |sim: &FlightSim| {
            let x = sim.sample().state;
            sim.mission().unwrap().advice(&sim.plane, &x)
        };
        assert!(advice(&sim).fix.offset.abs() > 500.0);
        assert!(sim.engage());
        sim.advance(400.0);
        assert!(advice(&sim).fix.offset.abs() < 100.0);
        assert_eq!(sim.crash(), None);
    }

    #[test]
    fn assisted_pilot_holds_the_attitude_reached() {
        for spec in Catalog::load(None).aircraft {
            let mut sim = FlightSim::new(&spec, 9000.0, 0.75).unwrap();
            let level = Stick {
                throttle: sim.throttle(),
                assisted: true,
                ..Stick::default()
            };
            sim.mode = ControlMode::Pilot(Stick { roll: 1.0, ..level });
            sim.advance(1.5);
            sim.mode = ControlMode::Pilot(level);
            sim.advance(8.0);
            let bank = sim.sample().state.roll();
            assert!((0.3..0.5).contains(&bank), "{} {bank}", spec.id);
            let before = sim.sample().state.pitch();
            sim.mode = ControlMode::Pilot(Stick {
                pitch: 1.0,
                ..level
            });
            sim.advance(1.0);
            let pulled = sim.sample();
            println!(
                "{} {} {}",
                spec.id,
                pulled.state.pitch() - before,
                pulled.load_factor
            );
            assert!(pulled.state.pitch() > before + 0.02, "{}", spec.id);
            assert!((1.4..2.5).contains(&pulled.load_factor));
            sim.advance(3.0);
            assert!(sim.sample().load_factor < 2.5, "{}", spec.id);
            sim.advance(60.0);
            assert!(sim.sample().state.0.iter().all(|v| v.is_finite()));
        }
    }

    #[test]
    fn flying_into_the_ground_ends_the_flight() {
        let spec = &Catalog::load(None).aircraft[0];
        let mut sim = FlightSim::new(spec, 500.0, 0.4).unwrap();
        sim.mode = ControlMode::Pilot(Stick {
            pitch: -1.0,
            assisted: true,
            ..Stick::default()
        });
        sim.advance(60.0);
        assert_eq!(sim.crash(), Some(Crash::BodyContact));
        let time = sim.time();
        sim.advance(5.0);
        assert!((sim.time() - time).abs() < 1e-9);
    }

    #[test]
    fn unreachable_altitude_is_refused() {
        assert!(FlightSim::new(&Catalog::load(None).aircraft[0], 15_000.0, 0.3).is_none());
    }
}
