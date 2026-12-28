//! A whole flight under automatic control, from one runway to another.

use super::{
    Airframe, Autopilot, Configuration, Controls, Fix, Guidance, Power, State, Track, Vertical,
    atmosphere,
};
use glam::DVec2;
use std::f64::consts::{PI, TAU};

/// Length and width in m of the runways of a flight straight to the north.
pub const RUNWAY: (f64, f64) = (3000.0, 45.0);
/// Touchdown aim point behind the threshold.
const AIM: f64 = 300.0;
/// Slope of the last part of the approach, 3 degrees.
const GLIDE: f64 = 0.0524;
/// Slope of the descent from cruise.
const DESCENT: f64 = 0.038;
/// Height and length of the level part in which the aircraft slows down.
const LEVEL: (f64, f64) = (900.0, 11_000.0);
const TAKEOFF_FLAPS: f64 = 0.4;
/// Pitch attitude and rate of the rotation, in radians.
const ROTATION: (f64, f64) = (8.5_f64.to_radians(), 3.0_f64.to_radians());
/// The flare lets the sink rate fall with the height, by this time constant, to a small rest.
const FLARE_TIME: f64 = 5.0;
const FLARE_REST: f64 = 0.5;
const MAX_CLIMB: f64 = 11.0;
const MAX_SINK: f64 = 14.0;

/// Where to fly.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Plan {
    /// Cruise altitude in m.
    pub altitude: f64,
    pub mach: f64,
    /// Ground track from the start to the threshold of the destination.
    pub track: Track,
}

/// What the flight plan asks for at one moment.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Advice {
    pub fix: Fix,
    /// Distance along the track to the threshold of the destination in m.
    pub to_go: f64,
    /// Airspeed in m/s.
    pub speed: f64,
    /// Altitude of the centre of gravity in m.
    pub altitude: f64,
    /// Bank angle that leads back to the track, in radians.
    pub bank: f64,
}

impl Plan {
    /// Shortest distance in m that leaves room to reach an altitude and to descend from it.
    pub fn shortest(altitude: f64) -> f64 {
        25.0_f64.mul_add(altitude, descent_length(altitude)) + 10_000.0
    }
}

/// Distance from the aim point at which the descent from `altitude` starts.
fn descent_length(altitude: f64) -> f64 {
    LEVEL.0 / GLIDE + LEVEL.1 + (altitude - LEVEL.0).max(0.0) / DESCENT
}

/// Height of the descent path and its slope at `distance` from the aim point.
fn descent_path(distance: f64) -> (f64, f64) {
    let level = LEVEL.0 / GLIDE;
    if distance < level {
        (GLIDE * distance, GLIDE)
    } else if distance < level + LEVEL.1 {
        (LEVEL.0, 0.0)
    } else {
        let beyond = distance - level - LEVEL.1;
        (DESCENT.mul_add(beyond, LEVEL.0), DESCENT)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Phase {
    TakeoffRoll,
    Rotation,
    Climb,
    Cruise,
    Descent,
    Approach,
    Flare,
    Rollout,
    Stopped,
}

impl Phase {
    pub const ALL: [Self; 9] = [
        Self::TakeoffRoll,
        Self::Rotation,
        Self::Climb,
        Self::Cruise,
        Self::Descent,
        Self::Approach,
        Self::Flare,
        Self::Rollout,
        Self::Stopped,
    ];
}

/// Progress of a flight.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mission {
    pub plan: Plan,
    pub phase: Phase,
    /// Commanded pitch attitude while rotating and after touchdown.
    pitch: f64,
}

impl Mission {
    pub const fn new(plan: Plan) -> Self {
        Self {
            plan,
            phase: Phase::TakeoffRoll,
            pitch: 0.0,
        }
    }

    /// Shape of the aircraft standing at the start of the runway.
    pub const fn start_configuration() -> Configuration {
        Configuration {
            flaps: TAKEOFF_FLAPS,
            gear: 1.0,
            spoilers: 0.0,
            brakes: 0.0,
        }
    }

    /// Speed at which the nose is lifted, in m/s at sea level.
    pub fn rotation_speed(plane: &Airframe) -> f64 {
        1.08 * plane.stall_speed(TAKEOFF_FLAPS)
    }

    fn fix(self, x: &State) -> Fix {
        self.plan.track.fix(DVec2::new(x.east(), x.north()))
    }

    /// Distance to the aim point on the destination runway.
    fn to_go(self, x: &State) -> f64 {
        self.plan.track.distance + AIM - self.fix(x).along
    }

    /// Bank that keeps the aircraft on the track or leads it back.
    fn bank(x: &State, fix: &Fix) -> f64 {
        // The correction makes the return well damped at any speed.
        let back = (-0.04 * fix.offset / x.airspeed().max(70.0)).clamp(-0.7, 0.7);
        Autopilot::bank_along(x, fix.course + back, fix.curvature)
    }

    /// What a pilot should aim for.
    pub fn advice(&self, plane: &Airframe, x: &State) -> Advice {
        let fix = self.fix(x);
        let to_go = self.plan.track.distance - fix.along;
        let standing = plane.gear.standing_height();
        let path = descent_path((to_go + AIM).max(0.0)).0 + standing;
        let altitude = match self.phase {
            Phase::TakeoffRoll | Phase::Rollout | Phase::Stopped => standing,
            _ => self.plan.altitude.min(path),
        };
        Advice {
            fix,
            to_go,
            speed: self.speed(plane, x),
            altitude,
            bank: Self::bank(x, &fix),
        }
    }

    /// Planned altitude of the centre of gravity at a distance along the track, without the climb.
    pub fn path_height(&self, along: f64) -> f64 {
        let to_go = (self.plan.track.distance + AIM - along).max(0.0);
        self.plan.altitude.min(descent_path(to_go).0)
    }

    /// Goes on from the present attitude.
    pub(super) fn resume(&mut self, x: &State) {
        self.pitch = x.pitch();
    }

    pub(super) fn power(&self, plane: &Airframe, x: &State) -> Power {
        let height = x.altitude() - plane.gear.standing_height();
        match self.phase {
            Phase::TakeoffRoll | Phase::Rotation => Power::Fixed(1.0),
            Phase::Flare if height < 6.0 => Power::Fixed(0.03),
            Phase::Rollout | Phase::Stopped => Power::Fixed(0.0),
            _ => Power::Speed(self.speed(plane, x)),
        }
    }

    pub(super) fn update_phase(&mut self, plane: &Airframe, x: &State, now: &Controls) {
        let height = x.altitude() - plane.gear.standing_height();
        let to_go = self.to_go(x);
        let sinking =
            descent_path(to_go).0 < x.altitude() && to_go < 1.1 * self.plan.track.distance;
        let next = match self.phase {
            Phase::TakeoffRoll => x.airspeed() >= Self::rotation_speed(plane),
            Phase::Rotation => height > 12.0,
            // A short flight starts down before it reaches its altitude.
            Phase::Climb if height > 500.0 && sinking => {
                self.phase = Phase::Descent;
                false
            }
            Phase::Climb => self.plan.altitude - x.altitude() < 20.0,
            Phase::Cruise => sinking,
            Phase::Descent => to_go < LEVEL.0 / GLIDE + LEVEL.1,
            Phase::Approach => height < FLARE_TIME * GLIDE.mul_add(x.airspeed(), -FLARE_REST),
            Phase::Flare => plane.gear.touches(x, now),
            Phase::Rollout => x.airspeed() < 0.6,
            Phase::Stopped => false,
        };
        if self.phase == Phase::Rollout && height > 30.0 {
            // The pilot goes around.
            self.phase = Phase::Climb;
            return;
        }
        if next {
            self.phase = Phase::ALL[self.phase as usize + 1];
            self.pitch = x.pitch();
        }
    }

    /// Airspeed in m/s for the present part of the flight.
    fn speed(&self, plane: &Airframe, x: &State) -> f64 {
        let air = atmosphere(x.altitude());
        // Speeds on the airspeed indicator, which shows the dynamic pressure.
        let (indicated, limit) = match self.phase {
            Phase::TakeoffRoll | Phase::Rotation => (plane.stall_speed(TAKEOFF_FLAPS) * 1.3, 1.0),
            Phase::Cruise => (175.0, self.plan.mach),
            Phase::Climb | Phase::Descent => {
                let t = ((x.altitude() - 3000.0) / 800.0).clamp(0.0, 1.0);
                let fast = 24.0_f64.mul_add(t, 126.0);
                // Accelerate gently while the flaps are still out.
                let low = plane.stall_speed(0.0) * 1.35;
                let t = ((x.altitude() - 300.0) / 500.0).clamp(0.0, 1.0);
                let climbing = self.phase == Phase::Climb;
                let slow = if climbing { t } else { 1.0 };
                (slow.mul_add(fast - low, low), self.plan.mach)
            }
            _ => {
                let flaps = self.flaps(plane, x);
                (1.3 * plane.stall_speed(flaps), 1.0)
            }
        };
        (indicated / (air.density / 1.225).sqrt()).min(limit * air.sound_speed)
    }

    fn flaps(&self, plane: &Airframe, x: &State) -> f64 {
        let indicated = x.airspeed() * (atmosphere(x.altitude()).density / 1.225).sqrt();
        match self.phase {
            Phase::TakeoffRoll | Phase::Rotation => TAKEOFF_FLAPS,
            Phase::Climb if indicated < 1.25 * plane.stall_speed(0.0) => TAKEOFF_FLAPS,
            Phase::Climb | Phase::Cruise | Phase::Descent => 0.0,
            Phase::Approach if self.to_go(x) > LEVEL.0 / GLIDE => {
                if indicated < 1.6 * plane.stall_speed(0.0) {
                    TAKEOFF_FLAPS
                } else {
                    0.0
                }
            }
            _ => 1.0,
        }
    }

    pub(super) fn configuration(&self, plane: &Airframe, x: &State) -> Configuration {
        let landed = self.phase >= Phase::Rollout;
        let gear = match self.phase {
            Phase::TakeoffRoll | Phase::Rotation => 1.0,
            Phase::Climb | Phase::Cruise | Phase::Descent => 0.0,
            Phase::Approach => f64::from(u8::from(self.to_go(x) < LEVEL.0 / GLIDE + 1500.0)),
            Phase::Flare | Phase::Rollout | Phase::Stopped => 1.0,
        };
        let nose_down = landed && x.pitch() < 0.02;
        Configuration {
            flaps: self.flaps(plane, x),
            gear,
            spoilers: f64::from(u8::from(landed)),
            brakes: f64::from(u8::from(nose_down)),
        }
    }

    /// Commands for the present moment. Moves on to the next phase when it is due.
    pub(super) fn command(
        &mut self,
        plane: &Airframe,
        autopilot: &mut Autopilot,
        x: &State,
        now: &Controls,
        dt: f64,
    ) -> Controls {
        self.update_phase(plane, x, now);
        let fix = self.fix(x);
        let mut guidance = Guidance {
            vertical: Vertical::Pitch(self.pitch),
            bank: Self::bank(x, &fix),
            power: self.power(plane, x),
        };
        let configuration = self.configuration(plane, x);
        match self.phase {
            Phase::TakeoffRoll => {
                autopilot.restart(x);
            }
            Phase::Rotation => {
                self.pitch = ROTATION.1.mul_add(dt, self.pitch).min(ROTATION.0);
                guidance.vertical = Vertical::Pitch(self.pitch);
                guidance.bank = 0.0;
            }
            Phase::Climb | Phase::Cruise => {
                let wanted = 0.08 * (self.plan.altitude - x.altitude());
                // Give way to the speed when the engines cannot provide both.
                let slow = self.speed(plane, x) - x.airspeed();
                let most = MAX_CLIMB * 0.05_f64.mul_add(-slow, 1.1).clamp(0.3, 1.0);
                guidance.vertical = Vertical::Climb(wanted.clamp(-MAX_CLIMB, most));
            }
            Phase::Descent | Phase::Approach => {
                let (height, slope) = descent_path(self.to_go(x));
                let error = height + plane.gear.standing_height() - x.altitude();
                let climb = 0.12_f64.mul_add(error, -slope * x.airspeed());
                guidance.vertical = Vertical::Climb(climb.clamp(-MAX_SINK, 3.0));
            }
            Phase::Flare => {
                let height = (x.altitude() - plane.gear.standing_height()).max(0.0);
                let wanted = -FLARE_REST - height / FLARE_TIME;
                // Ask for more than wanted, because the flare is over before the path settles.
                let climb = 2.0_f64.mul_add(wanted - x.climb_rate(), wanted);
                guidance.vertical = Vertical::Climb(climb);
                guidance.bank *= 0.5;
            }
            Phase::Rollout | Phase::Stopped => {
                self.pitch = (-0.5 * ROTATION.1).mul_add(dt, self.pitch).max(0.0);
                guidance.vertical = Vertical::Pitch(self.pitch);
                guidance.bank = 0.0;
            }
        }
        let mut controls = autopilot.fly(plane, x, &guidance, dt);
        controls.configuration = configuration;
        let rolling = matches!(
            self.phase,
            Phase::TakeoffRoll | Phase::Rollout | Phase::Stopped
        );
        if rolling {
            // Steer along the centre line with the rudder and the nose wheel.
            let wanted = fix.course + (-0.01 * fix.offset).clamp(-0.1, 0.1);
            let error = (x.heading() - wanted + PI).rem_euclid(TAU) - PI;
            controls.rudder = 2.0_f64.mul_add(error, 1.5 * x.rates()[2]).clamp(-0.4, 0.4);
        }
        if self.phase == Phase::TakeoffRoll
            || (self.phase >= Phase::Rollout && configuration.brakes > 0.0)
        {
            controls.elevator = autopilot.neutral_elevator();
        }
        controls
    }
}
