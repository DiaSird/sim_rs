//! A flight simulator: from airport to airport by hand or by autopilot, while the air flow and the
//! stress answer.

mod controller;
mod input;
mod live;
mod panels;
mod picture;

use crate::app::layers::stress_range;
use crate::flight::analysis::Theory;
use crate::flight_view::scenes::Plane;
use crate::i18n::Translator;
use crate::render::viewport::Viewport;
use crate::world::World;
use controller::Controller;
use eframe::egui;
use eframe::egui_wgpu::RenderState;
use input::{Action, Input};
use live::Live;
use sim_core::aircraft::AircraftSpec;
use sim_core::flight::{Configuration, ControlMode, FlightSim, Phase, Route, Stick};
use sim_core::sim::{Quantity, SliceRequest};
use std::collections::VecDeque;

/// Number of points in the charts, and real seconds between them.
const POINTS: usize = 600;
const RECORD: f64 = 0.1;
/// Close to the ground the flight slows down to these time scales: by hand and by autopilot.
const NEAR_GROUND: (f64, [f64; 2]) = (900.0, [1.0, 2.0]);
/// Longest flight in s that is skipped at once.
const LONGEST: f64 = 9000.0;

/// Which flight to make.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Flight {
    /// Index into the routes between airports.
    Route(usize),
    /// Starts in level flight and goes anywhere.
    Free,
}

/// What the charts show.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Tab {
    Air,
    Control,
}

/// What the colors of the aircraft show.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Shown {
    Paint,
    Pressure,
    Speed,
    Temperature,
    Stress,
}

impl Shown {
    const ALL: [(Self, &'static str); 5] = [
        (Self::Paint, "mode.paint"),
        (Self::Pressure, "mode.pressure"),
        (Self::Speed, "mode.speed"),
        (Self::Temperature, "mode.temperature"),
        (Self::Stress, "mode.stress"),
    ];

    const fn quantity(self) -> Quantity {
        match self {
            Self::Paint | Self::Pressure | Self::Stress => Quantity::Pressure,
            Self::Speed => Quantity::Speed,
            Self::Temperature => Quantity::Temperature,
        }
    }
}

/// Choices for the picture.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Look {
    pub shown: Shown,
    /// Color the change from the reference instead of the value.
    pub change: bool,
    /// Normal of the slice through the flow, if one is shown.
    pub slice: Option<usize>,
    /// Lines of the grid or of the elements.
    pub mesh: bool,
}

impl Look {
    fn request(&self, length: f32) -> SliceRequest {
        let axis = self.slice.unwrap_or(1);
        SliceRequest {
            axis,
            position: if axis == 0 { 0.47 * length } else { 0.0 },
            quantity: self.shown.quantity(),
        }
    }
}

/// Values of the charts at one moment.
#[derive(Clone, Copy, Debug)]
struct Point {
    time: f64,
    load: f64,
    /// Load factor from the pressure of the computed flow.
    flow_load: f64,
    alpha: f64,
    beta: f64,
    lift: f64,
    flow_lift: f64,
    stress: f64,
    altitude: f64,
    speed: f64,
    /// Altitude and speed of the flight plan.
    plan: [f64; 2],
    pitch: f64,
    roll: f64,
    /// Elevator, aileron and rudder in degrees.
    surfaces: [f64; 3],
    /// Share of the available thrust in percent.
    thrust: f64,
}

pub struct PilotPage {
    /// Missing in tests, which run without a window.
    view: Option<Viewport>,
    plane: Option<Plane>,
    aircraft: String,
    sim: Option<FlightSim>,
    live: Option<Live>,
    pub look: Look,
    flight: Flight,
    /// The flight that the world was built for.
    world_of: Option<Flight>,
    world: World,
    pub tab: Tab,
    input: Input,
    controller: Controller,
    controller_name: Option<String>,
    autopilot: bool,
    copilot: bool,
    time_scale: f64,
    slow: bool,
    /// Distance behind the threshold and to the right of the centre line at touchdown, in m.
    landing: Option<[f64; 2]>,
    linear: Option<(f64, Theory)>,
    throttle: f64,
    assisted: bool,
    shape: Configuration,
    altitude: f64,
    mach: f64,
    running: bool,
    pending: f64,
    points: VecDeque<Point>,
    /// Real time since the last point.
    since_point: f64,
    /// Upper end of the stress colors in MPa. It stays fixed during a flight, so that the same
    /// color always means the same stress.
    stress_top: Option<f32>,
    /// Time at which the flow and the stress of level flight were first known.
    settled: Option<f64>,
}

impl PilotPage {
    pub fn new(gpu: Option<RenderState>) -> Self {
        Self {
            controller: gpu
                .as_ref()
                .map_or_else(Controller::default, |_| Controller::new()),
            view: gpu.map(Viewport::new),
            plane: None,
            aircraft: String::new(),
            sim: None,
            live: None,
            look: Look {
                shown: Shown::Pressure,
                change: false,
                slice: None,
                mesh: false,
            },
            flight: Flight::Route(0),
            world_of: None,
            world: World::default(),
            tab: Tab::Air,
            controller_name: None,
            autopilot: false,
            copilot: true,
            time_scale: 1.0,
            slow: true,
            landing: None,
            linear: None,
            input: Input::default(),
            throttle: 0.0,
            assisted: true,
            shape: Configuration::default(),
            altitude: 9000.0,
            mach: 0.75,
            running: true,
            pending: 0.0,
            points: VecDeque::new(),
            since_point: 0.0,
            stress_top: None,
            settled: None,
        }
    }

    fn restart(&mut self, ctx: &egui::Context, spec: &AircraftSpec) {
        self.prepare(spec);
        self.start_live(ctx, spec);
    }

    fn start_live(&mut self, ctx: &egui::Context, spec: &AircraftSpec) {
        if let Some(sim) = &self.sim {
            let repaint = ctx.clone();
            let live = self
                .live
                .get_or_insert_with(|| Live::new(spec, move || repaint.request_repaint()));
            let slice = self.look.request(spec.fuselage.length.value as f32);
            live.restart(spec, &sim.sample(), slice);
        }
    }

    /// Puts the aircraft at the start of the flight.
    fn prepare(&mut self, spec: &AircraftSpec) {
        if self.plane.as_ref().is_none_or(|p| p.id != spec.id) {
            self.plane = Some(Plane::new(spec));
        }
        self.aircraft.clone_from(&spec.id);
        let route = match self.flight {
            Flight::Route(i) => Route::ALL.get(i),
            Flight::Free => None,
        };
        if self.world_of != Some(self.flight) {
            self.world = route.map_or_else(World::default, World::japan);
            self.world_of = Some(self.flight);
        }
        self.sim = route.map_or_else(
            || FlightSim::new(spec, self.altitude, self.mach),
            |r| FlightSim::on_runway(spec, r.plan()),
        );
        self.shape = Configuration::default();
        self.throttle = 0.0;
        self.sync();
        self.input = Input::default();
        self.points.clear();
        self.pending = 0.0;
        self.stress_top = None;
        self.settled = None;
        self.landing = None;
        self.linear = None;
        // On the runway the aircraft waits for the pilot.
        self.running = route.is_none();
    }

    /// Takes over what the automatic systems have set, so that nothing jumps when they let go.
    fn sync(&mut self) {
        if let Some(sim) = &self.sim {
            self.throttle = sim.throttle();
            let shape = sim.sample().controls.configuration;
            self.shape.flaps = shape.flaps;
            self.shape.gear = shape.gear.round();
        }
    }

    /// Whether thrust, flaps and landing gear are set by the flight plan.
    fn automatic(&self) -> bool {
        let planned = self.sim.as_ref().is_some_and(|s| s.mission().is_some());
        planned && (self.autopilot || self.copilot)
    }

    /// Starts a flight and lets the autopilot fly some seconds into a phase, for pictures.
    pub fn open(
        &mut self,
        ctx: &egui::Context,
        spec: &AircraftSpec,
        flight: Flight,
        to: Option<(Phase, f64)>,
    ) {
        self.flight = flight;
        self.prepare(spec);
        if let (Some(sim), Some((phase, seconds))) = (&mut self.sim, to) {
            while sim.phase().is_some_and(|p| p < phase) && sim.time() < LONGEST {
                sim.advance(1.0);
            }
            sim.advance(seconds);
            self.autopilot = true;
            self.sync();
        }
        self.start_live(ctx, spec);
        self.running = flight == Flight::Free || to.is_some();
    }

    /// The autopilot flies to the next phase at once.
    fn skip(&mut self) {
        let Some(sim) = &mut self.sim else { return };
        if !sim.engage() {
            return;
        }
        let (phase, end) = (sim.phase(), sim.time() + LONGEST);
        while sim.phase() == phase && sim.time() < end && sim.crash().is_none() {
            sim.advance(0.5);
        }
        self.sync();
        self.points.clear();
        if let Some(live) = &mut self.live {
            live.disturb();
        }
    }

    /// Whether the flow and the stress belong to the present flight.
    pub fn settled(&self) -> bool {
        self.live.as_ref().is_some_and(Live::settled)
    }

    /// Stops the computations while another page is shown.
    pub fn pause(&self) {
        if let Some(live) = &self.live {
            live.run(false);
        }
    }

    pub fn resume(&self) {
        if let Some(live) = &self.live {
            live.run(true);
        }
    }

    /// Holds the stick at a fixed place, for pictures.
    pub fn hold(&mut self, stick: Option<[f64; 3]>) {
        self.input.fixed = stick;
    }

    /// Seconds flown since the flow and the stress of level flight were known.
    pub fn computed(&self) -> Option<f64> {
        Some(self.sim.as_ref()?.sample().time - self.settled?)
    }

    fn act(&mut self, action: Action) {
        let flaps = |now: f64, by: f64| ((5.0 * now).round() / 5.0 + by).clamp(0.0, 1.0);
        match action {
            Action::Autopilot => self.autopilot = !self.autopilot,
            Action::Copilot => self.copilot = !self.copilot,
            Action::Gear => self.shape.gear = 1.0 - self.shape.gear.round(),
            Action::FlapsUp => self.shape.flaps = flaps(self.shape.flaps, -0.2),
            Action::FlapsDown => self.shape.flaps = flaps(self.shape.flaps, 0.2),
            Action::Pause => self.running = !self.running,
        }
    }

    /// Flight seconds per real second.
    fn pace(&self, sim: &FlightSim) -> f64 {
        let low = sim.mission().is_some_and(|m| m.phase != Phase::Stopped)
            && sim.sample().state.altitude() < NEAR_GROUND.0;
        if low && self.slow {
            let most = NEAR_GROUND.1[usize::from(self.autopilot)];
            self.time_scale.min(most)
        } else {
            self.time_scale
        }
    }

    fn advance(&mut self, elapsed: f64) {
        self.input.advance(elapsed);
        for action in std::mem::take(&mut self.input.actions) {
            self.act(action);
        }
        self.throttle = (0.4 * self.input.throttle)
            .mul_add(elapsed, self.throttle)
            .clamp(0.0, 1.0);
        self.since_point += elapsed;
        let Some(sim) = self.sim.as_mut().filter(|_| self.running) else {
            return;
        };
        self.shape.spoilers = self.input.brakes;
        self.shape.brakes = self.input.brakes;
        if self.autopilot {
            self.autopilot = sim.engage();
        }
        if !self.autopilot {
            let [pitch, roll, yaw] = self.input.stick;
            sim.mode = ControlMode::Pilot(Stick {
                pitch,
                roll,
                yaw,
                throttle: self.throttle,
                configuration: self.shape,
                assisted: self.assisted,
                copilot: self.copilot,
            });
        }
        let pace = self.sim.as_ref().map_or(1.0, |s| self.pace(s));
        self.pending = elapsed.min(0.1).mul_add(pace, self.pending);
        let whole = (self.pending * 100.0).floor() / 100.0;
        self.pending -= whole;
        if let Some(sim) = &mut self.sim {
            sim.advance(whole);
            if self.landing.is_none()
                && sim.touchdown().is_some()
                && let Some(mission) = sim.mission()
            {
                let advice = mission.advice(&sim.plane, &sim.sample().state);
                self.landing = Some([-advice.to_go, advice.fix.offset]);
            }
        }
        if self.automatic() {
            self.sync();
        }
    }

    /// Adds the present values to the charts.
    fn record(&mut self) {
        let Some(sim) = &self.sim else { return };
        let new = self.points.back().is_none_or(|p| sim.time() > p.time);
        if self.since_point < RECORD || !new {
            return;
        }
        self.since_point = 0.0;
        let mut point = panels::point(sim);
        if let Some(live) = &self.live {
            if let Some(f) = live.stress() {
                point.flow_load = f64::from(f.load_factor);
                point.stress = f64::from(f.stress.iter().copied().fold(0.0, f32::max));
            }
            if let Some(f) = live.flow().filter(|_| point.lift.is_finite()) {
                point.flow_lift = f64::from(f.forces.cl);
            }
        }
        self.points.push_back(point);
        while self.points.len() > POINTS {
            self.points.pop_front();
        }
    }

    pub fn show(&mut self, ui: &mut egui::Ui, tr: &Translator, spec: &AircraftSpec) {
        if self.aircraft != spec.id {
            self.restart(ui.ctx(), spec);
        }
        let pad = self.controller.poll();
        self.input.read(ui.ctx(), pad.as_ref());
        self.controller_name = pad.map(|p| p.name);
        self.advance(f64::from(ui.input(|i| i.stable_dt)).min(0.1));
        if let (Some(live), Some(sim)) = (&mut self.live, &self.sim) {
            let now = sim.sample();
            let level = sim.mission().is_none_or(|m| m.phase == Phase::Cruise);
            live.follow(&now, level);
            if self.settled.is_none() && live.reference.is_some() {
                self.settled = Some(now.time);
            }
            if let Some(f) = live
                .stress()
                .filter(|_| self.stress_top.is_none() && live.reference.is_some())
            {
                // Room for a load factor of two.
                self.stress_top = Some(2.0 * stress_range(&f.stress).1);
            }
        }
        self.record();
        ui.ctx().request_repaint();
        egui::Panel::left("pilot controls")
            .default_size(270.0)
            .show(ui, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| self.controls(ui, tr, spec));
            });
        egui::Panel::right("pilot answers")
            .default_size(320.0)
            .show(ui, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| self.answers(ui, tr));
            });
        egui::CentralPanel::default().show(ui, |ui| {
            let height = ui.available_height();
            self.picture(ui, tr, spec, height);
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::aircraft::Catalog;

    #[test]
    fn stick_moves_the_aircraft_and_charts_stay_short() {
        let spec = &Catalog::load(None).aircraft[0];
        let mut page = PilotPage::new(None);
        page.flight = Flight::Free;
        page.prepare(spec);
        page.hold(Some([0.0, 1.0, 0.0]));
        for _ in 0..60 {
            page.advance(1.0 / 60.0);
            page.record();
        }
        assert!(page.sim.as_ref().unwrap().sample().state.roll() > 0.1);
        page.hold(None);
        for _ in 0..1200 {
            page.advance(0.1);
            page.record();
        }
        assert!(page.points.len() <= POINTS && page.points.len() > 500);
        assert!(page.points.iter().all(|p| p.load.is_finite()));
    }

    #[test]
    fn flight_by_autopilot_can_be_taken_over_and_skipped() {
        let spec = &Catalog::load(None).aircraft[0];
        let mut page = PilotPage::new(None);
        page.flight = Flight::Route(1);
        page.prepare(spec);
        assert!(!page.running && page.automatic());
        page.act(Action::Pause);
        page.act(Action::Autopilot);
        let phase = |page: &PilotPage| page.sim.as_ref().unwrap().phase().unwrap();
        for _ in 0..600 {
            page.advance(0.1);
        }
        assert_eq!(phase(&page), Phase::Climb);
        page.act(Action::Autopilot);
        page.advance(0.1);
        let mode = &page.sim.as_ref().unwrap().mode;
        assert!(matches!(mode, ControlMode::Pilot(_)) && !page.autopilot);
        let set = page.sim.as_ref().unwrap().throttle();
        assert!(set > 0.1 && (page.throttle - set).abs() < 1e-9, "{set}");
        for _ in 0..6 {
            page.skip();
        }
        assert_eq!(phase(&page), Phase::Stopped);
        page.advance(0.1);
        assert!(page.landing.is_some() && page.sim.as_ref().unwrap().crash().is_none());
    }

    #[test]
    fn live_flow_and_stress_follow_the_flight() {
        let spec = &Catalog::load(None).aircraft[0];
        let mut page = PilotPage::new(None);
        page.flight = Flight::Free;
        page.restart(&egui::Context::default(), spec);
        let start = std::time::Instant::now();
        while page.live.as_ref().unwrap().stress().is_none() {
            let now = page.sim.as_ref().unwrap().sample();
            page.live.as_mut().unwrap().follow(&now, true);
            assert!(start.elapsed().as_secs() < 170, "no stress");
            std::thread::sleep(std::time::Duration::from_millis(20));
        }
        let field = page.live.as_ref().unwrap().stress().unwrap();
        assert!(field.stress.iter().all(|s| s.is_finite()));
        page.pause();
    }
}
