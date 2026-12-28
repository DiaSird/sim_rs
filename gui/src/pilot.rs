//! Fly the aircraft by hand and watch how the air flow and the stress answer.

mod input;
mod live;
mod picture;

use crate::app::layers::stress_range;
use crate::flight::crash_key;
use crate::flight_view::scenes::Plane;
use crate::i18n::Translator;
use crate::plot::{Line, chart, horizon};
use crate::render::viewport::Viewport;
use eframe::egui::{self, RichText, Slider};
use eframe::egui_wgpu::RenderState;
use input::Input;
use live::Live;
use sim_core::aircraft::AircraftSpec;
use sim_core::flight::{Configuration, ControlMode, FlightSim, GRAVITY, Sample, Stick, atmosphere};
use sim_core::sim::{Quantity, SliceRequest};
use std::collections::VecDeque;

/// Seconds shown in the charts, and between their points.
const WINDOW: f64 = 60.0;
const RECORD: f64 = 0.1;

/// What the colors of the aircraft show.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Shown {
    Pressure,
    Speed,
    Temperature,
    Stress,
}

impl Shown {
    const ALL: [(Self, &'static str); 4] = [
        (Self::Pressure, "mode.pressure"),
        (Self::Speed, "mode.speed"),
        (Self::Temperature, "mode.temperature"),
        (Self::Stress, "mode.stress"),
    ];

    const fn quantity(self) -> Quantity {
        match self {
            Self::Pressure | Self::Stress => Quantity::Pressure,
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
}

pub struct PilotPage {
    /// Missing in tests, which run without a window.
    view: Option<Viewport>,
    plane: Option<Plane>,
    aircraft: String,
    sim: Option<FlightSim>,
    live: Option<Live>,
    pub look: Look,
    input: Input,
    throttle: f64,
    assisted: bool,
    shape: Configuration,
    altitude: f64,
    mach: f64,
    running: bool,
    pending: f64,
    points: VecDeque<Point>,
    /// Upper end of the stress colors in MPa. It stays fixed during a flight, so that the same
    /// color always means the same stress.
    stress_top: Option<f32>,
    /// Time at which the flow and the stress of level flight were first known.
    settled: Option<f64>,
}

impl PilotPage {
    pub fn new(gpu: Option<RenderState>) -> Self {
        Self {
            view: gpu.map(Viewport::new),
            plane: None,
            aircraft: String::new(),
            sim: None,
            live: None,
            look: Look {
                shown: Shown::Pressure,
                change: false,
                slice: Some(0),
                mesh: false,
            },
            input: Input::default(),
            throttle: 0.0,
            assisted: true,
            shape: Configuration::default(),
            altitude: 9000.0,
            mach: 0.75,
            running: true,
            pending: 0.0,
            points: VecDeque::new(),
            stress_top: None,
            settled: None,
        }
    }

    fn restart(&mut self, ctx: &egui::Context, spec: &AircraftSpec) {
        self.prepare(spec);
        if let Some(sim) = &self.sim {
            let repaint = ctx.clone();
            let live = self
                .live
                .get_or_insert_with(|| Live::new(spec, move || repaint.request_repaint()));
            let slice = self.look.request(spec.fuselage.length.value as f32);
            live.restart(spec, &sim.sample(), slice);
        }
    }

    /// Puts the aircraft into level flight.
    fn prepare(&mut self, spec: &AircraftSpec) {
        if self.plane.as_ref().is_none_or(|p| p.id != spec.id) {
            self.plane = Some(Plane::new(spec));
        }
        self.aircraft.clone_from(&spec.id);
        self.sim = FlightSim::new(spec, self.altitude, self.mach);
        self.throttle = self.sim.as_ref().map_or(0.0, FlightSim::throttle);
        self.shape = Configuration::default();
        self.input = Input::default();
        self.points.clear();
        self.pending = 0.0;
        self.stress_top = None;
        self.settled = None;
        self.running = true;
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

    fn advance(&mut self, elapsed: f64) {
        self.input.advance(elapsed);
        self.throttle = (0.4 * self.input.throttle)
            .mul_add(elapsed, self.throttle)
            .clamp(0.0, 1.0);
        let Some(sim) = self.sim.as_mut().filter(|_| self.running) else {
            return;
        };
        let [pitch, roll, yaw] = self.input.stick;
        self.shape.spoilers = self.input.spoilers;
        sim.mode = ControlMode::Pilot(Stick {
            pitch,
            roll,
            yaw,
            throttle: self.throttle,
            configuration: self.shape,
            assisted: self.assisted,
        });
        self.pending += elapsed.min(0.1);
        let whole = (self.pending * 100.0).floor() / 100.0;
        self.pending -= whole;
        sim.advance(whole);
    }

    /// Adds the present values to the charts.
    fn record(&mut self) {
        let Some(sim) = &self.sim else { return };
        let now = sim.sample();
        if self
            .points
            .back()
            .is_some_and(|p| now.time - p.time < RECORD)
        {
            return;
        }
        let (flow, stress) = self
            .live
            .as_ref()
            .map_or((None, None), |l| (l.flow(), l.stress()));
        let s = &now.state;
        let pressure = 0.5 * atmosphere(s.altitude()).density * s.airspeed().powi(2);
        let weight = sim.plane.mass * GRAVITY;
        self.points.push_back(Point {
            time: now.time,
            load: now.load_factor,
            flow_load: stress
                .as_ref()
                .map_or(f64::NAN, |f| f64::from(f.load_factor)),
            alpha: s.alpha().to_degrees(),
            beta: s.beta().to_degrees(),
            lift: now.load_factor * weight / (pressure * sim.plane.aero.wing_area),
            flow_lift: flow.map_or(f64::NAN, |f| f64::from(f.forces.cl)),
            stress: stress.as_ref().map_or(f64::NAN, |f| {
                f64::from(f.stress.iter().copied().fold(0.0, f32::max))
            }),
        });
        while self
            .points
            .front()
            .is_some_and(|p| now.time - p.time > WINDOW)
        {
            self.points.pop_front();
        }
    }

    pub fn show(&mut self, ui: &mut egui::Ui, tr: &Translator, spec: &AircraftSpec) {
        if self.aircraft != spec.id {
            self.restart(ui.ctx(), spec);
        }
        self.input.read(ui.ctx());
        self.advance(f64::from(ui.input(|i| i.stable_dt)).min(0.1));
        if let (Some(live), Some(sim)) = (&mut self.live, &self.sim) {
            let now = sim.sample();
            live.follow(&now);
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

    fn controls(&mut self, ui: &mut egui::Ui, tr: &Translator, spec: &AircraftSpec) {
        ui.horizontal(|ui| {
            let action = if self.running {
                "action.pause"
            } else {
                "action.run"
            };
            if ui.button(RichText::new(tr.t(action)).strong()).clicked() {
                self.running = !self.running;
            }
            if ui.button(tr.t("flight.restart")).clicked() {
                self.restart(ui.ctx(), spec);
            }
        });
        let Some(sim) = &self.sim else {
            ui.colored_label(ui.visuals().error_fg_color, tr.t("flight.refused"));
            self.start(ui, tr);
            return;
        };
        if let Some(crash) = sim.crash() {
            ui.colored_label(ui.visuals().error_fg_color, tr.t(crash_key(crash)));
        }
        let now = sim.sample();
        ui.separator();
        ui.horizontal(|ui| {
            self.input.pad(ui, 120.0);
            horizon(ui, now.state.roll(), now.state.pitch(), 120.0);
        });
        ui.label(RichText::new(tr.t("pilot.keys")).small());
        ui.checkbox(&mut self.assisted, tr.t("pilot.assisted"))
            .on_hover_text(tr.t("pilot.assisted_hint"));
        ui.label(tr.t("flight.throttle"));
        let percent = |v: f64, _| format!("{:.0} %", 100.0 * v);
        ui.add(Slider::new(&mut self.throttle, 0.0..=1.0).custom_formatter(percent));
        ui.label(tr.t("flight.flaps"));
        ui.add(Slider::new(&mut self.shape.flaps, 0.0..=1.0).custom_formatter(percent));
        ui.separator();
        ui.strong(tr.t("pilot.colors"));
        let old = self.look;
        ui.horizontal_wrapped(|ui| {
            for (shown, key) in Shown::ALL {
                ui.selectable_value(&mut self.look.shown, shown, tr.t(key));
            }
        });
        ui.checkbox(&mut self.look.change, tr.t("pilot.change"))
            .on_hover_text(tr.t("pilot.change_hint"));
        if let Some(live) = &mut self.live {
            if ui.button(tr.t("pilot.set_reference")).clicked() {
                live.set_reference();
            }
        }
        ui.label(tr.t("label.slice_axis"));
        for (slice, key) in [
            (None, "pilot.no_slice"),
            (Some(0), "axis.x"),
            (Some(1), "axis.y"),
            (Some(2), "axis.z"),
        ] {
            ui.radio_value(&mut self.look.slice, slice, tr.t(key));
        }
        ui.checkbox(&mut self.look.mesh, tr.t("pilot.mesh"));
        if old != self.look {
            let length = spec.fuselage.length.value as f32;
            if let Some(live) = &self.live {
                live.set_slice(self.look.request(length));
            }
        }
        ui.separator();
        self.start(ui, tr);
    }

    /// Condition for the next start.
    fn start(&mut self, ui: &mut egui::Ui, tr: &Translator) {
        ui.strong(tr.t("flight.start"));
        ui.label(tr.t("label.altitude"));
        ui.add(
            Slider::new(&mut self.altitude, 1000.0..=12_000.0)
                .suffix(" m")
                .fixed_decimals(0),
        );
        ui.label(tr.t("label.mach"));
        ui.add(Slider::new(&mut self.mach, 0.3..=0.85).fixed_decimals(2));
    }

    fn answers(&self, ui: &mut egui::Ui, tr: &Translator) {
        ui.heading(tr.t("pilot.answers"));
        let ready = self.live.as_ref().is_some_and(|l| l.reference.is_some());
        if !ready {
            ui.horizontal(|ui| {
                ui.spinner();
                ui.label(tr.t("pilot.starting"));
            });
        }
        let line = |name, value: &dyn Fn(&Point) -> f64| Line {
            name,
            points: self.points.iter().map(|p| [p.time, value(p)]).collect(),
        };
        let (model, flow) = (tr.t("pilot.flight_model"), tr.t("pilot.computed_flow"));
        let charts = [
            (
                "plot.load",
                0.4,
                vec![line(model, &|p| p.load), line(flow, &|p| p.flow_load)],
            ),
            (
                "plot.lift",
                0.2,
                vec![line(model, &|p| p.lift), line(flow, &|p| p.flow_lift)],
            ),
            (
                "plot.angles",
                2.0,
                vec![
                    line(tr.t("label.alpha"), &|p| p.alpha),
                    line(tr.t("label.beta"), &|p| p.beta),
                ],
            ),
            ("plot.stress", 40.0, vec![line("", &|p| p.stress)]),
        ];
        for (title, least, lines) in charts {
            chart(ui, tr.t(title), &lines, least, 118.0);
        }
        if let Some(sim) = &self.sim {
            let Sample { controls: c, .. } = sim.sample();
            egui::Grid::new("surfaces").num_columns(2).show(ui, |ui| {
                for (key, angle) in [
                    ("flight.elevator", c.elevator),
                    ("flight.aileron", c.aileron),
                    ("flight.rudder", c.rudder),
                ] {
                    ui.label(tr.t(key));
                    ui.strong(format!("{:.1}°", angle.to_degrees()));
                    ui.end_row();
                }
            });
        }
        ui.label(RichText::new(tr.t("pilot.scope")).small().weak());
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
        assert!(page.points.len() as f64 <= WINDOW / RECORD + 2.0);
        assert!(page.points.iter().all(|p| p.load.is_finite()));
    }

    #[test]
    fn live_flow_and_stress_follow_the_flight() {
        let spec = &Catalog::load(None).aircraft[0];
        let mut page = PilotPage::new(None);
        page.restart(&egui::Context::default(), spec);
        let start = std::time::Instant::now();
        while page.live.as_ref().unwrap().stress().is_none() {
            let now = page.sim.as_ref().unwrap().sample();
            page.live.as_mut().unwrap().follow(&now);
            assert!(start.elapsed().as_secs() < 170, "no stress");
            std::thread::sleep(std::time::Duration::from_millis(20));
        }
        let field = page.live.as_ref().unwrap().stress().unwrap();
        assert!(field.stress.iter().all(|s| s.is_finite()));
        page.pause();
    }
}
