//! Flight control page: fly the aircraft and inspect its transfer functions.

pub mod analysis;
mod history;

use crate::flight_view::{FlightView, Gain};
use crate::i18n::Translator;
use crate::plot::{Line, chart, horizon};
use analysis::{Theory, channel_key, mode_key};
use eframe::egui::{self, RichText, Slider};
use eframe::egui_wgpu::RenderState;
use history::History;
use sim_core::aircraft::AircraftSpec;
use sim_core::flight::{
    Channel, ControlMode, Controls, Crash, FlightSim, Leg, Phase, Plan, Sample, Targets, Track,
};

/// Seconds between recorded samples at first.
const RECORD: f64 = 0.1;
/// Shortest part of a second that is flown at once.
const TICK: f64 = 0.01;
/// Height in m below which take-off and landing are shown slowly, and the time scale there.
const NEAR_GROUND: (f64, f64) = (300.0, 2.0);

pub struct FlightPage {
    /// Missing in tests, which run without a window.
    pub view: Option<FlightView>,
    /// Aircraft the current flight belongs to.
    aircraft: String,
    sim: Option<FlightSim>,
    theory: Option<Theory>,
    history: History,
    /// Simulated time not yet flown.
    pending: f64,
    running: bool,
    time_scale: f64,
    start_altitude: f64,
    start_mach: f64,
    /// Fly from runway to runway instead of starting in level flight.
    from_runway: bool,
    /// Distance flown in cruise beyond the shortest flight, in km.
    cruise_km: f64,
    slow_near_ground: bool,
    manual: bool,
    altitude: f64,
    heading_deg: f64,
    mach: f64,
    /// Elevator, aileron and rudder in degrees.
    surfaces_deg: [f64; 3],
    /// Thrust change as a percentage of the weight.
    thrust_percent: f64,
    channel: Channel,
}

impl Default for FlightPage {
    fn default() -> Self {
        Self {
            view: None,
            aircraft: String::new(),
            sim: None,
            theory: None,
            history: History::default(),
            pending: 0.0,
            running: false,
            time_scale: 5.0,
            start_altitude: 8000.0,
            start_mach: 0.70,
            from_runway: true,
            cruise_km: 50.0,
            slow_near_ground: true,
            manual: false,
            altitude: 8000.0,
            heading_deg: 0.0,
            mach: 0.70,
            surfaces_deg: [0.0; 3],
            thrust_percent: 0.0,
            channel: Channel::ElevatorToPitch,
        }
    }
}

impl FlightPage {
    pub fn new(gpu: RenderState) -> Self {
        Self {
            view: Some(FlightView::new(gpu)),
            ..Self::default()
        }
    }

    fn restart(&mut self, spec: &AircraftSpec) {
        self.aircraft.clone_from(&spec.id);
        self.sim = if self.from_runway {
            let altitude = self.start_altitude;
            let plan = Plan {
                altitude,
                mach: self.start_mach,
                track: Track::straight(
                    1000.0_f64.mul_add(self.cruise_km, Plan::shortest(altitude)),
                ),
            };
            FlightSim::on_runway(spec, plan)
        } else {
            FlightSim::new(spec, self.start_altitude, self.start_mach)
        };
        self.theory = self.sim.as_ref().map(|s| Theory::new(s, self.channel));
        self.history = History::new(self.sim.as_ref().map(FlightSim::sample), RECORD);
        self.pending = 0.0;
        self.altitude = self.start_altitude;
        self.mach = self.start_mach;
        self.heading_deg = 0.0;
        self.surfaces_deg = [0.0; 3];
        self.thrust_percent = 0.0;
    }

    /// Hands the control settings to the simulation. This ends a running flight plan.
    fn command(&mut self) {
        let Some(sim) = &mut self.sim else { return };
        let mode = if self.manual {
            let [elevator, aileron, rudder] = self.surfaces_deg.map(f64::to_radians);
            let thrust = 0.01 * self.thrust_percent * sim.plane.mass * 9.81;
            ControlMode::Manual(Controls {
                elevator,
                aileron,
                rudder,
                thrust,
                configuration: sim.sample().controls.configuration,
            })
        } else {
            ControlMode::Autopilot(Targets {
                altitude: self.altitude,
                heading: self.heading_deg.to_radians(),
                mach: self.mach,
            })
        };
        sim.set_plan(&[]);
        sim.mode = mode;
    }

    /// Starts a flight from runway to runway and flies up to `phase`.
    pub fn skip_to(&mut self, spec: &AircraftSpec, phase: Phase, seconds: f64) {
        self.from_runway = true;
        self.restart(spec);
        let before = |sim: &FlightSim| sim.phase().is_some_and(|p| p < phase);
        while self.sim.as_ref().is_some_and(before) && self.time() < 10_000.0 {
            self.fly(0.5);
        }
        self.fly(seconds);
        self.running = false;
    }

    /// Seconds flown.
    pub fn time(&self) -> f64 {
        self.history.last().map_or(0.0, |s| s.time)
    }

    /// Flies the demonstration plan at the highest speed.
    pub fn start_demo(&mut self, spec: &AircraftSpec) {
        self.from_runway = false;
        self.restart(spec);
        self.time_scale = 30.0;
        self.fly_demo();
    }

    fn fly_demo(&mut self) {
        let Some(sim) = &mut self.sim else { return };
        let leg = |climb: f64, heading: f64, faster: f64, duration| Leg {
            targets: Targets {
                altitude: self.start_altitude + climb,
                heading: heading.to_radians(),
                mach: self.start_mach + faster,
            },
            duration,
        };
        sim.set_plan(&[
            leg(800.0, 0.0, 0.0, 180.0),
            leg(800.0, 90.0, 0.0, 180.0),
            leg(800.0, 90.0, 0.05, 300.0),
        ]);
        self.manual = false;
        self.running = true;
    }

    /// Flies the time that passed on screen, multiplied by the time scale.
    fn advance(&mut self, elapsed: f64) {
        let Some(sim) = self.sim.as_mut().filter(|_| self.running) else {
            return;
        };
        let low = sim.phase().is_some() && sim.sample().state.altitude() < NEAR_GROUND.0;
        let scale = if low && self.slow_near_ground {
            self.time_scale.min(NEAR_GROUND.1)
        } else {
            self.time_scale
        };
        self.pending = elapsed.min(0.1).mul_add(scale, self.pending);
        let whole = (self.pending / TICK).floor() * TICK;
        self.pending -= whole;
        self.fly(whole);
        let Some(sim) = &self.sim else { return };
        if sim.crash().is_some() || sim.phase() == Some(Phase::Stopped) {
            self.running = false;
        }
        if let ControlMode::Autopilot(t) = sim.mode {
            // Follow the flight plan with the sliders.
            (self.altitude, self.mach) = (t.altitude, t.mach);
            self.heading_deg = t.heading.to_degrees();
        }
    }

    /// Flies some seconds and records them.
    fn fly(&mut self, seconds: f64) {
        let Some(sim) = &mut self.sim else { return };
        for i in 0..(seconds / RECORD - 1e-6).ceil() as usize {
            sim.advance((i as f64).mul_add(-RECORD, seconds).min(RECORD));
            self.history.push(sim.sample());
        }
    }

    pub fn show(&mut self, ui: &mut egui::Ui, tr: &Translator, spec: &AircraftSpec) {
        if self.aircraft != spec.id {
            self.restart(spec);
        }
        self.advance(f64::from(ui.input(|i| i.stable_dt)));
        if self.running {
            ui.ctx().request_repaint();
        }
        egui::Panel::left("flight controls")
            .default_size(260.0)
            .show(ui, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| self.controls(ui, tr, spec));
            });
        egui::Panel::right("flight theory")
            .default_size(330.0)
            .show(ui, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| self.theory(ui, tr));
            });
        egui::CentralPanel::default().show(ui, |ui| {
            if let (Some(view), Some(sim)) = (&mut self.view, &self.sim) {
                let height = 0.54 * ui.available_height();
                let gain = self.theory.as_ref().map(|t| Gain {
                    transfer: &t.transfer,
                    modes: &t.modes,
                    title: tr.t(channel_key(t.channel)),
                });
                view.show(ui, tr, spec, &self.history.samples, sim, gain, height);
            }
            self.recorder(ui, tr);
        });
    }

    fn controls(&mut self, ui: &mut egui::Ui, tr: &Translator, spec: &AircraftSpec) {
        ui.heading(tr.t("flight.start"));
        let was = self.from_runway;
        ui.radio_value(&mut self.from_runway, true, tr.t("flight.from_runway"));
        ui.radio_value(&mut self.from_runway, false, tr.t("flight.from_cruise"));
        if was != self.from_runway {
            self.restart(spec);
        }
        ui.label(tr.t(if self.from_runway {
            "flight.cruise_altitude"
        } else {
            "label.altitude"
        }));
        ui.add(
            Slider::new(&mut self.start_altitude, 2000.0..=12_000.0)
                .suffix(" m")
                .fixed_decimals(0),
        );
        ui.label(tr.t("label.mach"));
        ui.add(Slider::new(&mut self.start_mach, 0.3..=0.85).fixed_decimals(2));
        if self.from_runway {
            ui.label(tr.t("flight.cruise_distance"));
            ui.add(
                Slider::new(&mut self.cruise_km, 0.0..=1000.0)
                    .suffix(" km")
                    .fixed_decimals(0),
            );
        }
        if ui.button(tr.t("flight.restart")).clicked() {
            self.restart(spec);
        }
        if self.sim.is_none() {
            ui.colored_label(ui.visuals().error_fg_color, tr.t("flight.refused"));
            return;
        }
        ui.separator();
        ui.horizontal(|ui| {
            let action = if self.running {
                "action.pause"
            } else {
                "action.run"
            };
            if ui.button(RichText::new(tr.t(action)).strong()).clicked() {
                self.running = !self.running;
            }
            let time = self.time();
            ui.label(tr.fill("flight.time", &[("value", format!("{time:.0}"))]));
        });
        ui.label(tr.t("flight.time_scale"));
        ui.add(
            Slider::new(&mut self.time_scale, 1.0..=30.0)
                .suffix("×")
                .fixed_decimals(0),
        );
        if self.from_runway {
            ui.checkbox(&mut self.slow_near_ground, tr.t("flight.slow_near_ground"));
        }
        ui.separator();
        self.outcome(ui, tr);
        if self.mission(ui, tr) {
            return;
        }
        ui.heading(tr.t("flight.control"));
        let mut changed = ui
            .radio_value(&mut self.manual, false, tr.t("flight.autopilot"))
            .changed();
        changed |= ui
            .radio_value(&mut self.manual, true, tr.t("flight.manual"))
            .changed();
        let mut slider =
            |ui: &mut egui::Ui, key: &str, value: &mut f64, range, unit: &str, digits| {
                ui.label(tr.t(key));
                let slider = Slider::new(value, range)
                    .suffix(unit)
                    .fixed_decimals(digits);
                changed |= ui.add(slider).changed();
            };
        if self.manual {
            let [elevator, aileron, rudder] = &mut self.surfaces_deg;
            slider(ui, "flight.elevator", elevator, -5.0..=5.0, "°", 1);
            slider(ui, "flight.aileron", aileron, -10.0..=10.0, "°", 1);
            slider(ui, "flight.rudder", rudder, -10.0..=10.0, "°", 1);
            slider(
                ui,
                "flight.thrust",
                &mut self.thrust_percent,
                -5.0..=5.0,
                " %",
                1,
            );
            if ui.button(tr.t("flight.center")).clicked() {
                self.surfaces_deg = [0.0; 3];
                self.thrust_percent = 0.0;
                changed = true;
            }
            ui.label(RichText::new(tr.t("flight.manual_hint")).small().weak());
        } else {
            slider(
                ui,
                "label.altitude",
                &mut self.altitude,
                1000.0..=12_500.0,
                " m",
                0,
            );
            slider(
                ui,
                "flight.heading",
                &mut self.heading_deg,
                0.0..=359.0,
                "°",
                0,
            );
            slider(ui, "label.mach", &mut self.mach, 0.3..=0.85, "", 2);
            if ui.button(tr.t("flight.demo")).clicked() {
                self.fly_demo();
            }
        }
        if changed {
            self.command();
        }
        ui.separator();
        if let Some(s) = self.history.last() {
            horizon(ui, s.state.roll(), s.state.pitch(), 150.0);
        }
        ui.label(RichText::new(tr.t("flight.scope")).small().weak());
    }

    /// Says how the flight ended.
    fn outcome(&self, ui: &mut egui::Ui, tr: &Translator) {
        let Some(sim) = &self.sim else { return };
        if let Some(crash) = sim.crash() {
            ui.colored_label(ui.visuals().error_fg_color, tr.t(crash_key(crash)));
        }
        if let Some(sink) = sim.touchdown() {
            ui.label(tr.fill("flight.touchdown", &[("value", format!("{sink:.1}"))]));
        }
    }

    /// Progress of a flight from runway to runway. Returns whether one is under way.
    fn mission(&mut self, ui: &mut egui::Ui, tr: &Translator) -> bool {
        let Some(sim) = &self.sim else { return false };
        let ControlMode::Mission(mission) = &sim.mode else {
            return false;
        };
        let now = sim.sample();
        ui.heading(tr.t("flight.phases"));
        for phase in Phase::ALL {
            let name = RichText::new(tr.t(phase_key(phase)));
            ui.label(match phase.cmp(&mission.phase) {
                std::cmp::Ordering::Less => name.weak(),
                std::cmp::Ordering::Equal => name
                    .strong()
                    .color(ui.visuals().selection.bg_fill.gamma_multiply(1.6)),
                std::cmp::Ordering::Greater => name,
            });
        }
        ui.add_space(4.0);
        let c = &now.controls.configuration;
        let percent = |v: f64| format!("{:.0} %", 100.0 * v);
        let to_go = (mission.plan.track.distance - now.state.north()) / 1000.0;
        egui::Grid::new("mission").num_columns(2).show(ui, |ui| {
            for (key, value) in [
                ("flight.to_go", format!("{to_go:.1} km")),
                ("flight.throttle", percent(sim.throttle())),
                ("flight.flaps", percent(c.flaps)),
                ("flight.gear", percent(c.gear)),
                ("flight.spoilers", percent(c.spoilers)),
                ("flight.brakes", percent(c.brakes)),
            ] {
                ui.label(tr.t(key));
                ui.strong(value);
                ui.end_row();
            }
        });
        let airborne = (Phase::Climb..=Phase::Descent).contains(&mission.phase);
        let take_over = ui
            .add_enabled(airborne, egui::Button::new(tr.t("flight.take_over")))
            .clicked();
        horizon(ui, now.state.roll(), now.state.pitch(), 150.0);
        if take_over {
            // Go on in the present direction, level.
            self.altitude = now.state.altitude().clamp(1000.0, 12_500.0);
            self.mach = now.state.mach().clamp(0.3, 0.85);
            self.heading_deg = now.state.heading().to_degrees();
            self.command();
        }
        ui.label(RichText::new(tr.t("flight.scope")).small().weak());
        true
    }

    fn recorder(&self, ui: &mut egui::Ui, tr: &Translator) {
        let line = |name, value: &dyn Fn(&Sample) -> f64| Line {
            name,
            points: self
                .history
                .samples
                .iter()
                .map(|s| [s.time, value(s)])
                .collect(),
        };
        // Shown from -180 to 180 so that flying north does not jump between 0 and 360.
        let heading =
            |s: &Sample| (s.state.heading().to_degrees() + 180.0).rem_euclid(360.0) - 180.0;
        let charts = [
            (
                "plot.altitude",
                20.0,
                vec![line("", &|s| s.state.altitude())],
            ),
            ("plot.heading", 4.0, vec![line("", &heading)]),
            ("plot.mach", 0.02, vec![line("", &|s| s.state.mach())]),
            (
                "plot.attitude",
                4.0,
                vec![
                    line(tr.t("plot.pitch"), &|s| s.state.pitch().to_degrees()),
                    line(tr.t("plot.roll"), &|s| s.state.roll().to_degrees()),
                ],
            ),
            (
                "plot.surfaces",
                2.0,
                vec![
                    line(tr.t("flight.elevator"), &|s| {
                        s.controls.elevator.to_degrees()
                    }),
                    line(tr.t("flight.aileron"), &|s| s.controls.aileron.to_degrees()),
                    line(tr.t("flight.rudder"), &|s| s.controls.rudder.to_degrees()),
                ],
            ),
        ];
        // Three charts on the left, and the two with several lines on the right.
        let (free, gap) = (ui.available_height(), ui.spacing().item_spacing.y);
        ui.columns(2, |columns| {
            for (i, (title, least, lines)) in charts.iter().enumerate() {
                let (column, rows) = if i < 3 { (0, 3.0) } else { (1, 2.0) };
                let height = (free / rows - gap).max(60.0);
                chart(&mut columns[column], tr.t(title), lines, *least, height);
            }
        });
    }

    fn theory(&mut self, ui: &mut egui::Ui, tr: &Translator) {
        ui.heading(tr.t("theory.title"));
        let Some(theory) = &self.theory else { return };
        linear_summary(ui, tr, theory);
        ui.add_space(8.0);
        ui.strong(tr.t("theory.transfer"));
        let mut channel = self.channel;
        egui::ComboBox::from_id_salt("channel")
            .width(240.0)
            .selected_text(tr.t(channel_key(channel)))
            .show_ui(ui, |ui| {
                for c in Channel::ALL {
                    ui.selectable_value(&mut channel, c, tr.t(channel_key(c)));
                }
            });
        let line = |points: &Vec<[f64; 2]>| {
            [Line {
                name: "",
                points: points.clone(),
            }]
        };
        chart(ui, tr.t("plot.step"), &line(&theory.step), 1e-3, 150.0);
        chart(ui, tr.t("plot.bode"), &line(&theory.gain), 20.0, 150.0);
        self.channel = channel;
        if theory.channel != channel {
            self.theory = self.sim.as_ref().map(|s| Theory::new(s, channel));
        }
    }
}

/// Natural motions, and how much the control loops can bear.
pub fn linear_summary(ui: &mut egui::Ui, tr: &Translator, theory: &Theory) {
    ui.strong(tr.t("theory.modes"));
    egui::Grid::new("modes").striped(true).show(ui, |ui| {
        for m in &theory.modes {
            ui.label(tr.t(mode_key(m.kind)));
            let two = |v: f64| {
                if v.abs() < 0.1 {
                    format!("{v:.3}")
                } else {
                    format!("{v:.2}")
                }
            };
            if m.pole.im > 1e-6 {
                ui.label(tr.fill("theory.frequency", &[("value", two(m.frequency()))]));
                ui.label(tr.fill("theory.damping", &[("value", two(m.damping()))]));
            } else {
                let seconds = format!("{:.1}", -1.0 / m.pole.re);
                ui.label(tr.fill("theory.time_constant", &[("value", seconds)]));
            }
            ui.end_row();
        }
    });
    ui.add_space(8.0);
    ui.strong(tr.t("theory.margins"));
    for (key, m) in [
        ("theory.pitch_loop", &theory.pitch),
        ("theory.roll_loop", &theory.roll),
    ] {
        let gain = if m.gain_db.is_finite() {
            format!("{:.0}", m.gain_db)
        } else {
            "∞".into()
        };
        ui.label(tr.fill(
            key,
            &[("gain", gain), ("phase", format!("{:.0}", m.phase_deg))],
        ));
    }
}

pub const fn crash_key(crash: Crash) -> &'static str {
    match crash {
        Crash::HardLanding => "crash.hard",
        Crash::BodyContact => "crash.body",
    }
}

pub const fn phase_key(phase: Phase) -> &'static str {
    match phase {
        Phase::TakeoffRoll => "phase.takeoff",
        Phase::Rotation => "phase.rotation",
        Phase::Climb => "phase.climb",
        Phase::Cruise => "phase.cruise",
        Phase::Descent => "phase.descent",
        Phase::Approach => "phase.approach",
        Phase::Flare => "phase.flare",
        Phase::Rollout => "phase.rollout",
        Phase::Stopped => "phase.stopped",
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::aircraft::Catalog;

    #[test]
    fn whole_flight_is_recorded_from_runway_to_runway() {
        let spec = &Catalog::load(None).aircraft[0];
        let mut page = FlightPage {
            time_scale: 30.0,
            start_altitude: 3000.0,
            start_mach: 0.5,
            running: true,
            ..FlightPage::default()
        };
        page.restart(spec);
        page.running = true;
        for _ in 0..4000 {
            page.advance(0.1);
        }
        let sim = page.sim.as_ref().unwrap();
        assert_eq!(sim.phase(), Some(Phase::Stopped));
        assert!(!page.running && sim.crash().is_none());
        assert!(page.history.samples[0].time < 1e-9);
        assert!(page.history.last().unwrap().state.north() > 200_000.0 * 0.9);
    }

    #[test]
    fn demo_plan_climbs_and_history_is_bounded() {
        let spec = &Catalog::load(None).aircraft[0];
        let mut page = FlightPage {
            time_scale: 30.0,
            from_runway: false,
            ..FlightPage::default()
        };
        page.restart(spec);
        page.fly_demo();
        for _ in 0..2500 {
            page.advance(0.1);
        }
        assert!(page.history.samples.len() <= history::LIMIT);
        let last = page.history.last().unwrap().state;
        assert!((last.altitude() - 8800.0).abs() < 20.0, "{last:?}");
        assert!((page.heading_deg - 90.0).abs() < 1e-9);
    }

    #[test]
    fn impossible_start_is_refused_without_a_crash() {
        let spec = &Catalog::load(None).aircraft[0];
        let mut page = FlightPage {
            start_altitude: 12_000.0,
            start_mach: 0.3,
            from_runway: false,
            ..FlightPage::default()
        };
        page.restart(spec);
        page.running = true;
        page.advance(1.0);
        page.command();
        assert!(page.sim.is_none() && page.theory.is_none());
    }
}
