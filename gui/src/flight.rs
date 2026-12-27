//! Flight control page: fly the aircraft and inspect its transfer functions.

use crate::i18n::Translator;
use crate::plot::{Line, chart, horizon};
use eframe::egui::{self, RichText, Slider};
use sim_core::aircraft::AircraftSpec;
use sim_core::flight::{
    Channel, ControlMode, Controls, FlightSim, Gains, Leg, Margins, Mode, ModeKind, Sample, Targets,
};
use std::collections::VecDeque;

/// Seconds between recorded samples, and how many are kept.
const RECORD: f64 = 0.1;
const HISTORY: usize = 6000;

/// Results derived from the linear model at the starting condition.
struct Theory {
    modes: Vec<Mode>,
    pitch: Margins,
    roll: Margins,
    channel: Channel,
    step: Vec<[f64; 2]>,
    gain: Vec<[f64; 2]>,
}

impl Theory {
    fn new(sim: &FlightSim, channel: Channel) -> Self {
        let model = sim.linear_model();
        let gains = Gains::design(&model);
        let g = model.transfer(channel);
        let step = g.step_response(0.05, 401);
        Self {
            modes: model.modes(),
            pitch: gains.pitch_loop(&model).margins(),
            roll: gains.roll_loop(&model).margins(),
            channel,
            step: step
                .into_iter()
                .enumerate()
                .map(|(i, y)| [i as f64 * 0.05, y])
                .collect(),
            gain: (0..=200)
                .map(|i| {
                    let decade = f64::from(i).mul_add(0.02, -2.0);
                    [
                        decade,
                        20.0 * g.at_frequency(10.0_f64.powf(decade)).abs().log10(),
                    ]
                })
                .collect(),
        }
    }
}

pub struct FlightPage {
    /// Aircraft the current flight belongs to.
    aircraft: String,
    sim: Option<FlightSim>,
    theory: Option<Theory>,
    history: VecDeque<Sample>,
    /// Simulated time not yet flown.
    pending: f64,
    running: bool,
    time_scale: f64,
    start_altitude: f64,
    start_mach: f64,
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
            aircraft: String::new(),
            sim: None,
            theory: None,
            history: VecDeque::new(),
            pending: 0.0,
            running: false,
            time_scale: 5.0,
            start_altitude: 8000.0,
            start_mach: 0.70,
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
    fn restart(&mut self, spec: &AircraftSpec) {
        self.aircraft.clone_from(&spec.id);
        self.sim = FlightSim::new(spec, self.start_altitude, self.start_mach);
        self.theory = self.sim.as_ref().map(|s| Theory::new(s, self.channel));
        self.history = self.sim.iter().map(FlightSim::sample).collect();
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

    /// Seconds flown.
    pub fn time(&self) -> f64 {
        self.history.back().map_or(0.0, |s| s.time)
    }

    /// Flies the demonstration plan at the highest speed.
    pub fn start_demo(&mut self) {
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
        self.pending = elapsed.min(0.1).mul_add(self.time_scale, self.pending);
        let samples = (self.pending / RECORD).floor();
        self.pending = samples.mul_add(-RECORD, self.pending);
        for _ in 0..samples as usize {
            sim.advance(RECORD);
            if self.history.len() == HISTORY {
                self.history.pop_front();
            }
            self.history.push_back(sim.sample());
        }
        if let ControlMode::Autopilot(t) = sim.mode {
            // Follow the flight plan with the sliders.
            (self.altitude, self.mach) = (t.altitude, t.mach);
            self.heading_deg = t.heading.to_degrees();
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
        egui::CentralPanel::default().show(ui, |ui| self.recorder(ui, tr));
    }

    fn controls(&mut self, ui: &mut egui::Ui, tr: &Translator, spec: &AircraftSpec) {
        ui.heading(tr.t("flight.start"));
        ui.label(tr.t("label.altitude"));
        ui.add(
            Slider::new(&mut self.start_altitude, 1000.0..=12_000.0)
                .suffix(" m")
                .fixed_decimals(0),
        );
        ui.label(tr.t("label.mach"));
        ui.add(Slider::new(&mut self.start_mach, 0.3..=0.85).fixed_decimals(2));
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
            let time = self.history.back().map_or(0.0, |s| s.time);
            ui.label(tr.fill("flight.time", &[("value", format!("{time:.0}"))]));
        });
        ui.label(tr.t("flight.time_scale"));
        ui.add(
            Slider::new(&mut self.time_scale, 1.0..=30.0)
                .suffix("×")
                .fixed_decimals(0),
        );
        ui.separator();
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
        if let Some(s) = self.history.back() {
            horizon(ui, s.state.roll(), s.state.pitch(), 150.0);
        }
        ui.label(RichText::new(tr.t("flight.scope")).small().weak());
    }

    fn recorder(&self, ui: &mut egui::Ui, tr: &Translator) {
        let line = |name, value: &dyn Fn(&Sample) -> f64| Line {
            name,
            points: self.history.iter().map(|s| [s.time, value(s)]).collect(),
        };
        let height = (ui.available_height() / 5.0 - ui.spacing().item_spacing.y).max(70.0);
        chart(
            ui,
            tr.t("plot.altitude"),
            &[line("", &|s| s.state.altitude())],
            20.0,
            height,
        );
        // Shown from -180 to 180 so that flying north does not jump between 0 and 360.
        let heading =
            |s: &Sample| (s.state.heading().to_degrees() + 180.0).rem_euclid(360.0) - 180.0;
        chart(ui, tr.t("plot.heading"), &[line("", &heading)], 4.0, height);
        chart(
            ui,
            tr.t("plot.mach"),
            &[line("", &|s| s.state.mach())],
            0.02,
            height,
        );
        let attitude = [
            line(tr.t("plot.pitch"), &|s| s.state.pitch().to_degrees()),
            line(tr.t("plot.roll"), &|s| s.state.roll().to_degrees()),
        ];
        chart(ui, tr.t("plot.attitude"), &attitude, 4.0, height);
        let surfaces = [
            line(tr.t("flight.elevator"), &|s| {
                s.controls.elevator.to_degrees()
            }),
            line(tr.t("flight.aileron"), &|s| s.controls.aileron.to_degrees()),
            line(tr.t("flight.rudder"), &|s| s.controls.rudder.to_degrees()),
        ];
        chart(ui, tr.t("plot.surfaces"), &surfaces, 2.0, height);
    }

    fn theory(&mut self, ui: &mut egui::Ui, tr: &Translator) {
        ui.heading(tr.t("theory.title"));
        let Some(theory) = &self.theory else { return };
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

const fn mode_key(kind: ModeKind) -> &'static str {
    match kind {
        ModeKind::ShortPeriod => "mode.short_period",
        ModeKind::Phugoid => "mode.phugoid",
        ModeKind::DutchRoll => "mode.dutch_roll",
        ModeKind::RollSubsidence => "mode.roll",
        ModeKind::Spiral => "mode.spiral",
        ModeKind::Other => "mode.other",
    }
}

const fn channel_key(channel: Channel) -> &'static str {
    match channel {
        Channel::ElevatorToPitch => "channel.elevator_pitch",
        Channel::ElevatorToPitchRate => "channel.elevator_rate",
        Channel::AileronToRoll => "channel.aileron_roll",
        Channel::RudderToYawRate => "channel.rudder_yaw",
        Channel::RudderToSideslip => "channel.rudder_slip",
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::aircraft::Catalog;

    #[test]
    fn demo_plan_climbs_and_history_is_bounded() {
        let spec = &Catalog::load(None).aircraft[0];
        let mut page = FlightPage {
            time_scale: 30.0,
            ..FlightPage::default()
        };
        page.restart(spec);
        page.fly_demo();
        for _ in 0..2500 {
            page.advance(0.1);
        }
        assert_eq!(page.history.len(), HISTORY);
        let last = page.history.back().unwrap().state;
        assert!((last.altitude() - 8800.0).abs() < 20.0, "{last:?}");
        assert!((page.heading_deg - 90.0).abs() < 1e-9);
    }

    #[test]
    fn impossible_start_is_refused_without_a_crash() {
        let spec = &Catalog::load(None).aircraft[0];
        let mut page = FlightPage {
            start_altitude: 12_000.0,
            start_mach: 0.3,
            ..FlightPage::default()
        };
        page.restart(spec);
        page.running = true;
        page.advance(1.0);
        page.command();
        assert!(page.sim.is_none() && page.theory.is_none());
    }
}
