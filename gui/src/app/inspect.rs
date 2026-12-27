//! Results for the structure, the cabin and the engines.

use super::layers::engine_of;
use super::state::ViewMode;
use super::{App, SETTLED};
use eframe::egui::{self, RichText, Slider};
use sim_core::detail::Component;
use sim_core::flight::atmosphere;
use sim_core::geometry::Part;
use sim_core::sim::Snapshot;
use std::sync::Arc;

pub const fn component_key(c: Component) -> &'static str {
    match c {
        Component::Fan => "engine.fan",
        Component::Bypass => "engine.bypass",
        Component::Booster => "engine.booster",
        Component::Compressor => "engine.compressor",
        Component::Combustor => "engine.combustor",
        Component::HighTurbine => "engine.high_turbine",
        Component::LowTurbine => "engine.low_turbine",
        Component::CoreNozzle => "engine.core_nozzle",
    }
}

fn row(ui: &mut egui::Ui, name: &str, value: impl Into<String>) {
    ui.label(name);
    ui.label(RichText::new(value).strong());
    ui.end_row();
}

impl App {
    pub(super) fn stress_panel(&mut self, ui: &mut egui::Ui, snapshot: Option<&Arc<Snapshot>>) {
        let result = self.stress();
        let Self {
            translator: tr,
            state,
            ..
        } = self;
        ui.strong(tr.t("stress.loads"));
        ui.checkbox(&mut state.loads.air, tr.t("stress.air"));
        ui.checkbox(&mut state.loads.cabin_pressure, tr.t("stress.cabin"));
        if state.loads.air && snapshot.is_none_or(|s| s.step < SETTLED) {
            ui.colored_label(ui.visuals().warn_fg_color, tr.t("stress.needs_flow"));
        }
        ui.add_space(4.0);
        ui.label(tr.t("stress.exaggeration"));
        ui.add(
            Slider::new(&mut state.exaggeration, 0.0..=30.0)
                .suffix("×")
                .fixed_decimals(0),
        );
        match result.map(|r| r.outcome) {
            None => {}
            Some(Err(e)) => {
                ui.colored_label(ui.visuals().error_fg_color, tr.structure_error(e));
            }
            Some(Ok(f)) => {
                let peak = f.stress.iter().copied().fold(0.0, f32::max);
                ui.add_space(6.0);
                egui::Grid::new("stress").num_columns(2).show(ui, |ui| {
                    row(ui, tr.t("stress.peak"), format!("{peak:.0} MPa"));
                    row(
                        ui,
                        tr.t("stress.utilisation"),
                        format!("{:.0} %", 100.0 * f.utilisation),
                    );
                    row(
                        ui,
                        tr.t("stress.deflection"),
                        format!("{:.2} m", f.deflection),
                    );
                    row(
                        ui,
                        tr.t("stress.load_factor"),
                        format!("{:.2} g", f.load_factor),
                    );
                    row(
                        ui,
                        tr.t("stress.cabin_difference"),
                        format!("{:.0} kPa", f.cabin_pressure / 1000.0),
                    );
                });
            }
        }
        ui.label(RichText::new(tr.t("stress.scope")).small().weak());
    }

    pub(super) fn cabin_panel(&mut self, ui: &mut egui::Ui, snapshot: Option<&Arc<Snapshot>>) {
        if self.state.mode == ViewMode::Stress {
            self.stress_panel(ui, snapshot);
            return;
        }
        let (tr, state) = (&self.translator, &self.state);
        let Some(craft) = &self.craft else { return };
        ui.strong(tr.t("cabin.title"));
        let s = &craft.spec.structure;
        let outside = atmosphere(f64::from(state.altitude_m)).pressure;
        let inside = atmosphere(s.cabin_altitude.value).pressure.max(outside);
        let field = self.view.cabin_field();
        egui::Grid::new("cabin").num_columns(2).show(ui, |ui| {
            row(
                ui,
                tr.t("cabin.inside"),
                format!("{:.0} kPa", inside / 1000.0),
            );
            row(
                ui,
                tr.t("cabin.outside"),
                format!("{:.0} kPa", outside / 1000.0),
            );
            if let Some(f) = &field {
                let mean = |v: &[f32]| {
                    let finite: Vec<f32> = v.iter().copied().filter(|v| v.is_finite()).collect();
                    finite.iter().sum::<f32>() / finite.len().max(1) as f32
                };
                row(
                    ui,
                    tr.t("cabin.mean"),
                    format!("{:.1} °C", mean(&f.temperature) - 273.15),
                );
                row(
                    ui,
                    tr.t("cabin.speed"),
                    format!("{:.2} m/s", mean(&f.speed)),
                );
                row(ui, tr.t("cabin.time"), format!("{:.0} s", f.time));
            }
        });
        if let Some(f) = field {
            ui.add_space(6.0);
            ui.strong(tr.t("cabin.seats"));
            egui::Grid::new("seats")
                .striped(true)
                .num_columns(3)
                .show(ui, |ui| {
                    for (i, (t, v)) in f.at_seats.iter().zip(&f.speed_at_seats).enumerate() {
                        ui.label((i + 1).to_string());
                        ui.label(format!("{:.1} °C", t - 273.15));
                        ui.label(format!("{v:.2} m/s"));
                        ui.end_row();
                    }
                });
        }
        if matches!(state.mode, ViewMode::Paint | ViewMode::Pressure) {
            ui.label(RichText::new(tr.t("cabin.hint")).small().weak());
        }
        ui.label(RichText::new(tr.t("cabin.scope")).small().weak());
    }

    pub(super) fn engine_panel(&mut self, ui: &mut egui::Ui) {
        let Self {
            translator: tr,
            state,
            craft,
            ..
        } = self;
        let Some(craft) = craft else { return };
        ui.strong(&craft.spec.engine.name);
        ui.label(tr.t("engine.throttle"));
        ui.add(
            Slider::new(&mut state.throttle, 0.6..=1.0)
                .custom_formatter(|v, _| format!("{:.0} %", 100.0 * v)),
        );
        let e = engine_of(craft, state);
        egui::Grid::new("engine").num_columns(2).show(ui, |ui| {
            row(
                ui,
                tr.t("engine.thrust"),
                format!("{:.1} kN", e.thrust / 1000.0),
            );
            row(ui, tr.t("engine.air"), format!("{:.0} kg/s", e.air_flow));
            row(ui, tr.t("engine.fuel"), format!("{:.2} kg/s", e.fuel_flow));
            row(
                ui,
                tr.t("engine.fan_speed"),
                format!("{:.0} rpm", e.fan_rpm),
            );
            row(
                ui,
                tr.t("engine.core_speed"),
                format!("{:.0} rpm", e.core_rpm),
            );
        });
        ui.add_space(6.0);
        ui.strong(tr.t("engine.exits"));
        for s in &e.sections {
            ui.label(tr.t(component_key(s.component)));
            let text = tr.fill(
                "engine.state",
                &[
                    ("temperature", format!("{:.0}", s.exit.temperature - 273.15)),
                    ("pressure", format!("{:.0}", s.exit.pressure / 1000.0)),
                    ("speed", format!("{:.0}", s.exit.velocity)),
                    ("stress", format!("{:.0}", s.stress / 1e6)),
                ],
            );
            ui.label(RichText::new(text).small().weak());
        }
        if let Some(m) = craft.spec.material(Part::Nacelle) {
            ui.label(RichText::new(tr.fill("engine.cowl", &[("name", m.name.clone())])).small());
        }
        ui.label(RichText::new(tr.t("engine.scope")).small().weak());
    }
}
