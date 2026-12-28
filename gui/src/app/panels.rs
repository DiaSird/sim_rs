//! Controls around the 3D view.

use super::layers::{cabin_values, engine_of, engine_range, stress_range, typical_range};
use super::state::{Focus, ViewMode};
use super::{App, Page};
use crate::colormap::color;
use crate::i18n::{Language, Translator};
use eframe::egui::{self, Color32, RichText, Sense};
use sim_core::flight::atmosphere;
use sim_core::geometry::Part;
use sim_core::sim::{Command, Domain, Method, Quality, Snapshot, Status};
use std::sync::Arc;

impl App {
    pub(super) fn toolbar(&mut self, ui: &mut egui::Ui) {
        let Self {
            translator: tr,
            state,
            catalog,
            sim,
            page,
            ..
        } = self;
        let mut language = tr.language();
        ui.horizontal(|ui| {
            let name = catalog
                .aircraft
                .get(state.aircraft)
                .map_or("", |a| a.name.as_str());
            ui.selectable_value(page, Page::Flow, tr.t("page.flow"));
            ui.selectable_value(page, Page::Flight, tr.t("page.flight"));
            ui.selectable_value(page, Page::Pilot, tr.t("page.pilot"));
            ui.selectable_value(page, Page::Theory, tr.t("page.theory"));
            ui.separator();
            ui.label(tr.t("label.aircraft"));
            egui::ComboBox::from_id_salt("aircraft")
                .selected_text(name)
                .width(150.0)
                .show_ui(ui, |ui| {
                    for (i, a) in catalog.aircraft.iter().enumerate() {
                        ui.selectable_value(&mut state.aircraft, i, &a.name);
                    }
                });
            if *page == Page::Flow {
                ui.separator();
                ui.label(tr.t("label.method"));
                ui.selectable_value(&mut state.method, Method::Fdm, "FDM");
                ui.selectable_value(&mut state.method, Method::Fvm, "FVM");
                ui.separator();
                let action = if state.running {
                    "action.pause"
                } else {
                    "action.run"
                };
                if ui.button(RichText::new(tr.t(action)).strong()).clicked() {
                    state.running = !state.running;
                }
                if ui.button(tr.t("action.reset")).clicked() {
                    sim.send(Command::Reset);
                    sim.send(Command::Run(state.running));
                }
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                for choice in Language::ALL.into_iter().rev() {
                    ui.selectable_value(&mut language, choice, choice.label());
                }
            });
        });
        if language != tr.language() {
            *tr = Translator::new(language);
            let title = tr.t("app.title").to_owned();
            ui.ctx()
                .send_viewport_cmd(egui::ViewportCommand::Title(title));
        }
    }

    pub(super) fn flow_panel(&mut self, ui: &mut egui::Ui) {
        let Self {
            translator: tr,
            state,
            catalog,
            ..
        } = self;
        ui.heading(tr.t("section.flow"));
        ui.label(tr.t("label.domain"));
        for (domain, key) in [(Domain::Full, "domain.full"), (Domain::Half, "domain.half")] {
            ui.radio_value(&mut state.domain, domain, tr.t(key))
                .on_hover_text(tr.t("hint.domain"));
        }
        ui.add_space(6.0);
        ui.label(tr.t("label.quality"));
        for (quality, key) in [
            (Quality::Interactive, "quality.interactive"),
            (Quality::High, "quality.high"),
        ] {
            ui.radio_value(&mut state.quality, quality, tr.t(key));
        }
        ui.add_space(6.0);
        let mut slider = |key: &str, value: &mut f32, range, suffix: &str, decimals| {
            ui.label(tr.t(key));
            ui.add(
                egui::Slider::new(value, range)
                    .suffix(suffix)
                    .fixed_decimals(decimals),
            );
        };
        slider("label.mach", &mut state.flow.mach, 0.2..=0.95, "", 2);
        slider(
            "label.alpha",
            &mut state.flow.alpha_deg,
            -5.0..=15.0,
            "°",
            1,
        );
        if state.domain == Domain::Full {
            slider("label.beta", &mut state.flow.beta_deg, -10.0..=10.0, "°", 1);
        }
        slider(
            "label.altitude",
            &mut state.altitude_m,
            0.0..=13_000.0,
            " m",
            0,
        );
        let air = atmosphere(f64::from(state.altitude_m));
        for (key, value) in [
            (
                "flow.speed",
                format!("{:.0}", f64::from(state.flow.mach) * air.sound_speed),
            ),
            ("flow.pressure", format!("{:.1}", air.pressure / 1000.0)),
            (
                "flow.temperature",
                format!("{:.0}", air.temperature - 273.15),
            ),
        ] {
            ui.label(RichText::new(tr.fill(key, &[("value", value)])).weak());
        }
        if let Some(key) = state.advice() {
            ui.add_space(6.0);
            ui.colored_label(ui.visuals().warn_fg_color, tr.t(key));
        }

        ui.separator();
        ui.heading(tr.t("section.materials"));
        if let Some(aircraft) = catalog.aircraft.get(state.aircraft) {
            for part in Part::ALL {
                let Some(m) = aircraft.material(part) else {
                    continue;
                };
                let key = match part {
                    Part::Fuselage => "part.fuselage",
                    Part::Wing => "part.wing",
                    Part::HTail => "part.htail",
                    Part::VTail => "part.vtail",
                    Part::Nacelle => "part.nacelle",
                };
                let reference = aircraft.material_ref(part);
                let name = if reference.estimated {
                    tr.fill("material.assumed", &[("name", m.name.clone())])
                } else {
                    m.name.clone()
                };
                let details = tr.fill(
                    "material.properties",
                    &[
                        ("density", m.density.value.to_string()),
                        ("modulus", m.youngs_modulus.value.to_string()),
                        ("strength", m.strength.value.to_string()),
                        ("conductivity", m.thermal_conductivity.value.to_string()),
                        ("heat", m.specific_heat.value.to_string()),
                    ],
                );
                ui.label(RichText::new(tr.t(key)).weak());
                ui.label(name)
                    .on_hover_text(format!("{details}\n\n{}", reference.source));
            }
        }
        if !catalog.errors.is_empty() {
            ui.separator();
            ui.colored_label(ui.visuals().error_fg_color, tr.t("error.files"));
            for e in &catalog.errors {
                ui.label(format!("{}: {}", e.origin, tr.data_error(&e.error)));
            }
        }
    }

    pub(super) fn view_panel(&mut self, ui: &mut egui::Ui, snapshot: Option<&Arc<Snapshot>>) {
        let tr = &self.translator;
        ui.heading(tr.t("section.view"));
        for (mode, key) in ViewMode::ALL {
            ui.selectable_value(&mut self.state.mode, mode, tr.t(key));
        }
        ui.add_space(6.0);
        self.legend(ui);
        ui.separator();
        match self.state.focus {
            Focus::Aircraft if self.state.mode == ViewMode::Stress => {
                self.stress_panel(ui, snapshot);
                ui.separator();
                self.mesh_panel(ui, snapshot.map(|s| &**s));
            }
            Focus::Aircraft => {
                self.slice_panel(ui);
                ui.separator();
                self.mesh_panel(ui, snapshot.map(|s| &**s));
            }
            Focus::Cabin(_) => self.cabin_panel(ui, snapshot),
            Focus::Engine(_) => self.engine_panel(ui),
        }
        ui.separator();
        let tr = &self.translator;
        if ui.button(tr.t("action.fit")).clicked() {
            self.view.refit();
        }
        ui.label(RichText::new(tr.t("hint.camera")).small().weak());
        if self.state.focus == Focus::Aircraft {
            ui.label(RichText::new(tr.t("hint.touch")).small().weak());
        }
    }

    /// Color scale with units for what is on screen.
    fn legend(&self, ui: &mut egui::Ui) {
        let (tr, state) = (&self.translator, &self.state);
        let air = atmosphere(f64::from(state.altitude_m));
        // Title, range in shown units and decimals.
        let scale: Option<(&str, (f32, f32), usize)> = match (state.focus, state.mode) {
            (_, ViewMode::Paint) => None,
            (Focus::Engine(_), mode) => self.craft.as_ref().map(|c| {
                let key = match mode {
                    ViewMode::Pressure => "legend.total_pressure",
                    ViewMode::Speed => "legend.speed",
                    ViewMode::Temperature => "legend.total_temperature",
                    ViewMode::Paint | ViewMode::Stress => "legend.stress",
                };
                (key, engine_range(mode, &engine_of(c, state)), 0)
            }),
            (_, ViewMode::Stress) => self
                .stress()
                .and_then(|r| r.outcome.ok())
                .map(|f| ("legend.stress", stress_range(&f.stress), 0)),
            (Focus::Cabin(_), ViewMode::Speed | ViewMode::Temperature) => {
                let field = self.view.cabin_field();
                field
                    .and_then(|f| cabin_values(state.mode, &f))
                    .map(|(values, _)| {
                        let range = typical_range(&values);
                        if state.mode == ViewMode::Speed {
                            ("legend.cabin_speed", range, 2)
                        } else {
                            ("legend.cabin_temperature", range, 1)
                        }
                    })
            }
            (_, mode) => {
                let (lo, hi) = state.flow_range();
                Some(match mode {
                    ViewMode::Speed => {
                        let a = air.sound_speed as f32;
                        ("legend.speed", (lo * a, hi * a), 0)
                    }
                    ViewMode::Temperature => {
                        let t = air.temperature as f32;
                        let celsius = |v: f32| v.mul_add(t, -273.15);
                        ("legend.temperature", (celsius(lo), celsius(hi)), 0)
                    }
                    ViewMode::Paint | ViewMode::Pressure | ViewMode::Stress => {
                        ("legend.pressure", (lo, hi), 1)
                    }
                })
            }
        };
        if let Some((key, (lo, hi), decimals)) = scale {
            ui.label(tr.t(key));
            color_bar(ui, |t| format!("{:.decimals$}", t.mul_add(hi - lo, lo)));
        } else if state.mode != ViewMode::Paint {
            ui.horizontal(|ui| {
                ui.spinner();
                ui.label(tr.t("status.computing"));
            });
        }
        if state.focus == Focus::Aircraft && state.mode == ViewMode::Temperature {
            ui.label(RichText::new(tr.t("hint.temperature")).small().weak());
        }
    }

    fn slice_panel(&mut self, ui: &mut egui::Ui) {
        let Self {
            translator: tr,
            state,
            craft,
            ..
        } = self;
        let painted = state.mode == ViewMode::Paint;
        if painted {
            ui.label(tr.t("hint.paint"));
            if !state.mesh.flow {
                return;
            }
        } else {
            ui.checkbox(&mut state.show_slice, tr.t("label.show_slice"));
        }
        ui.add_enabled_ui(state.show_slice || state.mesh.flow, |ui| {
            ui.label(tr.t("label.slice_axis"));
            for (axis, key) in ["axis.x", "axis.y", "axis.z"].into_iter().enumerate() {
                if ui.radio(state.slice.axis == axis, tr.t(key)).clicked() {
                    state.slice.axis = axis;
                    state.slice.position = 0.0;
                }
            }
            if let Some(a) = craft.as_ref().map(|c| &c.spec) {
                let (length, span) = (
                    a.fuselage.length.value as f32,
                    a.wing.semi_span.value as f32,
                );
                let range = [
                    -0.2 * length..=1.2 * length,
                    -1.1 * span..=1.1 * span,
                    -10.0..=15.0,
                ];
                let position = &mut state.slice.position;
                ui.label(tr.t("label.slice_position"));
                let range = range[state.slice.axis].clone();
                ui.add(
                    egui::Slider::new(position, range)
                        .suffix(" m")
                        .fixed_decimals(1),
                );
            }
        });
    }

    /// Choice of the computation grids, with their sizes.
    fn mesh_panel(&mut self, ui: &mut egui::Ui, snapshot: Option<&Snapshot>) {
        let stress = self.stress().and_then(|r| r.outcome.ok());
        let Self {
            translator: tr,
            state,
            ..
        } = self;
        ui.strong(tr.t("mesh.title"));
        if state.mode != ViewMode::Stress {
            ui.checkbox(&mut state.mesh.flow, tr.t("mesh.flow"));
            ui.checkbox(&mut state.mesh.steps, tr.t("mesh.steps"));
            if let Some(s) = snapshot.filter(|s| state.mesh.flow && s.cells > 0) {
                let key = match state.method {
                    Method::Fvm => "mesh.volumes",
                    Method::Fdm => "mesh.points",
                };
                ui.label(RichText::new(tr.t(key)).small().weak());
                let [x, y, z] = s.dims.map(|n| n.to_string());
                let spacing = format!("{:.2}", s.spacing);
                let values = [("x", x), ("y", y), ("z", z), ("spacing", spacing)];
                ui.label(RichText::new(tr.fill("mesh.flow_size", &values)).small());
            }
        }
        if matches!(state.mode, ViewMode::Paint | ViewMode::Stress) {
            ui.checkbox(&mut state.mesh.elements, tr.t("mesh.elements"));
            ui.checkbox(&mut state.mesh.inner, tr.t("mesh.inner"));
            let shown = state.mesh.elements || state.mesh.inner;
            match stress.filter(|_| shown) {
                Some(f) => {
                    let values = [
                        ("shells", (f.triangles.len() + f.inner.len()).to_string()),
                        ("beams", f.beams.len().to_string()),
                        ("nodes", f.nodes.len().to_string()),
                    ];
                    ui.label(RichText::new(tr.fill("mesh.element_count", &values)).small());
                }
                None if shown => {
                    ui.horizontal(|ui| {
                        ui.spinner();
                        ui.label(tr.t("status.computing"));
                    });
                }
                None => {}
            }
        }
    }

    pub(super) fn status_bar(&self, ui: &mut egui::Ui, snapshot: Option<&Snapshot>) {
        let tr = &self.translator;
        ui.horizontal_wrapped(|ui| {
            let Some(s) = snapshot else {
                ui.label(tr.t("status.idle"));
                return;
            };
            match &s.status {
                Status::Building => {
                    ui.spinner();
                    ui.label(tr.t("status.building"));
                }
                Status::Paused => drop(ui.label(tr.t("status.paused"))),
                Status::Running => drop(ui.label(tr.t("status.running"))),
                Status::Failed(_) => {
                    ui.colored_label(ui.visuals().error_fg_color, tr.t("status.failed"));
                }
            }
            let fps = 1.0 / ui.input(|i| i.stable_dt).max(1e-3);
            for (key, value) in [
                ("stat.step", s.step.to_string()),
                ("stat.residual", format!("{:.1e}", s.residual)),
                ("stat.lift", format!("{:.3}", s.forces.cl)),
                ("stat.speed", format!("{:.1}", s.steps_per_second)),
                ("stat.cells", format!("{:.2}", s.cells as f32 / 1e6)),
                ("stat.memory", format!("{:.2}", s.bytes as f64 / 1e9)),
                ("stat.fps", format!("{fps:.0}")),
            ] {
                ui.separator();
                ui.label(tr.fill(key, &[("value", value)]));
            }
        });
        if let Some(Status::Failed(e)) = snapshot.map(|s| &s.status) {
            ui.colored_label(ui.visuals().error_fg_color, tr.sim_error(e));
        }
    }
}

/// Vertical color scale with labels at five positions.
fn color_bar(ui: &mut egui::Ui, label: impl Fn(f32) -> String) {
    const STEPS: usize = 64;
    let (rect, _) = ui.allocate_exact_size(egui::vec2(90.0, 150.0), Sense::hover());
    let bar = egui::Rect::from_min_size(rect.min + egui::vec2(2.0, 7.0), egui::vec2(18.0, 136.0));
    let y = |t: f32| egui::lerp(bar.bottom()..=bar.top(), t);
    let mut mesh = egui::Mesh::default();
    for i in 0..=STEPS {
        let t = i as f32 / STEPS as f32;
        let [r, g, b] = color(t).map(|c| (c * 255.0).round() as u8);
        for x in [bar.left(), bar.right()] {
            mesh.colored_vertex(egui::pos2(x, y(t)), Color32::from_rgb(r, g, b));
        }
        if i > 0 {
            let n = 2 * i as u32;
            mesh.add_triangle(n - 2, n - 1, n);
            mesh.add_triangle(n - 1, n + 1, n);
        }
    }
    ui.painter().add(mesh);
    for t in [0.0, 0.25, 0.5, 0.75, 1.0] {
        ui.painter().text(
            egui::pos2(bar.right() + 8.0, y(t)),
            egui::Align2::LEFT_CENTER,
            label(t),
            egui::FontId::proportional(12.0),
            ui.visuals().text_color(),
        );
    }
}
