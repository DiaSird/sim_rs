//! Page that shows how far the solvers are from known solutions.

use crate::i18n::Translator;
use crate::plot::{Line, chart};
use crate::theory_view::TheoryView;
use eframe::egui::{self, RichText};
use eframe::egui_wgpu::RenderState;
use sim_core::aircraft::AircraftSpec;
use sim_core::flight::AeroModel;
use sim_core::fluid::Freestream;
use sim_core::sim::{Method, Snapshot};
use sim_core::theory::{Case, Comparison, TheoryError, compare};
use std::sync::mpsc::{Receiver, channel};

type Outcome = Result<Comparison, TheoryError>;

struct Running {
    case: Case,
    method: Method,
    result: Receiver<Outcome>,
}

#[derive(Default)]
pub struct TheoryPage {
    /// Finished cases. Structure and cavity cases are stored under FDM.
    done: Vec<(Case, Method, Outcome)>,
    running: Option<Running>,
    /// Cases still to run, last first.
    queue: Vec<(Case, Method)>,
    fvm: bool,
    /// Missing in tests, which run without a window.
    pub view: Option<TheoryView>,
    /// Case to scroll to in the next frame.
    pub find: Option<Case>,
}

/// Translation keys of a case: title, explanation and axes.
const fn keys(case: Case) -> [&'static str; 3] {
    match case {
        Case::ShockTube => [
            "case.shock_tube",
            "case.shock_tube_text",
            "case.shock_tube_axes",
        ],
        Case::Sphere => ["case.sphere", "case.sphere_text", "case.sphere_axes"],
        Case::Hole => ["case.hole", "case.hole_text", "case.hole_axes"],
        Case::Cylinder => ["case.cylinder", "case.cylinder_text", "case.cylinder_axes"],
        Case::Cavity => ["case.cavity", "case.cavity_text", "case.cavity_axes"],
    }
}

/// Theory and simulation for the aircraft in flight, as (key, theory, computed, decimals).
fn aircraft_rows(
    spec: &AircraftSpec,
    flow: &Freestream,
    s: &Snapshot,
) -> [(&'static str, f64, f64, usize); 3] {
    let mach = f64::from(flow.mach);
    let d = AeroModel::new(spec).derivatives(mach);
    let lift = d
        .lift_alpha
        .mul_add(f64::from(flow.alpha_deg).to_radians(), d.lift_0);
    let ram = (0.2 * mach).mul_add(mach, 1.0);
    let stagnation = (ram.powf(3.5) - 1.0) / (0.7 * mach * mach);
    let largest = |v: &[Vec<f32>]| f64::from(v.iter().flatten().copied().fold(f32::MIN, f32::max));
    [
        ("live.lift", lift, f64::from(s.forces.cl), 3),
        ("live.stagnation", stagnation, largest(&s.surface.cp), 2),
        ("live.temperature", ram, largest(&s.surface.temperature), 3),
    ]
}

impl TheoryPage {
    pub fn new(gpu: RenderState) -> Self {
        Self {
            view: Some(TheoryView::new(gpu)),
            ..Self::default()
        }
    }

    const fn method(&self, case: Case) -> Method {
        if self.fvm && case.uses_flow_method() {
            Method::Fvm
        } else {
            Method::Fdm
        }
    }

    fn poll(&mut self, ctx: &egui::Context) {
        if let Some(r) = &self.running
            && let Ok(outcome) = r.result.try_recv()
        {
            self.done.retain(|d| (d.0, d.1) != (r.case, r.method));
            self.done.push((r.case, r.method, outcome));
            if let Some(view) = &mut self.view {
                view.forget(r.case);
            }
            self.running = None;
        }
        if self.running.is_none()
            && let Some((case, method)) = self.queue.pop()
        {
            let (sender, result) = channel();
            let ctx = ctx.clone();
            // One case at a time, because each already uses every processor core.
            std::thread::spawn(move || {
                // The page may have been closed in the meantime.
                let _ = sender.send(compare(case, method));
                ctx.request_repaint();
            });
            self.running = Some(Running {
                case,
                method,
                result,
            });
        }
    }

    pub fn run_all(&mut self) {
        for case in Case::ALL {
            self.enqueue(case);
        }
    }

    /// Cases with a result.
    pub const fn finished(&self) -> usize {
        self.done.len()
    }

    fn enqueue(&mut self, case: Case) {
        let job = (case, self.method(case));
        let busy = self
            .running
            .as_ref()
            .is_some_and(|r| (r.case, r.method) == job);
        if !busy && !self.queue.contains(&job) {
            self.queue.insert(0, job);
        }
    }

    pub fn show(
        &mut self,
        ui: &mut egui::Ui,
        tr: &Translator,
        spec: &AircraftSpec,
        flow: &Freestream,
        live: Option<&Snapshot>,
    ) {
        self.poll(ui.ctx());
        egui::CentralPanel::default().show(ui, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| {
                self.header(ui, tr);
                live_section(ui, tr, spec, flow, live);
                ui.separator();
                ui.columns(2, |columns| {
                    for (i, case) in Case::ALL.into_iter().enumerate() {
                        self.case(&mut columns[i % 2], tr, case);
                    }
                });
            });
        });
    }

    fn header(&mut self, ui: &mut egui::Ui, tr: &Translator) {
        ui.heading(tr.t("theory_page.title"));
        ui.label(tr.t("theory_page.intro"));
        ui.horizontal(|ui| {
            ui.label(tr.t("label.method"));
            ui.selectable_value(&mut self.fvm, false, "FDM");
            ui.selectable_value(&mut self.fvm, true, "FVM");
            if ui.button(tr.t("theory_page.run_all")).clicked() {
                self.run_all();
            }
            if let Some(view) = &mut self.view {
                ui.separator();
                ui.checkbox(&mut view.difference, tr.t("field.show_difference"));
            }
        });
        ui.separator();
    }

    fn case(&mut self, ui: &mut egui::Ui, tr: &Translator, case: Case) {
        let method = self.method(case);
        let [title, text, axes] = keys(case);
        if self.find == Some(case) {
            self.find = None;
            let now = egui::style::ScrollAnimation::none();
            ui.scroll_to_cursor_animation(Some(egui::Align::TOP), now);
        }
        ui.push_id(title, |ui| {
            ui.horizontal(|ui| {
                ui.strong(tr.t(title));
                let busy = self
                    .running
                    .as_ref()
                    .is_some_and(|r| (r.case, r.method) == (case, method))
                    || self.queue.contains(&(case, method));
                if busy {
                    ui.spinner();
                } else if ui.small_button(tr.t("theory_page.run")).clicked() {
                    self.enqueue(case);
                }
            });
            ui.label(RichText::new(tr.t(text)).weak());
            match self
                .done
                .iter()
                .find(|d| (d.0, d.1) == (case, method))
                .map(|d| &d.2)
            {
                Some(Ok(c)) => {
                    let error = format!("{:.1}", 100.0 * c.error());
                    ui.label(tr.fill("theory_page.error", &[("value", error)]));
                    let lines = [
                        Line {
                            name: tr.t("theory_page.theory"),
                            points: c.theory.clone(),
                        },
                        Line {
                            name: tr.t("theory_page.computed"),
                            points: c.computed.clone(),
                        },
                    ];
                    if let Some(view) = &mut self.view {
                        view.show(ui, tr, case, method, &c.field);
                    }
                    chart(ui, tr.t(axes), &lines, 1e-3, 150.0);
                }
                Some(Err(e)) => {
                    let message = match e {
                        TheoryError::Flow(e) => tr.sim_error(e),
                        TheoryError::Structure(e) => tr.structure_error(*e).to_owned(),
                    };
                    ui.colored_label(ui.visuals().error_fg_color, message);
                }
                None => {
                    ui.label(RichText::new(tr.t("theory_page.not_run")).weak());
                }
            }
            ui.add_space(14.0);
        });
    }
}

fn live_section(
    ui: &mut egui::Ui,
    tr: &Translator,
    spec: &AircraftSpec,
    flow: &Freestream,
    live: Option<&Snapshot>,
) {
    ui.strong(tr.fill("live.title", &[("name", spec.name.clone())]));
    let Some(s) = live else {
        ui.label(RichText::new(tr.t("live.missing")).weak());
        return;
    };
    egui::Grid::new("live")
        .striped(true)
        .num_columns(4)
        .spacing([28.0, 6.0])
        .show(ui, |ui| {
            ui.label("");
            for key in [
                "theory_page.theory",
                "theory_page.computed",
                "theory_page.difference",
            ] {
                ui.label(RichText::new(tr.t(key)).weak());
            }
            ui.end_row();
            for (key, theory, computed, digits) in aircraft_rows(spec, flow, s) {
                ui.label(tr.t(key));
                ui.label(format!("{theory:.digits$}"));
                ui.label(format!("{computed:.digits$}"));
                ui.label(format!("{:+.0} %", 100.0 * (computed / theory - 1.0)));
                ui.end_row();
            }
        });
    ui.label(RichText::new(tr.t("live.scope")).small().weak());
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn queued_cases_run_one_after_another() {
        let ctx = egui::Context::default();
        let mut page = TheoryPage::default();
        page.enqueue(Case::Cylinder);
        page.enqueue(Case::Hole);
        page.enqueue(Case::Hole);
        assert_eq!(page.queue.len(), 2);
        let start = std::time::Instant::now();
        while page.done.len() < 2 {
            page.poll(&ctx);
            assert!(start.elapsed().as_secs() < 60);
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        assert_eq!(page.done[0].0, Case::Cylinder);
        assert!(page.done.iter().all(|d| d.2.is_ok()));
    }
}
