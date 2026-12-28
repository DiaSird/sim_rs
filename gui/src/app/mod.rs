//! Window layout and the link between the controls and the simulations.

mod inspect;
pub mod layers;
mod panels;
mod state;
mod tour;
mod view;

use crate::flight::FlightPage;
use crate::i18n::{Language, Translator};
use crate::pilot::PilotPage;
use crate::style;
use crate::theory::TheoryPage;
use eframe::egui;
use sim_core::aircraft::{AircraftSpec, Catalog};
use sim_core::geometry::{SurfaceModel, build_surface};
use sim_core::sim::{Command, SimConfig, SimHandle, Snapshot, Status};
use sim_core::structure::{Request, StressResult, StructureHandle};
use state::UiState;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use view::View;

/// Folder with additional aircraft files, relative to the working directory.
const EXTRA_AIRCRAFT: &str = "aircraft";
/// The start-up of the flow is too far from steady to load the structure with it.
const SETTLED: u64 = 200;

/// Keeps a snapshot only if it belongs to the current settings.
fn current(snapshot: Option<Arc<Snapshot>>, config_id: u64) -> Option<Arc<Snapshot>> {
    snapshot.filter(|s| s.config_id == config_id)
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Page {
    Flow,
    Flight,
    Pilot,
    Theory,
}

/// The selected aircraft and its outer surface.
struct Craft {
    /// Changes with every selection.
    id: u64,
    spec: Arc<AircraftSpec>,
    surface: Arc<SurfaceModel>,
}

/// What the last stress analysis was asked for.
#[derive(Clone, PartialEq)]
struct Asked {
    id: u64,
    step: u64,
    settings: (f32, f32, sim_core::structure::LoadChoice),
}

pub struct App {
    page: Page,
    flight: FlightPage,
    pilot: PilotPage,
    /// Page whose computations are running.
    computing: Page,
    theory: TheoryPage,
    catalog: Catalog,
    craft: Option<Craft>,
    sim: SimHandle,
    structure: StructureHandle,
    asked: Option<Asked>,
    /// Result that was the latest when the pending analysis was requested.
    answered: Option<StressResult>,
    waiting: bool,
    state: UiState,
    translator: Translator,
    config_id: u64,
    view: View,
    tour: Option<tour::Tour>,
    /// When the tour ended.
    closing: Option<std::time::Instant>,
}

impl App {
    /// `tour` is a folder for pictures of the main views, and the names of those to take.
    pub fn new(
        cc: &eframe::CreationContext<'_>,
        tour: Option<(PathBuf, Vec<String>)>,
    ) -> Result<Self, String> {
        style::apply(&cc.egui_ctx);
        let gpu = cc
            .wgpu_render_state
            .clone()
            .ok_or("wgpu is not available")?;
        let repaint = || {
            let ctx = cc.egui_ctx.clone();
            move || ctx.request_repaint()
        };
        let extra = Path::new(EXTRA_AIRCRAFT);
        let mut app = Self {
            page: Page::Flow,
            flight: FlightPage::new(gpu.clone()),
            pilot: PilotPage::new(Some(gpu.clone())),
            computing: Page::Flow,
            theory: TheoryPage::new(gpu.clone()),
            catalog: Catalog::load(extra.is_dir().then_some(extra)),
            craft: None,
            sim: SimHandle::spawn(repaint()),
            structure: StructureHandle::spawn(repaint()),
            asked: None,
            answered: None,
            waiting: false,
            state: UiState::default(),
            translator: Translator::new(Language::default()),
            config_id: 0,
            view: View::new(gpu),
            tour: tour.map(|(dir, only)| tour::Tour::new(dir, &only)),
            closing: None,
        };
        app.sim.send(Command::SetSlice(app.state.slice));
        app.select_aircraft();
        app.configure();
        Ok(app)
    }

    fn select_aircraft(&mut self) {
        let id = self.craft.as_ref().map_or(1, |c| c.id + 1);
        self.craft = self
            .catalog
            .aircraft
            .get(self.state.aircraft)
            .map(|spec| Craft {
                id,
                spec: Arc::new(spec.clone()),
                surface: Arc::new(build_surface(spec)),
            });
        self.asked = None;
        self.state.focus = state::Focus::Aircraft;
    }

    fn configure(&mut self) {
        self.config_id += 1;
        let Some(craft) = &self.craft else { return };
        let config = SimConfig {
            aircraft: (*craft.spec).clone(),
            method: self.state.method,
            domain: self.state.domain,
            cells: self.state.quality.target_cells(),
            extent: self.state.quality.extent(),
            flow: self.state.flow,
        };
        self.sim.send(Command::Configure {
            id: self.config_id,
            config: Box::new(config),
        });
        self.sim.send(Command::Run(self.state.running));
    }

    /// Sends the differences between the old and the new settings to the simulation.
    fn apply_changes(&mut self, old: &UiState) {
        if let Some(quantity) = self.state.mode.quantity() {
            self.state.slice.quantity = quantity;
        }
        if old.aircraft != self.state.aircraft {
            self.select_aircraft();
        }
        let new = &self.state;
        if old.slice != new.slice {
            self.sim.send(Command::SetSlice(new.slice));
        }
        let grid = |s: &UiState| (s.aircraft, s.method, s.domain, s.quality);
        if grid(old) != grid(new) {
            self.configure();
            return;
        }
        if old.flow != new.flow {
            self.sim.send(Command::SetFlow(new.flow));
        }
        if old.running != new.running {
            self.sim.send(Command::Run(new.running));
        }
    }

    /// Requests a stress analysis when the shown one is out of date and none is running.
    fn update_stress(&mut self, snapshot: Option<&Arc<Snapshot>>) {
        let latest = self.structure.latest();
        let same = |a: &Option<StressResult>, b: &Option<StressResult>| match (a, b) {
            (Some(a), Some(b)) => match (&a.outcome, &b.outcome) {
                (Ok(x), Ok(y)) => a.id == b.id && Arc::ptr_eq(x, y),
                (Err(_), Err(_)) => a.id == b.id,
                _ => false,
            },
            (None, None) => true,
            _ => false,
        };
        if self.waiting && !same(&latest, &self.answered) {
            self.waiting = false;
        }
        let (Some(craft), Some(s)) = (&self.craft, snapshot) else {
            return;
        };
        if !self.state.shows_structure() || self.waiting || s.exposed.is_empty() {
            return;
        }
        let mut loads = self.state.loads;
        loads.air &= s.step >= SETTLED;
        let asked = Asked {
            id: craft.id,
            step: if loads.air { s.step } else { 0 },
            settings: (self.state.altitude_m, self.state.flow.mach, loads),
        };
        if self.asked.as_ref() == Some(&asked) {
            return;
        }
        self.structure.send(Request {
            id: craft.id,
            aircraft: Arc::clone(&craft.spec),
            surface: Arc::clone(&craft.surface),
            exposed: Arc::clone(&s.exposed),
            state: s.surface.clone(),
            mach: f64::from(self.state.flow.mach),
            altitude: f64::from(self.state.altitude_m),
            loads,
        });
        self.asked = Some(asked);
        self.answered = latest;
        self.waiting = true;
    }

    /// Latest stress analysis of the current aircraft.
    fn stress(&self) -> Option<StressResult> {
        let id = self.craft.as_ref()?.id;
        self.structure.latest().filter(|r| r.id == id)
    }
}

impl eframe::App for App {
    fn raw_input_hook(&mut self, _ctx: &egui::Context, raw: &mut egui::RawInput) {
        if let Some(tour) = &self.tour {
            tour.input(raw);
        }
    }

    fn ui(&mut self, ui: &mut egui::Ui, frame: &mut eframe::Frame) {
        let old = self.state.clone();
        let snapshot = current(self.sim.latest(), self.config_id);
        if self.page == Page::Flow {
            self.update_stress(snapshot.as_ref());
            let stress = self.stress();
            if let Some(craft) = &self.craft {
                self.view
                    .paint(ui, craft, &self.state, snapshot.as_ref(), stress.as_ref());
            }
        }
        if self.page != Page::Flow {
            let fill = ui.visuals().panel_fill;
            ui.painter().rect_filled(ui.max_rect(), 0.0, fill);
        }
        egui::Panel::top("toolbar")
            .frame(style::glass())
            .show_separator_line(false)
            .show(ui, |ui| self.toolbar(ui));
        match self.page {
            Page::Flow => self.flow_page(ui, snapshot.as_ref()),
            Page::Flight => {
                if let Some(craft) = &self.craft {
                    self.flight.show(ui, &self.translator, &craft.spec);
                }
            }
            Page::Pilot => {
                if let Some(craft) = &self.craft {
                    self.pilot.show(ui, &self.translator, &craft.spec);
                }
            }
            Page::Theory => {
                let state = &self.state;
                if let Some(craft) = &self.craft {
                    let live = snapshot.as_deref().filter(|s| s.step >= SETTLED);
                    self.theory
                        .show(ui, &self.translator, &craft.spec, &state.flow, live);
                }
            }
        }
        // A failed run stops itself.
        if matches!(snapshot.map(|s| s.status.clone()), Some(Status::Failed(_))) {
            self.state.running = false;
        }
        if let Some(mut tour) = self.tour.take() {
            if tour.advance(self, ui.ctx(), frame.info().cpu_usage) {
                self.tour = Some(tour);
            } else {
                self.closing = Some(std::time::Instant::now());
            }
        }
        if self.computing != self.page {
            self.change_page();
        }
        self.apply_changes(&old);
        // Leave time for the last picture to be written.
        if let Some(since) = self.closing {
            ui.ctx().request_repaint();
            if since.elapsed().as_secs() >= 2 {
                ui.ctx().send_viewport_cmd(egui::ViewportCommand::Close);
            }
        }
    }
}

impl App {
    /// Only one flow is computed at a time, because each would slow the other down.
    fn change_page(&mut self) {
        let from = std::mem::replace(&mut self.computing, self.page);
        if self.page == Page::Pilot {
            self.state.running = false;
            self.pilot.resume();
        } else if from == Page::Pilot {
            self.pilot.pause();
        }
    }

    fn flow_page(&mut self, ui: &mut egui::Ui, snapshot: Option<&Arc<Snapshot>>) {
        egui::Panel::bottom("status")
            .frame(style::glass())
            .show_separator_line(false)
            .show(ui, |ui| self.status_bar(ui, snapshot.map(|s| &**s)));
        egui::Panel::left("flow")
            .frame(style::glass())
            .show_separator_line(false)
            .default_size(250.0)
            .show(ui, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| self.flow_panel(ui));
            });
        egui::Panel::right("view")
            .frame(style::glass())
            .show_separator_line(false)
            .default_size(250.0)
            .show(ui, |ui| {
                egui::ScrollArea::vertical().show(ui, |ui| self.view_panel(ui, snapshot));
            });
        egui::CentralPanel::no_frame().show(ui, |ui| {
            if let Some(craft) = &self.craft {
                self.view
                    .interact(ui, craft, &mut self.state, &self.translator);
            }
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::fluid::{Forces, SurfaceState};

    #[test]
    fn stale_snapshot_is_ignored() {
        let snapshot = Arc::new(Snapshot {
            config_id: 1,
            status: Status::Paused,
            model: None,
            exposed: Arc::default(),
            walls: Arc::default(),
            spacing: 0.0,
            dims: [0; 3],
            surface: SurfaceState::default(),
            slice: None,
            step: 0,
            residual: 0.0,
            forces: Forces::default(),
            steps_per_second: 0.0,
            cells: 0,
            bytes: 0,
        });
        assert!(current(Some(Arc::clone(&snapshot)), 1).is_some());
        assert!(current(Some(snapshot), 2).is_none());
    }
}
