//! Drives the window through its main views and saves pictures of them for the documentation.
//!
//! Started with `sim_gui --tour DIR`. Parts are opened with simulated clicks, so the tour also
//! checks that the views can be reached.

use super::state::{Focus, MeshChoice, ViewMode};
use super::{App, Page};
use crate::flight_view::Show;
use crate::i18n::{Language, Translator};
use crate::pilot::{Flight, Shown, Tab};
use eframe::egui::{self, Event, Modifiers, PointerButton, Pos2, Vec2};
use sim_core::flight::Phase;
use sim_core::sim::{Method, Quantity};
use sim_core::theory::Case;
use std::path::{Path, PathBuf};
use std::time::Instant;

/// Frames for the layout to settle before a picture is taken.
const SETTLE: u32 = 30;
/// Frames in which a simulated click is moved to its place, pressed and released.
const CLICK: [u32; 3] = [6, 8, 10];
/// Seconds before a view counts as failed.
const PATIENCE: u64 = 400;
const FLOW_STEPS: u64 = 1500;

const STEPS: [&str; 24] = [
    "overview",
    "elements",
    "fdm_grid",
    "pressure",
    "speed",
    "temperature",
    "fvm_grid",
    "stress",
    "cabin",
    "engine",
    "flight",
    "attitude",
    "transfer",
    "takeoff",
    "landing",
    "route_takeoff",
    "route_cruise",
    "route_landing",
    "pilot",
    "pilot_stress",
    "theory",
    "theory_structure",
    "theory_difference",
    "japanese",
];

pub struct Tour {
    dir: PathBuf,
    steps: Vec<&'static str>,
    step: usize,
    frame: u32,
    since: Instant,
    click: Option<Pos2>,
}

fn save(path: &Path, image: &egui::ColorImage) -> Result<(), image::ImageError> {
    let [w, h] = image.resolution().map(|v| v as u32);
    let rgb: Vec<u8> = image
        .pixels()
        .iter()
        .flat_map(|p| [p.r(), p.g(), p.b()])
        .collect();
    image::save_buffer(path, &rgb, w, h, image::ColorType::Rgb8)
}

impl Tour {
    /// Takes the named pictures, or all if there are no names.
    pub fn new(dir: PathBuf, only: &[String]) -> Self {
        let wanted = |s: &&str| only.is_empty() || only.iter().any(|o| o == s);
        Self {
            dir,
            steps: STEPS.into_iter().filter(wanted).collect(),
            step: 0,
            frame: 0,
            since: Instant::now(),
            click: None,
        }
    }

    /// Replaces the user's input, so that a moving mouse does not disturb the pictures.
    pub fn input(&self, raw: &mut egui::RawInput) {
        raw.events.clear();
        let Some(pos) = self.click else { return };
        let button = |pressed| Event::PointerButton {
            pos,
            button: PointerButton::Primary,
            pressed,
            modifiers: Modifiers::NONE,
        };
        raw.events.extend(match self.frame {
            f if f == CLICK[0] => Some(Event::PointerMoved(pos)),
            f if f == CLICK[1] => Some(button(true)),
            f if f == CLICK[2] => Some(button(false)),
            _ => None,
        });
    }

    fn enter(&mut self, app: &mut App) {
        self.click = None;
        let state = &mut app.state;
        match self.steps[self.step] {
            "elements" => {
                state.mesh.elements = true;
                state.mesh.inner = true;
            }
            "fdm_grid" => {
                state.method = Method::Fdm;
                state.running = true;
                state.mode = ViewMode::Pressure;
                state.mesh = MeshChoice {
                    flow: true,
                    ..MeshChoice::default()
                };
                state.slice.axis = 1;
                state.slice.position = 0.0;
            }
            "fvm_grid" => {
                state.method = Method::Fvm;
                state.running = true;
                state.mode = ViewMode::Pressure;
                state.mesh = MeshChoice {
                    flow: true,
                    steps: true,
                    ..MeshChoice::default()
                };
                state.slice.axis = 1;
                state.slice.position = 0.0;
            }
            "pressure" => {
                app.view.camera = None;
                state.mesh = MeshChoice::default();
                state.method = Method::Fvm;
                state.running = true;
                state.mode = ViewMode::Pressure;
            }
            "speed" => {
                state.mode = ViewMode::Speed;
                state.slice.axis = 2;
                state.slice.position = -1.0;
            }
            "temperature" => {
                state.mode = ViewMode::Temperature;
                state.slice.axis = 1;
                state.slice.position = 0.0;
            }
            "stress" => {
                app.view.camera = None;
                state.mesh = MeshChoice::default();
                state.running = false;
                state.mode = ViewMode::Stress;
            }
            "cabin" => {
                state.mode = ViewMode::Temperature;
                self.click = app.craft.as_ref().and_then(|c| app.view.place_of(c, true));
            }
            "engine" => {
                state.focus = Focus::Aircraft;
            }
            "flight" => {
                state.focus = Focus::Aircraft;
                app.page = Page::Flight;
            }
            "attitude" | "transfer" => {
                app.page = Page::Flight;
                let show = if self.steps[self.step] == "attitude" {
                    Show::Aircraft
                } else {
                    Show::Transfer
                };
                if let Some(view) = &mut app.flight.view {
                    view.show = show;
                }
            }
            "takeoff" | "landing" => {
                app.page = Page::Flight;
                if let Some(view) = &mut app.flight.view {
                    view.show = Show::Chase;
                }
            }
            "route_takeoff" | "route_cruise" | "route_landing" => {
                app.page = Page::Pilot;
                app.pilot.look.shown = Shown::Pressure;
                app.pilot.look.slice = None;
                app.pilot.tab = match self.steps[self.step] {
                    "route_cruise" => Tab::Control,
                    _ => Tab::Air,
                };
            }
            "pilot" => {
                app.page = Page::Pilot;
                app.pilot.look.slice = Some(0);
            }
            "pilot_stress" => {
                app.page = Page::Pilot;
                app.pilot.look.shown = Shown::Stress;
                app.pilot.look.mesh = true;
            }
            "theory" => {
                app.page = Page::Theory;
                app.theory.run_all();
            }
            "theory_structure" => app.theory.find = Some(Case::Hole),
            "theory_difference" => {
                if let Some(view) = &mut app.theory.view {
                    view.difference = true;
                }
            }
            "japanese" => {
                app.page = Page::Flow;
                state.mode = ViewMode::Pressure;
                app.translator = Translator::new(Language::Japanese);
            }
            _ => {}
        }
    }

    /// Looks from the side at the grid near the nose.
    fn close_up(app: &mut App) {
        if let (Some(camera), Some(craft)) = (&mut app.view.camera, &app.craft) {
            let length = craft.surface.length;
            camera.target = glam::Vec3::new(0.12 * length, 0.0, 0.0);
            camera.distance = 0.55 * length;
            camera.yaw = -1.45;
            camera.pitch = 0.12;
        }
    }

    fn ready(&self, app: &App) -> bool {
        let snapshot = super::current(app.sim.latest(), app.config_id);
        let slice = |quantity| {
            let shown = snapshot.as_ref().and_then(|s| s.slice.as_ref());
            shown.is_some_and(|s| s.quantity == quantity)
        };
        match self.steps[self.step] {
            "pressure" => {
                slice(Quantity::Pressure) && snapshot.as_ref().is_some_and(|s| s.step >= FLOW_STEPS)
            }
            "elements" => app.stress().is_some_and(|s| s.outcome.is_ok()),
            "fdm_grid" | "fvm_grid" => {
                slice(Quantity::Pressure) && snapshot.as_ref().is_some_and(|s| s.step >= 400)
            }
            "route_takeoff" | "route_cruise" | "route_landing" => app.pilot.settled(),
            "pilot" => app.pilot.computed().is_some_and(|t| t >= 2.0),
            "pilot_stress" => app.pilot.computed().is_some_and(|t| t >= 5.0),
            "speed" => slice(Quantity::Speed),
            "temperature" => slice(Quantity::Temperature),
            "stress" => {
                let loaded = app.asked.as_ref().is_some_and(|a| a.step >= FLOW_STEPS);
                loaded && !app.waiting && app.stress().is_some_and(|s| s.outcome.is_ok())
            }
            "cabin" => {
                let time = app.view.cabin_field().map_or(0.0, |f| f.time);
                matches!(app.state.focus, Focus::Cabin(_)) && time >= 300.0
            }
            "engine" => matches!(app.state.focus, Focus::Engine(_)),
            "flight" => app.flight.time() >= 480.0,
            "attitude" | "transfer" => app.flight.time() > 0.0,
            "theory" => app.theory.finished() == Case::ALL.len(),
            _ => snapshot.is_some(),
        }
    }

    /// Called at the end of every frame. Returns `false` when the tour is over.
    pub fn advance(&mut self, app: &mut App, ctx: &egui::Context, busy: Option<f32>) -> bool {
        ctx.request_repaint();
        let Some(&name) = self.steps.get(self.step) else {
            return false;
        };
        if self.frame == 0 {
            self.since = Instant::now();
            self.enter(app);
        }
        if name == "engine" && self.frame == CLICK[0] - 2 {
            self.click = app.craft.as_ref().and_then(|c| app.view.place_of(c, false));
        }
        if let Some(craft) = app.craft.as_ref().filter(|_| self.frame == 2) {
            let pilot = &mut app.pilot;
            let mut open = |flight, to| pilot.open(ctx, &craft.spec, flight, to);
            match name {
                "route_takeoff" => open(Flight::Route(0), Some((Phase::Climb, 0.0))),
                "route_cruise" => open(Flight::Route(1), Some((Phase::Climb, 640.0))),
                "route_landing" => open(Flight::Route(2), Some((Phase::Approach, 260.0))),
                "pilot" => open(Flight::Free, None),
                "flight" => app.flight.start_demo(&craft.spec),
                "takeoff" => app.flight.skip_to(&craft.spec, Phase::Climb, 3.0),
                "landing" => app.flight.skip_to(&craft.spec, Phase::Flare, 0.0),
                _ => {}
            }
        }
        // The stick stays in the middle until there is a level flight to compare with.
        if app.pilot.computed().is_some() {
            match name {
                "pilot" => app.pilot.hold(Some([0.4, 0.8, 0.0])),
                "pilot_stress" => app.pilot.hold(Some([1.0, 0.0, 0.0])),
                _ => {}
            }
        }
        if name.ends_with("_grid") && self.frame == 2 {
            Self::close_up(app);
        }
        self.frame += 1;
        let late = self.since.elapsed().as_secs() > PATIENCE;
        if self.frame < SETTLE || !(late || self.ready(app)) {
            // Count on only while something happens in fixed frames.
            self.frame = self.frame.min(SETTLE - 1);
            return true;
        }
        if late {
            eprintln!("{name}: not ready after {PATIENCE} s");
        }
        let path = self.dir.join(format!("{name}.png"));
        let fps = 1.0 / ctx.input(|i| i.stable_dt);
        let work = 1000.0 * busy.unwrap_or(0.0);
        let time = self.since.elapsed().as_secs_f32();
        println!("{name}: {time:.1} s, {fps:.0} fps, {work:.1} ms of work per frame");
        ctx.request_screenshot(move |image| {
            if let Err(e) = save(&path, &image) {
                eprintln!("{}: {e}", path.display());
            }
        });
        self.step += 1;
        self.frame = 0;
        self.step < self.steps.len()
    }
}

impl super::View {
    /// Screen position of a visible spot on the fuselage or on an engine.
    fn place_of(&self, craft: &super::Craft, fuselage: bool) -> Option<Pos2> {
        let (n, f) = (&craft.spec.nacelle, &craft.spec.fuselage);
        let at = |x: f64, y: f64, z: f64| glam::Vec3::new(x as f32, y as f32, z as f32);
        let middle = n.length.value.mul_add(0.5, n.x.value);
        let spots = if fuselage {
            vec![at(0.36 * f.length.value, 0.0, 0.0)]
        } else {
            vec![
                at(middle, n.y.value, n.z.value),
                at(middle, -n.y.value, n.z.value),
            ]
        };
        let wanted = |part: usize| (part == 0) == fuselage;
        spots.into_iter().find_map(|spot| {
            let hit = self.hit_towards(craft, spot)?;
            wanted(hit).then(|| self.on_screen(spot))
        })
    }

    fn on_screen(&self, point: glam::Vec3) -> Pos2 {
        let p = self.view_proj.project_point3(point);
        let unit = Vec2::new(f32::midpoint(p.x, 1.0), f32::midpoint(-p.y, 1.0));
        self.full.min + unit * self.full.size()
    }
}
