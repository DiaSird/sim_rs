//! The 3D view: what is drawn, the camera and clicks on parts.

use super::Craft;
use super::layers::{
    FUSELAGE, darken_ends, interior, overlay, paint_look, part_color, pick, stress_range,
};
use super::state::{Focus, UiState, ViewMode};
use crate::camera::OrbitCamera;
use crate::colormap::rgba;
use crate::i18n::Translator;
use crate::render::mesh::{Mesh, SmoothBody, style};
use crate::render::viewport::Canvas;
use crate::render::{Layer, Look, cabin, field, grid, light};
use eframe::egui::{self, Color32, Sense};
use eframe::egui_wgpu;
use glam::{Mat4, Vec2, Vec3, Vec4};
use sim_core::detail::{CabinField, CabinHandle};
use sim_core::flight::atmosphere;
use sim_core::geometry::Part;
use sim_core::sim::Snapshot;
use sim_core::structure::{StressField, StressResult};
use std::sync::Arc;

/// Identifies what the layers currently hold.
#[derive(PartialEq)]
struct Shown {
    craft: u64,
    state: UiState,
    snapshot: usize,
    stress: usize,
    cabin: usize,
}

/// Identifies the lines that are shown. They change less often than the colors.
#[derive(PartialEq)]
struct ShownLines {
    craft: u64,
    state: UiState,
    /// Configuration and place of the flow grid.
    grid: (u64, usize, u32),
    stress: usize,
}

const EDGE: [u8; 4] = [14, 22, 36, 150];
/// Edges of a skin through which the inner structure can be seen.
const FAINT: [u8; 4] = [170, 190, 220, 60];

pub struct View {
    pub(super) camera: Option<OrbitCamera>,
    /// Focus and aircraft the camera was set up for.
    framed: Option<(u64, Focus)>,
    canvas: Canvas,
    shown: Option<Shown>,
    lines: Option<ShownLines>,
    body: Option<(u64, SmoothBody)>,
    /// Free area between the panels, from the previous frame.
    central: Option<egui::Rect>,
    pub(super) full: egui::Rect,
    pub(super) view_proj: Mat4,
    pub cabin: Option<(u64, CabinHandle)>,
}

fn address<T>(value: Option<&Arc<T>>) -> usize {
    value.map_or(0, |v| Arc::as_ptr(v).cast::<()>() as usize)
}

impl View {
    pub fn new(gpu: egui_wgpu::RenderState) -> Self {
        Self {
            camera: None,
            framed: None,
            canvas: Canvas::new(gpu),
            shown: None,
            lines: None,
            body: None,
            central: None,
            full: egui::Rect::NOTHING,
            view_proj: Mat4::IDENTITY,
            cabin: None,
        }
    }

    pub fn refit(&mut self) {
        self.camera = None;
    }

    fn frame(craft: &Craft, focus: Focus) -> OrbitCamera {
        let spec = &craft.spec;
        match focus {
            Focus::Aircraft => {
                let (lo, hi) = craft.surface.bounds();
                OrbitCamera::frame(lo, hi)
            }
            Focus::Cabin(x) => {
                let (from, to) = cabin::extent(spec, x);
                let (w, h) = (
                    spec.fuselage.width.value as f32 / 2.0,
                    spec.fuselage.height.value as f32 / 2.0,
                );
                let mut c = OrbitCamera::frame(Vec3::new(from, -w, -h * 0.4), Vec3::new(to, w, h));
                c.yaw = 2.2;
                c.pitch = 0.35;
                c
            }
            Focus::Engine(side) => {
                let n = &spec.nacelle;
                let center = Vec3::new(0.0, side * n.y.value as f32, n.z.value as f32);
                let r = Vec3::new(0.0, 1.0, 1.0) * n.diameter.value as f32 / 2.0;
                let (from, to) = (
                    Vec3::X * n.x.value as f32,
                    Vec3::X * (n.x.value + n.length.value) as f32,
                );
                let mut c = OrbitCamera::frame(center + from - r, center + to + r);
                c.yaw = 2.1 * side;
                c.pitch = 0.25;
                c
            }
        }
    }

    /// Draws the scene behind the panels.
    pub fn paint(
        &mut self,
        ui: &egui::Ui,
        craft: &Craft,
        state: &UiState,
        snapshot: Option<&Arc<Snapshot>>,
        stress: Option<&StressResult>,
    ) {
        if self.camera.is_none() || self.framed != Some((craft.id, state.focus)) {
            self.camera = Some(Self::frame(craft, state.focus));
            self.framed = Some((craft.id, state.focus));
        }
        self.run_cabin(ui, craft, state, snapshot);
        self.upload(craft, state, snapshot, stress);
        let Some(camera) = self.camera else { return };
        self.full = ui.max_rect();
        let scale = ui.ctx().pixels_per_point();
        let size =
            [self.full.width(), self.full.height()].map(|v| (v * scale).round().max(0.0) as u32);
        // Center the aircraft between the panels.
        let area = self.central.unwrap_or(self.full);
        // The camera fits the scene into the height of the picture.
        let zoom = (area.width().min(area.height()) / self.full.height().max(1.0)).clamp(0.2, 1.0);
        let shift = (area.center() - self.full.center()) / self.full.size() * 2.0;
        let place = Mat4::from_translation(Vec3::new(shift.x, -shift.y, 0.0))
            * Mat4::from_scale(Vec3::new(zoom, zoom, 1.0));
        self.view_proj = place * camera.view_proj(size[0] as f32 / size[1].max(1) as f32);
        let look = self.look(craft, state, &camera);
        let texture = self.canvas.draw(size, &look);
        let uv = egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0));
        ui.painter().image(texture, self.full, uv, Color32::WHITE);
    }

    fn look(&self, craft: &Craft, state: &UiState, camera: &OrbitCamera) -> Look {
        // Cut away the half that faces the camera.
        let side = if camera.eye().y >= camera.target.y {
            1.0
        } else {
            -1.0
        };
        let clip = match state.focus {
            Focus::Aircraft => Vec4::new(0.0, 0.0, 0.0, 1.0),
            Focus::Cabin(_) => Vec4::new(0.0, side, 0.0, 0.02),
            Focus::Engine(at) => {
                let y = at * craft.spec.nacelle.y.value as f32;
                Vec4::new(0.0, side, 0.0, side * y)
            }
        };
        Look {
            view_proj: self.view_proj,
            light: light(state.mode == ViewMode::Paint),
            eye: camera.eye().extend(1.0),
            clip,
            ..paint_look(&craft.spec)
        }
    }

    /// Keeps one cabin simulation per aircraft while the cabin is open.
    fn run_cabin(
        &mut self,
        ui: &egui::Ui,
        craft: &Craft,
        state: &UiState,
        snapshot: Option<&Arc<Snapshot>>,
    ) {
        let Focus::Cabin(_) = state.focus else {
            self.cabin = None;
            return;
        };
        if self.cabin.as_ref().is_some_and(|c| c.0 == craft.id) {
            return;
        }
        let air = atmosphere(f64::from(state.altitude_m)).temperature;
        // Without a flow result, use the recovery temperature of the free stream.
        let skin = snapshot
            .and_then(|s| s.surface.temperature.first())
            .filter(|t| !t.is_empty())
            .map_or_else(
                || (0.178 * f64::from(state.flow.mach)).mul_add(f64::from(state.flow.mach), 1.0),
                |t| f64::from(t.iter().sum::<f32>() / t.len() as f32),
            );
        let ctx = ui.ctx().clone();
        let handle = CabinHandle::spawn(&craft.spec, air * skin, move || ctx.request_repaint());
        self.cabin = Some((craft.id, handle));
    }

    /// Part that is hit first on the way from the eye to a point.
    pub fn hit_towards(&self, craft: &Craft, point: Vec3) -> Option<usize> {
        let eye = self.camera?.eye();
        Some(pick(craft, eye, (point - eye).normalize_or_zero())?.0)
    }

    pub fn cabin_field(&self) -> Option<Arc<CabinField>> {
        self.cabin.as_ref()?.1.latest()
    }

    fn upload(
        &mut self,
        craft: &Craft,
        state: &UiState,
        snapshot: Option<&Arc<Snapshot>>,
        stress: Option<&StressResult>,
    ) {
        let field = stress.and_then(|s| s.outcome.as_ref().ok());
        let cabin = self.cabin_field();
        let shown = Shown {
            craft: craft.id,
            state: UiState {
                running: false,
                ..state.clone()
            },
            snapshot: address(snapshot),
            stress: address(field),
            cabin: address(cabin.as_ref()),
        };
        self.upload_lines(craft, state, snapshot, field);
        if self.shown.as_ref() == Some(&shown) {
            return;
        }
        let keep = |part: usize| match state.focus {
            Focus::Aircraft => true,
            Focus::Cabin(_) => part == FUSELAGE,
            Focus::Engine(side) => part == if side > 0.0 { 6 } else { 7 },
        };
        let clipped = state.focus != Focus::Aircraft;
        let walls = snapshot.map(|s| &s.walls).filter(|w| !w.is_empty());
        let whole = state.focus == Focus::Aircraft;
        if state.mode == ViewMode::Paint && state.shows_structure() && whole {
            // The model without loads, in the paint of its parts.
            let mesh = field.filter(|_| !state.mesh.inner).map(|f| {
                let paint =
                    |part: usize| part_color(&craft.spec.paint, craft.surface.parts[part].part);
                field::painted_structure(f, paint)
            });
            if field.is_some() {
                let body = mesh.unwrap_or_default();
                self.canvas.renderer.set(Layer::Body, &body);
            } else {
                self.upload_body(craft, state, None, clipped, keep);
            }
        } else if let Some(walls) = walls.filter(|_| state.mesh.steps && state.shows_flow_grid()) {
            let body = grid::steps(walls).0;
            self.canvas.renderer.set(Layer::Body, &body);
        } else if state.mode == ViewMode::Stress && state.mesh.inner && whole && field.is_some() {
            self.canvas.renderer.set(Layer::Body, &Mesh::default());
        } else if state.mode == ViewMode::Stress {
            // Nothing is drawn as stressed until there is a result.
            if let Some(f) = field {
                let range = stress_range(&f.stress);
                let mut mesh =
                    field::structure(f, state.exaggeration, clipped, keep, |v| rgba(v, range));
                if let Focus::Cabin(x) = state.focus {
                    mesh.limit(cabin::extent(&craft.spec, x));
                }
                self.canvas.renderer.set(Layer::Body, &mesh);
            } else {
                self.upload_body(craft, state, None, clipped, keep);
            }
        } else {
            self.upload_body(craft, state, snapshot, clipped, keep);
        }
        let inner = field.filter(|_| whole && state.mesh.inner && state.shows_structure());
        let interior = inner.map_or_else(
            || interior(craft, state, cabin.as_deref()),
            |f| {
                let stressed = state.mode == ViewMode::Stress;
                let range = stress_range(&f.stress);
                grid::inner_structure(f, Self::deformation(state), |v| {
                    if stressed {
                        rgba(v, range)
                    } else {
                        [150, 162, 180, 255]
                    }
                })
                .0
            },
        );
        self.canvas.renderer.set(Layer::Interior, &interior);
        self.canvas.renderer.set(
            Layer::Slice,
            &overlay(craft, state, snapshot, cabin.as_deref()),
        );
        self.shown = Some(shown);
    }

    /// Factor of the displacements. Without a result on display the model keeps its shape.
    fn deformation(state: &UiState) -> f32 {
        if state.mode == ViewMode::Stress {
            state.exaggeration
        } else {
            0.0
        }
    }

    fn upload_lines(
        &mut self,
        craft: &Craft,
        state: &UiState,
        snapshot: Option<&Arc<Snapshot>>,
        field: Option<&Arc<StressField>>,
    ) {
        let slice = snapshot.and_then(|s| s.slice.as_ref());
        let shown = ShownLines {
            craft: craft.id,
            state: UiState {
                running: false,
                ..state.clone()
            },
            grid: snapshot.zip(slice).map_or((0, 0, 0), |(s, slice)| {
                (s.config_id, slice.axis, slice.position.to_bits())
            }),
            stress: address(field),
        };
        if self.lines.as_ref() == Some(&shown) {
            return;
        }
        self.lines = Some(shown);
        let choice = state.mesh;
        let mut lines = Mesh::default();
        if let Some(f) = field.filter(|_| state.shows_structure()) {
            let scale = Self::deformation(state);
            let whole = state.focus == Focus::Aircraft;
            let inner = choice.inner && whole;
            if inner {
                lines = grid::inner_structure(f, scale, |_| EDGE).1;
            }
            if choice.elements {
                let color = if inner { FAINT } else { EDGE };
                let keep = |part: usize| match state.focus {
                    Focus::Aircraft => true,
                    Focus::Cabin(_) => part == FUSELAGE,
                    Focus::Engine(side) => part == if side > 0.0 { 6 } else { 7 },
                };
                let inside = |x: f32| match state.focus {
                    Focus::Cabin(at) => {
                        let (from, to) = cabin::extent(&craft.spec, at);
                        (from..=to).contains(&x)
                    }
                    Focus::Aircraft | Focus::Engine(_) => true,
                };
                lines.extend(&grid::elements(f, scale, !whole, color, keep, inside));
            }
        }
        if state.shows_flow_grid() {
            if let Some(s) = snapshot.filter(|_| choice.steps) {
                lines.extend(&grid::steps(&s.walls).1);
            }
            if let Some(slice) = slice.filter(|_| choice.flow) {
                lines.extend(&grid::flow(slice, state.method));
            }
        }
        self.canvas.renderer.set(Layer::Lines, &lines);
    }

    fn upload_body(
        &mut self,
        craft: &Craft,
        state: &UiState,
        snapshot: Option<&Arc<Snapshot>>,
        clipped: bool,
        keep: impl Fn(usize) -> bool,
    ) {
        if self.body.as_ref().is_none_or(|b| b.0 != craft.id) {
            self.body = Some((craft.id, SmoothBody::new(&craft.surface, |_| style::LIT)));
        }
        let Some((_, body)) = &mut self.body else {
            return;
        };
        // An opened part has its own color scale, so its shell keeps the paint.
        let outer = snapshot.filter(|_| !clipped);
        let values = outer.and_then(|s| match state.mode {
            ViewMode::Pressure => Some(&s.surface.cp),
            ViewMode::Speed => Some(&s.surface.speed),
            ViewMode::Temperature => Some(&s.surface.temperature),
            ViewMode::Paint | ViewMode::Stress => None,
        });
        let painted = values.is_none_or(Vec::is_empty);
        body.paint(|part| part_color(&craft.spec.paint, craft.surface.parts[part].part));
        if let Some(values) = values.filter(|_| !painted) {
            let range = state.flow_range();
            body.shade(values, |v| rgba(v, range));
        }
        let cut = if clipped { style::CLIPPED } else { 0 };
        let mut mesh = Mesh::default();
        let mut first = 0;
        for (part, n) in body.parts.iter().enumerate() {
            let range = first..first + 3 * n;
            first = range.end;
            if !keep(part) {
                continue;
            }
            let kind = if painted && part == FUSELAGE {
                style::FUSELAGE
            } else {
                style::LIT
            };
            let from = mesh.vertices.len();
            mesh.vertices
                .extend_from_slice(&body.mesh.vertices[range.clone()]);
            mesh.colors.extend_from_slice(&body.mesh.colors[range]);
            for v in &mut mesh.vertices[from..] {
                v.style = kind | cut;
            }
            if painted && craft.surface.parts[part].part == Part::Nacelle && !clipped {
                darken_ends(&mut mesh, from, &craft.spec.nacelle);
            }
        }
        if let Focus::Cabin(x) = state.focus {
            mesh.limit(cabin::extent(&craft.spec, x));
        }
        self.canvas.renderer.set(Layer::Body, &mesh);
    }

    /// Camera control and selection of parts in the free area between the panels.
    pub fn interact(
        &mut self,
        ui: &mut egui::Ui,
        craft: &Craft,
        state: &mut UiState,
        tr: &Translator,
    ) {
        let (rect, response) = ui.allocate_exact_size(ui.available_size(), Sense::click_and_drag());
        if self.central != Some(rect) {
            self.central = Some(rect);
            ui.ctx().request_repaint();
        }
        let Some(camera) = &mut self.camera else {
            return;
        };
        let drag = response.drag_delta();
        let drag = Vec2::new(drag.x, drag.y);
        if response.dragged_by(egui::PointerButton::Primary) {
            camera.orbit(drag);
        } else if response.dragged() {
            camera.pan(drag / rect.height().max(1.0));
        }
        if response.hovered() {
            camera.zoom((ui.input(|i| i.smooth_scroll_delta.y) * 0.003).exp());
        }
        if state.focus != Focus::Aircraft {
            let button = egui::Button::new(tr.t("action.back"));
            let at = egui::Rect::from_min_size(
                rect.min + egui::vec2(12.0, 12.0),
                egui::vec2(170.0, 30.0),
            );
            if ui.put(at, button).clicked() || ui.input(|i| i.key_pressed(egui::Key::Escape)) {
                state.focus = Focus::Aircraft;
            }
            return;
        }
        let Some(pointer) = response.hover_pos().filter(|_| !response.dragged()) else {
            return;
        };
        let at = (pointer - self.full.min) / self.full.size();
        let clip = Vec2::new(2.0_f32.mul_add(at.x, -1.0), 2.0_f32.mul_add(-at.y, 1.0));
        let ray = camera.ray(self.view_proj, clip);
        let Some((part, point)) = pick(craft, camera.eye(), ray) else {
            return;
        };
        let (focus, hint) = match craft.surface.parts[part].part {
            Part::Fuselage => (Focus::Cabin(point.x), "hint.open_cabin"),
            Part::Nacelle => (Focus::Engine(point.y.signum()), "hint.open_engine"),
            Part::Wing | Part::HTail | Part::VTail => return,
        };
        if response.clicked() {
            state.focus = focus;
        }
        response
            .on_hover_cursor(egui::CursorIcon::PointingHand)
            .on_hover_text_at_pointer(tr.t(hint));
    }
}
