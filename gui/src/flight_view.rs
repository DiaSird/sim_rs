//! 3D pictures of the flight: its path, the aircraft with its controls, and a transfer function.

pub mod scenes;

use crate::app::layers::paint_look;
use crate::camera::OrbitCamera;
use crate::chase::{self, Extras};
use crate::colormap::color;
use crate::flight::analysis::mode_key;
use crate::i18n::Translator;
use crate::plot::color_strip;
use crate::render::diagram::tube;
use crate::render::mesh::Mesh;
use crate::render::viewport::{Projection, Scene, Viewport};
use crate::render::{Layer, Look, light};
use crate::world::World;
use bytemuck::Zeroable as _;
use eframe::egui::{self, Align2, Color32, FontId, Pos2, RichText, vec2};
use eframe::egui_wgpu::RenderState;
use glam::{Mat3, Mat4, Vec2, Vec3};
use scenes::{GAIN, Path, Plane, Relief, aircraft_mesh, path, small_aircraft, turned};
use sim_core::aircraft::AircraftSpec;
use sim_core::flight::{FlightSim, Mode, Sample, TransferFunction};
use sim_core::geometry::Deflection;
use std::collections::VecDeque;
use std::f32::consts::FRAC_PI_2;

/// Control deflections are small, so they are drawn larger.
const DEFLECTION: f64 = 3.0;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Show {
    Chase,
    Path,
    Aircraft,
    Transfer,
}

/// The transfer function to show, and the motions that explain its peaks.
pub struct Gain<'a> {
    pub transfer: &'a TransferFunction,
    pub modes: &'a [Mode],
    pub title: &'a str,
}

pub struct FlightView {
    pub show: Show,
    shown: Show,
    view: Viewport,
    plane: Option<Plane>,
    /// Path up to a time, kept while the flight is paused.
    path: Option<(f64, Path)>,
    /// Surface of the last transfer function shown.
    relief: Option<(TransferFunction, Relief)>,
}

/// Writes a label on a dark ground.
pub fn label(painter: &egui::Painter, at: Pos2, align: Align2, text: &str) {
    let color = Color32::from_rgb(222, 229, 240);
    let font = FontId::proportional(12.0);
    let galley = painter.layout_no_wrap(text.to_owned(), font, color);
    let rect = align.anchor_size(at, galley.size());
    painter.rect_filled(rect.expand(3.0), 4.0, Color32::from_black_alpha(110));
    painter.galley(rect.min, galley, color);
}

impl FlightView {
    pub fn new(gpu: RenderState) -> Self {
        Self {
            show: Show::Chase,
            shown: Show::Chase,
            view: Viewport::new(gpu),
            plane: None,
            path: None,
            relief: None,
        }
    }

    #[expect(
        clippy::too_many_arguments,
        reason = "everything the pictures depend on"
    )]
    pub fn show(
        &mut self,
        ui: &mut egui::Ui,
        tr: &Translator,
        spec: &AircraftSpec,
        history: &VecDeque<Sample>,
        sim: &FlightSim,
        gain: Option<Gain<'_>>,
        height: f32,
    ) {
        let now = &sim.sample();
        ui.horizontal(|ui| {
            for (show, key) in [
                (Show::Chase, "view.chase"),
                (Show::Path, "view.path"),
                (Show::Aircraft, "view.aircraft"),
                (Show::Transfer, "view.transfer"),
            ] {
                ui.selectable_value(&mut self.show, show, tr.t(key));
            }
            ui.label(RichText::new(tr.t("view.reset")).small().weak());
        });
        if self.shown != self.show {
            self.shown = self.show;
            self.view.reset();
            (self.path, self.relief) = (None, None);
            for layer in Layer::ALL {
                self.view.set(layer, &Mesh::default());
            }
        }
        if self.plane.as_ref().is_none_or(|p| p.id != spec.id) {
            self.plane = Some(Plane::new(spec));
            self.path = None;
        }
        match self.show {
            Show::Chase => self.chase(ui, tr, spec, sim, height),
            Show::Path => self.path(ui, tr, history, now, height),
            Show::Aircraft => self.aircraft(ui, tr, spec, now, height),
            Show::Transfer => {
                if let Some(gain) = gain {
                    self.transfer(ui, tr, &gain, height);
                }
            }
        }
    }

    fn path(
        &mut self,
        ui: &mut egui::Ui,
        tr: &Translator,
        history: &VecDeque<Sample>,
        now: &Sample,
        height: f32,
    ) {
        let Some(plane) = &self.plane else { return };
        let old = self.path.take().filter(|p| p.0 == now.time);
        let (_, path) = self.path.insert(old.unwrap_or_else(|| {
            let path = path(history);
            self.view.set(Layer::Body, &path.solid);
            self.view.set(Layer::Slice, &path.curtain);
            self.view.set(
                Layer::Interior,
                &small_aircraft(plane, &now.state, path.end),
            );
            (now.time, path)
        }));
        let scene = Scene {
            height,
            start: &|aspect| {
                let (min, max) = (Vec3::new(-0.5, -0.5, 0.0), Vec3::new(0.5, 0.5, 0.3));
                OrbitCamera::frame_from(min, max, [-FRAC_PI_2 - 0.45, 0.5], aspect)
            },
            motion: Mat4::IDENTITY,
            look: Look {
                light: light(true),
                ..Look::zeroed()
            },
            wheel: true,
        };
        let Some(shown) = self.view.show(ui, &scene) else {
            return;
        };
        let painter = ui.painter_at(shown.rect);
        compass(&painter, tr, &shown, |v| v * 0.6);
        let note = tr.fill(
            "view.path_scale",
            &[
                ("height", format!("{:.0}", path.height)),
                ("grid", format!("{}", path.grid_km)),
            ],
        );
        let corner = shown.rect.min + vec2(10.0, 8.0);
        label(&painter, corner, Align2::LEFT_TOP, &note);
        let ends = <[f32; 2]>::from(path.mach).map(|m| format!("{m:.3}"));
        color_strip(&painter, shown.rect, tr.t("view.path_color"), ends, color);
    }

    fn chase(
        &mut self,
        ui: &mut egui::Ui,
        tr: &Translator,
        spec: &AircraftSpec,
        sim: &FlightSim,
        height: f32,
    ) {
        let Some(plane) = &self.plane else { return };
        let now = sim.sample();
        let world = World::straight(sim.mission().map(|m| m.plan.track.distance));
        let extras = Extras {
            slice: Mesh::default(),
            lines: Mesh::default(),
            world: &world,
            mission: None,
        };
        let body = aircraft_mesh(plane, spec, &now.controls.deflection());
        let view = &mut self.view;
        let shown = chase::show(view, ui, spec, &sim.plane, body, &now, extras, height);
        if let Some(shown) = shown {
            instruments(&ui.painter_at(shown.rect), tr, shown.rect, &now);
        }
    }

    fn aircraft(
        &mut self,
        ui: &mut egui::Ui,
        tr: &Translator,
        spec: &AircraftSpec,
        now: &Sample,
        height: f32,
    ) {
        let Some(plane) = &self.plane else { return };
        let actual = now.controls.deflection();
        let deflection = Deflection {
            elevator: DEFLECTION * actual.elevator,
            aileron: DEFLECTION * actual.aileron,
            rudder: DEFLECTION * actual.rudder,
            ..actual
        };
        self.view
            .set(Layer::Body, &aircraft_mesh(plane, spec, &deflection));
        // The camera stays behind the aircraft, so the compass turns instead.
        let length = plane.model.length;
        let middle = Vec3::X * 0.45 * length;
        let motion = Mat4::from_mat3(turned(&now.state, 0.0)) * Mat4::from_translation(-middle);
        let back = motion.inverse();
        let heading = Mat3::from_rotation_z(now.state.heading() as f32);
        let level = Vec3::NEG_Z * 0.32 * length;
        let on_ring = |v: Vec3| heading * v * 0.62 * length + level;
        let mut ring = Mesh::default();
        let circle: Vec<Vec3> = (0..=72)
            .map(|i| {
                let (s, c) = (f32::from(i as u8) * 5.0).to_radians().sin_cos();
                back.transform_point3(on_ring(Vec3::new(s, c, 0.0)))
            })
            .collect();
        tube(&mut ring, &circle, 0.002 * length, |_| [120, 144, 178, 255]);
        for i in 0..12 {
            let (s, c) = (i as f32 * 30.0).to_radians().sin_cos();
            let out = Vec3::new(s, c, 0.0);
            let ends = [0.93, 1.0].map(|r| back.transform_point3(on_ring(out * r)));
            tube(&mut ring, &ends, 0.003 * length, |_| [160, 184, 214, 255]);
        }
        self.view.set(Layer::Interior, &ring);
        let scene = Scene {
            height,
            start: &|aspect| {
                let half = Vec3::new(0.5, 0.5, 0.25) * length;
                OrbitCamera::frame_from(-half, half, [-FRAC_PI_2 - 0.55, 0.42], aspect)
            },
            motion,
            look: Look {
                light: light(true),
                ..paint_look(spec)
            },
            wheel: true,
        };
        let Some(shown) = self.view.show(ui, &scene) else {
            return;
        };
        let painter = ui.painter_at(shown.rect);
        compass(&painter, tr, &shown, |v| {
            back.transform_point3(on_ring(v * 1.08))
        });
        let note = tr.fill(
            "view.surfaces_scale",
            &[("value", format!("{DEFLECTION:.0}"))],
        );
        let corner = shown.rect.min + vec2(10.0, 8.0);
        label(&painter, corner, Align2::LEFT_TOP, &note);
    }

    fn transfer(&mut self, ui: &mut egui::Ui, tr: &Translator, gain: &Gain<'_>, height: f32) {
        let old = self.relief.take().filter(|r| r.0 == *gain.transfer);
        let (_, relief) = self.relief.insert(old.unwrap_or_else(|| {
            let relief = Relief::new(gain.transfer);
            self.view.set(Layer::Body, &relief.mesh);
            (gain.transfer.clone(), relief)
        }));
        let scene = Scene {
            height,
            start: &|aspect| {
                let (min, max) = (Vec3::new(-1.0, -1.0, 0.0), Vec3::new(0.4, 1.0, 0.7));
                OrbitCamera::frame_from(min, max, [-FRAC_PI_2 + 0.65, 0.55], aspect)
            },
            motion: Mat4::IDENTITY,
            look: Look {
                light: light(false),
                ..Look::zeroed()
            },
            wheel: true,
        };
        let Some(shown) = self.view.show(ui, &scene) else {
            return;
        };
        let painter = ui.painter_at(shown.rect);
        let mut taken: Vec<Pos2> = Vec::new();
        for pole in gain.transfer.poles().iter().filter(|p| p.im > -1e-6) {
            let distance = |m: &Mode| (m.pole.re - pole.re).hypot(m.pole.im - pole.im);
            let mode = gain
                .modes
                .iter()
                .min_by(|a, b| distance(a).total_cmp(&distance(b)))
                .filter(|m| distance(m) < 1e-3 * (1.0 + pole.abs()));
            let Some(mode) = mode else { continue };
            let s = Vec2::new(pole.re as f32, pole.im as f32);
            let mut at = shown.at(Relief::place(relief.reach, s, GAIN.1)) - vec2(0.0, 8.0);
            // Slow motions lie close together near the origin, so stack their names.
            while taken
                .iter()
                .any(|t| (t.y - at.y).abs() < 20.0 && (t.x - at.x).abs() < 110.0)
            {
                at.y -= 20.0;
            }
            taken.push(at);
            label(
                &painter,
                at,
                Align2::CENTER_BOTTOM,
                tr.t(mode_key(mode.kind)),
            );
        }
        let real = shown.at(Vec3::new(-0.3, -1.12, -0.02));
        let imaginary = shown.at(Vec3::new(0.52, 0.0, -0.02));
        label(&painter, real, Align2::CENTER_TOP, tr.t("view.real"));
        label(
            &painter,
            imaginary,
            Align2::LEFT_TOP,
            tr.t("view.imaginary"),
        );
        let corner = shown.rect.min + vec2(10.0, 8.0);
        label(&painter, corner, Align2::LEFT_TOP, gain.title);
        let below = corner + vec2(0.0, 24.0);
        label(&painter, below, Align2::LEFT_TOP, tr.t("view.gain_hint"));
        let ends = <[f32; 2]>::from(GAIN).map(|g| format!("{g:.0}"));
        color_strip(&painter, shown.rect, tr.t("view.gain"), ends, color);
    }
}

/// Writes speed, height and load over the picture.
pub fn instruments(painter: &egui::Painter, tr: &Translator, rect: egui::Rect, now: &Sample) {
    let s = &now.state;
    let one = |v: f64| format!("{v:.1}");
    let rows = [
        ("hud.speed", format!("{:.0}", s.airspeed())),
        ("hud.altitude", format!("{:.0}", s.altitude())),
        ("hud.climb", one(s.climb_rate())),
        (
            "hud.heading",
            format!("{:.0}", s.heading().to_degrees().rem_euclid(360.0)),
        ),
        ("hud.load", format!("{:.2}", now.load_factor)),
        ("hud.alpha", one(s.alpha().to_degrees())),
    ];
    for (i, (key, value)) in rows.into_iter().enumerate() {
        let at = rect.min + vec2(10.0, (i as f32).mul_add(23.0, 8.0));
        let text = tr.fill(key, &[("value", value)]);
        label(painter, at, Align2::LEFT_TOP, &text);
    }
}

/// Names the four directions. `place` puts a unit vector (x east, y north) into the scene.
fn compass(
    painter: &egui::Painter,
    tr: &Translator,
    shown: &Projection,
    place: impl Fn(Vec3) -> Vec3,
) {
    for (key, way) in [
        ("view.north", Vec3::Y),
        ("view.east", Vec3::X),
        ("view.south", Vec3::NEG_Y),
        ("view.west", Vec3::NEG_X),
    ] {
        label(
            painter,
            shown.at(place(way)),
            Align2::CENTER_CENTER,
            tr.t(key),
        );
    }
}
