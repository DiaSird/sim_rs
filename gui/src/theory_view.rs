//! Theory cases in 3D: simulation and theory side by side, or their difference.

use crate::camera::OrbitCamera;
use crate::colormap::{color, rgba, signed};
use crate::i18n::Translator;
use crate::plot::color_strip;
use crate::render::diagram::surface;
use crate::render::mesh::Mesh;
use crate::render::viewport::{Scene, Viewport};
use crate::render::{Layer, Look, light};
use bytemuck::Zeroable as _;
use eframe::egui::{self, Align2, Color32, FontId, vec2};
use eframe::egui_wgpu::RenderState;
use glam::{Mat4, Vec3};
use sim_core::sim::Method;
use sim_core::theory::{Case, Field};
use std::collections::HashMap;

struct Picture {
    view: Viewport,
    /// Method and coloring of the mesh that is loaded, and its layout.
    loaded: Option<(Method, bool, Layout)>,
}

pub struct TheoryView {
    gpu: RenderState,
    pictures: HashMap<Case, Picture>,
    pub difference: bool,
}

/// Translation key of the caption, and yaw and pitch of the first view.
const fn setup(case: Case) -> (&'static str, [f32; 2]) {
    match case {
        Case::ShockTube => ("field.shock_tube", [-1.68, 0.6]),
        Case::Sphere => ("field.sphere", [-1.75, 0.3]),
        Case::Hole => ("field.hole", [-1.75, 0.8]),
        Case::Cylinder => ("field.cylinder", [-0.45, 0.35]),
        Case::Cavity => ("field.cavity", [-1.85, 0.7]),
    }
}

fn range(values: impl Iterator<Item = f32>) -> (f32, f32) {
    let (lo, hi) = values.fold((f32::INFINITY, f32::NEG_INFINITY), |(a, b), v| {
        (a.min(v), b.max(v))
    });
    (lo, hi.max(lo + 1e-6))
}

/// Range of all values, or the largest difference on both sides of zero.
fn shown_range(f: &Field, difference: bool) -> (f32, f32) {
    match &f.theory {
        Some(t) if difference => {
            let pairs = f.computed.iter().zip(t);
            let most = pairs.map(|(a, b)| (a - b).abs()).fold(1e-6, f32::max);
            (-most, most)
        }
        Some(t) => range(f.computed.iter().chain(t).copied()),
        None => range(f.computed.iter().copied()),
    }
}

/// Points raised by their values.
fn raised(f: &Field, values: &[f32], base: f32) -> Vec<Vec3> {
    let lift = |(p, v): (&Vec3, &f32)| *p + Vec3::Z * (v - base) * f.relief;
    f.points.iter().zip(values).map(lift).collect()
}

fn bounds(points: &[Vec3]) -> (Vec3, Vec3) {
    points
        .iter()
        .fold((Vec3::INFINITY, Vec3::NEG_INFINITY), |(a, b), p| {
            (a.min(*p), b.max(*p))
        })
}

/// What a case looks like.
struct Layout {
    min: Vec3,
    max: Vec3,
    /// Places for the names of simulation and theory.
    names: Vec<Vec3>,
}

fn arrange(case: Case, f: &Field, difference: bool) -> (Mesh, Layout) {
    let ends = shown_range(f, difference);
    let (base, _) = shown_range(f, false);
    let points = raised(f, &f.computed, base);
    let (min, max) = bounds(&points);
    let size = max - min;
    let mut mesh = Mesh::default();
    let mut out = Layout {
        min,
        max,
        names: Vec::new(),
    };
    // Above the middle of round bodies, and above the far edge of raised surfaces.
    let over = |lo: Vec3, hi: Vec3| {
        let middle = ((lo + hi) / 2.0).with_z(hi.z);
        if f.relief > 0.0 {
            middle.with_y(hi.y)
        } else {
            middle
        }
    };
    let theory = f.theory.as_ref();
    if let Some(t) = theory.filter(|_| difference) {
        let pairs = f.computed.iter().zip(t);
        let colors: Vec<_> = pairs
            .map(|(a, b)| {
                let [r, g, b] = signed((a - b) / ends.1).map(|c| (c * 255.0).round() as u8);
                [r, g, b, 255]
            })
            .collect();
        surface(&mut mesh, &points, &f.triangles, &colors);
        return (mesh, out);
    }
    let paint = |values: &[f32]| values.iter().map(|v| rgba(*v, ends)).collect::<Vec<_>>();
    surface(&mut mesh, &points, &f.triangles, &paint(&f.computed));
    if let Some(t) = theory {
        out.names.push(over(min, max));
        // The row of cylinders is long, so its copy goes below instead of beside it.
        let aside = if case == Case::Cylinder {
            Vec3::NEG_Z * 1.25 * size.z
        } else {
            Vec3::X * 1.15 * size.x
        };
        let mut points = raised(f, t, base);
        for p in &mut points {
            *p += aside;
        }
        surface(&mut mesh, &points, &f.triangles, &paint(t));
        let (lo, hi) = bounds(&points);
        out.names.push(over(lo, hi));
        (out.min, out.max) = (min.min(lo), max.max(hi));
    }
    (mesh, out)
}

impl TheoryView {
    pub fn new(gpu: RenderState) -> Self {
        Self {
            gpu,
            pictures: HashMap::new(),
            difference: false,
        }
    }

    /// Reloads a case the next time it is shown, because its result has changed.
    pub fn forget(&mut self, case: Case) {
        if let Some(p) = self.pictures.get_mut(&case) {
            p.loaded = None;
        }
    }

    pub fn show(
        &mut self,
        ui: &mut egui::Ui,
        tr: &Translator,
        case: Case,
        method: Method,
        field: &Field,
    ) {
        let gpu = &self.gpu;
        let difference = self.difference && field.theory.is_some();
        let picture = self.pictures.entry(case).or_insert_with(|| Picture {
            view: Viewport::new(gpu.clone()),
            loaded: None,
        });
        let old = picture.loaded.take();
        let current = old.filter(|l| (l.0, l.1) == (method, difference));
        let loaded = current.unwrap_or_else(|| {
            // The two arrangements differ in size, so start again from the first view.
            picture.view.reset();
            let (mesh, layout) = arrange(case, field, difference);
            picture.view.set(Layer::Body, &mesh);
            (method, difference, layout)
        });
        let (_, _, layout) = picture.loaded.insert(loaded);
        let (caption, angles) = setup(case);
        let scene = Scene {
            height: 250.0,
            start: &|aspect| OrbitCamera::frame_from(layout.min, layout.max, angles, aspect),
            motion: Mat4::IDENTITY,
            look: Look {
                light: light(false),
                ..Look::zeroed()
            },
            wheel: false,
        };
        let Some(shown) = picture.view.show(ui, &scene) else {
            return;
        };
        let painter = ui.painter_at(shown.rect);
        let text = Color32::from_rgb(222, 229, 240);
        let font = FontId::proportional(12.0);
        let corner = shown.rect.min + vec2(10.0, 8.0);
        let title = painter.text(corner, Align2::LEFT_TOP, tr.t(caption), font.clone(), text);
        if field.theory.is_none() {
            let below = title.left_bottom() + vec2(0.0, 2.0);
            let note = tr.t("field.no_theory");
            painter.text(below, Align2::LEFT_TOP, note, font.clone(), text);
        }
        for (at, key) in layout
            .names
            .iter()
            .zip(["theory_page.computed", "theory_page.theory"])
        {
            let at = shown.at(*at) - vec2(0.0, 6.0);
            painter.text(at, Align2::CENTER_BOTTOM, tr.t(key), font.clone(), text);
        }
        let (lo, hi) = shown_range(field, difference);
        let digits = (2.0 - (hi - lo).log10()).ceil().clamp(0.0, 4.0) as usize;
        let ends = [lo, hi].map(|v| format!("{v:.digits$}"));
        if difference {
            let title = tr.t("field.difference");
            color_strip(&painter, shown.rect, title, ends, |t| {
                signed(t.mul_add(2.0, -1.0))
            });
        } else {
            color_strip(&painter, shown.rect, "", ends, color);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sim_core::theory::compare;

    #[test]
    fn theory_stands_beside_the_simulation() {
        for case in [Case::Hole, Case::Cylinder, Case::ShockTube] {
            let field = compare(case, Method::Fdm).unwrap().field;
            let both = arrange(case, &field, false);
            let one = arrange(case, &field, true);
            assert_eq!(both.1.names.len(), 2);
            assert_eq!(both.0.vertices.len(), 2 * one.0.vertices.len());
            let (both, one) = (both.1, one.1);
            assert!((both.max - both.min).length() > 1.1 * (one.max - one.min).length());
            let (lo, hi) = shown_range(&field, true);
            assert!(lo < 0.0 && (lo + hi).abs() < 1e-9);
        }
    }
}
