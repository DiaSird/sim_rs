//! The flying aircraft in the colors of its air flow or its stress.

use super::{Look, PilotPage, Shown};
use crate::chase::{self, Extras};
use crate::colormap::{color, rgba, signed};
use crate::flight_view::scenes::{Plane, aircraft_mesh};
use crate::flight_view::{instruments, label};
use crate::i18n::Translator;
use crate::plot::color_strip;
use crate::render::mesh::{Mesh, Rgba, style};
use crate::render::{field, grid};
use eframe::egui::{self, Align2, vec2};
use glam::Vec3;
use sim_core::aircraft::AircraftSpec;
use sim_core::flight::{Sample, atmosphere};
use sim_core::sim::{Method, Snapshot};
use sim_core::structure::StressField;

/// Enlargement of the deformation.
const DEFORMATION: f32 = 5.0;
const EDGE: Rgba = [14, 22, 36, 130];

/// Values that the ends of the color scale stand for.
struct Scale {
    range: (f32, f32),
    change: bool,
}

impl Scale {
    fn color(&self, value: f32) -> Rgba {
        if self.change {
            let [r, g, b] = signed(value / self.range.1).map(|c| (c * 255.0).round() as u8);
            [r, g, b, 255]
        } else {
            rgba(value, self.range)
        }
    }
}

fn scale(look: Look, mach: f32, stress_top: f32) -> Scale {
    let heat = 0.2 * mach * mach;
    let (range, change) = match look.shown {
        Shown::Paint | Shown::Pressure => ((-1.2, 1.0), 0.4),
        Shown::Speed => ((0.0, 1.6 * mach), 0.2),
        Shown::Temperature => ((1.0 - heat, 1.0 + heat), 0.3 * heat),
        Shown::Stress => ((0.0, stress_top), 0.3 * stress_top),
    };
    if look.change {
        Scale {
            range: (-change, change),
            change: true,
        }
    } else {
        Scale {
            range,
            change: false,
        }
    }
}

fn difference(now: &[Vec<f32>], before: &[Vec<f32>]) -> Vec<Vec<f32>> {
    now.iter()
        .zip(before)
        .map(|(a, b)| a.iter().zip(b).map(|(a, b)| a - b).collect())
        .collect()
}

impl PilotPage {
    /// The aircraft colored by the flow, or in its paint while there is none.
    fn flow_body(
        &self,
        plane: &Plane,
        spec: &AircraftSpec,
        now: &Sample,
        flow: Option<&Snapshot>,
        scale: &Scale,
    ) -> Mesh {
        let mut mesh = aircraft_mesh(plane, spec, &now.controls.deflection());
        let select = |s: &sim_core::fluid::SurfaceState| match self.look.shown {
            Shown::Paint | Shown::Pressure | Shown::Stress => s.cp.clone(),
            Shown::Speed => s.speed.clone(),
            Shown::Temperature => s.temperature.clone(),
        };
        let values = flow.map(|f| select(&f.surface));
        let values = if scale.change {
            let before = self.live.as_ref().and_then(|l| l.reference.as_ref());
            values
                .zip(before)
                .map(|(v, r)| difference(&v, &select(&r.surface)))
        } else {
            values
        };
        if let Some(colors) = values.and_then(|v| plane.colors(&v, |v| scale.color(v))) {
            mesh.colors = colors;
            for v in &mut mesh.vertices {
                v.style = style::LIT;
            }
        }
        mesh
    }

    /// The deformed structure, and the edges of its elements if wanted.
    fn stressed_body(&self, f: &StressField, scale: &Scale) -> Option<(Mesh, Mesh)> {
        let mut body = field::structure(f, DEFORMATION, false, |_| true, |v| scale.color(v));
        if scale.change {
            let before = &self.live.as_ref()?.reference.as_ref()?.stress;
            if before.len() != f.stress.len() {
                return None;
            }
            body.colors = f
                .stress
                .iter()
                .zip(before)
                .flat_map(|(a, b)| [scale.color(a - b); 3])
                .collect();
        }
        let lines = if self.look.mesh {
            grid::elements(f, DEFORMATION, false, EDGE, |_| true, |_| true)
        } else {
            Mesh::default()
        };
        Some((body, lines))
    }

    pub(super) fn picture(
        &mut self,
        ui: &mut egui::Ui,
        tr: &Translator,
        spec: &AircraftSpec,
        height: f32,
    ) {
        let (Some(sim), Some(plane)) = (&self.sim, &self.plane) else {
            return;
        };
        let now = sim.sample();
        let live = self.live.as_ref();
        let (flow, stress) = (
            live.and_then(super::Live::flow),
            live.and_then(super::Live::stress),
        );
        let mach = now.state.mach() as f32;
        let scale = scale(self.look, mach, self.stress_top.unwrap_or(200.0));
        let stressed = stress
            .as_ref()
            .filter(|_| self.look.shown == Shown::Stress)
            .and_then(|f| self.stressed_body(f, &scale));
        let waiting = self.look.shown == Shown::Stress && stressed.is_none();
        let (body, mut lines) = stressed.unwrap_or_else(|| {
            let paint = self.look.shown == Shown::Paint;
            let flow = flow.as_deref().filter(|_| !waiting && !paint);
            let body = self.flow_body(plane, spec, &now, flow, &scale);
            (body, Mesh::default())
        });
        let mut slice = Mesh::default();
        let wanted = self
            .look
            .slice
            .map(|axis| (axis, self.look.shown.quantity()));
        let cut = flow
            .as_ref()
            .and_then(|f| f.slice.as_ref())
            .filter(|s| wanted == Some((s.axis, s.quantity)));
        if let Some(cut) = cut {
            let (lo, hi) = plane.model.bounds();
            let margin = Vec3::splat(0.25 * plane.model.length);
            // A slice has no reference, so it always shows the values themselves.
            let look = Look {
                change: false,
                shown: if self.look.shown == Shown::Stress {
                    Shown::Pressure
                } else {
                    self.look.shown
                },
                ..self.look
            };
            let plain = self::scale(look, mach, 1.0);
            slice = field::slice(cut, (lo - margin, hi + margin), |v| {
                let [r, g, b, _] = plain.color(v);
                [r, g, b, 110]
            });
            if self.look.mesh && self.look.shown != Shown::Stress {
                lines = grid::flow(cut, Method::Fvm);
            }
        }
        let extras = Extras {
            slice,
            lines,
            world: &self.world,
            mission: sim.mission(),
        };
        let Some(view) = &mut self.view else { return };
        let shown = chase::show(view, ui, spec, &sim.plane, body, &now, extras, height);
        let Some(shown) = shown else { return };
        let painter = ui.painter_at(shown.rect);
        instruments(&painter, tr, shown.rect, &now);
        self.navigation(&painter, tr, shown.rect);
        if self.look.shown == Shown::Paint {
            return;
        }
        let (title, ends) = legend(self.look, &now, scale.range);
        let title = if scale.change {
            tr.fill("pilot.change_of", &[("value", tr.t(title).to_owned())])
        } else {
            tr.t(title).to_owned()
        };
        color_strip(&painter, shown.rect, &title, ends, |t| {
            if scale.change {
                signed(t.mul_add(2.0, -1.0))
            } else {
                color(t)
            }
        });
        if scale.change || waiting {
            let known = self.live.as_ref().is_some_and(|l| l.reference.is_some());
            if !known {
                let at = shown.rect.left_bottom() + vec2(12.0, -64.0);
                label(
                    &painter,
                    at,
                    Align2::LEFT_BOTTOM,
                    tr.t("pilot.no_reference"),
                );
            }
        }
    }
}

/// Title and end values of the color scale in physical units.
fn legend(look: Look, now: &Sample, (lo, hi): (f32, f32)) -> (&'static str, [String; 2]) {
    let air = atmosphere(now.state.altitude());
    let (title, factor, offset, digits) = match look.shown {
        Shown::Paint | Shown::Pressure => ("legend.pressure", 1.0, 0.0, 1),
        Shown::Speed => ("legend.speed", air.sound_speed as f32, 0.0, 0),
        Shown::Temperature => {
            let offset = if look.change { 0.0 } else { -273.15 };
            ("legend.temperature", air.temperature as f32, offset, 0)
        }
        Shown::Stress => ("legend.stress", 1.0, 0.0, 0),
    };
    let text = |v: f32| format!("{:.digits$}", v.mul_add(factor, offset));
    (title, [text(lo), text(hi)])
}
