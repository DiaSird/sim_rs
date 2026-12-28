//! Settings, instruments and charts of the page.

use super::{Flight, PilotPage, Point, Shown, Tab};
use crate::flight::analysis::Theory;
use crate::flight::{crash_key, linear_summary, phase_key};
use crate::flight_view::label;
use crate::i18n::Translator;
use crate::plot::{Line, chart, horizon};
use crate::world::World;
use eframe::egui::{self, Align2, Color32, Pos2, Rect, RichText, Shape, Slider, Stroke, vec2};
use glam::DVec2;
use sim_core::aircraft::AircraftSpec;
use sim_core::flight::{Advice, Channel, FlightSim, Mission, Phase, Route, Sample, atmosphere};

const AMBER: Color32 = Color32::from_rgb(240, 150, 60);
const PINK: Color32 = Color32::from_rgb(240, 110, 205);
/// Seconds between two updates of the linear model.
const LINEAR: f64 = 5.0;

pub const fn airport_key(code: &str) -> &'static str {
    match code.as_bytes() {
        b"RJTT" => "airport.haneda",
        b"RJCC" => "airport.chitose",
        b"RJOO" => "airport.itami",
        b"RJFF" => "airport.fukuoka",
        _ => "airport.naha",
    }
}

fn route_name(tr: &Translator, route: &Route) -> String {
    let [from, to] = [route.from, route.to].map(|s| tr.t(airport_key(s.airport)));
    format!("{from} → {to}")
}

/// What to do next in each part of the flight.
const fn guide_key(phase: Phase) -> &'static str {
    match phase {
        Phase::TakeoffRoll => "guide.takeoff",
        Phase::Rotation => "guide.rotation",
        Phase::Climb => "guide.climb",
        Phase::Cruise => "guide.cruise",
        Phase::Descent => "guide.descent",
        Phase::Approach => "guide.approach",
        Phase::Flare => "guide.flare",
        Phase::Rollout => "guide.rollout",
        Phase::Stopped => "guide.stopped",
    }
}

impl PilotPage {
    pub(super) fn controls(&mut self, ui: &mut egui::Ui, tr: &Translator, spec: &AircraftSpec) {
        self.choose_flight(ui, tr, spec);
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
            if ui.button(tr.t("flight.restart")).clicked() {
                self.restart(ui.ctx(), spec);
            }
        });
        let Some(sim) = &self.sim else {
            ui.colored_label(ui.visuals().error_fg_color, tr.t("flight.refused"));
            return;
        };
        if let Some(crash) = sim.crash() {
            ui.colored_label(ui.visuals().error_fg_color, tr.t(crash_key(crash)));
        }
        let now = sim.sample();
        let phase = sim.phase();
        ui.label(tr.t("flight.time_scale"));
        ui.add(
            Slider::new(&mut self.time_scale, 1.0..=30.0)
                .suffix("×")
                .fixed_decimals(0)
                .logarithmic(true),
        );
        if let Some(phase) = phase {
            ui.checkbox(&mut self.slow, tr.t("pilot.slow"));
            let next = egui::Button::new(tr.t("pilot.skip"));
            let more = phase != Phase::Stopped && sim.crash().is_none();
            if ui
                .add_enabled(more, next)
                .on_hover_text(tr.t("pilot.skip_hint"))
                .clicked()
            {
                self.skip();
            }
            ui.separator();
            ui.strong(tr.t("pilot.who"));
            ui.checkbox(&mut self.autopilot, tr.t("pilot.autopilot"))
                .on_hover_text(tr.t("pilot.autopilot_hint"));
            ui.add_enabled(
                !self.autopilot,
                egui::Checkbox::new(&mut self.copilot, tr.t("pilot.copilot")),
            )
            .on_hover_text(tr.t("pilot.copilot_hint"));
        }
        ui.add_enabled(
            !self.autopilot,
            egui::Checkbox::new(&mut self.assisted, tr.t("pilot.assisted")),
        )
        .on_hover_text(tr.t("pilot.assisted_hint"));
        ui.horizontal(|ui| {
            self.input.pad(ui, 120.0);
            horizon(ui, now.state.roll(), now.state.pitch(), 120.0);
        });
        if let Some(name) = &self.controller_name {
            ui.label(tr.fill("pilot.controller", &[("name", name.clone())]));
            ui.label(RichText::new(tr.t("pilot.buttons")).small());
        } else {
            ui.label(RichText::new(tr.t("pilot.no_controller")).small().weak());
        }
        ui.label(RichText::new(tr.t("pilot.keys")).small());
        ui.label(RichText::new(tr.t("pilot.more_keys")).small());
        let own = !self.automatic();
        let percent = |v: f64, _| format!("{:.0} %", 100.0 * v);
        for (key, value) in [
            ("flight.throttle", &mut self.throttle),
            ("flight.flaps", &mut self.shape.flaps),
        ] {
            ui.label(tr.t(key));
            ui.add_enabled(own, Slider::new(value, 0.0..=1.0).custom_formatter(percent));
        }
        let mut down = self.shape.gear > 0.5;
        ui.add_enabled(own, egui::Checkbox::new(&mut down, tr.t("flight.gear")));
        self.shape.gear = f64::from(u8::from(down));
        ui.separator();
        self.choose_look(ui, tr, spec);
    }

    fn choose_flight(&mut self, ui: &mut egui::Ui, tr: &Translator, spec: &AircraftSpec) {
        ui.strong(tr.t("pilot.flight"));
        let old = self.flight;
        for (i, route) in Route::ALL.iter().enumerate() {
            ui.radio_value(&mut self.flight, Flight::Route(i), route_name(tr, route));
        }
        ui.radio_value(&mut self.flight, Flight::Free, tr.t("pilot.free"));
        if let Flight::Route(i) = self.flight {
            if let Some(route) = Route::ALL.get(i) {
                let values = [
                    ("from", route.from.name.to_owned()),
                    ("to", route.to.name.to_owned()),
                    ("altitude", format!("{:.0}", route.altitude)),
                    ("mach", format!("{:.2}", route.mach)),
                ];
                ui.label(RichText::new(tr.fill("pilot.route", &values)).small());
            }
        } else {
            ui.label(tr.t("label.altitude"));
            ui.add(
                Slider::new(&mut self.altitude, 1000.0..=12_000.0)
                    .suffix(" m")
                    .fixed_decimals(0),
            );
            ui.label(tr.t("label.mach"));
            ui.add(Slider::new(&mut self.mach, 0.3..=0.85).fixed_decimals(2));
        }
        if old != self.flight {
            self.restart(ui.ctx(), spec);
        }
    }

    fn choose_look(&mut self, ui: &mut egui::Ui, tr: &Translator, spec: &AircraftSpec) {
        ui.strong(tr.t("pilot.colors"));
        let old = self.look;
        ui.horizontal_wrapped(|ui| {
            for (shown, key) in Shown::ALL {
                ui.selectable_value(&mut self.look.shown, shown, tr.t(key));
            }
        });
        ui.checkbox(&mut self.look.change, tr.t("pilot.change"))
            .on_hover_text(tr.t("pilot.change_hint"));
        if let Some(live) = &mut self.live
            && ui.button(tr.t("pilot.set_reference")).clicked()
        {
            live.set_reference();
        }
        ui.label(tr.t("label.slice_axis"));
        for (slice, key) in [
            (None, "pilot.no_slice"),
            (Some(0), "axis.x"),
            (Some(1), "axis.y"),
            (Some(2), "axis.z"),
        ] {
            ui.radio_value(&mut self.look.slice, slice, tr.t(key));
        }
        ui.checkbox(&mut self.look.mesh, tr.t("pilot.mesh"));
        if old != self.look {
            let length = spec.fuselage.length.value as f32;
            if let Some(live) = &self.live {
                live.set_slice(self.look.request(length));
            }
        }
    }

    pub(super) fn answers(&mut self, ui: &mut egui::Ui, tr: &Translator) {
        ui.heading(tr.t("pilot.answers"));
        ui.horizontal(|ui| {
            ui.selectable_value(&mut self.tab, Tab::Air, tr.t("pilot.tab_air"));
            ui.selectable_value(&mut self.tab, Tab::Control, tr.t("pilot.tab_control"));
        });
        if !self.settled() {
            ui.horizontal(|ui| {
                ui.spinner();
                ui.label(tr.t("pilot.starting"));
            });
        }
        match self.tab {
            Tab::Air => self.air(ui, tr),
            Tab::Control => self.control(ui, tr),
        }
    }

    fn charts(&self, ui: &mut egui::Ui, tr: &Translator, charts: &[Chart<'_>]) {
        for (title, least, lines) in charts {
            let lines: Vec<Line<'_>> = lines
                .iter()
                .map(|(name, value)| Line {
                    name,
                    points: self.points.iter().map(|p| [p.time, value(p)]).collect(),
                })
                .collect();
            chart(ui, tr.t(title), &lines, *least, 118.0);
        }
    }

    fn air(&self, ui: &mut egui::Ui, tr: &Translator) {
        let (model, flow) = (tr.t("pilot.flight_model"), tr.t("pilot.computed_flow"));
        self.charts(
            ui,
            tr,
            &[
                (
                    "plot.load",
                    0.4,
                    vec![(model, |p| p.load), (flow, |p| p.flow_load)],
                ),
                (
                    "plot.lift",
                    0.2,
                    vec![(model, |p| p.lift), (flow, |p| p.flow_lift)],
                ),
                (
                    "plot.angles",
                    2.0,
                    vec![
                        (tr.t("label.alpha"), |p| p.alpha),
                        (tr.t("label.beta"), |p| p.beta),
                    ],
                ),
                ("plot.stress", 40.0, vec![("", |p| p.stress)]),
            ],
        );
        if self
            .sim
            .as_ref()
            .is_some_and(|s| s.sample().state.mach() < 0.2)
        {
            ui.label(tr.t("pilot.slow_air"));
        }
        ui.label(RichText::new(tr.t("pilot.scope")).small().weak());
    }

    fn control(&mut self, ui: &mut egui::Ui, tr: &Translator) {
        let (actual, wanted) = (tr.t("pilot.actual"), tr.t("pilot.wanted"));
        self.charts(
            ui,
            tr,
            &[
                (
                    "plot.altitude",
                    50.0,
                    vec![(actual, |p| p.altitude), (wanted, |p| p.plan[0])],
                ),
                (
                    "plot.speed",
                    10.0,
                    vec![(actual, |p| p.speed), (wanted, |p| p.plan[1])],
                ),
                (
                    "plot.attitude",
                    4.0,
                    vec![
                        (tr.t("plot.pitch"), |p| p.pitch),
                        (tr.t("plot.roll"), |p| p.roll),
                    ],
                ),
                (
                    "plot.surfaces",
                    2.0,
                    vec![
                        (tr.t("flight.elevator"), |p| p.surfaces[0]),
                        (tr.t("flight.aileron"), |p| p.surfaces[1]),
                        (tr.t("flight.rudder"), |p| p.surfaces[2]),
                    ],
                ),
                ("plot.thrust", 10.0, vec![("", |p| p.thrust)]),
            ],
        );
        let Some(sim) = &self.sim else { return };
        let old = |(time, _): &(f64, Theory)| !(0.0..LINEAR).contains(&(sim.time() - time));
        if self.linear.as_ref().is_none_or(old) {
            let theory = Theory::about(&sim.present_model(), Channel::ElevatorToPitch);
            self.linear = Some((sim.time(), theory));
        }
        ui.add_space(8.0);
        ui.heading(tr.t("pilot.linear"));
        if let Some((_, theory)) = &self.linear {
            linear_summary(ui, tr, theory);
        }
    }

    /// Navigation over the picture: what to do, the map and the approach.
    pub(super) fn navigation(&self, painter: &egui::Painter, tr: &Translator, rect: Rect) {
        let Some(sim) = &self.sim else { return };
        let Some(mission) = sim.mission() else { return };
        let now = sim.sample();
        let advice = mission.advice(&sim.plane, &now.state);
        let top = rect.center_top() + vec2(0.0, 10.0);
        let line = |i: f32, text: &str| {
            label(painter, top + vec2(0.0, 23.0 * i), Align2::CENTER_TOP, text);
        };
        let phase = tr.t(phase_key(mission.phase));
        if self.autopilot {
            line(
                0.0,
                &tr.fill("guide.automatic", &[("phase", phase.to_owned())]),
            );
        } else {
            line(0.0, &format!("{phase}: {}", tr.t(guide_key(mission.phase))));
        }
        let course = advice.fix.course.to_degrees().rem_euclid(360.0);
        line(
            1.0,
            &tr.fill(
                "guide.targets",
                &[
                    ("speed", format!("{:.0}", advice.speed)),
                    ("altitude", format!("{:.0}", advice.altitude)),
                    ("course", format!("{course:.0}")),
                    ("distance", format!("{:.1}", advice.to_go.max(0.0) / 1000.0)),
                ],
            ),
        );
        if let Some(crash) = sim.crash() {
            line(2.0, tr.t(crash_key(crash)));
        } else if let (Some(sink), Some([along, off])) = (sim.touchdown(), self.landing) {
            let values = [
                ("sink", format!("{sink:.1}")),
                ("along", format!("{along:.0}")),
                ("off", format!("{off:.1}")),
            ];
            line(2.0, &tr.fill("guide.landing", &values));
        } else if !self.running && sim.time() < 0.01 {
            line(2.0, tr.t("guide.ready"));
        }
        if mission.phase >= Phase::Descent
            && mission.phase <= Phase::Flare
            && advice.to_go < 40_000.0
        {
            let center = rect.center_bottom() - vec2(0.0, 75.0);
            approach(painter, center, &advice, &now);
        }
        let side = (0.3 * rect.width()).min(0.42 * rect.height()).min(240.0);
        let corner = rect.max - vec2(side + 10.0, side + 10.0);
        let frame = Rect::from_min_size(corner, vec2(side, side));
        if let Flight::Route(i) = self.flight
            && let Some(route) = Route::ALL.get(i)
        {
            map(painter, tr, frame, &self.world, mission, &now, route);
        }
    }
}

/// Title, smallest range and lines of a chart.
type Chart<'a> = (&'static str, f64, Vec<(&'a str, fn(&Point) -> f64)>);

/// Deviation from the approach path. The bars show where the path is, seen from the aircraft.
fn approach(painter: &egui::Painter, center: Pos2, advice: &Advice, now: &Sample) {
    const HALF: f32 = 50.0;
    let rect = Rect::from_center_size(center, egui::Vec2::splat(2.0 * HALF));
    painter.rect_filled(rect, 6.0, Color32::from_black_alpha(150));
    let weak = Stroke::new(1.0, Color32::from_gray(120));
    painter.circle_stroke(center, 4.0, weak);
    for i in [-2.0_f32, -1.0, 1.0, 2.0] {
        painter.circle_filled(center + vec2(i * 20.0, 0.0), 2.0, weak.color);
        painter.circle_filled(center + vec2(0.0, i * 20.0), 2.0, weak.color);
    }
    // Full deflection stands for 2.5 degrees across and 0.7 degrees in height.
    let distance = advice.to_go.max(0.0) + 300.0;
    let across = advice.fix.offset.atan2(distance + 3000.0).to_degrees() / 2.5;
    let above = (now.state.altitude() - advice.altitude)
        .atan2(distance)
        .to_degrees()
        / 0.7;
    let [across, above] = [across, above].map(|v| v.clamp(-1.0, 1.0) as f32 * 0.9 * HALF);
    let bar = Stroke::new(2.5, PINK);
    painter.vline(center.x - across, rect.y_range().shrink(6.0), bar);
    painter.hline(rect.x_range().shrink(6.0), center.y + above, bar);
}

fn map(
    painter: &egui::Painter,
    tr: &Translator,
    rect: Rect,
    world: &World,
    mission: &Mission,
    now: &Sample,
    route: &Route,
) {
    let painter = painter.with_clip_rect(rect);
    painter.rect_filled(rect, 6.0, Color32::from_rgba_unmultiplied(12, 24, 42, 215));
    let track = &mission.plan.track;
    let way: Vec<DVec2> = (0..=160)
        .map(|i| track.at(track.distance * f64::from(i) / 160.0).position)
        .collect();
    let (lo, hi) = way
        .iter()
        .fold((DVec2::INFINITY, DVec2::NEG_INFINITY), |(lo, hi), p| {
            (lo.min(*p), hi.max(*p))
        });
    let middle = 0.5 * (lo + hi);
    let scale = f64::from(rect.width()) / (1.35 * (hi - lo).max_element());
    let at = |p: DVec2| {
        let d = (p - middle) * scale;
        rect.center() + vec2(d.x as f32, -d.y as f32)
    };
    let line = |points: Vec<Pos2>, width, color| {
        painter.add(Shape::line(points, Stroke::new(width, color)));
    };
    if let Some(scenery) = &world.scenery {
        for ring in &scenery.coast {
            let points = ring.iter().chain(ring.first()).map(|p| at(*p)).collect();
            line(points, 1.0, Color32::from_rgb(120, 150, 130));
        }
    }
    line(way.into_iter().map(at).collect(), 1.5, PINK);
    for (runway, strip) in world.runways.iter().zip([route.from, route.to]) {
        let point = at(runway.start.position);
        painter.circle_filled(point, 3.5, Color32::WHITE);
        let align = if point.x > rect.center().x {
            Align2::RIGHT_CENTER
        } else {
            Align2::LEFT_CENTER
        };
        let away = if point.x > rect.center().x { -7.0 } else { 7.0 };
        let name = tr.t(airport_key(strip.airport));
        label(&painter, point + vec2(away, 0.0), align, name);
    }
    let s = &now.state;
    let here = at(DVec2::new(s.east(), s.north()));
    let (sin, cos) = (s.heading() as f32).sin_cos();
    let turned = |x: f32, y: f32| here + vec2(x.mul_add(cos, y * sin), x.mul_add(sin, -y * cos));
    let shape = vec![turned(0.0, 9.0), turned(5.5, -6.0), turned(-5.5, -6.0)];
    painter.add(Shape::convex_polygon(shape, AMBER, Stroke::NONE));
}

/// Values of the charts now.
pub(super) fn point(sim: &FlightSim) -> Point {
    let now = sim.sample();
    let s = &now.state;
    let c = &now.controls;
    let pressure = 0.5 * atmosphere(s.altitude()).density * s.airspeed().powi(2);
    let weight = sim.plane.mass * sim_core::flight::GRAVITY;
    let advice = sim.mission().map(|m| m.advice(&sim.plane, s));
    // The coefficient means nothing while the wing hardly carries.
    let lift = if s.mach() > 0.1 {
        now.load_factor * weight / (pressure * sim.plane.aero.wing_area)
    } else {
        f64::NAN
    };
    Point {
        time: now.time,
        load: now.load_factor,
        flow_load: f64::NAN,
        alpha: s.alpha().to_degrees(),
        beta: s.beta().to_degrees(),
        lift,
        flow_lift: f64::NAN,
        stress: f64::NAN,
        altitude: s.altitude(),
        speed: s.airspeed(),
        plan: advice.map_or([f64::NAN; 2], |a| [a.altitude, a.speed]),
        pitch: s.pitch().to_degrees(),
        roll: s.roll().to_degrees(),
        surfaces: [c.elevator, c.aileron, c.rudder].map(f64::to_degrees),
        thrust: 100.0 * sim.throttle(),
    }
}
