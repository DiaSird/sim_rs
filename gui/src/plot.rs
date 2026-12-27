//! Small line charts and an attitude indicator.

use eframe::egui::{self, Align2, Color32, FontId, Pos2, Rect, Sense, Shape, Stroke, pos2, vec2};

/// Line colors that stay apart on the dark background.
pub const COLORS: [Color32; 3] = [
    Color32::from_rgb(90, 165, 250),
    Color32::from_rgb(240, 150, 60),
    Color32::from_rgb(80, 205, 150),
];

pub struct Line<'a> {
    pub name: &'a str,
    pub points: Vec<[f64; 2]>,
}

/// Smallest range around all values that is at least `least` high.
fn value_range(lines: &[Line<'_>], least: f64) -> (f64, f64) {
    let values = lines
        .iter()
        .flat_map(|l| &l.points)
        .map(|p| p[1])
        .filter(|v| v.is_finite());
    let (lo, hi) = values.fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), v| {
        (lo.min(v), hi.max(v))
    });
    if lo > hi {
        return (0.0, least);
    }
    let pad = (0.5 * (least - (hi - lo))).max(0.05 * (hi - lo));
    (lo - pad, hi + pad)
}

/// Draws lines over a shared horizontal axis. `least` is the smallest vertical range shown, so
/// that tiny changes do not fill the chart.
pub fn chart(ui: &mut egui::Ui, title: &str, lines: &[Line<'_>], least: f64, height: f32) {
    let (rect, _) = ui.allocate_exact_size(vec2(ui.available_width(), height), Sense::hover());
    let painter = ui.painter_at(rect);
    let (text, weak) = (ui.visuals().text_color(), ui.visuals().weak_text_color());
    painter.rect_filled(rect, 4.0, ui.visuals().extreme_bg_color);
    let font = FontId::proportional(11.0);
    let titled = painter.text(
        rect.min + vec2(8.0, 4.0),
        Align2::LEFT_TOP,
        title,
        font.clone(),
        text,
    );
    let area = Rect::from_min_max(rect.min + vec2(52.0, 22.0), rect.max - vec2(8.0, 8.0));
    let (lo, hi) = value_range(lines, least);
    let xs = lines.iter().flat_map(|l| &l.points).map(|p| p[0]);
    let (x0, x1) = xs.fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), x| {
        (a.min(x), b.max(x))
    });
    let place = |p: &[f64; 2]| -> Pos2 {
        let tx = ((p[0] - x0) / (x1 - x0).max(1e-9)) as f32;
        let ty = ((p[1] - lo) / (hi - lo)) as f32;
        pos2(
            egui::lerp(area.x_range(), tx),
            egui::lerp(area.bottom()..=area.top(), ty),
        )
    };
    let digits = (1.5 - (hi - lo).log10()).ceil().clamp(0.0, 5.0) as usize;
    for t in [0.0_f32, 0.5, 1.0] {
        let y = egui::lerp(area.bottom()..=area.top(), t);
        painter.hline(
            area.x_range(),
            y,
            Stroke::new(1.0, weak.gamma_multiply(0.3)),
        );
        let label = format!("{:.digits$}", f64::from(t).mul_add(hi - lo, lo));
        painter.text(
            pos2(area.left() - 5.0, y),
            Align2::RIGHT_CENTER,
            label,
            font.clone(),
            weak,
        );
    }
    let mut legend_x = titled.right() + 14.0;
    for (line, color) in lines.iter().zip(COLORS) {
        let points: Vec<Pos2> = line
            .points
            .iter()
            .filter(|p| p[1].is_finite())
            .map(place)
            .collect();
        painter.add(Shape::line(points, Stroke::new(1.6, color)));
        if lines.len() > 1 {
            let y = titled.center().y;
            painter.hline(legend_x..=legend_x + 12.0, y, Stroke::new(2.5, color));
            let at = pos2(legend_x + 16.0, y);
            let named = painter.text(at, Align2::LEFT_CENTER, line.name, font.clone(), text);
            legend_x = named.right() + 12.0;
        }
    }
}

/// Draws a horizontal color scale with its title and end values into the lower left corner.
pub fn color_strip(
    painter: &egui::Painter,
    view: Rect,
    title: &str,
    ends: [String; 2],
    color: impl Fn(f32) -> [f32; 3],
) {
    const STEPS: usize = 48;
    let bar = Rect::from_min_size(view.left_bottom() + vec2(12.0, -26.0), vec2(150.0, 8.0));
    let mut mesh = egui::Mesh::default();
    for i in 0..=STEPS {
        let t = i as f32 / STEPS as f32;
        let [r, g, b] = color(t).map(|c| (c * 255.0).round() as u8);
        for y in [bar.top(), bar.bottom()] {
            let x = egui::lerp(bar.x_range(), t);
            mesh.colored_vertex(pos2(x, y), Color32::from_rgb(r, g, b));
        }
        if i > 0 {
            let n = 2 * i as u32;
            mesh.add_triangle(n - 2, n - 1, n);
            mesh.add_triangle(n - 1, n + 1, n);
        }
    }
    painter.add(mesh);
    let text = Color32::from_rgb(222, 229, 240);
    let font = FontId::proportional(11.0);
    let above = bar.left_top() - vec2(0.0, 3.0);
    painter.text(above, Align2::LEFT_BOTTOM, title, font.clone(), text);
    let below = [
        (bar.left_bottom(), Align2::LEFT_TOP),
        (bar.right_bottom(), Align2::RIGHT_TOP),
    ];
    for ((at, align), end) in below.into_iter().zip(ends) {
        painter.text(at + vec2(0.0, 1.0), align, end, font.clone(), text);
    }
}

/// Artificial horizon seen from the cockpit. Angles are in radians.
pub fn horizon(ui: &mut egui::Ui, roll: f64, pitch: f64, size: f32) {
    let (rect, _) = ui.allocate_exact_size(egui::Vec2::splat(size), Sense::hover());
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, 6.0, Color32::from_rgb(45, 110, 175));
    let per_degree = size / 50.0;
    let (sin, cos) = (-roll as f32).sin_cos();
    // Turns a point given in horizon coordinates, with y down.
    let place = |x: f32, y: f32| {
        let y = (pitch.to_degrees() as f32).mul_add(per_degree, y);
        rect.center() + vec2(x.mul_add(cos, -y * sin), x.mul_add(sin, y * cos))
    };
    let far = 4.0 * size;
    painter.add(Shape::convex_polygon(
        vec![
            place(-far, 0.0),
            place(far, 0.0),
            place(far, far),
            place(-far, far),
        ],
        Color32::from_rgb(120, 85, 50),
        Stroke::new(1.5, Color32::WHITE),
    ));
    for degrees in [-20.0_f32, -10.0, 10.0, 20.0] {
        let y = -degrees * per_degree;
        painter.line_segment(
            [place(-0.12 * size, y), place(0.12 * size, y)],
            Stroke::new(1.0, Color32::WHITE),
        );
    }
    let mark = Stroke::new(3.0, Color32::from_rgb(255, 210, 60));
    let c = rect.center();
    painter.hline(
        0.3_f32.mul_add(-size, c.x)..=0.1_f32.mul_add(-size, c.x),
        c.y,
        mark,
    );
    painter.hline(
        0.1_f32.mul_add(size, c.x)..=0.3_f32.mul_add(size, c.x),
        c.y,
        mark,
    );
    painter.circle_filled(c, 2.5, mark.color);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn range_never_collapses() {
        let line = |values: &[f64]| Line {
            name: "",
            points: values.iter().map(|&v| [0.0, v]).collect(),
        };
        assert_eq!(value_range(&[line(&[5.0, 5.0])], 2.0), (4.0, 6.0));
        assert_eq!(value_range(&[line(&[])], 2.0), (0.0, 2.0));
        let (lo, hi) = value_range(&[line(&[0.0, f64::NAN, 100.0])], 2.0);
        assert!(lo < 0.0 && hi > 100.0 && hi < 110.0);
    }
}
