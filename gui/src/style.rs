//! Glass look: translucent rounded panels over the 3D view.

use eframe::egui::{self, Color32, CornerRadius, Frame, Margin, Shadow, Stroke};

pub const GLASS: Color32 = Color32::from_rgba_premultiplied(22, 31, 48, 178);

pub fn apply(ctx: &egui::Context) {
    ctx.set_theme(egui::Theme::Dark);
    ctx.all_styles_mut(|style| {
        style.spacing.item_spacing = egui::vec2(8.0, 6.0);
        style.spacing.button_padding = egui::vec2(9.0, 4.0);
        let v = &mut style.visuals;
        let radius = CornerRadius::same(8);
        for w in [
            &mut v.widgets.inactive,
            &mut v.widgets.hovered,
            &mut v.widgets.active,
            &mut v.widgets.open,
        ] {
            w.corner_radius = radius;
        }
        v.widgets.inactive.weak_bg_fill = Color32::from_white_alpha(18);
        v.widgets.inactive.bg_fill = Color32::from_white_alpha(28);
        v.widgets.hovered.weak_bg_fill = Color32::from_white_alpha(36);
        v.widgets.noninteractive.bg_stroke = Stroke::new(1.0, Color32::from_white_alpha(28));
        v.widgets.noninteractive.fg_stroke.color = Color32::from_rgb(222, 229, 240);
        v.selection.bg_fill = Color32::from_rgb(38, 112, 196);
        v.extreme_bg_color = Color32::from_black_alpha(90);
        v.panel_fill = Color32::from_rgb(19, 28, 43);
        v.window_fill = Color32::from_rgb(27, 38, 57);
        v.weak_text_color = Some(Color32::from_rgb(158, 172, 194));
    });
}

/// Frame of a floating panel.
pub fn glass() -> Frame {
    Frame::new()
        .fill(GLASS)
        .stroke(Stroke::new(1.0, Color32::from_white_alpha(40)))
        .corner_radius(14)
        .inner_margin(Margin::symmetric(14, 12))
        .outer_margin(Margin::same(8))
        .shadow(Shadow {
            offset: [0, 4],
            blur: 18,
            spread: 0,
            color: Color32::from_black_alpha(90),
        })
}
