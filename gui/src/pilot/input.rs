//! Keyboard and pointer as the controls of the aircraft.

use eframe::egui::{self, Color32, Key, Sense, Stroke, vec2};

/// How fast the stick follows a key, in full deflections per second.
const FOLLOW: f64 = 3.5;

#[derive(Default)]
pub struct Input {
    /// Pitch, roll and yaw from -1 to 1. Positive raises the nose, and turns to the right.
    pub stick: [f64; 3],
    /// Direction in which the throttle is moved.
    pub throttle: f64,
    pub spoilers: f64,
    /// Overrides the user.
    pub fixed: Option<[f64; 3]>,
    wanted: [f64; 3],
    /// Pitch and roll set with the pointer.
    pointer: Option<[f64; 2]>,
}

impl Input {
    /// Reads the keys. Pulling the stick, the key down, raises the nose as in an aircraft.
    pub fn read(&mut self, ctx: &egui::Context) {
        // The arrow keys belong to the stick, not to the sliders.
        ctx.memory_mut(|m| {
            if let Some(id) = m.focused() {
                m.surrender_focus(id);
            }
        });
        let axis = |i: &egui::InputState, plus: [Key; 2], minus: [Key; 2]| {
            let down = |keys: [Key; 2]| f64::from(u8::from(keys.iter().any(|k| i.key_down(*k))));
            down(plus) - down(minus)
        };
        ctx.input(|i| {
            self.wanted = [
                axis(i, [Key::S, Key::ArrowDown], [Key::W, Key::ArrowUp]),
                axis(i, [Key::D, Key::ArrowRight], [Key::A, Key::ArrowLeft]),
                axis(i, [Key::E, Key::E], [Key::Q, Key::Q]),
            ];
            self.throttle = axis(i, [Key::R, Key::PageUp], [Key::F, Key::PageDown]);
            self.spoilers = f64::from(u8::from(i.key_down(Key::B)));
        });
    }

    /// Moves the stick towards the keys that are held, or to the pointer.
    pub fn advance(&mut self, elapsed: f64) {
        let mut wanted = self.wanted;
        if let Some([pitch, roll]) = self.pointer {
            wanted = [pitch, roll, wanted[2]];
        }
        let wanted = self.fixed.unwrap_or(wanted);
        let most = FOLLOW * elapsed;
        for (now, to) in self.stick.iter_mut().zip(wanted) {
            *now += (to - *now).clamp(-most, most);
        }
    }

    /// A stick to drag with the pointer. It shows the keys as well.
    pub fn pad(&mut self, ui: &mut egui::Ui, size: f32) {
        let (rect, response) = ui.allocate_exact_size(vec2(size, size), Sense::drag());
        let reach = 0.42 * size;
        self.pointer = response
            .interact_pointer_pos()
            .filter(|_| response.dragged() || response.is_pointer_button_down_on())
            .map(|p| {
                let d = (p - rect.center()) / reach;
                [d.y, d.x].map(|v| f64::from(v.clamp(-1.0, 1.0)))
            });
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, 8.0, ui.visuals().extreme_bg_color);
        let weak = Stroke::new(1.0, ui.visuals().weak_text_color().gamma_multiply(0.5));
        painter.hline(rect.x_range(), rect.center().y, weak);
        painter.vline(rect.center().x, rect.y_range(), weak);
        let [pitch, roll, yaw] = self.stick.map(|v| v as f32);
        let knob = rect.center() + vec2(roll, pitch) * reach;
        let color = Color32::from_rgb(240, 150, 60);
        painter.line_segment([rect.center(), knob], Stroke::new(2.0, color));
        painter.circle_filled(knob, 8.0, color);
        // Pedals along the lower edge.
        let y = rect.bottom() - 5.0;
        let x = yaw.mul_add(reach, rect.center().x);
        painter.hline(
            rect.center().x.min(x)..=rect.center().x.max(x),
            y,
            (4.0, color),
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stick_follows_and_returns_to_the_middle() {
        let mut input = Input {
            wanted: [1.0, -1.0, 0.0],
            ..Input::default()
        };
        input.advance(0.1);
        assert!(input.stick[0] > 0.2 && input.stick[0] < 0.5);
        input.advance(1.0);
        assert_eq!(input.stick, [1.0, -1.0, 0.0]);
        input.wanted = [0.0; 3];
        input.advance(1.0);
        assert_eq!(input.stick, [0.0; 3]);
    }
}
