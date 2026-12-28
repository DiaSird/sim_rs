//! Game controllers. They are found by themselves, also when connected later.

use super::input::Action;
use gilrs::{Axis, Button, EventType, GamepadId, Gilrs};

/// Movement of a stick that is ignored, because sticks never rest exactly in the middle.
const DEAD_ZONE: f32 = 0.12;

/// State of the controller in use.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Pad {
    pub name: String,
    /// Pitch, roll and yaw as in [`Input`](super::input::Input).
    pub stick: [f64; 3],
    /// Direction in which the throttle is moved.
    pub throttle: f64,
    pub brakes: bool,
    pub actions: Vec<Action>,
}

#[derive(Default)]
pub struct Controller {
    gilrs: Option<Gilrs>,
    active: Option<GamepadId>,
}

/// Fine near the middle and strong at the end.
fn shaped(value: f32) -> f64 {
    let beyond = ((value.abs() - DEAD_ZONE) / (1.0 - DEAD_ZONE)).clamp(0.0, 1.0);
    f64::from((beyond * 0.6_f32.mul_add(beyond, 0.4)).copysign(value))
}

const fn action(button: Button) -> Option<Action> {
    Some(match button {
        Button::South => Action::Autopilot,
        Button::North => Action::Copilot,
        Button::West => Action::Gear,
        Button::DPadUp => Action::FlapsUp,
        Button::DPadDown => Action::FlapsDown,
        Button::Start => Action::Pause,
        _ => return None,
    })
}

/// Turns axes and buttons into flight controls. Pulling the left stick raises the nose.
fn mapped(axis: impl Fn(Axis) -> f32, button: impl Fn(Button) -> f32) -> Pad {
    let shoulders = button(Button::RightTrigger) - button(Button::LeftTrigger);
    let yaw = shaped(axis(Axis::RightStickX)) + f64::from(shoulders);
    Pad {
        stick: [
            shaped(-axis(Axis::LeftStickY)),
            shaped(axis(Axis::LeftStickX)),
            yaw.clamp(-1.0, 1.0),
        ],
        throttle: shaped(button(Button::RightTrigger2) - button(Button::LeftTrigger2)),
        brakes: button(Button::East) > 0.5,
        ..Pad::default()
    }
}

impl Controller {
    /// Without support by the system there is simply no controller.
    pub fn new() -> Self {
        Self {
            gilrs: Gilrs::new().ok(),
            active: None,
        }
    }

    /// State of the controller that was used last.
    pub fn poll(&mut self) -> Option<Pad> {
        let gilrs = self.gilrs.as_mut()?;
        let mut actions = Vec::new();
        while let Some(event) = gilrs.next_event() {
            match event.event {
                EventType::Disconnected => {}
                EventType::ButtonPressed(button, _) => {
                    self.active = Some(event.id);
                    actions.extend(action(button));
                }
                EventType::AxisChanged(_, value, _) if value.abs() < 0.5 => {}
                _ => self.active = Some(event.id),
            }
        }
        let used = self.active.and_then(|id| gilrs.connected_gamepad(id));
        let pad = used.or_else(|| gilrs.gamepads().next().map(|(_, pad)| pad))?;
        Some(Pad {
            name: pad.name().to_owned(),
            actions,
            ..mapped(
                |axis| pad.value(axis),
                |button| {
                    pad.button_data(button)
                        .map_or(0.0, gilrs::ev::state::ButtonData::value)
                },
            )
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sticks_rest_in_the_middle_and_reach_the_end() {
        assert!(shaped(0.1).abs() < 1e-9 && shaped(-0.1).abs() < 1e-9);
        assert!((shaped(1.0) - 1.0).abs() < 1e-6 && (shaped(-1.0) + 1.0).abs() < 1e-6);
        assert!(shaped(0.5) > 0.0 && shaped(0.5) < 0.5);
    }

    #[test]
    fn controls_have_the_right_direction() {
        let still = mapped(|_| 0.0, |_| 0.0);
        assert_eq!(still, Pad::default());
        let pulled = mapped(
            |a| match a {
                Axis::LeftStickY => -1.0,
                Axis::LeftStickX => 0.5,
                _ => 0.0,
            },
            |b| {
                f32::from(u8::from(matches!(
                    b,
                    Button::RightTrigger2 | Button::RightTrigger
                )))
            },
        );
        assert!(pulled.stick[0] > 0.9 && pulled.stick[1] > 0.1 && pulled.stick[2] > 0.9);
        assert!(pulled.throttle > 0.9 && !pulled.brakes);
        assert_eq!(action(Button::South), Some(Action::Autopilot));
        assert_eq!(action(Button::East), None);
    }
}
