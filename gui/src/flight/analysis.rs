//! What linear control theory says about a flight.

use sim_core::flight::{
    Channel, FlightSim, Gains, LinearModel, Margins, Mode, ModeKind, TransferFunction,
};

/// Results derived from the linear model at one flight condition.
pub struct Theory {
    pub modes: Vec<Mode>,
    pub pitch: Margins,
    pub roll: Margins,
    pub channel: Channel,
    pub step: Vec<[f64; 2]>,
    pub gain: Vec<[f64; 2]>,
    pub transfer: TransferFunction,
}

impl Theory {
    /// About the condition at the start.
    pub fn new(sim: &FlightSim, channel: Channel) -> Self {
        Self::about(&sim.linear_model(), channel)
    }

    pub fn about(model: &LinearModel, channel: Channel) -> Self {
        let gains = Gains::design(model);
        let g = model.transfer(channel);
        let step = g.step_response(0.05, 401);
        Self {
            modes: model.modes(),
            pitch: gains.pitch_loop(model).margins(),
            roll: gains.roll_loop(model).margins(),
            channel,
            step: step
                .into_iter()
                .enumerate()
                .map(|(i, y)| [i as f64 * 0.05, y])
                .collect(),
            gain: (0..=200)
                .map(|i| {
                    let decade = f64::from(i).mul_add(0.02, -2.0);
                    [
                        decade,
                        20.0 * g.at_frequency(10.0_f64.powf(decade)).abs().log10(),
                    ]
                })
                .collect(),
            transfer: g,
        }
    }
}

pub const fn mode_key(kind: ModeKind) -> &'static str {
    match kind {
        ModeKind::ShortPeriod => "mode.short_period",
        ModeKind::Phugoid => "mode.phugoid",
        ModeKind::DutchRoll => "mode.dutch_roll",
        ModeKind::RollSubsidence => "mode.roll",
        ModeKind::Spiral => "mode.spiral",
        ModeKind::Other => "mode.other",
    }
}

pub const fn channel_key(channel: Channel) -> &'static str {
    match channel {
        Channel::ElevatorToPitch => "channel.elevator_pitch",
        Channel::ElevatorToPitchRate => "channel.elevator_rate",
        Channel::AileronToRoll => "channel.aileron_roll",
        Channel::RudderToYawRate => "channel.rudder_yaw",
        Channel::RudderToSideslip => "channel.rudder_slip",
    }
}
