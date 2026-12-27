use super::dynamics::at;
use super::{Airframe, Complex, Controls, State, TransferFunction, Trim};

/// Four states and two inputs: `x' = a x + b u`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StateSpace {
    pub a: [[f64; 4]; 4],
    pub b: [[f64; 2]; 4],
}

impl StateSpace {
    /// Transfer function from one input to a weighted sum of the states.
    ///
    /// Uses the Faddeev-LeVerrier recursion for the resolvent of `a`.
    pub fn transfer(&self, input: usize, output: [f64; 4]) -> TransferFunction {
        let b = self.b.map(|row| row[input]);
        // m holds the current matrix coefficient of adj(sI - a).
        let mut m: [[f64; 4]; 4] =
            std::array::from_fn(|i| std::array::from_fn(|j| f64::from(u8::from(i == j))));
        let mut den = vec![1.0];
        let mut num = Vec::with_capacity(4);
        for k in 1..=4 {
            num.push(
                (0..4)
                    .map(|i| output[i] * (0..4).map(|j| m[i][j] * b[j]).sum::<f64>())
                    .sum(),
            );
            let am: [[f64; 4]; 4] = std::array::from_fn(|i| {
                std::array::from_fn(|j| (0..4).map(|n| self.a[i][n] * m[n][j]).sum())
            });
            let c = -(0..4).map(|i| am[i][i]).sum::<f64>() / f64::from(k);
            den.push(c);
            m = am;
            for (i, row) in m.iter_mut().enumerate() {
                row[i] += c;
            }
        }
        TransferFunction::new(num, den)
    }

    pub fn eigenvalues(&self) -> Vec<Complex> {
        self.transfer(0, [1.0, 0.0, 0.0, 0.0]).poles()
    }
}

/// Input and output pairs of interest for control.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Channel {
    ElevatorToPitch,
    ElevatorToPitchRate,
    AileronToRoll,
    RudderToYawRate,
    RudderToSideslip,
}

impl Channel {
    pub const ALL: [Self; 5] = [
        Self::ElevatorToPitch,
        Self::ElevatorToPitchRate,
        Self::AileronToRoll,
        Self::RudderToYawRate,
        Self::RudderToSideslip,
    ];
}

/// Classical name of a natural motion.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ModeKind {
    ShortPeriod,
    Phugoid,
    DutchRoll,
    RollSubsidence,
    Spiral,
    /// Does not fit the usual pattern.
    Other,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mode {
    pub kind: ModeKind,
    pub pole: Complex,
}

impl Mode {
    /// Undamped natural frequency in rad/s.
    pub fn frequency(&self) -> f64 {
        self.pole.abs()
    }

    pub fn damping(&self) -> f64 {
        -self.pole.re / self.pole.abs().max(1e-12)
    }
}

/// Small motions about a trimmed flight condition.
#[derive(Clone, Copy, Debug)]
pub struct LinearModel {
    /// States u, w, q, θ. Inputs elevator and thrust.
    pub longitudinal: StateSpace,
    /// States v, p, r, φ. Inputs aileron and rudder.
    pub lateral: StateSpace,
    pub airspeed: f64,
}

impl LinearModel {
    /// Differentiates the equations of motion numerically at the trim point.
    pub fn new(plane: &Airframe, trim: &Trim) -> Self {
        let slope = |change: &dyn Fn(&mut State, &mut Controls, f64), step: f64| -> [f64; 12] {
            let side = |h: f64| {
                let (mut x, mut u) = (trim.state, trim.controls);
                change(&mut x, &mut u, h);
                plane.derivative(&x, &u).0
            };
            let (hi, lo) = (side(step), side(-step));
            std::array::from_fn(|i| (hi[i] - lo[i]) / (2.0 * step))
        };
        let by_state =
            |i: usize| slope(&move |x, _, h| x.0[i] += h, if i < 3 { 1e-2 } else { 1e-4 });
        let block = |states: [usize; 4], inputs: [[f64; 12]; 2]| {
            let columns = states.map(by_state);
            StateSpace {
                a: std::array::from_fn(|i| std::array::from_fn(|j| columns[j][states[i]])),
                b: std::array::from_fn(|i| std::array::from_fn(|j| inputs[j][states[i]])),
            }
        };
        Self {
            longitudinal: block(
                [at::U, at::W, at::Q, at::THETA],
                [
                    slope(&|_, u, h| u.elevator += h, 1e-4),
                    slope(&|_, u, h| u.thrust += h, 10.0),
                ],
            ),
            lateral: block(
                [at::V, at::P, at::R, at::PHI],
                [
                    slope(&|_, u, h| u.aileron += h, 1e-4),
                    slope(&|_, u, h| u.rudder += h, 1e-4),
                ],
            ),
            airspeed: trim.state.airspeed(),
        }
    }

    pub fn transfer(&self, channel: Channel) -> TransferFunction {
        match channel {
            Channel::ElevatorToPitch => self.longitudinal.transfer(0, [0.0, 0.0, 0.0, 1.0]),
            Channel::ElevatorToPitchRate => self.longitudinal.transfer(0, [0.0, 0.0, 1.0, 0.0]),
            Channel::AileronToRoll => self.lateral.transfer(0, [0.0, 0.0, 0.0, 1.0]),
            Channel::RudderToYawRate => self.lateral.transfer(1, [0.0, 0.0, 1.0, 0.0]),
            Channel::RudderToSideslip => self
                .lateral
                .transfer(1, [1.0 / self.airspeed, 0.0, 0.0, 0.0]),
        }
    }

    /// Natural motions, with one entry for each oscillating pair.
    pub fn modes(&self) -> Vec<Mode> {
        let mut out = Vec::new();
        for (system, longitudinal) in [(&self.longitudinal, true), (&self.lateral, false)] {
            let mut poles = system.eigenvalues();
            poles.retain(|p| p.im > -1e-6);
            poles.sort_by(|a, b| b.abs().total_cmp(&a.abs()));
            let oscillating = |p: &Complex| p.im > 1e-6;
            let real = poles.iter().filter(|p| !oscillating(p)).count();
            let mut reals = [ModeKind::RollSubsidence, ModeKind::Spiral].into_iter();
            let mut pairs = [ModeKind::ShortPeriod, ModeKind::Phugoid].into_iter();
            for pole in poles {
                let kind = match (longitudinal, oscillating(&pole)) {
                    (true, true) if real == 0 => pairs.next(),
                    (false, true) if real == 2 => Some(ModeKind::DutchRoll),
                    (false, false) if real == 2 => reals.next(),
                    _ => None,
                };
                out.push(Mode {
                    kind: kind.unwrap_or(ModeKind::Other),
                    pole,
                });
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::aircraft::Catalog;

    #[test]
    fn transfer_function_matches_a_hand_calculation() {
        // Double integrator chain: x0' = x1, x1' = -4 x0 - 2 x1 + 3 u.
        let mut a = [[0.0; 4]; 4];
        a[0][1] = 1.0;
        a[1] = [-4.0, -2.0, 0.0, 0.0];
        a[2][2] = -1.0;
        a[3][3] = -5.0;
        let mut b = [[0.0; 2]; 4];
        b[1][0] = 3.0;
        let g = StateSpace { a, b }.transfer(0, [1.0, 0.0, 0.0, 0.0]);
        let (s, one) = (Complex::new(0.3, 1.1), Complex::new(1.0, 0.0));
        let two_s = s + s;
        let want = Complex::new(3.0, 0.0) / (s * s + two_s + Complex::new(4.0, 0.0));
        assert!((g.eval(s) / want - one).abs() < 1e-9);
    }

    #[test]
    fn cruise_shows_the_five_classical_modes() {
        for spec in Catalog::load(None).aircraft {
            let plane = Airframe::new(&spec);
            let model = LinearModel::new(&plane, &plane.trim(10_668.0, 0.78).unwrap());
            let modes = model.modes();
            println!("{}", spec.id);
            for m in &modes {
                println!(
                    "  {:?} w {:.3} z {:.3} {:?}",
                    m.kind,
                    m.frequency(),
                    m.damping(),
                    m.pole
                );
            }
            let find = |kind| *modes.iter().find(|m| m.kind == kind).unwrap();
            let short = find(ModeKind::ShortPeriod);
            let phugoid = find(ModeKind::Phugoid);
            assert!((0.5..5.0).contains(&short.frequency()) && short.damping() > 0.2);
            assert!(phugoid.frequency() < 0.15 && phugoid.frequency() * 5.0 < short.frequency());
            let dutch = find(ModeKind::DutchRoll);
            assert!((0.3..4.0).contains(&dutch.frequency()) && dutch.damping() > 0.0);
            assert!(find(ModeKind::RollSubsidence).pole.re < -0.3);
            assert!(find(ModeKind::Spiral).pole.re.abs() < 0.1);
        }
    }

    #[test]
    fn linear_and_nonlinear_responses_agree_for_small_inputs() {
        let plane = Airframe::new(&Catalog::load(None).aircraft[0]);
        let trim = plane.trim(10_668.0, 0.78).unwrap();
        let g = LinearModel::new(&plane, &trim).transfer(Channel::ElevatorToPitchRate);
        let (dt, step) = (0.01, 1e-4);
        let linear = g.step_response(dt, 500);
        let controls = Controls {
            elevator: trim.controls.elevator + step,
            ..trim.controls
        };
        let mut state = trim.state;
        let peak = linear.iter().fold(0.0_f64, |m, y| m.max(y.abs()));
        for want in linear {
            assert!((state.rates()[1] / step - want).abs() < 0.01 * peak);
            state = plane.step(&state, &controls, dt);
        }
    }
}
