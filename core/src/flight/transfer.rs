use std::ops::{Add, Div, Mul, Sub};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Complex {
    pub re: f64,
    pub im: f64,
}

impl Complex {
    pub const fn new(re: f64, im: f64) -> Self {
        Self { re, im }
    }

    pub fn abs(self) -> f64 {
        self.re.hypot(self.im)
    }

    pub fn arg(self) -> f64 {
        self.im.atan2(self.re)
    }
}

impl Add for Complex {
    type Output = Self;
    fn add(self, o: Self) -> Self {
        Self::new(self.re + o.re, self.im + o.im)
    }
}

impl Sub for Complex {
    type Output = Self;
    fn sub(self, o: Self) -> Self {
        Self::new(self.re - o.re, self.im - o.im)
    }
}

impl Mul for Complex {
    type Output = Self;
    fn mul(self, o: Self) -> Self {
        Self::new(
            self.re.mul_add(o.re, -self.im * o.im),
            self.re.mul_add(o.im, self.im * o.re),
        )
    }
}

impl Div for Complex {
    type Output = Self;
    fn div(self, o: Self) -> Self {
        let n = o.re.mul_add(o.re, o.im * o.im);
        let p = self * Self::new(o.re, -o.im);
        Self::new(p.re / n, p.im / n)
    }
}

/// Stability margins of an open loop under unity negative feedback.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Margins {
    /// Smallest factor by which the gain may grow, in decibels. Infinite if there is none.
    pub gain_db: f64,
    pub phase_deg: f64,
    /// Highest frequency with unit gain, in rad/s.
    pub crossover: f64,
}

/// Ratio of two polynomials in the Laplace variable, highest power first.
#[derive(Clone, Debug, PartialEq)]
pub struct TransferFunction {
    pub num: Vec<f64>,
    pub den: Vec<f64>,
}

impl TransferFunction {
    /// Drops leading coefficients that are zero to rounding.
    pub fn new(num: Vec<f64>, den: Vec<f64>) -> Self {
        let clean = |mut p: Vec<f64>| {
            let scale = p.iter().fold(0.0_f64, |m, c| m.max(c.abs()));
            let first = p
                .iter()
                .position(|c| c.abs() > 1e-12 * scale)
                .unwrap_or(p.len());
            p.drain(..first);
            if p.is_empty() { vec![0.0] } else { p }
        };
        Self {
            num: clean(num),
            den: clean(den),
        }
    }

    /// `gain / (1 + s * lag)`
    pub fn lag(gain: f64, lag: f64) -> Self {
        Self::new(vec![gain], vec![lag, 1.0])
    }

    pub fn series(&self, o: &Self) -> Self {
        Self::new(product(&self.num, &o.num), product(&self.den, &o.den))
    }

    pub fn eval(&self, s: Complex) -> Complex {
        polynomial(&self.num, s) / polynomial(&self.den, s)
    }

    /// Response to a sine wave of angular frequency `omega`.
    pub fn at_frequency(&self, omega: f64) -> Complex {
        self.eval(Complex::new(0.0, omega))
    }

    pub fn poles(&self) -> Vec<Complex> {
        roots(&self.den)
    }

    pub fn zeros(&self) -> Vec<Complex> {
        roots(&self.num)
    }

    pub fn is_stable(&self) -> bool {
        self.poles().iter().all(|p| p.re < 0.0)
    }

    /// Closed loop with unity negative feedback.
    pub fn feedback(&self) -> Self {
        let mut den = self.den.clone();
        let offset = den.len() - self.num.len();
        for (d, n) in den[offset..].iter_mut().zip(&self.num) {
            *d += n;
        }
        Self::new(self.num.clone(), den)
    }

    /// Reads the margins off the frequency response between 0.001 and 100 rad/s.
    pub fn margins(&self) -> Margins {
        const POINTS: i32 = 4000;
        /// Decades between points.
        const STEP: f64 = 5.0 / 4000.0;
        let mut out = Margins {
            gain_db: f64::INFINITY,
            phase_deg: f64::INFINITY,
            crossover: 0.0,
        };
        let mut last: Option<(f64, f64)> = None;
        for i in 0..=POINTS {
            let omega = 10.0_f64.powf(f64::from(i).mul_add(STEP, -3.0));
            let g = self.at_frequency(omega);
            let mut phase = g.arg().to_degrees();
            let gain = g.abs();
            if let Some((old_gain, old_phase)) = last {
                phase = 360.0_f64.mul_add(((old_phase - phase) / 360.0).round(), phase);
                let (old_db, db) = (20.0 * old_gain.log10(), 20.0 * gain.log10());
                if (old_db > 0.0) != (db > 0.0) {
                    let t = old_db / (old_db - db);
                    let margin =
                        ((phase - old_phase).mul_add(t, old_phase) + 180.0).rem_euclid(360.0);
                    out.phase_deg = out.phase_deg.min(margin.min(360.0 - margin));
                    out.crossover = omega * 10.0_f64.powf((t - 1.0) * STEP);
                }
                // Odd multiples of 180 degrees, where feedback turns positive.
                let line = ((old_phase.max(phase) + 180.0) / 360.0)
                    .floor()
                    .mul_add(360.0, -180.0);
                if line >= old_phase.min(phase) && old_phase.max(phase) > old_phase.min(phase) {
                    let t = (line - old_phase) / (phase - old_phase);
                    let crossing = (db - old_db).mul_add(t, old_db);
                    if crossing < 0.0 {
                        out.gain_db = out.gain_db.min(-crossing);
                    }
                }
            }
            last = Some((gain, phase));
        }
        out
    }

    /// Output for a unit step at time zero, sampled every `dt`.
    pub fn step_response(&self, dt: f64, samples: usize) -> Vec<f64> {
        let lead = self.den[0];
        let n = self.den.len() - 1;
        let a: Vec<f64> = self.den[1..].iter().map(|c| c / lead).collect();
        let mut b = vec![0.0; n + 1 - self.num.len().min(n + 1)];
        b.extend(self.num.iter().map(|c| c / lead));
        let direct = b[0];
        let c: Vec<f64> = (0..n).map(|i| direct.mul_add(-a[i], b[i + 1])).collect();
        // Controllable canonical form; x[0] is the highest derivative.
        let rate = |x: &[f64]| -> Vec<f64> {
            let top = 1.0 - a.iter().zip(x).map(|(a, x)| a * x).sum::<f64>();
            std::iter::once(top)
                .chain(x.iter().take(n.max(1) - 1).copied())
                .take(n)
                .collect()
        };
        let moved = |x: &[f64], k: &[f64], h: f64| -> Vec<f64> {
            x.iter().zip(k).map(|(x, k)| k.mul_add(h, *x)).collect()
        };
        let mut x = vec![0.0; n];
        (0..samples)
            .map(|_| {
                let y = c.iter().zip(&x).map(|(c, x)| c * x).sum::<f64>() + direct;
                let k1 = rate(&x);
                let k2 = rate(&moved(&x, &k1, dt / 2.0));
                let k3 = rate(&moved(&x, &k2, dt / 2.0));
                let k4 = rate(&moved(&x, &k3, dt));
                for (i, x) in x.iter_mut().enumerate() {
                    *x = (dt / 6.0).mul_add(2.0_f64.mul_add(k2[i] + k3[i], k1[i] + k4[i]), *x);
                }
                y
            })
            .collect()
    }
}

fn product(a: &[f64], b: &[f64]) -> Vec<f64> {
    let mut out = vec![0.0; a.len() + b.len() - 1];
    for (i, x) in a.iter().enumerate() {
        for (j, y) in b.iter().enumerate() {
            out[i + j] += x * y;
        }
    }
    out
}

fn polynomial(coefficients: &[f64], s: Complex) -> Complex {
    coefficients
        .iter()
        .fold(Complex::default(), |sum, &c| sum * s + Complex::new(c, 0.0))
}

/// All roots at once with the Durand-Kerner iteration.
fn roots(coefficients: &[f64]) -> Vec<Complex> {
    let n = coefficients.len() - 1;
    if n == 0 {
        return Vec::new();
    }
    let monic: Vec<f64> = coefficients.iter().map(|c| c / coefficients[0]).collect();
    // Start on a circle that matches the geometric mean of the roots.
    let radius = monic[n].abs().powf(1.0 / n as f64).max(1e-3);
    let mut z: Vec<Complex> = (0..n)
        .map(|i| {
            let (s, c) = std::f64::consts::TAU
                .mul_add(i as f64 / n as f64, 0.4)
                .sin_cos();
            Complex::new(radius * c, radius * s)
        })
        .collect();
    for _ in 0..500 {
        let mut change = 0.0_f64;
        for i in 0..n {
            let others = (0..n)
                .filter(|&j| j != i)
                .fold(Complex::new(1.0, 0.0), |p, j| p * (z[i] - z[j]));
            let delta = polynomial(&monic, z[i]) / others;
            z[i] = z[i] - delta;
            change = change.max(delta.abs());
        }
        if change < 1e-14 * radius {
            break;
        }
    }
    z
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn poles_of_a_known_polynomial() {
        // (s + 1)(s + 2)(s² + 2s + 5)
        let g = TransferFunction::new(vec![1.0], vec![1.0, 5.0, 13.0, 19.0, 10.0]);
        for want in [(-1.0, 0.0), (-2.0, 0.0), (-1.0, 2.0), (-1.0, -2.0)] {
            let want = Complex::new(want.0, want.1);
            assert!(
                g.poles().iter().any(|p| (*p - want).abs() < 1e-9),
                "{:?}",
                g.poles()
            );
        }
    }

    #[test]
    fn step_response_of_first_and_second_order_lags() {
        let y = TransferFunction::lag(2.0, 0.5).step_response(0.01, 101);
        assert!(2.0_f64.mul_add(-(1.0 - (-2.0_f64).exp()), y[100]).abs() < 1e-6);
        // Damping 0.5 overshoots by 16.3 %.
        let y = TransferFunction::new(vec![1.0], vec![1.0, 1.0, 1.0]).step_response(0.01, 2000);
        let peak = y.iter().copied().fold(0.0, f64::max);
        assert!((peak - 1.163).abs() < 1e-3, "{peak}");
    }

    #[test]
    fn margins_of_a_known_loop() {
        // 1 / (s (s + 1)²): gain margin 2, crossover 0.6823 rad/s, phase margin 21.4 degrees.
        let m = TransferFunction::new(vec![1.0], vec![1.0, 2.0, 1.0, 0.0]).margins();
        assert!((m.gain_db - 6.02).abs() < 0.05, "{m:?}");
        assert!(
            (m.phase_deg - 21.4).abs() < 0.3 && (m.crossover - 0.682).abs() < 0.005,
            "{m:?}"
        );
    }
}
