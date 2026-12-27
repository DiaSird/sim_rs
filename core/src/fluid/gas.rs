use super::Real;
use glam::Vec3;

pub const GAMMA: f32 = 1.4;

/// Density, momentum and total energy per unit volume.
pub type Cons<R> = [R; 5];

#[derive(Clone, Copy, Debug)]
pub struct Prim<R> {
    pub rho: R,
    pub vel: [R; 3],
    pub p: R,
}

impl<R: Real> Prim<R> {
    #[inline(always)]
    pub fn from_cons(u: Cons<R>) -> Self {
        let inv = R::splat(1.0) / u[0];
        let vel = [u[1] * inv, u[2] * inv, u[3] * inv];
        let kinetic = R::splat(0.5) * (u[1] * vel[0] + u[2] * vel[1] + u[3] * vel[2]);
        Self {
            rho: u[0],
            vel,
            p: R::splat(GAMMA - 1.0) * (u[4] - kinetic),
        }
    }

    #[inline(always)]
    pub fn to_cons(self) -> Cons<R> {
        let m = self.vel.map(|v| self.rho * v);
        [self.rho, m[0], m[1], m[2], self.energy()]
    }

    #[inline(always)]
    fn energy(self) -> R {
        let [u, v, w] = self.vel;
        self.p * R::splat(1.0 / (GAMMA - 1.0)) + R::splat(0.5) * self.rho * (u * u + v * v + w * w)
    }

    #[inline(always)]
    pub fn sound_speed(self) -> R {
        (R::splat(GAMMA) * self.p / self.rho).sqrt()
    }

    #[inline(always)]
    pub fn flux(self, axis: usize) -> Cons<R> {
        let un = self.vel[axis];
        let mass = self.rho * un;
        let mut f = [
            mass,
            mass * self.vel[0],
            mass * self.vel[1],
            mass * self.vel[2],
            (self.energy() + self.p) * un,
        ];
        f[axis + 1] = f[axis + 1] + self.p;
        f
    }
}

impl Prim<f32> {
    /// Static temperature relative to the free stream, from the ideal-gas law.
    pub fn temperature(&self) -> f32 {
        GAMMA * self.p / self.rho
    }

    pub fn mach(&self) -> f32 {
        Vec3::from(self.vel).length() / self.sound_speed()
    }

    /// Pressure coefficient.
    pub fn cp(&self, fs: &Freestream) -> f32 {
        (self.p - 1.0 / GAMMA) * 2.0 / (fs.mach * fs.mach).max(1e-6)
    }
}

#[inline(always)]
pub(super) fn zip<R: Real>(a: Cons<R>, b: Cons<R>, f: impl Fn(R, R) -> R) -> Cons<R> {
    std::array::from_fn(|i| f(a[i], b[i]))
}

/// Flux through a face between a left and a right state.
pub trait NumericalFlux {
    fn flux<R: Real>(l: Prim<R>, r: Prim<R>, axis: usize) -> Cons<R>;
}

/// Keeps shocks and contact surfaces sharp.
pub struct Hllc;

impl NumericalFlux for Hllc {
    #[inline(always)]
    fn flux<R: Real>(l: Prim<R>, r: Prim<R>, axis: usize) -> Cons<R> {
        let zero = R::splat(0.0);
        let (ul, ur) = (l.vel[axis], r.vel[axis]);
        let (al, ar) = (l.sound_speed(), r.sound_speed());
        let sl = (ul - al).min(ur - ar);
        let sr = (ul + al).max(ur + ar);
        let (ql, qr) = (l.rho * (sl - ul), r.rho * (sr - ur));
        let sm = (r.p - l.p + ql * ul - qr * ur) / (ql - qr);

        let star = |s: Prim<R>, speed: R, q: R, un: R| {
            let cons = s.to_cons();
            let rho = q / (speed - sm);
            let mut u = [rho, rho * s.vel[0], rho * s.vel[1], rho * s.vel[2], zero];
            u[axis + 1] = rho * sm;
            u[4] = rho * (cons[4] / s.rho + (sm - un) * (sm + s.p / q));
            zip(s.flux(axis), zip(u, cons, |a, b| a - b), |f, d| {
                f + speed * d
            })
        };
        let (fl, fr) = (l.flux(axis), r.flux(axis));
        let (fls, frs) = (star(l, sl, ql, ul), star(r, sr, qr, ur));
        std::array::from_fn(|i| {
            let left = R::select_gt(sl, zero, fl[i], fls[i]);
            let right = R::select_gt(sr, zero, frs[i], fr[i]);
            R::select_gt(sm, zero, left, right)
        })
    }
}

/// Very dissipative; used while the impulsive start settles.
pub struct Rusanov;

impl NumericalFlux for Rusanov {
    #[inline(always)]
    fn flux<R: Real>(l: Prim<R>, r: Prim<R>, axis: usize) -> Cons<R> {
        let half = R::splat(0.5);
        let speed = spectral_radius(l, axis).max(spectral_radius(r, axis));
        let mean = zip(l.flux(axis), r.flux(axis), |a, b| half * (a + b));
        let jump = zip(r.to_cons(), l.to_cons(), |a, b| a - b);
        zip(mean, jump, |m, d| m - half * speed * d)
    }
}

#[inline(always)]
pub(super) fn spectral_radius<R: Real>(s: Prim<R>, axis: usize) -> R {
    s.vel[axis].abs() + s.sound_speed()
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Freestream {
    pub mach: f32,
    pub alpha_deg: f32,
    /// Sideslip. Positive when the wind blows towards the right wing tip.
    pub beta_deg: f32,
}

impl Freestream {
    /// Unit vector along the wind.
    pub fn direction(&self) -> Vec3 {
        let (sa, ca) = self.alpha_deg.to_radians().sin_cos();
        let (sb, cb) = self.beta_deg.to_radians().sin_cos();
        Vec3::new(ca * cb, sb, sa * cb)
    }

    pub fn prim(&self) -> Prim<f32> {
        Prim {
            rho: 1.0,
            vel: (self.mach * self.direction()).into(),
            p: 1.0 / GAMMA,
        }
    }
}

/// The state behind a slip wall with unit normal `n`.
pub fn mirror(s: Prim<f32>, n: Vec3) -> Prim<f32> {
    let v = Vec3::from(s.vel);
    Prim {
        vel: (v - 2.0 * v.dot(n) * n).into(),
        ..s
    }
}

/// Outer-boundary state from the Riemann invariants normal to the face.
pub fn farfield(inside: Prim<f32>, axis: usize, plus: bool, fs: &Freestream) -> Prim<f32> {
    let out = fs.prim();
    let sign = if plus { 1.0 } else { -1.0 };
    let (vi, vo) = (inside.vel[axis] * sign, out.vel[axis] * sign);
    let (ai, ao) = (inside.sound_speed(), out.sound_speed());
    if vo.abs() >= ao {
        return if vo > 0.0 { inside } else { out };
    }
    let g1 = GAMMA - 1.0;
    let (rp, rm) = (vi + 2.0 * ai / g1, vo - 2.0 * ao / g1);
    let vn = 0.5 * (rp + rm);
    let a = 0.25 * g1 * (rp - rm);
    let from = if vn > 0.0 { inside } else { out };
    // Scaling from the upwind state keeps its entropy.
    let ratio = a / from.sound_speed();
    let rho = from.rho * ratio.powf(2.0 / g1);
    let mut vel = from.vel;
    vel[axis] = vn * sign;
    Prim {
        rho,
        vel,
        p: rho * a * a / GAMMA,
    }
}

/// Exact solution of the Riemann problem along x, sampled at `x / t`.
pub fn exact_riemann(l: Prim<f32>, r: Prim<f32>, x_over_t: f32) -> Prim<f32> {
    let g = GAMMA as f64;
    let side = |s: Prim<f32>| (s.rho as f64, s.vel[0] as f64, s.p as f64);
    let ((rl, ul, pl), (rr, ur, pr)) = (side(l), side(r));
    let (al, ar) = ((g * pl / rl).sqrt(), (g * pr / rr).sqrt());
    // Velocity change across one wave, and its derivative in p.
    let wave = |p: f64, rho: f64, pk: f64, a: f64| {
        if p > pk {
            let (ca, cb) = (2.0 / ((g + 1.0) * rho), (g - 1.0) / (g + 1.0) * pk);
            let q = (ca / (p + cb)).sqrt();
            ((p - pk) * q, q * (1.0 - (p - pk) / (2.0 * (p + cb))))
        } else {
            let e = (g - 1.0) / (2.0 * g);
            (
                2.0 * a / (g - 1.0) * ((p / pk).powf(e) - 1.0),
                (p / pk).powf(-(g + 1.0) / (2.0 * g)) / (rho * a),
            )
        }
    };
    let mut p = 0.5 * (pl + pr);
    for _ in 0..100 {
        let ((fl, dl), (fr, dr)) = (wave(p, rl, pl, al), wave(p, rr, pr, ar));
        let next = (p - (fl + fr + ur - ul) / (dl + dr)).max(1e-9);
        let done = (next - p).abs() < 1e-12 * p;
        p = next;
        if done {
            break;
        }
    }
    let u = 0.5 * (ul + ur + wave(p, rr, pr, ar).0 - wave(p, rl, pl, al).0);
    let s = x_over_t as f64;
    // Solve the left side as is and the right side mirrored.
    let (m, rho, uk, pk, a, transverse) = if s <= u {
        (1.0, rl, ul, pl, al, l.vel)
    } else {
        (-1.0, rr, -ur, pr, ar, r.vel)
    };
    let (s, us) = (s * m, u * m);
    let ratio = p / pk;
    let (rho, v, p) = if p > pk {
        let speed = f64::mul_add(
            a,
            -((g + 1.0) / (2.0 * g))
                .mul_add(ratio, (g - 1.0) / (2.0 * g))
                .sqrt(),
            uk,
        );
        if s < speed {
            (rho, uk, pk)
        } else {
            let k = (g - 1.0) / (g + 1.0);
            (rho * (ratio + k) / k.mul_add(ratio, 1.0), us, p)
        }
    } else {
        let star_a = a * ratio.powf((g - 1.0) / (2.0 * g));
        if s < uk - a {
            (rho, uk, pk)
        } else if s > us - star_a {
            (rho * ratio.powf(1.0 / g), us, p)
        } else {
            let c = ((g - 1.0) / ((g + 1.0) * a)).mul_add(uk - s, 2.0 / (g + 1.0));
            (
                rho * c.powf(2.0 / (g - 1.0)),
                2.0 / (g + 1.0) * (((g - 1.0) / 2.0).mul_add(uk, a) + s),
                pk * c.powf(2.0 * g / (g - 1.0)),
            )
        }
    };
    Prim {
        rho: rho as f32,
        vel: [(v * m) as f32, transverse[1], transverse[2]],
        p: p as f32,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use wide::f32x8;

    /// Deterministic pseudo-random subsonic and supersonic states.
    fn states(n: usize) -> Vec<Prim<f32>> {
        let mut seed = 1_u32;
        let mut next = move |lo: f32, hi: f32| {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            lo + (hi - lo) * (seed >> 8) as f32 / (1 << 24) as f32
        };
        (0..n)
            .map(|_| Prim {
                rho: next(0.2, 3.0),
                vel: [next(-2.0, 2.0), next(-2.0, 2.0), next(-2.0, 2.0)],
                p: next(0.2, 3.0),
            })
            .collect()
    }

    fn assert_close(a: Cons<f32>, b: Cons<f32>, tol: f32) {
        let scale = a.iter().chain(&b).fold(1.0_f32, |m, v| m.max(v.abs()));
        for i in 0..5 {
            assert!((a[i] - b[i]).abs() <= tol * scale, "{a:?} {b:?}");
        }
    }

    #[test]
    fn cons_prim_round_trip() {
        for s in states(100) {
            let u = s.to_cons();
            assert_close(Prim::from_cons(u).to_cons(), u, 1e-5);
        }
    }

    #[test]
    fn fluxes_are_consistent() {
        for s in states(100) {
            for axis in 0..3 {
                assert_close(Hllc::flux(s, s, axis), s.flux(axis), 1e-5);
                assert_close(Rusanov::flux(s, s, axis), s.flux(axis), 1e-5);
            }
        }
    }

    #[test]
    fn simd_matches_scalar() {
        let (l, r) = (states(512), states(512).split_off(256));
        for c in (0..256).step_by(8) {
            let pack = |s: &[Prim<f32>]| {
                let get = |f: &dyn Fn(&Prim<f32>) -> f32| {
                    f32x8::from(std::array::from_fn::<f32, 8, _>(|i| f(&s[c + i])))
                };
                Prim {
                    rho: get(&|p| p.rho),
                    vel: [get(&|p| p.vel[0]), get(&|p| p.vel[1]), get(&|p| p.vel[2])],
                    p: get(&|p| p.p),
                }
            };
            for axis in 0..3 {
                let h = Hllc::flux(pack(&l), pack(&r), axis).map(|v| v.to_array());
                let s = Rusanov::flux(pack(&l), pack(&r), axis).map(|v| v.to_array());
                for i in 0..8 {
                    assert_close(h.map(|v| v[i]), Hllc::flux(l[c + i], r[c + i], axis), 1e-4);
                    assert_close(
                        s.map(|v| v[i]),
                        Rusanov::flux(l[c + i], r[c + i], axis),
                        1e-4,
                    );
                }
            }
        }
    }

    #[test]
    fn hllc_keeps_stationary_contact() {
        let l = Prim {
            rho: 1.0,
            vel: [0.0; 3],
            p: 1.0,
        };
        let r = Prim { rho: 0.125, ..l };
        for axis in 0..3 {
            let mut expected = [0.0; 5];
            expected[axis + 1] = 1.0;
            assert_close(Hllc::flux(l, r, axis), expected, 1e-6);
        }
    }

    #[test]
    fn exact_riemann_sod_star_state() {
        let l = Prim {
            rho: 1.0,
            vel: [0.0; 3],
            p: 1.0,
        };
        let r = Prim {
            rho: 0.125,
            vel: [0.0; 3],
            p: 0.1,
        };
        for x in [0.9, 0.95] {
            let s = exact_riemann(l, r, x);
            assert!(
                (s.p - 0.30313).abs() < 1e-3 && (s.vel[0] - 0.92745).abs() < 1e-3,
                "{s:?}"
            );
        }
        assert!((exact_riemann(l, r, 0.9).rho - 0.42632).abs() < 1e-3);
        assert!((exact_riemann(l, r, 0.95).rho - 0.26557).abs() < 1e-3);
        assert_eq!(exact_riemann(l, r, 2.0).rho, 0.125);
        assert_eq!(exact_riemann(l, r, -2.0).rho, 1.0);
    }

    #[test]
    fn farfield_returns_freestream_for_freestream() {
        for mach in [0.3, 0.78, 1.5] {
            let fs = Freestream {
                mach,
                alpha_deg: 3.0,
                beta_deg: 2.0,
            };
            for axis in 0..3 {
                for plus in [false, true] {
                    let g = farfield(fs.prim(), axis, plus, &fs);
                    assert_close(g.to_cons(), fs.prim().to_cons(), 1e-5);
                }
            }
        }
    }

    #[test]
    fn mirrored_state_has_no_mean_normal_velocity() {
        let n = Vec3::new(1.0, 2.0, -0.5).normalize();
        for s in states(50) {
            let m = mirror(s, n);
            assert!((Vec3::from(s.vel) + Vec3::from(m.vel)).dot(n).abs() < 1e-5);
            assert_eq!((s.rho, s.p), (m.rho, m.p));
        }
    }
}
