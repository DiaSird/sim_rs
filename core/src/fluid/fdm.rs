use super::gas::{spectral_radius, zip};
use super::{Cons, NumericalFlux, Prim, Real, Rusanov, Scheme, Stencil};

/// Finite differences: fourth-order central differences of the fluxes in conservative form,
/// with blended second- and fourth-difference artificial viscosity.
pub struct Fdm;

const K2: f32 = 0.5;
const K4: f32 = 1.0 / 32.0;
/// Constant second-difference viscosity next to walls. The pressure sensor vanishes in smooth
/// flow, which would leave the central scheme undamped there.
const WALL: f32 = 0.25;

impl Scheme for Fdm {
    #[inline(always)]
    fn face<R: Real>(s: &[Prim<R>; 4], axis: usize, stencil: Stencil) -> Cons<R> {
        let speed = spectral_radius(s[1], axis).max(spectral_radius(s[2], axis));
        match stencil {
            // Equal to the sensor held at 1.
            Stencil::Robust => Rusanov::flux(s[1], s[2], axis),
            Stencil::NearWall { .. } => {
                let mean = zip(s[1].flux(axis), s[2].flux(axis), |a, b| {
                    R::splat(0.5) * (a + b)
                });
                let jump = zip(s[2].to_cons(), s[1].to_cons(), |a, b| a - b);
                zip(mean, jump, |m, d| m - R::splat(WALL) * speed * d)
            }
            Stencil::Full => {
                let f = s.map(|p| p.flux(axis));
                let u = s.map(|p| p.to_cons());
                let nu = sensor(s[0].p, s[1].p, s[2].p).max(sensor(s[1].p, s[2].p, s[3].p));
                let e2 = R::splat(K2) * nu;
                let e4 = (R::splat(K4) - e2).max(R::splat(0.0));
                std::array::from_fn(|i| {
                    let central = (R::splat(7.0) * (f[1][i] + f[2][i]) - (f[0][i] + f[3][i]))
                        * R::splat(1.0 / 12.0);
                    let d1 = u[2][i] - u[1][i];
                    let d3 = (u[3][i] - u[0][i]) - R::splat(3.0) * d1;
                    central - speed * (e2 * d1 - e4 * d3)
                })
            }
        }
    }
}

#[inline(always)]
fn sensor<R: Real>(a: R, b: R, c: R) -> R {
    let two_b = b + b;
    (a - two_b + c).abs() / (a + two_b + c)
}
