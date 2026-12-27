use super::{Cons, Hllc, NumericalFlux, Prim, Real, Rusanov, Scheme, Stencil};

/// Finite volumes: limited second-order reconstruction and an HLLC flux.
pub struct Fvm;

impl Scheme for Fvm {
    #[inline(always)]
    fn face<R: Real>(s: &[Prim<R>; 4], axis: usize, stencil: Stencil) -> Cons<R> {
        let (use_left, use_right) = match stencil {
            Stencil::Robust => return Rusanov::flux(s[1], s[2], axis),
            Stencil::Full => (true, true),
            Stencil::NearWall {
                left_open,
                right_open,
            } => (left_open, right_open),
        };
        let l = if use_left {
            reconstruct(s[0], s[1], s[2])
        } else {
            s[1]
        };
        let r = if use_right {
            reconstruct(s[3], s[2], s[1])
        } else {
            s[2]
        };
        Hllc::flux(l, r, axis)
    }
}

/// Value on the face of `b` that points towards `c`.
#[inline(always)]
fn reconstruct<R: Real>(a: Prim<R>, b: Prim<R>, c: Prim<R>) -> Prim<R> {
    let side = |a: R, b: R, c: R| b + R::splat(0.5) * van_albada(b - a, c - b);
    let (rho, p) = (side(a.rho, b.rho, c.rho), side(a.p, b.p, c.p));
    // Fall back to first order where the face value would not be physical.
    let tiny = R::splat(1e-6);
    let ok = rho.min(p);
    let keep = |new: R, old: R| R::select_gt(ok, tiny, new, old);
    Prim {
        rho: keep(rho, b.rho),
        vel: std::array::from_fn(|i| keep(side(a.vel[i], b.vel[i], c.vel[i]), b.vel[i])),
        p: keep(p, b.p),
    }
}

#[inline(always)]
fn van_albada<R: Real>(x: R, y: R) -> R {
    let product = x * y;
    let zero = R::splat(0.0);
    let slope = product * (x + y) / (x * x + y * y + R::splat(1e-12));
    R::select_gt(product, zero, slope, zero)
}
