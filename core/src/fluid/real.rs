use std::ops::{Add, Div, Mul, Neg, Sub};
use wide::f32x8;

/// Lets one formula serve both single cells (`f32`) and blocks of eight (`f32x8`).
pub trait Real:
    Copy
    + Add<Output = Self>
    + Sub<Output = Self>
    + Mul<Output = Self>
    + Div<Output = Self>
    + Neg<Output = Self>
{
    const LANES: usize;
    fn splat(v: f32) -> Self;
    /// Reads the first `LANES` values.
    fn load(s: &[f32]) -> Self;
    fn store(self, s: &mut [f32]);
    fn sqrt(self) -> Self;
    fn abs(self) -> Self;
    fn min(self, o: Self) -> Self;
    fn max(self, o: Self) -> Self;
    /// `a > b ? yes : no`, lane by lane.
    fn select_gt(a: Self, b: Self, yes: Self, no: Self) -> Self;
}

impl Real for f32 {
    const LANES: usize = 1;
    #[inline(always)]
    fn splat(v: f32) -> Self {
        v
    }
    #[inline(always)]
    fn load(s: &[f32]) -> Self {
        s[0]
    }
    #[inline(always)]
    fn store(self, s: &mut [f32]) {
        s[0] = self;
    }
    #[inline(always)]
    fn sqrt(self) -> Self {
        Self::sqrt(self)
    }
    #[inline(always)]
    fn abs(self) -> Self {
        Self::abs(self)
    }
    #[inline(always)]
    fn min(self, o: Self) -> Self {
        Self::min(self, o)
    }
    #[inline(always)]
    fn max(self, o: Self) -> Self {
        Self::max(self, o)
    }
    #[inline(always)]
    fn select_gt(a: Self, b: Self, yes: Self, no: Self) -> Self {
        if a > b { yes } else { no }
    }
}

impl Real for f32x8 {
    const LANES: usize = 8;
    #[inline(always)]
    fn splat(v: f32) -> Self {
        Self::splat(v)
    }
    #[inline(always)]
    fn load(s: &[f32]) -> Self {
        let mut block = [0.0; 8];
        block.copy_from_slice(&s[..8]);
        Self::from(block)
    }
    #[inline(always)]
    fn store(self, s: &mut [f32]) {
        s[..8].copy_from_slice(&self.to_array());
    }
    #[inline(always)]
    fn sqrt(self) -> Self {
        Self::sqrt(self)
    }
    #[inline(always)]
    fn abs(self) -> Self {
        Self::abs(self)
    }
    #[inline(always)]
    fn min(self, o: Self) -> Self {
        self.fast_min(o)
    }
    #[inline(always)]
    fn max(self, o: Self) -> Self {
        self.fast_max(o)
    }
    #[inline(always)]
    fn select_gt(a: Self, b: Self, yes: Self, no: Self) -> Self {
        a.simd_gt(b).select(yes, no)
    }
}
