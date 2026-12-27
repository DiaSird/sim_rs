use super::{Cons, Prim, Real, SimError};

/// Conserved variables as one array per component, ghosts included.
pub struct Field(pub(super) [Vec<f32>; 5]);

impl Field {
    pub fn try_new(len: usize) -> Result<Self, SimError> {
        let mut parts: [Vec<f32>; 5] = Default::default();
        for v in &mut parts {
            *v = try_zeroed(len, 5 * len.saturating_mul(4))?;
        }
        Ok(Self(parts))
    }

    #[inline(always)]
    pub fn get(&self, cell: usize) -> Cons<f32> {
        std::array::from_fn(|v| self.0[v][cell])
    }

    #[inline(always)]
    pub fn set(&mut self, cell: usize, u: Cons<f32>) {
        for (array, value) in self.0.iter_mut().zip(u) {
            array[cell] = value;
        }
    }

    /// Primitive state of `R::LANES` neighbouring cells.
    #[inline(always)]
    pub(super) fn prim<R: Real>(&self, cell: usize) -> Prim<R> {
        Prim::from_cons(std::array::from_fn(|v| {
            R::load(&self.0[v][cell..cell + R::LANES])
        }))
    }

    pub(super) fn bytes(&self) -> usize {
        self.0.iter().map(|v| v.capacity() * 4).sum()
    }
}

pub(super) fn try_zeroed(len: usize, needed_bytes: usize) -> Result<Vec<f32>, SimError> {
    let mut v = Vec::new();
    v.try_reserve_exact(len)
        .map_err(|_| SimError::OutOfMemory { needed_bytes })?;
    v.resize(len, 0.0);
    Ok(v)
}
