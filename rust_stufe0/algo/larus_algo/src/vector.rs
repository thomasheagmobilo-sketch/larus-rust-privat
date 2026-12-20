use crate::cmsis::fm;
use crate::{fmath, EPSILON};
use core::ops::{Add, Index, IndexMut, Mul, Sub};

/// Mathematischer Vektor (entspricht `vector<float, N>`)
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Vector<const N: usize> {
    pub e: [f32; N],
}

pub type Float3Vector = Vector<3>;

impl<const N: usize> Default for Vector<N> {
    fn default() -> Self {
        Vector { e: [0.0; N] }
    }
}

impl<const N: usize> Vector<N> {
    pub const fn new(e: [f32; N]) -> Self {
        Vector { e }
    }

    /// Skalarprodukt: retval += right.e[i] * e[i]
    pub fn scalar_multiply(&self, right: &Self) -> f32 {
        let mut retval = 0.0f32;
        for i in 0..N {
            retval = fm(right.e[i], self.e[i], retval);
        }
        retval
    }

    /// Kreuzprodukt (nur N=3 sinnvoll)
    pub fn vector_multiply(&self, right: &Self) -> Self {
        debug_assert!(N == 3);
        let mut t = Self::default();
        let (a, b) = (&self.e, &right.e);
        t.e[0] = fm(a[1], b[2], -(a[2] * b[1]));
        t.e[1] = fm(a[2], b[0], -(a[0] * b[2]));
        t.e[2] = fm(a[0], b[1], -(a[1] * b[0]));
        t
    }

    pub fn element_wise_multiply(&self, right: &Self) -> Self {
        let mut r = Self::default();
        for i in 0..N {
            r.e[i] = self.e[i] * right.e[i];
        }
        r
    }

    /// Betrag
    pub fn abs(&self) -> f32 {
        let mut squaresum = 0.0f32;
        for i in 0..N {
            squaresum = fm(self.e[i], self.e[i], squaresum);
        }
        fmath::sqrt(squaresum)
    }

    pub fn zero(&mut self) {
        self.e = [0.0; N];
    }

    pub fn negate(&mut self) -> &mut Self {
        for i in 0..N {
            self.e[i] = -self.e[i];
        }
        self
    }

    /// Normieren; ein (nahezu) Nullvektor bleibt unveraendert
    pub fn normalize(&mut self) {
        let mut norm = self.abs();
        if norm <= EPSILON {
            return;
        }
        norm = 1.0f32 / norm;
        for i in 0..N {
            self.e[i] = self.e[i] * norm;
        }
    }

    pub fn scale(&self, right: f32) -> Self {
        let mut r = *self;
        for i in 0..N {
            r.e[i] *= right;
        }
        r
    }
}

impl<const N: usize> Index<usize> for Vector<N> {
    type Output = f32;
    fn index(&self, i: usize) -> &f32 {
        &self.e[i]
    }
}
impl<const N: usize> IndexMut<usize> for Vector<N> {
    fn index_mut(&mut self, i: usize) -> &mut f32 {
        &mut self.e[i]
    }
}
impl<const N: usize> Add for Vector<N> {
    type Output = Self;
    fn add(self, r: Self) -> Self {
        let mut t = self;
        for i in 0..N {
            t.e[i] += r.e[i];
        }
        t
    }
}
impl<const N: usize> Sub for Vector<N> {
    type Output = Self;
    fn sub(self, r: Self) -> Self {
        let mut t = self;
        for i in 0..N {
            t.e[i] -= r.e[i];
        }
        t
    }
}
/// Vektor mal Skalar
impl<const N: usize> Mul<f32> for Vector<N> {
    type Output = Self;
    fn mul(self, r: f32) -> Self {
        self.scale(r)
    }
}
