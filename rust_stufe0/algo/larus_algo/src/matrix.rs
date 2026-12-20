use crate::cmsis::fm;
use crate::vector::Vector;

/// Quadratische Matrix (entspricht `matrix<float, N>`), zeilenweise
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Matrix<const N: usize> {
    pub e: [[f32; N]; N],
}
pub type Matrix3 = Matrix<3>;

impl<const N: usize> Default for Matrix<N> {
    /// Einheitsmatrix (wie der C++-Standardkonstruktor)
    fn default() -> Self {
        let mut e = [[0.0f32; N]; N];
        for i in 0..N {
            e[i][i] = 1.0;
        }
        Matrix { e }
    }
}

impl<const N: usize> Matrix<N> {
    pub const fn new(e: [[f32; N]; N]) -> Self {
        Matrix { e }
    }

    pub fn transpose(&mut self) {
        for i in 0..N {
            for k in (i + 1)..N {
                let tmp = self.e[k][i];
                self.e[k][i] = self.e[i][k];
                self.e[i][k] = tmp;
            }
        }
    }

    /// Matrix mal Vektor
    pub fn mul_vec(&self, right: &Vector<N>) -> Vector<N> {
        let mut retv = Vector::<N>::default();
        for row in 0..N {
            let mut tmp = 0.0f32;
            for col in 0..N {
                tmp = fm(self.e[row][col], right.e[col], tmp);
            }
            retv.e[row] = tmp;
        }
        retv
    }

    /// Transponierte Matrix mal Vektor
    pub fn reverse_map(&self, right: &Vector<N>) -> Vector<N> {
        let mut retv = Vector::<N>::default();
        for row in 0..N {
            let mut tmp = 0.0f32;
            for col in 0..N {
                tmp = fm(self.e[col][row], right.e[col], tmp);
            }
            retv.e[row] = tmp;
        }
        retv
    }
}
