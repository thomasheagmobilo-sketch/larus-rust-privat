use crate::cmsis::fm;
use crate::euler::EulerAngle;
use crate::matrix::Matrix3;
use crate::vector::Vector;
use crate::{fmath, EPSILON};
use core::ops::{Mul, MulAssign};

/// Quaternion fuer Lagedarstellung (entspricht `quaternion<float>`)
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Quaternion {
    pub e: [f32; 4],
}

impl Default for Quaternion {
    /// Identitaet
    fn default() -> Self {
        Quaternion { e: [1.0, 0.0, 0.0, 0.0] }
    }
}

impl Quaternion {
    pub fn from_euler_angles(init: &Vector<3>) -> Self {
        let mut q = Self::default();
        q.from_euler(init.e[0], init.e[1], init.e[2]);
        q
    }

    /// Betrag auf EINS normieren; (nahezu) Null-Quaternion wird Identitaet
    pub fn normalize(&mut self) {
        let e = &mut self.e;
        let mut tmp = fm(e[3], e[3], fm(e[2], e[2], fm(e[0], e[0], e[1] * e[1])));
        #[cfg(not(feature = "mutant2"))]
        let degenerate = tmp <= EPSILON;
        #[cfg(feature = "mutant2")]
        let degenerate = tmp < EPSILON;
        if degenerate {
            e[0] = 1.0;
            e[1] = 0.0;
            e[2] = 0.0;
            e[3] = 0.0;
            return;
        }
        tmp = 1.0f32 / tmp;
        tmp = fmath::sqrt(tmp);
        for i in 0..4 {
            e[i] *= tmp;
        }
    }

    /// Quaternion -> Euler-Winkel (Roenbaeck S. 34)
    pub fn to_euler(&self) -> EulerAngle {
        let [e0, e1, e2, e3] = self.e;
        // Nenner ohne FMA: im Geraetecode sind e0*e0..e3*e3 zwischen roll und yaw gemeinsame Produkte (CSE) -> nicht kontrahiert
        let roll = fmath::atan2(2.0 * fm(e0, e1, e2 * e3), e0 * e0 - e1 * e1 - e2 * e2 + e3 * e3);
        let mut sine = 2.0 * fm(e0, e2, -(e3 * e1));
        if sine > 1.0 {
            sine = 1.0;
        } else if sine < -1.0 {
            sine = -1.0;
        }
        let pitch = fmath::asin(sine);
        let yaw = fmath::atan2(2.0 * fm(e0, e3, e1 * e2), e0 * e0 + e1 * e1 - e2 * e2 - e3 * e3);
        EulerAngle { roll, pitch, yaw }
    }

    pub fn get_north(&self) -> f32 {
        let [e0, e1, e2, e3] = self.e;
        fm(-e3, e3, fm(-e2, e2, fm(e0, e0, e1 * e1)))
    }

    pub fn get_east(&self) -> f32 {
        let [e0, e1, e2, e3] = self.e;
        #[cfg(not(feature = "mutant1"))]
        { 2.0 * fm(e0, e3, e1 * e2) }
        #[cfg(feature = "mutant1")]
        { 2.0 * (e0 * e3 - e1 * e2) }
    }

    pub fn get_down(&self) -> f32 {
        let [e0, e1, e2, e3] = self.e;
        2.0 * fm(e1, e3, -(e0 * e2))
    }

    pub fn get_heading(&self) -> f32 {
        let [e0, e1, e2, e3] = self.e;
        fmath::atan2(2.0 * fm(e0, e3, e1 * e2), fm(-e3, e3, fm(-e2, e2, fm(e0, e0, e1 * e1))))
    }

    /// Update mit Drehvektor (Rogers 2.92)
    pub fn rotate(&mut self, p: f32, q: f32, r: f32) {
        let [e0, e1, e2, e3] = self.e;
        self.e[0] += fm(-e3, r, fm(-e1, p, -(e2 * q)));
        self.e[1] += fm(-e3, q, fm(e0, p, e2 * r));
        self.e[2] += fm(e3, p, fm(e0, q, -(e1 * r)));
        self.e[3] += fm(-e2, p, fm(e0, r, e1 * q));
        self.normalize();
    }

    pub fn from_rotation_vector(&mut self, r: &Vector<3>) {
        let theta = r.abs();
        // Vergleich im Original: float < double-Literal 1e-8 -> in double
        #[cfg(not(feature = "mutant3"))]
        let small = (theta as f64) < 1e-8f64;
        #[cfg(feature = "mutant3")]
        let small = theta < 1e-8f32;
        if small {
            self.e = [1.0, 0.0, 0.0, 0.0];
        } else {
            let theta_half = theta * 0.5;
            let s = fmath::sin(theta_half);
            let inv_theta = 1.0f32 / theta;
            self.e[0] = fmath::cos(theta_half);
            self.e[1] = r.e[0] * inv_theta * s;
            self.e[2] = r.e[1] * inv_theta * s;
            self.e[3] = r.e[2] * inv_theta * s;
        }
    }

    /// Euler (3-2-1: yaw, pitch, roll) -> Quaternion; Argumente heissen wie im Original p,q,r
    pub fn from_euler(&mut self, p: f32, q: f32, r: f32) {
        let p = p * 0.5;
        let q = q * 0.5;
        let r = r * 0.5;
        let sinphi = fmath::sin(p);
        let cosphi = fmath::cos(p);
        let sintheta = fmath::sin(q);
        let costheta = fmath::cos(q);
        let sinpsi = fmath::sin(r);
        let cospsi = fmath::cos(r);
        self.e[0] = fm(cosphi * costheta, cospsi, sinphi * sintheta * sinpsi);
        self.e[1] = fm(sinphi * costheta, cospsi, -(cosphi * sintheta * sinpsi));
        self.e[2] = fm(cosphi * sintheta, cospsi, sinphi * costheta * sinpsi);
        self.e[3] = fm(cosphi * costheta, sinpsi, -(sinphi * sintheta * cospsi));
    }

    /// Quaternion -> Drehmatrix (Rogers 2.90)
    pub fn get_rotation_matrix(&self, m: &mut Matrix3) {
        let [e0, e1, e2, e3] = self.e;
        m.e[0][0] = 2.0 * fm(e0, e0, e1 * e1) - 1.0;
        m.e[0][1] = 2.0 * fm(e1, e2, -(e0 * e3));
        m.e[0][2] = 2.0 * fm(e1, e3, e0 * e2);

        m.e[1][0] = 2.0 * fm(e1, e2, e0 * e3);
        m.e[1][1] = 2.0 * fm(e0, e0, e2 * e2) - 1.0;
        m.e[1][2] = 2.0 * fm(e2, e3, -(e0 * e1));

        m.e[2][0] = 2.0 * fm(e1, e3, -(e0 * e2));
        m.e[2][1] = 2.0 * fm(e2, e3, e0 * e1);
        m.e[2][2] = 2.0 * fm(e0, e0, e3 * e3) - 1.0;
    }

    pub fn from_rotation_matrix(&mut self, m: &Matrix3) {
        let m = &m.e;
        let trace = m[0][0] + m[1][1] + m[2][2];
        if trace > 0.0 {
            let s = fmath::sqrt(trace + 1.0) * 2.0;
            self.e[0] = 0.25 * s;
            self.e[1] = (m[2][1] - m[1][2]) / s;
            self.e[2] = (m[0][2] - m[2][0]) / s;
            self.e[3] = (m[1][0] - m[0][1]) / s;
        } else if m[0][0] > m[1][1] && m[0][0] > m[2][2] {
            let s = fmath::sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2.0;
            self.e[0] = (m[2][1] - m[1][2]) / s;
            self.e[1] = 0.25 * s;
            self.e[2] = (m[0][1] + m[1][0]) / s;
            self.e[3] = (m[0][2] + m[2][0]) / s;
        } else if m[1][1] > m[2][2] {
            let s = fmath::sqrt(1.0 - m[0][0] + m[1][1] - m[2][2]) * 2.0;
            self.e[0] = (m[0][2] - m[2][0]) / s;
            self.e[1] = (m[0][1] + m[1][0]) / s;
            self.e[2] = 0.25 * s;
            self.e[3] = (m[1][2] + m[2][1]) / s;
        } else {
            let s = fmath::sqrt(1.0 - m[0][0] - m[1][1] + m[2][2]) * 2.0;
            self.e[0] = (m[1][0] - m[0][1]) / s;
            self.e[1] = (m[0][2] + m[2][0]) / s;
            self.e[2] = (m[1][2] + m[2][1]) / s;
            self.e[3] = 0.25 * s;
        }
    }

    /// Konjugiert und normiert
    pub fn inverse(&self) -> Self {
        let mut r = Quaternion { e: [self.e[0], -self.e[1], -self.e[2], -self.e[3]] };
        r.normalize();
        r
    }
}

impl Mul for Quaternion {
    type Output = Quaternion;
    fn mul(self, right: Quaternion) -> Quaternion {
        let [e0, e1, e2, e3] = self.e;
        let [re0, re1, re2, re3] = right.e;
        let mut result = Quaternion::default();
        result.e[0] = fm(-e3, re3, fm(-e2, re2, fm(e0, re0, -(e1 * re1))));
        result.e[1] = fm(e0, re1, fm(-e3, re2, fm(e1, re0, e2 * re3)));
        result.e[2] = fm(e2, re0, fm(-e1, re3, fm(e3, re1, e0 * re2)));
        result.e[3] = fm(e3, re0, fm(e0, re3, fm(e1, re2, -(e2 * re1))));
        result
    }
}
impl MulAssign for Quaternion {
    fn mul_assign(&mut self, right: Quaternion) {
        *self = *self * right;
    }
}
