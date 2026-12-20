//! larus_algo: no_std-Portierung der Larus-Bibliothek `Generic_Algorithms`
//! (vector.h, matrix.h, quaternion.h, euler.h) fuer f32.
//!
//! Abgeleitet von Code von Dr. Klaus Schaefer (GPL-3.0). Diese Bearbeitung steht
//! ebenfalls unter GPL-3.0-or-later und wird nur lokal verwendet.
//! Rechenreihenfolge und Konstanten entsprechen bewusst 1:1 dem C++-Original
//! (kein FMA, keine Umordnung), damit bitgleiche Ergebnisse moeglich sind.
#![no_std]
#[cfg(feature = "alloc")]
extern crate alloc;

pub mod armmat;
#[cfg(feature = "alloc")]
pub mod ascii;
pub mod earth_table;
pub mod cmsis;
pub mod cmsis_table;
pub mod euler;
pub mod filters;
pub mod fmath;
pub mod matrix;
pub mod nav_ahrs;
pub mod nav_basic;
pub mod nav_misc;
pub mod nav_navigator;
pub mod nav_organizer;
pub mod nav_wind;
pub mod newlib_pow;
#[cfg(feature = "alloc")]
pub mod nmea;
#[cfg(feature = "alloc")]
pub mod persistent;
pub mod quaternion;
pub mod vector;

pub use euler::EulerAngle;
pub use matrix::Matrix3;
pub use quaternion::Quaternion;
pub use vector::{Float3Vector, Vector};

/// EPSILON wie in embedded_math.h (1e-12f)
pub const EPSILON: f32 = 1e-12;
