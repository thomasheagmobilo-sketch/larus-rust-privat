//! Mathe-Funktionen. In der Firmware ersetzt durch CMSIS (arm_sin_f32 ...); auf dem
//! Host-Pruefstand wahlweise System-libm (bitgleich zur C++-Referenz) oder libm-Crate.

#[cfg(all(feature = "sys-libm", not(feature = "cmsis")))]
mod imp {
    extern "C" {
        fn sinf(x: f32) -> f32;
        fn cosf(x: f32) -> f32;
        fn asinf(x: f32) -> f32;
        fn atan2f(y: f32, x: f32) -> f32;
        fn sqrtf(x: f32) -> f32;
        fn powf(x: f32, y: f32) -> f32;
    }
    #[inline] pub fn pow(x: f32, y: f32) -> f32 { unsafe { powf(x, y) } }
    #[inline] pub fn sin(x: f32) -> f32 { unsafe { sinf(x) } }
    #[inline] pub fn cos(x: f32) -> f32 { unsafe { cosf(x) } }
    #[inline] pub fn asin(x: f32) -> f32 { unsafe { asinf(x) } }
    #[inline] pub fn atan2(y: f32, x: f32) -> f32 { unsafe { atan2f(y, x) } }
    #[inline] pub fn sqrt(x: f32) -> f32 { unsafe { sqrtf(x) } }
}

#[cfg(all(not(feature = "sys-libm"), not(feature = "cmsis")))]
mod imp {
    #[inline] pub fn pow(x: f32, y: f32) -> f32 { libm::powf(x, y) }
    #[inline] pub fn sin(x: f32) -> f32 { libm::sinf(x) }
    #[inline] pub fn cos(x: f32) -> f32 { libm::cosf(x) }
    #[inline] pub fn asin(x: f32) -> f32 { libm::asinf(x) }
    #[inline] pub fn atan2(y: f32, x: f32) -> f32 { libm::atan2f(y, x) }
    #[inline] pub fn sqrt(x: f32) -> f32 { libm::sqrtf(x) }
}

pub use imp::*;

/// Firmware-Mathe: CMSIS-Tabellen-Sinus/Kosinus, CMSIS-atan2 mit Nulltrap, fdlibm-asin.
/// Wurzel = IEEE (auf dem Chip `vsqrt.f32`): System-sqrtf (Host) oder libm-Crate.
#[cfg(feature = "cmsis")]
mod imp {
    use crate::cmsis;
    #[cfg(feature = "sys-libm")]
    extern "C" {
        fn sqrtf(x: f32) -> f32;
    }
    #[cfg(all(feature = "sys-libm", not(feature = "fma")))]
    extern "C" {
        fn powf(x: f32, y: f32) -> f32;
    }
    // Host: System-powf (wie die C++-Referenz); Geraet (fma): libm-Crate = ARM-optimized-routines-powf, wie newlib
    #[cfg(all(feature = "sys-libm", not(feature = "fma")))]
    #[inline] pub fn pow(x: f32, y: f32) -> f32 { unsafe { powf(x, y) } }
    // Geraetemodell (fma): exakt die Newlib-powf der Firmware (Fusionen nachgebaut, Breitentest 0 Abweichungen)
    #[cfg(feature = "fma")]
    #[inline] pub fn pow(x: f32, y: f32) -> f32 { crate::newlib_pow::powf(x, y) }
    #[cfg(all(not(feature = "sys-libm"), not(feature = "fma")))]
    #[inline] pub fn pow(x: f32, y: f32) -> f32 { libm::powf(x, y) }
    #[cfg(feature = "sys-libm")]
    #[inline] pub fn sqrt(x: f32) -> f32 { unsafe { sqrtf(x) } }
    #[cfg(all(not(feature = "sys-libm"), not(all(feature = "hwfma", target_arch = "arm"))))]
    #[inline] pub fn sqrt(x: f32) -> f32 { libm::sqrtf(x) }
    // Chip: Hardware-Wurzel `vsqrt.f32` (IEEE, bitgleich zu libm::sqrtf)
    #[cfg(all(not(feature = "sys-libm"), feature = "hwfma", target_arch = "arm"))]
    #[inline] pub fn sqrt(x: f32) -> f32 {
        let mut d = x;
        unsafe { core::arch::asm!("vsqrt.f32 {d}, {d}", d = inout(sreg) d, options(pure, nomem, nostack)); }
        d
    }
    #[inline] pub fn sin(x: f32) -> f32 { cmsis::arm_sin_f32(x) }
    #[inline] pub fn cos(x: f32) -> f32 { cmsis::arm_cos_f32(x) }
    #[inline] pub fn asin(x: f32) -> f32 { cmsis::my_asinf(x, sqrt) }
    #[inline] pub fn atan2(y: f32, x: f32) -> f32 { cmsis::atan2_fw(y, x) }
}
