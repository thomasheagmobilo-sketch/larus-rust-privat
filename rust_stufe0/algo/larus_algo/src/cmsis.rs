//! Exakter Nachbau der in der Larus-Firmware benutzten Mathe-Funktionen:
//! `arm_sin_f32`, `arm_cos_f32`, `arm_atan2_f32` (CMSIS-DSP, ARM, Apache-2.0, in
//! `sw_stm32/Math_functions/`) und `my_asinf` (fdlibm `ef_asin.c`, Sun, frei nutzbar).
//! Der Ausdrucksaufbau folgt Zeile fuer Zeile dem C-Original (kein FMA, keine Umordnung).
//! Das Ganze ist Teil einer Bearbeitung von GPL-3-Code (Larus), nur lokal.
//!
//! Hinweis zu C-Verhalten ausserhalb des Wertebereichs (UB in C): Rust-`as` saturiert und
//! bildet NaN auf 0 ab. Das entspricht dem ARM-Befehl `vcvt` (Cortex-M4) und `fcvtzs/fcvtzu`
//! (Apple M, auf dem die C-Referenz laeuft).

use crate::cmsis_table::{FAST_MATH_TABLE_SIZE, SIN_TABLE_F32};

/// a*b+c. Mit Feature `fma` einfach-gerundet (Befehl vfma.f32 des Cortex-M4F, wie ihn
/// arm-none-eabi-gcc bei -ffp-contract=fast = Standard setzt), sonst zweifach gerundet (-ffp-contract=off).
/// Einfach gerundetes a*b+c: auf dem Chip der Befehl `vfma.f32` (Feature `hwfma`), sonst `libm::fmaf` (Software, exakt)
#[inline(always)]
pub fn fused(a: f32, b: f32, c: f32) -> f32 {
    #[cfg(all(feature = "hwfma", target_arch = "arm"))]
    {
        let mut d = c;
        unsafe { core::arch::asm!("vfma.f32 {d}, {a}, {b}", d = inout(sreg) d, a = in(sreg) a, b = in(sreg) b, options(pure, nomem, nostack)); }
        d
    }
    #[cfg(not(all(feature = "hwfma", target_arch = "arm")))]
    { libm::fmaf(a, b, c) }
}

/// Fusionierte Multiplikation-Addition fuer den CMSIS-Mathe-Code (Math_functions, -O3, Feature `fma`)
#[inline]
pub fn fmc(a: f32, b: f32, c: f32) -> f32 {
    if cfg!(feature = "fma") { fused(a, b, c) } else { a * b + c }
}

pub fn fm(a: f32, b: f32, c: f32) -> f32 {
    // Feature `o0`: NAV_Algorithms (und die darin instanziierten Generic_Algorithms-Header) sind in der echten Firmware
    // (Release, .cproject: Ordner lib/NAV_Algorithms = -O0) NICHT fusioniert; nur die Math_functions (-O3) sind es.
    if cfg!(all(feature = "fma", not(feature = "o0"))) { fused(a, b, c) } else { a * b + c }
}

const TS: f32 = FAST_MATH_TABLE_SIZE as f32;

#[inline(always)]
fn table_interp(mut inn: f32) -> f32 {
    // Ab hier identisch fuer sin und cos (Original-Zeilen nach der Skalierung)
    let mut n: i32 = inn as i32;
    if inn < 0.0 && !cfg!(feature = "mutant4") {
        n = n.wrapping_sub(1);
    }
    inn -= n as f32;
    let mut findex: f32 = TS * inn;
    // (uint16_t)findex: ARM/AArch64 wandeln erst saturierend nach 32 Bit, dann Abschneiden auf 16 Bit
    let mut index: u16 = (findex as u32) as u16;
    if index as usize >= FAST_MATH_TABLE_SIZE {
        index = 0;
        findex -= TS;
    }
    let fract: f32 = findex - index as f32;
    let a = SIN_TABLE_F32[index as usize];
    let b = SIN_TABLE_F32[index as usize + 1];
    fmc(1.0f32 - fract, a, fract * b)
}

// Mischbetrieb (Feature `c-math`): die C-Funktionen der Firmware (Math_functions, -O3) aufrufen statt die Tabelle zu duplizieren
#[cfg(feature = "c-math")]
extern "C" {
    #[link_name = "arm_sin_f32"] fn c_arm_sin_f32(x: f32) -> f32;
    #[link_name = "arm_cos_f32"] fn c_arm_cos_f32(x: f32) -> f32;
}

/// arm_sin_f32
#[cfg(not(feature = "c-math"))]
pub fn arm_sin_f32(x: f32) -> f32 {
    table_interp(x * 0.159154943092f32)
}
#[cfg(feature = "c-math")]
pub fn arm_sin_f32(x: f32) -> f32 { unsafe { c_arm_sin_f32(x) } }

/// arm_cos_f32
#[cfg(not(feature = "c-math"))]
pub fn arm_cos_f32(x: f32) -> f32 {
    table_interp(fmc(x, 0.159154943092f32, if cfg!(feature = "mutant5") { 0.25000003f32 } else { 0.25f32 }))
}
#[cfg(feature = "c-math")]
pub fn arm_cos_f32(x: f32) -> f32 { unsafe { c_arm_cos_f32(x) } }

const PIHALFF32: f32 = 1.5707963267948966192313f32;
const PI_F: f32 = 3.14159265358979f32;
const ATAN2_COEFS: [f32; 10] = [
    0.0,
    1.0000001638308195518,
    -0.0000228941363602264,
    if cfg!(feature = "mutant6") { -0.33280867 } else { -0.3328086544578890873 },
    -0.004404814619311061,
    0.2162217461808173258,
    -0.0207504842057097504,
    -0.1745263362250363339,
    0.1340557235283553386,
    -0.0323664125927477625,
];

#[inline(always)]
fn atan_limited(x: f32) -> f32 {
    let mut res = ATAN2_COEFS[9];
    let mut i = 1;
    while i < 10 {
        res = fmc(x, res, ATAN2_COEFS[9 - i]);
        i += 1;
    }
    res
}

#[inline(always)]
fn atan(mut x: f32) -> f32 {
    let mut sign = false;
    let mut res = 0.0f32;
    if x < 0.0 {
        sign = true;
        x = -x;
    }
    if x > 1.0 {
        x = 1.0 / x;
        res = PIHALFF32 - atan_limited(x);
    } else {
        res += atan_limited(x);
    }
    if sign {
        res = -res;
    }
    res
}

/// arm_atan2_f32. `None` = Status ARM_MATH_NANINF (Ergebnis wird im Original NICHT geschrieben).
pub fn arm_atan2_f32(y: f32, x: f32) -> Option<f32> {
    if x > 0.0 {
        return Some(atan(y / x));
    }
    if x < 0.0 {
        if y > 0.0 {
            return Some(atan(y / x) + PI_F);
        } else if y < 0.0 {
            return Some(atan(y / x) - PI_F);
        } else if y.is_sign_negative() {
            return Some(-PI_F);
        } else {
            return Some(PI_F);
        }
    }
    if x == 0.0 {
        if y > 0.0 {
            return Some(PIHALFF32);
        }
        if y < 0.0 {
            return Some(-PIHALFF32);
        }
    }
    None
}

/// ATAN2 aus Core/Inc/embedded_math.h (Division-durch-Null-Falle).
/// Bei NaN/Inf-Status bleibt `result` im Original uninitialisiert (Stackmuell); hier und in der
/// Pruefstand-Referenz = 0.0.
pub fn atan2_fw(y: f32, x: f32) -> f32 {
    if x == 0.0 && y == 0.0 {
        return 0.0;
    }
    arm_atan2_f32(y, x).unwrap_or(0.0)
}

// ---- my_asinf (Math_functions/my_asin.cpp) ----
const ONE: f32 = 1.0;
const HUGE: f32 = 1.000e+30;
const PIO2_HI: f32 = 1.57079637050628662109375;
const PIO2_LO: f32 = -4.37113900018624283e-8;
const PIO4_HI: f32 = 0.785398185253143310546875;
const PS0: f32 = 1.6666667163e-01;
const PS1: f32 = -3.2556581497e-01;
const PS2: f32 = 2.0121252537e-01;
const PS3: f32 = -4.0055535734e-02;
const PS4: f32 = 7.9153501429e-04;
const PS5: f32 = 3.4793309169e-05;
const QS1: f32 = -2.4033949375e+00;
const QS2: f32 = 2.0209457874e+00;
const QS3: f32 = -6.8828397989e-01;
const QS4: f32 = 7.7038154006e-02;

/// my_asinf (SQRT = IEEE-Wurzel; auf dem Chip `vsqrt.f32`, bitgleich zu sqrtf)
pub fn my_asinf(x: f32, sqrt: fn(f32) -> f32) -> f32 {
    let hx = x.to_bits() as i32;
    let ix = hx & 0x7fffffff;
    let mut t: f32;
    let mut w: f32;
    let p: f32;
    let q: f32;
    if ix == 0x3f800000 {
        return fmc(x, PIO2_HI, x * PIO2_LO);
    } else if ix > 0x3f800000 {
        return (x - x) / (x - x);
    } else if ix < 0x3f000000 {
        if ix < 0x32000000 {
            if HUGE + x > ONE {
                return x;
            }
        } else {
            t = x * x;
            let pp = t * fmc(t, fmc(t, fmc(t, fmc(t, fmc(t, PS5, PS4), PS3), PS2), PS1), PS0);
            let qq = fmc(t, fmc(t, fmc(t, fmc(t, QS4, QS3), QS2), QS1), ONE);
            w = pp / qq;
            return fmc(x, w, x);
        }
    }
    // 1 > |x| >= 0.5
    w = ONE - (if (x as f64) >= 0.0 { x } else { -x });
    t = w * 0.5f32;
    p = t * fmc(t, fmc(t, fmc(t, fmc(t, fmc(t, PS5, PS4), PS3), PS2), PS1), PS0);
    q = fmc(t, fmc(t, fmc(t, fmc(t, QS4, QS3), QS2), QS1), ONE);
    let s = sqrt(t);
    if ix >= if cfg!(feature = "mutant7") { 0x3F7A0000 } else { 0x3F79999A } {
        w = p / q;
        t = PIO2_HI - (2.0f32 * fmc(s, w, s) - PIO2_LO);
    } else {
        w = s;
        let iw = w.to_bits() as i32;
        w = f32::from_bits((iw & 0xfffff000u32 as i32) as u32);
        let c = fmc(-w, w, t) / (s + w);
        let r = p / q;
        let pp = fmc(2.0f32 * s, r, -(PIO2_LO - 2.0f32 * c));
        let qq = PIO4_HI - 2.0f32 * w;
        t = PIO4_HI - (pp - qq);
    }
    if hx > 0 {
        t
    } else {
        -t
    }
}
