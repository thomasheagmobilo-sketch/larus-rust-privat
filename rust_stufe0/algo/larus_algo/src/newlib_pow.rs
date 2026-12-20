//! `powf` exakt wie die Newlib der Arm-GNU-Toolchain 14.3 (`__ieee754_powf`, Sun-fdlibm `ef_pow.c`),
//! gebaut mit FMA-Kontraktion (31 fusionierte Stellen, Muster aus `-fdump-tree-optimized` von gcc 14.3 -O2
//! fuer Cortex-M4F). Jede Stelle `fma(a, b, c)` ist ein einfach gerundetes a*b+c.
//! Quelle (nur gelesen): Newlib `newlib/libm/math/ef_pow.c` (Sun Microsystems, frei verwendbar).

#[inline(always)]
fn fma(a: f32, b: f32, c: f32) -> f32 { crate::cmsis::fused(a, b, c) }

#[inline(always)] fn bits(x: f32) -> i32 { x.to_bits() as i32 }
#[inline(always)] fn from(i: i32) -> f32 { f32::from_bits(i as u32) }

const BP: [f32; 2] = [1.0, 1.5];
const DP_H: [f32; 2] = [0.0, 5.84960938e-01];
const DP_L: [f32; 2] = [0.0, 1.56322085e-06];
const TWO24: f32 = 16777216.0;
const L1: f32 = 6.0000002384e-01;
const L2: f32 = 4.2857143283e-01;
const L3: f32 = 3.3333334327e-01;
const L4: f32 = 2.7272811532e-01;
const L5: f32 = 2.3066075146e-01;
const L6: f32 = 2.0697501302e-01;
const P1: f32 = 1.6666667163e-01;
const P2: f32 = -2.7777778450e-03;
const P3: f32 = 6.6137559770e-05;
const P4: f32 = -1.6533901999e-06;
const P5: f32 = 4.1381369442e-08;
const LG2: f32 = 6.9314718246e-01;
const LG2_H: f32 = 6.93145752e-01;
const LG2_L: f32 = 1.42860654e-06;
const OVT: f32 = 4.2995665694e-08;
const CP: f32 = 9.6179670095e-01;
const CP_H: f32 = 9.6191406250e-01;
const CP_L: f32 = -1.1736857402e-04;
const IVLN2: f32 = 1.4426950216e+00;
const IVLN2_H: f32 = 1.4426879883e+00;
const IVLN2_L: f32 = 7.0526075433e-06;

const EXP_MAX: i32 = 0x43000000;
const EXP_MIN: i32 = 0x43160000;

fn oflow(neg: bool) -> f32 { if neg { f32::NEG_INFINITY } else { f32::INFINITY } }
fn uflow(neg: bool) -> f32 { if neg { -0.0 } else { 0.0 } }
fn sqrtf(x: f32) -> f32 { libm::sqrtf(x) }
/// Newlib-`scalbnf` wie auf dem Geraet gemessen (Breitentest im QEMU, 200.000 Faelle, x in [0,5;2), n in [-170;-91]):
/// ist `k = Exponentenfeld(x) + n <= -23`, liefert sie 0 statt der korrekt gerundeten kleinsten Subnormalen; sonst korrekt gerundet.
fn scalbnf(x: f32, n: i32) -> f32 {
    let k = ((x.to_bits() >> 23) & 0xff) as i32 + n;
    if k <= -23 { f32::from_bits(x.to_bits() & 0x80000000) } else { libm::scalbnf(x, n) }
}

pub fn powf(x: f32, y: f32) -> f32 {
    let hx = bits(x);
    let hy = bits(y);
    let mut ix = hx & 0x7fffffff;
    let iy = hy & 0x7fffffff;

    if iy == 0 { return 1.0; }
    if ix > 0x7f800000 || iy > 0x7f800000 {
        if hx == 0x3f800000 { return 1.0; } else { return x + y; }
    }
    let mut yisint = 0i32;
    if hx < 0 {
        if iy >= 0x4b800000 { yisint = 2; }
        else if iy >= 0x3f800000 {
            let k = (iy >> 23) - 0x7f;
            let j = iy >> (23 - k);
            if (j << (23 - k)) == iy { yisint = 2 - (j & 1); }
        }
    }
    if iy == 0x7f800000 {
        if ix == 0x3f800000 { return 1.0; }
        else if ix > 0x3f800000 { return if hy >= 0 { y } else { 0.0 }; }
        else { return if hy < 0 { -y } else { 0.0 }; }
    }
    if iy == 0x3f800000 { return if hy < 0 { 1.0 / x } else { x }; }
    if hy == 0x40000000 { return x * x; }
    if hy == 0x3f000000 && hx >= 0 { return sqrtf(x); }

    let mut ax = if x < 0.0 || (x == 0.0 && hx < 0) { -x } else { x };
    if ix == 0x7f800000 || ix == 0 || ix == 0x3f800000 {
        let mut z = ax;
        if hy < 0 { z = 1.0 / z; }
        if hx < 0 {
            if ((ix - 0x3f800000) | yisint) == 0 { z = (z - z) / (z - z); }
            else if yisint == 1 { z = -z; }
        }
        return z;
    }
    if ((((hx as u32) >> 31).wrapping_sub(1)) | (yisint as u32)) == 0 { return (x - x) / (x - x); }

    let t1: f32;
    let t2: f32;
    if iy > 0x4d000000 {
        if ix < 0x3f7ffff4 { return if hy < 0 { oflow(false) } else { uflow(false) }; }
        if ix > 0x3f800007 { return if hy > 0 { oflow(false) } else { uflow(false) }; }
        let t = ax - 1.0;
        let w = (t * t) * fma(t, -fma(-t, 0.25, 0.333333333333f32), 0.5);
        let v = fma(t, IVLN2_L, -(w * IVLN2));
        let t1f = fma(t, IVLN2_H, v);
        let t1m = from(bits(t1f) & 0xfffff000u32 as i32);
        t1 = t1m;
        t2 = v - fma(-t, IVLN2_H, t1m);
    } else {
        let mut n: i32 = 0;
        if ix < 0x00800000 { ax *= TWO24; n -= 24; ix = bits(ax); }
        n += (ix >> 23) - 0x7f;
        let j = ix & 0x007fffff;
        ix = j | 0x3f800000;
        let k: usize;
        if j <= 0x1cc471 { k = 0; }
        else if j < 0x5db3d7 { k = 1; }
        else { k = 0; n += 1; ix -= 0x00800000; }
        ax = from(ix);

        let u = ax - BP[k];
        let v = 1.0 / (ax + BP[k]);
        let s = u * v;
        let s_h = from(bits(s) & 0xfffff000u32 as i32);
        let is = (((ix >> 1) as u32 & 0xfffff000u32) | 0x20000000) as i32;
        let t_h = from(is + 0x00400000 + ((k as i32) << 21));
        let t_l = ax - (t_h - BP[k]);
        let s_l = fma(s_h, -t_l, fma(s_h, -t_h, u)) * v;
        let s2 = s * s;
        let mut poly = fma(s2, L6, L5);
        poly = fma(poly, s2, L4);
        poly = fma(poly, s2, L3);
        poly = fma(poly, s2, L2);
        poly = fma(poly, s2, L1);
        let r = fma(s2 * s2, poly, (s + s_h) * s_l);
        let s2b = s_h * s_h;
        let t_h2f = fma(s_h, s_h, 3.0) + r;
        let t_h2 = from(bits(t_h2f) & 0xfffff000u32 as i32);
        let t_l2 = r - fma(s_h, -s_h, t_h2 - 3.0);
        let _ = s2b;
        let vv = fma(s_l, t_h2, s * t_l2);
        let p_hf = fma(t_h2, s_h, vv);
        let p_h = from(bits(p_hf) & 0xfffff000u32 as i32);
        let p_l = vv - fma(-s_h, t_h2, p_h);
        let z_h = CP_H * p_h;
        let z_l = fma(p_h, CP_L, p_l * CP) + DP_L[k];
        let t = n as f32;
        let t1f = (fma(p_h, CP_H, z_l) + DP_H[k]) + t;
        let t1m = from(bits(t1f) & 0xfffff000u32 as i32);
        let _ = z_h;
        t1 = t1m;
        t2 = z_l - fma(-p_h, CP_H, (t1m - t) - DP_H[k]);
    }

    let mut s = 1.0f32;
    if ((((hx as u32) >> 31).wrapping_sub(1)) | ((yisint - 1) as u32)) == 0 { s = -1.0; }

    let y1 = from(bits(y) & 0xfffff000u32 as i32);
    let p_l = fma(y - y1, t1, t2 * y);
    let mut p_h = y1 * t1;
    let z = p_l + p_h;
    let j = bits(z);
    let i = j & 0x7fffffff;
    if j > 0 {
        if i > EXP_MAX { return oflow(s < 0.0); }
        else if i == EXP_MAX && p_l + OVT > z - p_h { return oflow(s < 0.0); }
    } else {
        if i > EXP_MIN { return uflow(s < 0.0); }
        else if i == EXP_MIN && p_l <= z - p_h { return uflow(s < 0.0); }
    }
    let mut k = (i >> 23) - 0x7f;
    let mut n: i32 = 0;
    if i > 0x3f000000 {
        n = j.wrapping_add(0x00800000 >> (k + 1));
        k = (((n & 0x7fffffff) >> 23) - 0x7f) as i32;
        let t = from(n & !(0x007fffff >> k));
        n = ((n & 0x007fffff) | 0x00800000) >> (23 - k);
        if j < 0 { n = -n; }
        p_h -= t;
    }
    let t = from(bits(p_l + p_h) & 0xffff8000u32 as i32);
    let v = fma(p_l - (t - p_h), LG2, t * LG2_L);
    let z = fma(t, LG2_H, v);
    let w = v - fma(-t, LG2_H, z);
    let t = z * z;
    let mut pol = fma(t, P5, P4);
    pol = fma(pol, t, P3);
    pol = fma(pol, t, P2);
    pol = fma(pol, t, P1);
    let t1 = fma(t, -pol, z);
    let r = (z * t1) / (t1 - 2.0) - fma(z, w, w);
    let z = 1.0 - (r - z);
    let mut jj = bits(z);
    jj = jj.wrapping_add(n << 23);
    let zz = if (jj >> 23) <= 0 { scalbnf(z, n) } else { from(jj) };
    s * zz
}

