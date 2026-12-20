//! Geraete-Orakel-Vergleich: Rust gegen die ORIGINAL-Firmware-Dateien, ausgefuehrt im QEMU
//! (Cortex-M4F, `device/`). Modi (Umgebungsvariable DEVMODE): `gen` schreibt die Eingabedateien,
//! `cmp` vergleicht die vom Orakel geschriebenen Ausgabedateien mit Rust.
use super::{Bench, Rng};
use larus_algo::{Float3Vector, Matrix3, Quaternion};
use std::io::Write;

pub fn gen_math(rng: &mut Rng) -> Vec<(f32, f32)> {
    let specials: Vec<f32> = vec![
        0.0, -0.0, 1.0, -1.0, 0.5, -0.5, 0.25, std::f32::consts::PI, -std::f32::consts::PI, std::f32::consts::FRAC_PI_2,
        2.0 * std::f32::consts::PI, 1e-8, 1e-20, 1e-40, -1e-40, f32::MIN_POSITIVE, 1e30, -1e30, 3.4e38, f32::MAX, f32::MIN,
        1.0000001, 0.9999999, 2.0, 1e7, -1e7, 16777216.0, 2147483648.0, -2147483648.0, 4294967296.0, 1e10,
        f32::INFINITY, f32::NEG_INFINITY, f32::NAN,
    ];
    let mut r: Vec<(f32, f32)> = vec![];
    for _ in 0..2000 { r.push((rng.f(), rng.f())); }
    for _ in 0..20000 { r.push((rng.range(-40.0, 40.0), rng.range(-40.0, 40.0))); }
    for _ in 0..30000 { r.push((f32::from_bits(rng.next() as u32), f32::from_bits(rng.next() as u32))); }
    for _ in 0..30000 { r.push((rng.range(-1.0, 1.0), rng.range(-1.0, 1.0))); }
    for _ in 0..30000 {
        let x = rng.range(-2.0, 2.0);
        r.push((x * rng.range(0.9999, 1.0001), x));
    }
    for k in -1100i32..=1100 {
        let c = (k as f32) * (2.0 * std::f32::consts::PI / 512.0);
        let c2 = c - std::f32::consts::FRAC_PI_2;
        for d in -3i32..=3 {
            r.push((f32::from_bits((c.to_bits() as i32 + d) as u32), f32::from_bits((c2.to_bits() as i32 + d) as u32)));
        }
    }
    for anchor in [0x3f000000u32, 0x3F79999A, 0x32000000, 0x3f800000, 0x00000000, 0x7f800000] {
        for d in -40i32..=40 {
            let v = f32::from_bits((anchor as i32 + d) as u32);
            r.push((v, -v));
        }
    }
    for &y in &specials { for &x in &specials { r.push((y, x)); } }
    for d in -40i32..=40 {
        let one = f32::from_bits((1.0f32.to_bits() as i32 + d) as u32);
        r.push((one, 1.0)); r.push((-one, 1.0)); r.push((one, -1.0)); r.push((-one, -1.0));
    }
    r
}

pub fn gen_cases(rng: &mut Rng) -> Vec<[f32; 27]> {
    let mut out = vec![];
    let mk = |q: &[f32; 4], q2: &[f32; 4], v: &[f32; 3], w: &[f32; 3], m: &[f32; 9], s: f32, ang: &[f32; 3]| -> [f32; 27] {
        let mut c = [0.0f32; 27];
        c[0..4].copy_from_slice(q); c[4..8].copy_from_slice(q2); c[8..11].copy_from_slice(v);
        c[11..14].copy_from_slice(w); c[14..23].copy_from_slice(m); c[23] = s; c[24..27].copy_from_slice(ang);
        c
    };
    for _ in 0..2000 {
        let q = rng.quat(); let q2 = rng.quat(); let v = rng.arr::<3>(); let w = rng.arr::<3>();
        let mut m = rng.arr::<9>();
        if rng.next() % 2 == 0 {
            let mut qq = Quaternion { e: rng.quat() };
            qq.normalize();
            let mut mm = Matrix3::default();
            qq.get_rotation_matrix(&mut mm);
            for i in 0..3 { for k in 0..3 { m[3 * i + k] = mm.e[i][k]; } }
        }
        let s = rng.f();
        let ang = [rng.range(-3.2, 3.2), rng.range(-1.6, 1.6), rng.range(-3.2, 3.2)];
        out.push(mk(&q, &q2, &v, &w, &m, s, &ang));
    }
    // Zusaetzlich: realistische Fluglagen (normierte Quaternionen aus Euler) und echte Winkel
    for _ in 0..4000 {
        let ang = [rng.range(-3.1, 3.1), rng.range(-1.5, 1.5), rng.range(-3.1, 3.1)];
        let mut qq = Quaternion::default();
        qq.from_euler(ang[0], ang[1], ang[2]);
        let q2 = rng.quat();
        let v = [rng.range(-1.0, 1.0), rng.range(-1.0, 1.0), rng.range(-1.0, 1.0)];
        let w = [rng.range(-10.0, 10.0), rng.range(-10.0, 10.0), rng.range(-10.0, 10.0)];
        let mut mm = Matrix3::default();
        qq.get_rotation_matrix(&mut mm);
        let mut m = [0.0f32; 9];
        for i in 0..3 { for k in 0..3 { m[3 * i + k] = mm.e[i][k]; } }
        out.push(mk(&qq.e, &q2, &v, &w, &m, rng.f(), &ang));
    }
    // Grenzfaelle (endliche Werte; NaN/Inf-Pfade laufen im Math-Teil)
    let eps = larus_algo::EPSILON;
    let special: Vec<f32> = vec![0.0, -0.0, 1.0, -1.0, 0.5, std::f32::consts::PI, std::f32::consts::FRAC_PI_2, 1e-8, 1.0000001, 0.9999999,
        1e-20, 1e30, -1e30, 3.4e38, f32::MIN_POSITIVE, 1e-40, eps, 1e-6, f32::INFINITY, f32::NAN];
    let ns = special.len();
    for i in 0..ns { for j in 0..ns { for k in 0..ns { for l in 0..ns {
        if (i * 7 + j * 5 + k * 3 + l) % 9 != 0 { continue; }
        let q = [special[i], special[j], special[k], special[l]];
        let q2 = [special[l], special[k], special[j], special[i]];
        let v = [special[i], special[j], special[k]];
        let w = [special[k], special[l], special[i]];
        let mut m = [0.0f32; 9];
        for (t, mv) in m.iter_mut().enumerate() { *mv = special[(i + t * (j + 1) + l) % ns]; }
        let ang = [special[j], special[k], special[l]];
        out.push(mk(&q, &q2, &v, &w, &m, special[(i + l) % ns], &ang));
    }}}}
    out
}

fn wr(path: &str, f: impl Fn(&mut Vec<u8>)) {
    let mut buf = vec![];
    f(&mut buf);
    std::fs::File::create(path).unwrap().write_all(&buf).unwrap();
}

pub fn gen(dir: &str) {
    let mut rng = Rng(0xdead_beef_cafe_0042);
    let m = gen_math(&mut rng);
    wr(&format!("{dir}/math_in.bin"), |b| for (y, x) in &m { b.extend(y.to_le_bytes()); b.extend(x.to_le_bytes()); });
    let c = gen_cases(&mut rng);
    wr(&format!("{dir}/quat_in.bin"), |b| for case in &c { for v in case { b.extend(v.to_le_bytes()); } });
    println!("gen: {} Math-Eintraege, {} Quaternion-Faelle", m.len(), c.len());
}

fn rd(path: &str) -> Vec<f32> {
    let b = std::fs::read(path).unwrap();
    b.chunks_exact(4).map(|c| f32::from_le_bytes([c[0], c[1], c[2], c[3]])).collect()
}

/// Rust-Ausgaben eines Falls in Reihenfolge des Orakels
pub const GROUPS: [(&str, usize); 24] = [
    ("q.normalize", 4), ("q.to_euler", 3), ("q.get_north", 1), ("q.get_east", 1), ("q.get_down", 1), ("q.get_heading", 1),
    ("q.rotate", 4), ("q.from_rotation_vector", 4), ("q.from_euler", 4), ("q.get_rotation_matrix", 9), ("q.mul", 4),
    ("q.from_rotation_matrix", 4), ("q.inverse", 4), ("v.abs", 1), ("v.dot", 1), ("v.cross", 3), ("v.element_wise_multiply", 3),
    ("v.normalize", 3), ("v.scale", 3), ("v.add", 3), ("v.sub", 3), ("m.mul_vec", 3), ("m.reverse_map", 3), ("m.transpose", 9),
];

pub fn rust_case(c: &[f32; 27]) -> Vec<f32> {
    let q = [c[0], c[1], c[2], c[3]];
    let q2 = [c[4], c[5], c[6], c[7]];
    let v = [c[8], c[9], c[10]];
    let w = [c[11], c[12], c[13]];
    let m = &c[14..23];
    let s = c[23];
    let ang = [c[24], c[25], c[26]];
    let rq = Quaternion { e: q };
    let rq2 = Quaternion { e: q2 };
    let rv = Float3Vector::new(v);
    let rw = Float3Vector::new(w);
    let mut rm = Matrix3::default();
    for i in 0..3 { for k in 0..3 { rm.e[i][k] = m[3 * i + k]; } }
    let mut o: Vec<f32> = vec![];
    let mut x = rq; x.normalize(); o.extend(x.e);
    let e = rq.to_euler(); o.extend([e.roll, e.pitch, e.yaw]);
    o.push(rq.get_north()); o.push(rq.get_east()); o.push(rq.get_down()); o.push(rq.get_heading());
    let mut x = rq; x.rotate(ang[0], ang[1], ang[2]); o.extend(x.e);
    let mut x = Quaternion::default(); x.from_rotation_vector(&rv); o.extend(x.e);
    let mut x = Quaternion::default(); x.from_euler(ang[0], ang[1], ang[2]); o.extend(x.e);
    let mut mm = Matrix3::default(); rq.get_rotation_matrix(&mut mm); for i in 0..3 { for k in 0..3 { o.push(mm.e[i][k]); } }
    o.extend((rq * rq2).e);
    let mut x = Quaternion::default(); x.from_rotation_matrix(&rm); o.extend(x.e);
    o.extend(rq.inverse().e);
    o.push(rv.abs()); o.push(rv.scalar_multiply(&rw));
    o.extend(rv.vector_multiply(&rw).e); o.extend(rv.element_wise_multiply(&rw).e);
    let mut x = rv; x.normalize(); o.extend(x.e);
    o.extend((rv * s).e); o.extend((rv + rw).e); o.extend((rv - rw).e);
    o.extend(rm.mul_vec(&rv).e); o.extend(rm.reverse_map(&rv).e);
    let mut t = rm; t.transpose(); for i in 0..3 { for k in 0..3 { o.push(t.e[i][k]); } }
    o
}

pub fn cmp(dir: &str, b: &mut Bench) {
    // --- Math ---
    use larus_algo::cmsis::*;
    let inp = rd(&format!("{dir}/math_in.bin"));
    let out = rd(&format!("{dir}/math_out.bin"));
    let n = inp.len() / 2;
    assert_eq!(out.len(), n * 9, "math_out.bin unvollstaendig");
    fn sq(x: f32) -> f32 { extern "C" { fn sqrtf(x: f32) -> f32; } unsafe { sqrtf(x) } }
    for i in 0..n {
        let (y, x) = (inp[2 * i], inp[2 * i + 1]);
        let o = &out[9 * i..9 * i + 9];
        let ins = format!("y={:?} x={:?} ({:#010x},{:#010x})", y, x, y.to_bits(), x.to_bits());
        b.cmp("dev.sin", &ins, &[arm_sin_f32(x), arm_sin_f32(y)], &[o[0], o[3]]);
        b.cmp("dev.cos", &ins, &[arm_cos_f32(x), arm_cos_f32(y)], &[o[1], o[4]]);
        b.cmp("dev.my_asinf", &ins, &[my_asinf(x, sq), my_asinf(y, sq)], &[o[2], o[5]]);
        let a = arm_atan2_f32(y, x);
        b.cmp("dev.atan2.status", &ins, &[if a.is_some() { 0.0 } else { -4.0 }], &[o[6]]);
        if o[6] == 0.0 { b.cmp("dev.atan2", &ins, &[a.unwrap_or(f32::NAN)], &[o[7]]); }
        b.cmp("dev.ATAN2(wrapper)", &ins, &[atan2_fw(y, x)], &[o[8]]);
    }
    println!("Geraete-Orakel Math: {} Eintraege", n);
    // --- Quaternion ---
    let inp = rd(&format!("{dir}/quat_in.bin"));
    let out = rd(&format!("{dir}/quat_out.bin"));
    let ncase = inp.len() / 27;
    let per: usize = GROUPS.iter().map(|g| g.1).sum();
    assert_eq!(out.len(), ncase * per, "quat_out.bin unvollstaendig ({} statt {})", out.len(), ncase * per);
    for i in 0..ncase {
        let mut c = [0.0f32; 27];
        c.copy_from_slice(&inp[27 * i..27 * i + 27]);
        let r = rust_case(&c);
        assert_eq!(r.len(), per);
        let ins = format!("case={:?}", c);
        let mut off = 0;
        for (name, len) in GROUPS.iter() {
            let leaf: &'static str = Box::leak(format!("dev.{}", name).into_boxed_str());
            b.cmp(leaf, &ins, &r[off..off + len], &out[per * i + off..per * i + off + len]);
            off += len;
        }
    }
    println!("Geraete-Orakel Quaternion/Vektor/Matrix: {} Faelle", ncase);
}
