//! Vergleichspruefstand larus_algo (Rust) gegen C++-Referenz (Original-Header, g++-16 -ffp-contract=off).
use larus_algo::{Float3Vector, Matrix3, Quaternion};
use std::collections::BTreeMap;
#[cfg(feature = "cmsis")]
mod dev;
#[cfg(feature = "cmsis")]
mod filt;
#[cfg(feature = "cmsis")]
mod nav;
mod nav2;
mod flight;
#[cfg(feature = "cmsis")]
mod persist;

extern "C" {
    fn r_q_normalize(q: *const f32, o: *mut f32);
    fn r_q_to_euler(q: *const f32, o: *mut f32);
    fn r_q_north(q: *const f32) -> f32;
    fn r_q_east(q: *const f32) -> f32;
    fn r_q_down(q: *const f32) -> f32;
    fn r_q_heading(q: *const f32) -> f32;
    fn r_q_rotate(q: *const f32, p: f32, qq: f32, r: f32, o: *mut f32);
    fn r_q_from_rotvec(r: *const f32, o: *mut f32);
    fn r_q_from_euler(p: f32, q: f32, r: f32, o: *mut f32);
    fn r_q_rotmat(q: *const f32, m: *mut f32);
    fn r_q_mul(a: *const f32, b: *const f32, o: *mut f32);
    fn r_q_from_matrix(m: *const f32, o: *mut f32);
    fn r_q_inverse(q: *const f32, o: *mut f32);
    fn r_v_abs(a: *const f32) -> f32;
    fn r_v_dot(a: *const f32, b: *const f32) -> f32;
    fn r_v_cross(a: *const f32, b: *const f32, o: *mut f32);
    fn r_v_elem(a: *const f32, b: *const f32, o: *mut f32);
    fn r_v_normalize(a: *const f32, o: *mut f32);
    fn r_v_scale(a: *const f32, s: f32, o: *mut f32);
    fn r_v_add(a: *const f32, b: *const f32, o: *mut f32);
    fn r_v_sub(a: *const f32, b: *const f32, o: *mut f32);
    fn r_m_mulvec(m: *const f32, v: *const f32, o: *mut f32);
    fn r_m_revmap(m: *const f32, v: *const f32, o: *mut f32);
    fn r_m_transpose(m: *const f32, o: *mut f32);
}

// --- Zufall: xorshift64* (reproduzierbar, Seed fest) ---
struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        self.0.wrapping_mul(0x2545F4914F6CDD1D)
    }
    fn unit(&mut self) -> f32 {
        (self.next() >> 40) as f32 / (1u64 << 24) as f32
    }
    fn range(&mut self, a: f32, b: f32) -> f32 {
        a + (b - a) * self.unit()
    }
    /// gemischte Groessenordnungen
    fn f(&mut self) -> f32 {
        let s = if self.next() & 1 == 0 { 1.0 } else { -1.0 };
        match self.next() % 6 {
            0 => self.range(-1.0, 1.0),
            1 => self.range(-10.0, 10.0),
            2 => s * self.range(1e-4, 1e-2),
            3 => s * self.range(1e-9, 1e-6),
            4 => s * self.range(1e2, 1e6),
            _ => s * self.range(1.0, 4.0),
        }
    }
    fn arr<const N: usize>(&mut self) -> [f32; N] {
        let mut a = [0.0; N];
        for x in a.iter_mut() {
            *x = self.f();
        }
        a
    }
    fn quat(&mut self) -> [f32; 4] {
        match self.next() % 3 {
            0 => self.arr::<4>(),
            _ => {
                let mut q = self.arr::<4>();
                // auf ca. 1 normieren (mit Rundungsrauschen, wie im Flug)
                let n = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
                if n > 0.0 && n.is_finite() {
                    for x in q.iter_mut() {
                        *x /= n;
                    }
                }
                q
            }
        }
    }
}

// --- Statistik ---
#[derive(Default)]
struct Stat {
    n: u64,
    bad: u64,
    max_ulp: u64,
    first: Option<String>,
}
fn ord(x: f32) -> i64 {
    let b = x.to_bits() as i32 as i64;
    if b < 0 {
        i32::MIN as i64 - b
    } else {
        b
    }
}
struct Bench {
    stats: BTreeMap<&'static str, Stat>,
}
impl Bench {
    fn cmp(&mut self, name: &'static str, input: &str, rust: &[f32], cpp: &[f32]) {
        let st = self.stats.entry(name).or_default();
        st.n += 1;
        let mut bad = false;
        for (a, b) in rust.iter().zip(cpp.iter()) {
            if a.to_bits() == b.to_bits() || (a.is_nan() && b.is_nan()) {
                continue;
            }
            bad = true;
            let u = if a.is_nan() || b.is_nan() { u64::MAX } else { (ord(*a) - ord(*b)).unsigned_abs() };
            st.max_ulp = st.max_ulp.max(u);
        }
        if bad {
            st.bad += 1;
            if st.first.is_none() {
                st.first = Some(format!("in={} rust={:?} cpp={:?}", input, rust, cpp));
            }
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn run_all(b: &mut Bench, q: &[f32; 4], q2: &[f32; 4], v: &[f32; 3], w: &[f32; 3], m: &[f32; 9], s: f32, ang: &[f32; 3]) {
    let ins = format!("q={:?} q2={:?} v={:?} w={:?} m={:?} s={} ang={:?}", q, q2, v, w, m, s, ang);
    let rq = Quaternion { e: *q };
    let rq2 = Quaternion { e: *q2 };
    let rv = Float3Vector::new(*v);
    let rw = Float3Vector::new(*w);
    let mut rm = Matrix3::default();
    for i in 0..3 {
        for k in 0..3 {
            rm.e[i][k] = m[3 * i + k];
        }
    }
    let mut o = [0.0f32; 9];
    unsafe {
        // Quaternion
        let mut x = rq;
        x.normalize();
        r_q_normalize(q.as_ptr(), o.as_mut_ptr());
        b.cmp("q.normalize", &ins, &x.e, &o[..4]);

        let e = rq.to_euler();
        r_q_to_euler(q.as_ptr(), o.as_mut_ptr());
        b.cmp("q.to_euler", &ins, &[e.roll, e.pitch, e.yaw], &o[..3]);

        b.cmp("q.get_north", &ins, &[rq.get_north()], &[r_q_north(q.as_ptr())]);
        b.cmp("q.get_east", &ins, &[rq.get_east()], &[r_q_east(q.as_ptr())]);
        b.cmp("q.get_down", &ins, &[rq.get_down()], &[r_q_down(q.as_ptr())]);
        b.cmp("q.get_heading", &ins, &[rq.get_heading()], &[r_q_heading(q.as_ptr())]);

        let mut x = rq;
        x.rotate(ang[0], ang[1], ang[2]);
        r_q_rotate(q.as_ptr(), ang[0], ang[1], ang[2], o.as_mut_ptr());
        b.cmp("q.rotate", &ins, &x.e, &o[..4]);

        let mut x = Quaternion::default();
        x.from_rotation_vector(&rv);
        r_q_from_rotvec(v.as_ptr(), o.as_mut_ptr());
        b.cmp("q.from_rotation_vector", &ins, &x.e, &o[..4]);

        let mut x = Quaternion::default();
        x.from_euler(ang[0], ang[1], ang[2]);
        r_q_from_euler(ang[0], ang[1], ang[2], o.as_mut_ptr());
        b.cmp("q.from_euler", &ins, &x.e, &o[..4]);

        let mut mm = Matrix3::default();
        rq.get_rotation_matrix(&mut mm);
        r_q_rotmat(q.as_ptr(), o.as_mut_ptr());
        let flat: Vec<f32> = mm.e.iter().flatten().copied().collect();
        b.cmp("q.get_rotation_matrix", &ins, &flat, &o[..9]);

        let x = rq * rq2;
        r_q_mul(q.as_ptr(), q2.as_ptr(), o.as_mut_ptr());
        b.cmp("q.mul", &ins, &x.e, &o[..4]);

        let mut x = Quaternion::default();
        x.from_rotation_matrix(&rm);
        r_q_from_matrix(m.as_ptr(), o.as_mut_ptr());
        b.cmp("q.from_rotation_matrix", &ins, &x.e, &o[..4]);

        let x = rq.inverse();
        r_q_inverse(q.as_ptr(), o.as_mut_ptr());
        b.cmp("q.inverse", &ins, &x.e, &o[..4]);

        // Vektor
        b.cmp("v.abs", &ins, &[rv.abs()], &[r_v_abs(v.as_ptr())]);
        b.cmp("v.dot", &ins, &[rv.scalar_multiply(&rw)], &[r_v_dot(v.as_ptr(), w.as_ptr())]);
        r_v_cross(v.as_ptr(), w.as_ptr(), o.as_mut_ptr());
        b.cmp("v.cross", &ins, &rv.vector_multiply(&rw).e, &o[..3]);
        r_v_elem(v.as_ptr(), w.as_ptr(), o.as_mut_ptr());
        b.cmp("v.element_wise_multiply", &ins, &rv.element_wise_multiply(&rw).e, &o[..3]);
        let mut x = rv;
        x.normalize();
        r_v_normalize(v.as_ptr(), o.as_mut_ptr());
        b.cmp("v.normalize", &ins, &x.e, &o[..3]);
        r_v_scale(v.as_ptr(), s, o.as_mut_ptr());
        b.cmp("v.scale", &ins, &(rv * s).e, &o[..3]);
        r_v_add(v.as_ptr(), w.as_ptr(), o.as_mut_ptr());
        b.cmp("v.add", &ins, &(rv + rw).e, &o[..3]);
        r_v_sub(v.as_ptr(), w.as_ptr(), o.as_mut_ptr());
        b.cmp("v.sub", &ins, &(rv - rw).e, &o[..3]);

        // Matrix
        r_m_mulvec(m.as_ptr(), v.as_ptr(), o.as_mut_ptr());
        b.cmp("m.mul_vec", &ins, &rm.mul_vec(&rv).e, &o[..3]);
        r_m_revmap(m.as_ptr(), v.as_ptr(), o.as_mut_ptr());
        b.cmp("m.reverse_map", &ins, &rm.reverse_map(&rv).e, &o[..3]);
        let mut t = rm;
        t.transpose();
        r_m_transpose(m.as_ptr(), o.as_mut_ptr());
        let flat: Vec<f32> = t.e.iter().flatten().copied().collect();
        b.cmp("m.transpose", &ins, &flat, &o[..9]);
    }
}

// ---- Direkttest der Firmware-Mathe (nur mit Feature cmsis) ----
#[cfg(feature = "cmsis")]
extern "C" {
    fn r_arm_sin(x: f32) -> f32;
    fn r_arm_cos(x: f32) -> f32;
    fn r_arm_atan2(y: f32, x: f32, res: *mut f32) -> i32;
    fn r_my_asinf(x: f32) -> f32;
}

#[cfg(feature = "cmsis")]
fn rust_sqrt(x: f32) -> f32 {
    extern "C" {
        fn sqrtf(x: f32) -> f32;
    }
    unsafe { sqrtf(x) }
}

#[cfg(feature = "cmsis")]
fn direct_math(b: &mut Bench, rng: &mut Rng) -> (u64, u64) {
    use larus_algo::cmsis::*;
    let mut n_rand = 0u64;
    let mut n_edge = 0u64;
    let specials: Vec<f32> = vec![
        0.0, -0.0, 1.0, -1.0, 0.5, -0.5, 0.25, std::f32::consts::PI, -std::f32::consts::PI, std::f32::consts::FRAC_PI_2,
        2.0 * std::f32::consts::PI, 1e-8, 1e-20, 1e-40, -1e-40, f32::MIN_POSITIVE, 1e30, -1e30, 3.4e38, f32::MAX, f32::MIN,
        1.0000001, 0.9999999, 2.0, 1e7, -1e7, 16777216.0, 2147483648.0, -2147483648.0, 4294967296.0, 1e10,
        f32::INFINITY, f32::NEG_INFINITY, f32::NAN,
    ];
    let mut xs: Vec<f32> = vec![];
    // Zufall: 2000 gemischt + Winkelbereiche + 100000 beliebige Bitmuster
    for _ in 0..2000 {
        xs.push(rng.f());
    }
    let n_first = xs.len();
    for _ in 0..20000 {
        xs.push(rng.range(-40.0, 40.0));
    }
    for _ in 0..100000 {
        xs.push(f32::from_bits(rng.next() as u32));
    }
    // Tabellenkanten: x = k*2pi/512 und Nachbarn (ULP)
    for k in -1100i32..=1100 {
        let c = (k as f32) * (2.0 * std::f32::consts::PI / 512.0);
        let base = c.to_bits();
        for d in -3i32..=3 {
            xs.push(f32::from_bits((base as i32 + d) as u32));
        }
        // Viertelkreis-Versatz fuer cos
        let c2 = c - std::f32::consts::FRAC_PI_2;
        for d in -2i32..=2 {
            xs.push(f32::from_bits((c2.to_bits() as i32 + d) as u32));
        }
    }
    xs.extend(specials.iter());
    for (i, &x) in xs.iter().enumerate() {
        let ins = format!("x={:?} ({:#010x})", x, x.to_bits());
        let (s_r, c_r) = unsafe { (r_arm_sin(x), r_arm_cos(x)) };
        b.cmp("cmsis.sin", &ins, &[arm_sin_f32(x)], &[s_r]);
        b.cmp("cmsis.cos", &ins, &[arm_cos_f32(x)], &[c_r]);
        if i < n_first {
            n_rand += 1;
        } else {
            n_edge += 1;
        }
    }
    // asin: Zufall [-1,1], Bitmuster, Schwellen (0.5, 0.975 = 0x3F79999A, 2^-27=0x32000000, 1.0)
    let mut ax: Vec<f32> = vec![];
    for _ in 0..2000 {
        ax.push(rng.range(-1.0, 1.0));
    }
    let n_first = ax.len();
    for _ in 0..100000 {
        ax.push(rng.range(-1.0, 1.0));
    }
    for _ in 0..50000 {
        ax.push(f32::from_bits(rng.next() as u32));
    }
    for anchor in [0x3f000000u32, 0x3F79999A, 0x32000000, 0x3f800000, 0x00000000, 0x7f800000] {
        for d in -40i32..=40 {
            let v = f32::from_bits((anchor as i32 + d) as u32);
            ax.push(v);
            ax.push(-v);
        }
    }
    ax.extend(specials.iter());
    for (i, &x) in ax.iter().enumerate() {
        let ins = format!("x={:?} ({:#010x})", x, x.to_bits());
        b.cmp("cmsis.my_asinf", &ins, &[my_asinf(x, rust_sqrt)], &[unsafe { r_my_asinf(x) }]);
        if i < n_first {
            n_rand += 1;
        } else {
            n_edge += 1;
        }
    }
    // atan2: Status + Ergebnis
    let mut ps: Vec<(f32, f32)> = vec![];
    for _ in 0..2000 {
        ps.push((rng.f(), rng.f()));
    }
    let n_first = ps.len();
    for _ in 0..100000 {
        ps.push((rng.range(-5.0, 5.0), rng.range(-5.0, 5.0)));
    }
    for _ in 0..100000 {
        let x = rng.range(-2.0, 2.0);
        ps.push((x * rng.range(0.9999, 1.0001), x)); // |y/x| um 1 (Umschaltung 1/x)
    }
    for _ in 0..50000 {
        ps.push((f32::from_bits(rng.next() as u32), f32::from_bits(rng.next() as u32)));
    }
    for &y in &specials {
        for &x in &specials {
            ps.push((y, x));
        }
    }
    for d in -40i32..=40 {
        let one = f32::from_bits((1.0f32.to_bits() as i32 + d) as u32);
        ps.push((one, 1.0));
        ps.push((-one, 1.0));
        ps.push((one, -1.0));
        ps.push((-one, -1.0));
    }
    for (i, &(y, x)) in ps.iter().enumerate() {
        let ins = format!("y={:?} x={:?}", y, x);
        let mut res = 0.0f32;
        let st = unsafe { r_arm_atan2(y, x, &mut res) };
        let mine = arm_atan2_f32(y, x);
        // Status vergleichen (0 ok / -4 NaNInf)
        let my_st = if mine.is_some() { 0.0 } else { -4.0 };
        b.cmp("cmsis.atan2.status", &ins, &[my_st], &[st as f32]);
        if st == 0 {
            b.cmp("cmsis.atan2", &ins, &[mine.unwrap_or(f32::NAN)], &[res]);
        }
        // Firmware-Wrapper (Nulltrap)
        let rw = if x == 0.0 && y == 0.0 { 0.0 } else if st == 0 { res } else { 0.0 };
        b.cmp("cmsis.ATAN2(wrapper)", &ins, &[atan2_fw(y, x)], &[rw]);
        if i < n_first {
            n_rand += 1;
        } else {
            n_edge += 1;
        }
    }
    (n_rand, n_edge)
}

fn main() {
    if let Ok(dir) = std::env::var("FLIGHTCMP") { flight::cmp(&dir); return; }
    #[cfg(feature = "cmsis")]
    if let Ok(mode) = std::env::var("DEVMODE") {
        let dir = std::env::var("DEVDIR").unwrap_or_else(|_| "device/run".into());
        if mode == "gen" {
            dev::gen(&dir);
            let mut r2 = Rng(0x0f11_7e25_aaaa_5555);
            let recs = filt::gen(&mut r2);
            filt::write_inputs(&dir, &recs);
            println!("gen: {} Filter-Eintraege", recs.len());
            let mut r4 = Rng(0x4a57_0000_beef_0001);
            let navs = nav::gen(&mut r4);
            nav::write_inputs(&dir, &navs);
            println!("gen: {} NAV-Eintraege", navs.len());
            return;
        }
        let mut b = Bench { stats: BTreeMap::new() };
        if std::env::var("NAVONLY").is_err() {
            dev::cmp(&dir, &mut b);
            let nf = filt::cmp_device(&dir, &mut b);
            println!("Geraete-Orakel Filter: {} Eintraege", nf);
        }
        let nn = nav::cmp_device(&dir, &mut b);
        println!("Geraete-Orakel NAV: {} Eintraege", nn);
        println!("{:<30} {:>8} {:>8} {:>9}", "Funktion", "Faelle", "abweich.", "max ULP");
        let mut all_bad = 0u64;
        for (k, s) in &b.stats {
            println!("{:<30} {:>8} {:>8} {:>9}", k, s.n, s.bad, s.max_ulp);
            all_bad += s.bad;
            if let Some(f) = &s.first {
                println!("    erstes Beispiel: {}", &f[..f.len().min(500)]);
            }
        }
        println!("GESAMT abweichende Faelle (Geraet vs Rust): {}", all_bad);
        std::process::exit(if all_bad == 0 { 0 } else { 1 });
    }
    let mut rng = Rng(0x1234_5678_9abc_def1);
    let mut b = Bench { stats: BTreeMap::new() };
    let mut n_random = 0u64;
    let mut n_edge = 0u64;

    // 1) 2000 Zufallsfaelle
    for _ in 0..2000 {
        let q = rng.quat();
        let q2 = rng.quat();
        let v = rng.arr::<3>();
        let w = rng.arr::<3>();
        let mut m = rng.arr::<9>();
        if rng.next() % 2 == 0 {
            // echte Drehmatrix (typische Eingabe von from_rotation_matrix)
            let mut qq = Quaternion { e: rng.quat() };
            qq.normalize();
            let mut mm = Matrix3::default();
            qq.get_rotation_matrix(&mut mm);
            for i in 0..3 {
                for k in 0..3 {
                    m[3 * i + k] = mm.e[i][k];
                }
            }
        }
        let s = rng.f();
        let ang = [rng.range(-3.2, 3.2), rng.range(-1.6, 1.6), rng.range(-3.2, 3.2)];
        run_all(&mut b, &q, &q2, &v, &w, &m, s, &ang);
        n_random += 1;
    }

    // 2) Grenzfaelle
    let eps = larus_algo::EPSILON;
    // Wert x mit x*x == EPSILON exakt suchen (Schwelle in normalize)
    let mut eps_x = 1e-6f32;
    let mut found = false;
    for d in 0..100000u32 {
        for sgn in [0i64, 1] {
            let bits = if sgn == 0 { 1e-6f32.to_bits().wrapping_add(d) } else { 1e-6f32.to_bits().wrapping_sub(d) };
            let x = f32::from_bits(bits);
            if x * x == eps {
                eps_x = x;
                found = true;
            }
        }
        if found {
            break;
        }
    }
    println!("Grenzwert-Suche: EPSILON={:e}; x mit x*x==EPSILON gefunden: {} (x={:e})", eps, found, eps_x);
    let special: Vec<f32> = vec![
        0.0,
        -0.0,
        1.0,
        -1.0,
        0.5,
        std::f32::consts::PI,
        std::f32::consts::FRAC_PI_2,
        1e-8,
        1.0000001,
        0.9999999,
        1e-20,
        1e30,
        -1e30,
        3.4e38,
        f32::MIN_POSITIVE,
        1e-40,
        eps,
        eps_x,
        f32::INFINITY,
        f32::NEG_INFINITY,
        f32::NAN,
    ];
    let ns = special.len();
    for i in 0..ns {
        for j in 0..ns {
            for k in 0..ns {
                for l in 0..ns {
                    // Ausduennen: alle Kombinationen der ersten 12 Werte, sonst jede 7.
                    if (i.max(j).max(k).max(l) >= 12) && (i * 7 + j * 5 + k * 3 + l) % 7 != 0 {
                        continue;
                    }
                    let q = [special[i], special[j], special[k], special[l]];
                    let q2 = [special[l], special[k], special[j], special[i]];
                    let v = [special[i], special[j], special[k]];
                    let w = [special[k], special[l], special[i]];
                    let mut m = [0.0f32; 9];
                    for (t, mv) in m.iter_mut().enumerate() {
                        *mv = special[(i + t * (j + 1) + l) % ns];
                    }
                    let ang = [special[j], special[k], special[l]];
                    run_all(&mut b, &q, &q2, &v, &w, &m, special[(i + l) % ns], &ang);
                    n_edge += 1;
                }
            }
        }
    }
    // gezielte Faelle: Pitch +-90 Grad (asin-Klammer), Schwelle theta 1e-8 (float vs double), Betragsquadrat um EPSILON
    let mut gezielt: Vec<([f32; 4], [f32; 3])> = vec![];
    let h = std::f32::consts::FRAC_1_SQRT_2;
    gezielt.push(([1.0, 0.0, 0.0, 0.0], [0.0, 0.0, 0.0]));
    gezielt.push(([h, 0.0, h, 0.0], [1e-8, 0.0, 0.0]));
    gezielt.push(([h, 0.0, -h, 0.0], [0.0, 1e-8, 0.0]));
    gezielt.push(([0.0, 0.0, 0.0, 0.0], [0.0, 0.0, 1e-8]));
    for e in 0..400u32 {
        let t = f32::from_bits(1e-8f32.to_bits().wrapping_sub(200).wrapping_add(e));
        gezielt.push(([1.0, 0.0, 0.0, 0.0], [t, 0.0, 0.0]));
        gezielt.push(([1.0, 0.0, 0.0, 0.0], [0.0, -t, 0.0]));
    }
    for e in 0..64u32 {
        let t = f32::from_bits(eps_x.to_bits().wrapping_sub(32).wrapping_add(e));
        gezielt.push(([t, 0.0, 0.0, 0.0], [t, t, t]));
        gezielt.push(([0.0, t, 0.0, 0.0], [t, 0.0, 0.0]));
    }
    for (q, v) in &gezielt {
        let m = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
        run_all(&mut b, q, q, v, v, &m, 1.0, &[v[0], v[1], v[2]]);
        n_edge += 1;
    }

    #[cfg(feature = "cmsis")]
    {
        let (r, e) = direct_math(&mut b, &mut rng);
        {
            extern "C" { fn f_run(rec: *const f32, out: *mut f32); }
            let mut r2 = Rng(0x0f11_7e25_aaaa_5555);
            let recs = filt::gen(&mut r2);
            let n = filt::cmp_with(&mut b, &recs, |_, r| { let mut o = [0.0f32; 128]; unsafe { f_run(r.as_ptr(), o.as_mut_ptr()) }; o });
            println!("Filter (Host, contract=off): {} Eintraege, 13 Module", n);
        }
        {
            extern "C" { fn n_run(rec: *const f32, out: *mut f32); }
            let mut r4 = Rng(0x4a57_0000_beef_0001);
            let recs = nav::gen(&mut r4);
            let n = nav::cmp_with(&mut b, &recs, |_, r| { let mut o = [0.0f32; 256]; unsafe { n_run(r.as_ptr(), o.as_mut_ptr()) }; o });
            println!("NAV (Host, contract=off): {} Eintraege", n);
            nav::coverage(&recs);
        }
        {
            let mut r3 = Rng(0x7e57_0000_cafe_f00d);
            let (n, bad) = persist::run(&mut r3);
            println!("Persistent_Data (CRC16, flexible_log_file, EEPROM_file_system): {} Pruefungen, {} Abweichungen", n, bad);
            if bad != 0 { std::process::exit(1); }
        }
        println!("Direkttest Firmware-Mathe: {} Zufall + {} Grenz/Sweep-Eingaben (sin, cos, asin, atan2)", r, e);
    }
    println!("Eingabesaetze: {} Zufall + {} Grenz/gezielt (jede Funktion pro Satz einmal)", n_random, n_edge);
    println!("{:<26} {:>8} {:>8} {:>9}", "Funktion", "Faelle", "abweich.", "max ULP");
    let mut all_bad = 0u64;
    for (k, s) in &b.stats {
        println!("{:<26} {:>8} {:>8} {:>9}", k, s.n, s.bad, s.max_ulp);
        all_bad += s.bad;
        if let Some(f) = &s.first {
            println!("    erstes Beispiel: {}", &f[..f.len().min(400)]);
        }
    }
    println!("GESAMT abweichende Faelle: {}", all_bad);
    std::process::exit(if all_bad == 0 { 0 } else { 1 });
}
