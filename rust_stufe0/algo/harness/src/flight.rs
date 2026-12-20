//! Flugnachbildung (Modulebene): atmosphere + AHRS + variometer, ein Abtastwert je 10 ms.
//! Vergleicht die Rust-Ausgaben Schritt fuer Schritt mit (a) dem Geraete-Orakel (flight_out.bin aus QEMU) und
//! (b) bei Feature cmsis mit der Host-C++-Referenz (-ffp-contract=off). Siehe cpp/nav_ref.cpp: flight_init/flight_step.
use larus_algo::nav_ahrs::{Ahrs, AhrsConfig};
use larus_algo::nav_basic::{Atmosphere, Variometer};
use larus_algo::Float3Vector;

pub const NAMES: [&str; 24] = [
    "roll", "pitch", "yaw", "turn_rate", "g_load", "slip", "pitch_angle", "mag_disturb", "gyro_corr0", "gyro_corr1", "gyro_corr2",
    "gyro_int0", "gyro_int1", "gyro_int2", "acc_nav0", "acc_nav1", "acc_nav2", "circling", "vario_press", "vario_active",
    "speedcomp_IAS", "tas", "neg_alt", "density",
];

struct Fl { atm: Option<Atmosphere>, var: Option<Variometer>, ah: Ahrs, first: bool }
impl Fl {
    fn new() -> Self {
        let cfg = AhrsConfig { ant_slave_down: 0.0, ant_slave_right: 0.0, ant_baselength: 1.44, gnss_configuration: 0.0 };
        let mut ah = Ahrs::new(0.01, cfg);
        ah.update_magnetic_induction_data(2.0, 65.0);
        ah.set_earth_rotation(0.88);
        Fl { atm: None, var: None, ah, first: true }
    }
    fn step(&mut self, s: &[f32], o: &mut [f32; 24]) {
        if self.first {
            self.atm = Some(Atmosphere::new(s[0]));
            self.var = Some(Variometer::new(2.5, 3.0));
        }
        let atm = self.atm.as_mut().unwrap();
        let var = self.var.as_mut().unwrap();
        atm.set_pressure(s[0]);
        let neg_alt = atm.get_negative_pressure_altitude();
        let tas = if s[2] > 0.0 { atm.get_tas_from_dynamic_pressure(s[2]) } else { 0.0 };
        let acc = Float3Vector::new([s[3], s[4], s[5]]);
        let gyro = Float3Vector::new([s[6], s[7], s[8]]);
        let mag = Float3Vector::new([s[9], s[10], s[11]]);
        let zero = Float3Vector::default();
        if self.first { self.ah.attitude_setup(&acc, &mag); self.first = false; }
        self.ah.update(&gyro, &acc, &mag, &mag, false, &zero, 0.0, false, tas);
        let m = &self.ah.body2nav.e;
        let hv = Float3Vector::new([m[0][0], m[1][0], m[2][0]]);
        var.update_at_100hz(&zero, &self.ah.acceleration_nav_frame_ins, &hv, 0.0, neg_alt, tas, &zero, false);
        let eu = self.ah.get_euler();
        let mut k = 0;
        let mut put = |v: f32| { o[k] = v; k += 1; };
        put(eu.roll); put(eu.pitch); put(eu.yaw);
        put(self.ah.get_turn_rate()); put(self.ah.get_g_load()); put(self.ah.get_slip_angle()); put(self.ah.get_pitch_angle()); put(self.ah.get_magnetic_disturbance());
        for j in 0..3 { put(self.ah.gyro_correction[j]); }
        for j in 0..3 { put(self.ah.gyro_integrator[j]); }
        for j in 0..3 { put(self.ah.acceleration_nav_frame_ins[j]); }
        put(self.ah.circling_state as i32 as f32);
        put(var.get_vario_pressure()); put(var.get_active_vario()); put(var.get_speed_compensation_ias());
        put(tas); put(neg_alt); put(atm.get_density());
    }
}

fn rdf(path: &str) -> Vec<f32> {
    let b = std::fs::read(path).unwrap_or_else(|e| panic!("{path}: {e}"));
    b.chunks_exact(4).map(|c| f32::from_le_bytes([c[0], c[1], c[2], c[3]])).collect()
}

fn ulp(a: f32, b: f32) -> u64 {
    if a.to_bits() == b.to_bits() || (a.is_nan() && b.is_nan()) { return 0; }
    let f = |x: f32| { let i = x.to_bits() as i32; if i < 0 { i32::MIN.wrapping_sub(i) as i64 } else { i as i64 } };
    (f(a) - f(b)).unsigned_abs()
}

fn report(title: &str, n: usize, rust: &[f32], other: &[f32]) {
    println!("== {title}: {n} Schritte (je 10 ms), 24 Groessen");
    println!("{:<14} {:>8} {:>10} {:>12} {:>12} {:>12}", "Groesse", "abweich.", "1. Schritt", "max abs", "max ULP", "max rel");
    let mut total = 0;
    for c in 0..24 {
        let (mut cnt, mut first, mut maxabs, mut maxulp, mut maxrel) = (0usize, usize::MAX, 0.0f64, 0u64, 0.0f64);
        for i in 0..n {
            let (a, b) = (rust[24 * i + c], other[24 * i + c]);
            let u = ulp(a, b);
            if u != 0 {
                cnt += 1; if first == usize::MAX { first = i; }
                let d = ((a as f64) - (b as f64)).abs();
                maxabs = maxabs.max(d); maxulp = maxulp.max(u);
                if b != 0.0 { maxrel = maxrel.max(d / (b as f64).abs()); }
            }
        }
        total += cnt;
        println!("{:<14} {:>8} {:>10} {:>12.3e} {:>12} {:>12.3e}", NAMES[c], cnt, if cnt == 0 { "-".to_string() } else { first.to_string() }, maxabs, maxulp, maxrel);
    }
    println!("   Summe abweichender Werte: {total} von {}", n * 24);
}

#[cfg(feature = "cmsis")]
extern "C" { fn flight_init(); fn flight_step(s: *const f32, o: *mut f32); }

pub fn cmp(dir: &str) {
    let inp = rdf(&format!("{dir}/flight_in.bin"));
    let n = inp.len() / 12;
    let mut rust = vec![0.0f32; 24 * n];
    let mut fl = Fl::new();
    for i in 0..n {
        let mut o = [0.0f32; 24];
        fl.step(&inp[12 * i..12 * i + 12], &mut o);
        rust[24 * i..24 * i + 24].copy_from_slice(&o);
    }
    let fma = cfg!(feature = "fma");
    println!("Rust-Lauf: {} (FMA-Kontraktion {})", if fma { "Feature fma" } else { "ohne fma" }, if fma { "an" } else { "aus" });
    let dev = rdf(&format!("{dir}/flight_out.bin"));
    if dev.len() == 24 * n { report("Rust gegen Geraete-Orakel (QEMU, Cortex-M4F)", n, &rust, &dev); } else { println!("flight_out.bin fehlt/unvollstaendig ({} Werte)", dev.len()); }
    #[cfg(feature = "cmsis")]
    {
        let mut host = vec![0.0f32; 24 * n];
        unsafe {
            flight_init();
            for i in 0..n { flight_step(inp[12 * i..].as_ptr(), host[24 * i..].as_mut_ptr()); }
        }
        report("Rust gegen Host-C++ (-ffp-contract=off)", n, &rust, &host);
        if dev.len() == 24 * n { report("Geraet gegen Host-C++ (Wirkung der FMA-Kontraktion allein)", n, &dev, &host); }
    }
}
