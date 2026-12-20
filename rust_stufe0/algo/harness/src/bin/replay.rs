//! Flug-Wiedergabe: Rust-Navigator (und optional C++-Referenz) auf einer .f124-Messreihe (extract.py -> .f64).
//! Aufruf: replay <eingabe.f64> <ausgabe_rust.bin> [ausgabe_cpp.bin]  (je 40 f32 alle 10 Saetze)
use larus_algo::nav_ahrs::AhrsConfig;
use larus_algo::nav_navigator::*;
use larus_algo::Float3Vector;
use std::io::Write;

const K: usize = 56;
extern "C" {
    fn rp_init(r: *const f64);
    fn rp_step(r: *const f64, q: *mut f32) -> i32;
}

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let raw = std::fs::read(&a[1]).unwrap();
    let data: Vec<f64> = raw.chunks_exact(8).map(|c| f64::from_le_bytes(c.try_into().unwrap())).collect();
    let n = data.len() / K;
    let limit = std::env::var("REPLAY_LIMIT").ok().and_then(|v| v.parse::<usize>().ok()).unwrap_or(n).min(n);
    let mut fr = std::io::BufWriter::new(std::fs::File::create(&a[2]).unwrap());
    let mut fc = a.get(3).map(|p| std::io::BufWriter::new(std::fs::File::create(p).unwrap()));
    let cfg = NavigatorConfig {
        ahrs: AhrsConfig { ant_slave_down: 0.0, ant_slave_right: 0.0, ant_baselength: 1.44, gnss_configuration: 2.0 },
        vario_p_tc: 3.0, vario_tc: 2.0, wind_tc: 5.0, mean_wind_tc: 30.0, vario_int_tc: 30.0,
    };
    let mut nv = Navigator::new(cfg);
    let r0 = &data[0..K];
    nv.update_magnetic_induction_data(3.0, 64.0);
    nv.set_earth_rotation((r0[14] * 0.017453292519943295) as f32);
    nv.set_gnss_type(GnssType::F9pF9p);
    let v3 = |r: &[f64], o: usize| Float3Vector::new([r[o] as f32, r[o + 1] as f32, r[o + 2] as f32]);
    nv.set_from_acc_mag(&v3(r0, 0), &v3(r0, 6));
    nv.initialize_qff_density_metering(r0[16] as f32);
    if fc.is_some() { unsafe { rp_init(r0.as_ptr()); } }
    let mut prev_t = [-1i32; 4];
    let mut cnt: u64 = 0;
    let mut qc = [0.0f32; 40];
    let mut emitted = 0usize;
    for i in 0..limit {
        let r = &data[i * K..(i + 1) * K];
        nv.update_pressure(r[10] as f32);
        nv.update_pitot(r[9] as f32);
        let t = [r[21] as i32, r[22] as i32, r[23] as i32, r[25] as i32];
        if t != prev_t {
            prev_t = t;
            let mut g = GnssCoordinates::default();
            g.sat_fix_type = r[24] as u8;
            g.velocity = Float3Vector::new([r[17] as f32, r[18] as f32, r[19] as f32]);
            g.gnss_msl_altitude = r[16] as f32; g.speed_acc = r[20] as f32;
            g.hour = r[21] as u8; g.minute = r[22] as u8; g.second = r[23] as u8; g.nano = r[25] as i32;
            g.rel_pos_heading = r[26] as f32;
            nv.update_gnss_data(&g);
        }
        let xvalid = r[11] != 0.0 || r[12] != 0.0 || r[13] != 0.0;
        nv.update_at_100hz(&v3(r, 0), &v3(r, 6), &v3(r, 3), &v3(r, 11), xvalid);
        let emit = cnt % 10 == 9; cnt += 1;
        if emit {
            let landed = nv.update_at_10hz(true);
            let d = nv.report_data();
            let mut q = [0.0f32; 40];
            let mut k = 0;
            let mut put = |v: f32| { q[k] = v; k += 1; };
            put(d.tas); put(d.ias); put(d.ground_speed); put(d.ground_track);
            put(d.euler.roll); put(d.euler.pitch); put(d.euler.yaw);
            for c in 0..4 { put(d.q[c]); }
            put(d.vario); put(d.vario_average);
            for c in 0..3 { put(d.user_wind[c]); }
            for c in 0..3 { put(d.user_wind_average[c]); }
            put(d.effective_vertical_acceleration); put(d.flight_mode);
            put(d.turn_rate); put(d.slip_angle); put(d.pitch_angle); put(d.g_load);
            put(d.pressure_altitude); put(d.magnetic_disturbance); put(d.air_density);
            for c in 0..3 { put(d.nav_induction[c]); }
            put(if nv.get_system_error_condition(true) { 1.0 } else { 0.0 });
            put(if nv.get_system_error_condition(false) { 1.0 } else { 0.0 });
            put(if nv.is_airborne() { 1.0 } else { 0.0 });
            put(if nv.get_speed_accuracy_bad_status() { 1.0 } else { 0.0 });
            put(if nv.get_magnetic_disturbance_bad_status() { 1.0 } else { 0.0 });
            put(if landed { 1.0 } else { 0.0 });
            put(nv.get_pressure_altitude());
            for v in q.iter() { fr.write_all(&v.to_le_bytes()).unwrap(); }
            emitted += 1;
        }
        if let Some(f) = fc.as_mut() {
            let e = unsafe { rp_step(r.as_ptr(), qc.as_mut_ptr()) };
            if e == 1 { for v in qc.iter() { f.write_all(&v.to_le_bytes()).unwrap(); } }
        }
    }
    eprintln!("{} Saetze, {} Ausgaben", limit, emitted);
}
