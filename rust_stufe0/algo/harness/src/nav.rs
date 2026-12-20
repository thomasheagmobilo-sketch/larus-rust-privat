//! NAV-Pruefstand: Eintraege zu 256 Floats [id,p0,p1,p2,252 Werte] -> 256 Floats (siehe cpp/nav_ref.cpp).
use super::{Bench, Rng};
use larus_algo::nav_basic::*;
use larus_algo::nav_ahrs::{Ahrs, AhrsConfig, FlightState};
use larus_algo::Float3Vector;
use std::io::Write;

pub const NAMES: [&str; 13] = ["atmosphere", "air_density", "kalman", "variometer", "ahrs", "calibrator_calc", "earth_induction", "sensor_orientation", "wind_observer", "soaring_averager", "airborne_detector", "gyro_gain_adjust", "navigator"];
const NR: usize = 256;
static DBGN: std::sync::atomic::AtomicUsize = std::sync::atomic::AtomicUsize::new(0);

pub fn nz(i: u32, ch: u32) -> f32 {
    let mut h = i.wrapping_mul(2654435761).wrapping_add(ch.wrapping_mul(40503)).wrapping_add(12345);
    h ^= h >> 15; h = h.wrapping_mul(2246822519); h ^= h >> 13; h = h.wrapping_mul(3266489917); h ^= h >> 16;
    (((h >> 8) & 0xFFFF) as i32 - 32768) as f32 / 32768.0
}

pub fn run(rec: &[f32; NR]) -> [f32; NR] {
    let id = rec[0] as i32;
    let (p0, p1, p2) = (rec[1], rec[2], rec[3]);
    let x = &rec[4..];
    let mut out = [0.0f32; NR];
    match id {
        0 => {
            let mut a = Atmosphere::new(p0);
            let mut k = 0;
            let mut put = |v: f32| { out[k] = v; k += 1; };
            put(a.get_std_density(x[0]));
            put(a.get_pressure_density(x[1]));
            put(a.get_tas_from_ias_by_pressure(x[2]));
            put(a.get_density());
            put(a.get_negative_pressure_altitude());
            put(a.get_tas_from_dynamic_pressure(x[3]));
            put(a.get_ias_from_dynamic_pressure(x[3]));
            put(a.get_qff());
            put(a.get_pressure());
            put(Atmosphere::calculate_saturation_vapor_pressure(x[4]));
            put(Atmosphere::calculate_gas_constant_hum_air(x[5], x[6], x[4]));
            put(Atmosphere::calculate_air_density(x[5], x[6], x[4]));
            a.update_density(x[0], x[7] > 0.5);
            put(a.get_density());
            a.density_correction_factor = x[8];
            a.update_density(x[0], true);
            put(a.get_density());
            a.density_offset = x[9];
            a.density_slope = x[10];
            a.update_density(x[0], true);
            put(a.get_density());
            a.update_density(x[0], false);
            put(a.get_density());
            a.set_pressure(x[11]);
            put(a.get_pressure());
            put(a.get_density());
            put(a.get_negative_pressure_altitude());
            put(a.get_tas_from_ias_by_pressure(x[2]));
        }
        1 => {
            let (h0, amp) = (x[0], x[1]);
            let mut period = x[2] as u32;
            let mut n = x[3] as u32;
            let (k, na, np) = (x[4], x[5], x[6]);
            if period < 2 { period = 2; }
            if n > 24000 { n = 24000; }
            let refresh = x[8] as u32;
            let ground = x[9] as u32;
            let mut a = Atmosphere::new(p0);
            let mut o = AirDensityObserver::new();
            let direct = p2 > 0.5;
            if x[7] > 0.5 { if direct { o.initialize(h0); } else { a.initialize(h0); } }
            let (mut ne, mut base, mut valid_count) = (0u32, 0usize, 0u32);
            for i in 0..n {
                let ph = i % period;
                let half = period / 2;
                let mut fr = if ph < half { ph } else { period - ph };
                if i < ground { fr = 0; }
                let mut f = amp * fr as f32;
                f = f / half as f32;
                let mut alt = h0 + f;
                alt = alt + na * nz(i, 1);
                let dens = k * 1.2255f32;
                let dp = (dens * 9.81f32) * (alt + -h0);
                let mut pr = p0 + -dp;
                pr = pr + np * nz(i, 2);
                if refresh != 0 && i < ground && i % refresh == refresh - 1 {
                    if direct { o.refresh_on_ground(alt); } else { a.refresh_density_metering_on_ground(alt); }
                }
                if direct {
                    let r = o.feed_metering(pr, alt);
                    if r.valid {
                        valid_count += 1;
                        if ne < 24 { out[base] = i as f32; out[base + 1] = r.density_correction; out[base + 2] = r.qff; out[base + 3] = 1.0; base += 4; ne += 1; }
                    }
                } else {
                    let ev = a.air_density_metering(pr, alt);
                    if ev != 0 && ne < 24 {
                        out[base] = i as f32; out[base + 1] = ev as f32; out[base + 2] = a.density_correction_factor; out[base + 3] = a.density_offset;
                        base += 4; ne += 1; valid_count += 1;
                    }
                    if i % 25 == 0 { a.update_density(alt, (i % 7) != 0); }
                }
            }
            out[100] = valid_count as f32;
            out[101] = ne as f32;
            if !direct { out[102] = a.get_density(); out[103] = a.density_correction_factor; out[104] = a.get_negative_pressure_altitude(); }
            else { let s = o.debug_state(); out[102] = s[0]; out[103] = s[1]; out[104] = s[2]; out[105] = s[3]; out[106] = s[4]; }
        }
        2 => {
            let model = p0 as i32;
            let d = &x[4..];
            let nin = if model == 1 { 3 } else { 2 };
            let nstate = match model { 0 | 1 => 4, 2 => 2, _ => 3 };
            let mut k0 = KalmanVario::new(x[0], x[1], x[2], x[3]);
            let mut k1 = KalmanVarioPva::new(x[0], x[1], x[2], x[3]);
            let mut k2 = KalmanVAObserver::new(x[0], x[1]);
            let mut k3 = KalmanVAAoffObserver::new(x[0], x[1]);
            let rs = p1 as u32 % 50;
            let flags = p2 as u32;
            for i in 0..2050u32 {
                let inn = &d[nin * (i as usize % 50)..];
                if i == 25 && flags & 1 != 0 { match model { 0 => k0.reset(inn[0], inn[1]), 1 => k1.reset(inn[0], inn[1]), 3 => k3.reset(inn[0]), _ => {} } }
                if i == rs && flags & 2 != 0 { match model { 0 => k0.reset(inn[0], inn[1]), 1 => k1.reset(inn[0], inn[1]), 3 => k3.reset(inn[0]), _ => {} } }
                let r = match model {
                    0 => k0.update(inn[0], inn[1]),
                    1 => k1.update(inn[0], inn[1], inn[2]),
                    2 => k2.update(inn[0], inn[1]),
                    _ => { k3.update(inn[0], inn[1]); k3.x[1] }
                };
                if i < 50 { out[i as usize] = r; }
                if i == 49 || i == 2049 {
                    let s = 50 + if i == 2049 { 8 } else { 0 };
                    for j in 0..nstate {
                        out[s + j] = match model { 0 => k0.x[j], 1 => k1.x[j], 2 => k2.x[j], _ => k3.x[j] };
                    }
                }
            }
            if model == 0 { out[70] = k0.get_x(2); out[71] = k0.get_x(4); }
            if model == 1 { out[70] = k1.get_x(2); out[71] = k1.get_x(4); }
        }
        4 => {
            let ts = p0;
            let mode = p1 as i32;
            let cfg = AhrsConfig { ant_slave_down: x[0], ant_slave_right: x[1], ant_baselength: x[2], gnss_configuration: x[3] };
            let mut ah = Ahrs::new(ts, cfg);
            ah.update_magnetic_induction_data(x[4], x[5]);
            ah.set_earth_rotation(x[6]);
            let v3 = |o: usize| Float3Vector::new([x[o], x[o + 1], x[o + 2]]);
            let (gyro0, acc0, mag0, ga0) = (v3(24), v3(28), v3(32), v3(36));
            let mut calp = [0.0f32; 12];
            calp.copy_from_slice(&x[12..24]);
            if x[11] >= 0.5 { ah.compass_calibrator.set_current_parameters(&calp, false); }
            if x[11] >= 1.5 { ah.external_compass_calibrator.set_current_parameters(&calp, false); }
            let (gyn, accn, magn, gan, gh0, gh_rate) = (x[27], x[31], x[35], x[39], x[40], x[41]);
            let (hv0, hv1, ext_period, ext_on, ext_scale) = (x[42] as u32, x[43] as u32, x[44] as u32, x[45] as u32, x[46]);
            let (c0, c1, turn, rev) = (x[47] as u32, x[48] as u32, x[49], x[50] as u32);
            let (tas0, tasa, tas0s, tas1s) = (x[51], x[52], x[53] as u32, x[54] as u32);
            let (gav_end, rav_end) = (x[55] as u32, x[56] as u32);
            let mut n = x[57] as u32;
            if n > 2600 { n = 2600; }
            if n < 8 { n = 8; }
            let (e0, e1) = (x[59] as u32, x[60] as u32);
            if x[7] > 0.5 && x[7] < 1.5 { ah.attitude_setup(&acc0, &mag0); } else if x[7] > 1.5 { ah.set_from_euler(x[8], x[9], x[10]); }
            let mut snap_at = [0, 1, 2, n / 3, 2 * n / 3, n - 1];
            if x[58] > 0.5 { let (b, d) = (x[58] as u32, if x[61] as u32 == 0 { 1 } else { x[61] as u32 }); for j in 0..6 { snap_at[j] = b + j as u32 * d; } }
            let mut snap = 0usize;
            for i in 0..n {
                let mut gyro = Float3Vector::default();
                let mut acc = Float3Vector::default();
                let mut mag = Float3Vector::default();
                let mut xmag = Float3Vector::default();
                let mut ga = Float3Vector::default();
                for j in 0..3usize {
                    let ju = j as u32;
                    gyro[j] = gyro0[j] + gyn * nz(i, ju);
                    acc[j] = acc0[j] + accn * nz(i, 3 + ju);
                    mag[j] = mag0[j] + magn * nz(i, 6 + ju);
                    xmag[j] = mag0[j] * ext_scale + magn * nz(i, 9 + ju);
                    ga[j] = ga0[j] + gan * nz(i, 12 + ju);
                }
                if i >= c0 && i < c1 { gyro[2] = gyro[2] + if i < rev { turn } else { -turn }; }
                let gh = gh0 + gh_rate * i as f32;
                let hvalid = i >= hv0 && i < hv1;
                let xvalid = ext_period != 0 && (i % ext_period) < ext_on;
                let tas = if i >= tas0s && i < tas1s { tas0 + tasa * nz(i, 15) } else { 0.0 };
                if i == gav_end { ah.set_gnss_acceleration_valid(false); }
                if i == rav_end { ah.set_reference_acceleration_valid(false); }
                if mode == 1 && i >= e0 && i < e1 { ah.update_experimental(&gyro, &acc, &ga); }
                else { ah.update(&gyro, &acc, &mag, &xmag, xvalid, &ga, gh, hvalid, tas); }
                if snap < 6 && i == snap_at[snap] {
                    let q = &mut out[40 * snap..40 * snap + 40];
                    let mut k = 0;
                    let mut put = |v: f32| { q[k] = v; k += 1; };
                    let eu = ah.get_euler();
                    put(eu.roll); put(eu.pitch); put(eu.yaw);
                    for j in 0..4 { put(ah.attitude.e[j]); }
                    for j in 0..3 { put(ah.acceleration_nav_frame_ins[j]); }
                    for j in 0..3 { put(ah.induction_nav_frame[j]); }
                    for j in 0..3 { put(ah.nav_correction[j]); }
                    for j in 0..3 { put(ah.gyro_correction[j]); }
                    for j in 0..3 { put(ah.gyro_integrator[j]); }
                    put(ah.cross_acc_correction); put(ah.get_turn_rate()); put(ah.get_g_load()); put(ah.get_slip_angle());
                    put(ah.get_pitch_angle()); put(ah.circling_state as i32 as f32); put(ah.get_magnetic_disturbance());
                    put(ah.heading_difference_ahrs_dgnss); put(ah.gyro_correction_power);
                    for j in 0..3 { put(ah.body_induction[j]); }
                    for j in 0..3 { put(ah.body_induction_error[j]); }
                    snap += 1;
                }
            }
            out[240] = ah.trigger_calls[0] as f32;
            out[241] = ah.trigger_calls[1] as f32;
            out[242] = ah.compass_calibrator.populated_sectors as f32;
            out[243] = ah.external_compass_calibrator.populated_sectors as f32;
            out[244] = ah.circling_counter() as f32;
            out[245] = ah.compass_calibrator.mag_disturbance_sum;
            out[246] = ah.compass_calibrator.last_sector_collected as f32;
            let _ = FlightState::Circling;
        }
        3 => {
            let mut v = Variometer::new(p0, p1);
            let gv0 = [x[0], x[1], x[2]];
            let ac0 = [x[4], x[5], x[6]];
            let hd = Float3Vector::new([x[8], x[9], x[10]]);
            let w0 = [x[19], x[20], x[21]];
            let (gva, acca, alt0, climb, altn, pdiff, tas0, tasa) = (x[3], x[7], x[11], x[12], x[13], x[14], x[15], x[16]);
            let jump_step = x[17] as u32;
            let jump = x[18];
            let winda = x[22];
            let (drop0, drop1, spike) = (x[23] as u32, x[24] as u32, x[25] as u32);
            let spike_val = x[26];
            let mut n = x[27] as u32;
            if n > 3000 { n = 3000; }
            if n < 30 { n = 30; }
            let reset_step = x[28] as u32;
            let interval = n / 30;
            let mut snap = 0usize;
            for i in 0..n {
                let mut gv = Float3Vector::default();
                let mut ac = Float3Vector::default();
                let mut w = Float3Vector::default();
                for j in 0..3usize {
                    gv[j] = gv0[j] + gva * nz(i, j as u32);
                    ac[j] = ac0[j] + acca * nz(i, 3 + j as u32);
                    w[j] = w0[j] + winda * nz(i, 8 + j as u32);
                }
                let t = i as f32 * 0.01f32;
                let c = climb * t;
                let gna = -(alt0 + c) + altn * nz(i, 6);
                let pna = gna + pdiff;
                let mut tas = tas0 + tasa * nz(i, 7);
                if i == jump_step { tas = tas + jump; }
                if i == spike { gv[0] = spike_val; }
                let fix = !(i >= drop0 && i < drop1);
                if i == reset_step { v.reset(pna, gna); }
                v.update_at_100hz(&gv, &ac, &hd, gna, pna, tas, &w, fix);
                if (i % interval) == interval - 1 && snap < 30 {
                    let q = 8 * snap;
                    out[q] = v.get_vario_pressure(); out[q + 1] = v.get_vario_gnss(); out[q + 2] = v.get_active_vario(); out[q + 3] = v.get_speed_compensation_gnss();
                    out[q + 4] = v.get_speed_compensation_ias(); out[q + 5] = v.get_speed_compensation(1); out[q + 6] = v.get_speed_compensation(3); out[q + 7] = v.get_filtered_gnss_altitude();
                    snap += 1;
                }
            }
            out[240] = v.get_vario_uncompensated_gnss();
            out[241] = v.get_effective_vertical_acceleration();
            out[242] = if v.gnss_altitude_is_current() { 1.0 } else { 0.0 };
            out[243] = v.get_speed_compensation(0);
            out[244] = v.get_speed_compensation(2);
        }
        _ => return super::nav2::run(rec),
    }
    out
}

fn sample(rng: &mut Rng, kind: u64) -> f32 {
    match kind {
        0 => rng.f(),
        1 => rng.range(-10.0, 10.0),
        2 => rng.range(0.0, 1.0),
        _ => {
            const SP: [f32; 12] = [0.0, -0.0, 1.0, -1.0, 1e-40, 1e30, -1e30, 3.4e38, f32::INFINITY, f32::NEG_INFINITY, f32::NAN, 0.5];
            SP[(rng.next() % 12) as usize]
        }
    }
}

pub fn gen(rng: &mut Rng) -> Vec<[f32; NR]> {
    let mut v = vec![];
    // 0: atmosphere-Funktionen
    for n in 0..4000u32 {
        let mut r = [0.0f32; NR];
        r[0] = 0.0;
        let kind = match n % 10 { 0 => 3, 1..=2 => 0, _ => 1 };
        r[1] = match n % 4 { 0 => rng.range(30000.0, 110000.0), 1 => rng.range(0.0, 2000.0), 2 => sample(rng, 3), _ => rng.range(80000.0, 105000.0) };
        for i in 4..260usize.min(NR) { let kk = if kind == 3 && rng.next() % 4 != 0 { 1 } else { kind }; r[i] = sample(rng, kk); }
        r[4] = match n % 5 { 0 => rng.range(-500.0, 12000.0), 1 => rng.range(-5000.0, 20000.0), _ => rng.range(0.0, 4000.0) }; // alt
        r[5] = match n % 3 { 0 => rng.range(-1000.0, 110000.0), _ => rng.range(30000.0, 105000.0) }; // Druck fuer pressure_density
        r[6] = rng.range(-5.0, 120.0); // ias
        r[7] = match n % 6 { 0 => rng.range(-300.0, 4000.0), _ => rng.range(0.0, 1500.0) }; // dyn p
        r[8] = match n % 7 { 0 => rng.range(190.0, 360.0), 1 => rng.range(-50.0, 60.0), 2 => 273.16 + 1e-3 * (n as f32 % 5.0 - 2.0), 3 => [223.15f32, 273.16, 333.15, 333.1501, 223.1499][(n % 5) as usize], _ => rng.range(200.0, 340.0) };
        r[9] = rng.range(0.0, 1.0);
        r[10] = rng.range(50000.0, 110000.0);
        r[11] = rng.range(0.0, 1.0);
        r[12] = rng.range(0.7, 1.3);
        r[13] = rng.range(0.9, 1.3);
        r[14] = rng.range(-1e-4, 1e-4);
        r[15] = match n % 9 { 0 => rng.range(-2000.0, 110000.0), 1 => 1000.0, 2 => 1000.0001, 3 => 999.99994, _ => rng.range(30000.0, 110000.0) };
        if n % 13 == 0 { r[13] = 0.0; r[14] = 0.0; }
        if n % 10 == 0 { let k = 4 + (rng.next() % 12) as usize; let sv = sample(rng, 3); r[k] = sv; }
        v.push(r);
    }
    // 1: Messfolgen: Bodendruck, Hoehenprofil, Dichtefaktor, Rauschen
    for n in 0..1500u32 {
        let mut r = [0.0f32; NR];
        r[0] = 1.0;
        r[1] = rng.range(95000.0, 103000.0);
        r[3] = if n % 3 == 0 { 1.0 } else { 0.0 }; // direkt am Beobachter
        let h0 = match n % 4 { 0 => 0.0, 1 => rng.range(-300.0, 0.0), 2 => rng.range(0.0, 1500.0), _ => rng.range(100.0, 800.0) };
        r[4] = h0;
        r[5] = match n % 5 { 0 => rng.range(30.0, 150.0), 1 => rng.range(200.0, 400.0), 2 => rng.range(300.0, 900.0), 3 => rng.range(1000.0, 2500.0), _ => rng.range(0.0, 700.0) };
        r[6] = rng.range(400.0, 3000.0).floor();
        r[7] = rng.range(3000.0, 24000.0).floor();
        r[8] = match n % 6 { 0 => 1.0, 1 => 0.78, 2 => 1.22, 3 => 0.95, _ => rng.range(0.85, 1.15) };
        r[9] = match n % 3 { 0 => 0.0, 1 => rng.range(0.0, 1.0), _ => rng.range(0.0, 5.0) };
        r[10] = match n % 3 { 0 => 0.0, 1 => rng.range(0.0, 30.0), _ => rng.range(0.0, 150.0) };
        r[11] = (n % 2) as f32;
        r[12] = if n % 5 < 3 { rng.range(50.0, 400.0).floor() } else { 0.0 };
        r[13] = if r[12] > 0.0 { rng.range(0.0, 3000.0).floor() } else { 0.0 };
        v.push(r);
    }
    // 2: Kalman
    for n in 0..4000u32 {
        let mut r = [0.0f32; NR];
        r[0] = 2.0;
        r[1] = (n % 4) as f32;
        r[2] = rng.range(0.0, 50.0).floor();
        r[3] = (rng.next() % 4) as f32;
        let kind = match n % 10 { 0 => 3, 1..=3 => 0, _ => 1 };
        for i in 4..NR {
            let kk = if kind == 3 && rng.next() % 12 != 0 { 1 } else { kind }; r[i] = if i < 8 { rng.range(-20.0, 20.0) } else { sample(rng, kk) };
        }
        v.push(r);
    }
    // 3: Variometer
    for n in 0..1500u32 {
        let mut r = [0.0f32; NR];
        r[0] = 3.0;
        r[1] = match n % 5 { 0 => 3.0, 1 => 2.0, 2 => rng.range(0.0, 0.05), 3 => rng.range(0.1, 90.0), _ => f32::NAN };
        r[2] = match n % 4 { 0 => 2.0, 1 => 30.0, 2 => rng.range(0.0, 2000.0), _ => rng.range(0.1, 10.0) };
        let b = 4;
        let gv = [rng.range(-40.0, 40.0), rng.range(-40.0, 40.0), rng.range(-6.0, 6.0)];
        r[b] = gv[0]; r[b + 1] = gv[1]; r[b + 2] = gv[2];
        r[b + 3] = rng.range(0.0, 1.0);
        r[b + 4] = rng.range(-3.0, 3.0); r[b + 5] = rng.range(-3.0, 3.0); r[b + 6] = rng.range(-14.0, -6.0);
        r[b + 7] = rng.range(0.0, 0.8);
        // Kurs
        let hx = rng.range(-1.0, 1.0); let hy = rng.range(-1.0, 1.0);
        r[b + 8] = hx; r[b + 9] = hy; r[b + 10] = rng.range(-0.2, 0.2);
        r[b + 11] = rng.range(-300.0, 3000.0);
        r[b + 12] = rng.range(-6.0, 6.0);
        r[b + 13] = rng.range(0.0, 3.0);
        r[b + 14] = rng.range(-3.0, 3.0);
        r[b + 15] = rng.range(10.0, 60.0);
        r[b + 16] = rng.range(0.0, 3.0);
        r[b + 17] = if n % 3 == 0 { rng.range(0.0, 2500.0).floor() } else { 99999.0 };
        r[b + 18] = rng.range(-30.0, 30.0);
        r[b + 19] = rng.range(-15.0, 15.0); r[b + 20] = rng.range(-15.0, 15.0); r[b + 21] = rng.range(-1.0, 1.0);
        r[b + 22] = rng.range(0.0, 2.0);
        // Ausfall des GNSS: bei einem Teil der Faelle
        let (d0, d1) = if n % 4 == 0 { let a = rng.range(150.0, 2000.0).floor(); (a, a + rng.range(1.0, 600.0).floor()) } else { (99999.0, 99999.0) };
        r[b + 23] = d0; r[b + 24] = d1;
        r[b + 25] = if n % 5 == 0 { rng.range(0.0, 2500.0).floor() } else { 99999.0 };
        let kd = if n % 2 == 0 { 3 } else { 1 }; r[b + 26] = sample(rng, kd);
        r[b + 27] = match n % 4 { 0 => 3000.0, 1 => rng.range(400.0, 1400.0).floor(), 2 => 1300.0, _ => rng.range(30.0, 3000.0).floor() };
        r[b + 28] = if n % 3 == 0 { rng.range(0.0, 2000.0).floor() } else { 99999.0 };
        v.push(r);
    }
    // 4: AHRS (Parameter x[i] = r[4+i], siehe cpp/nav_ref.cpp case 4)
    for n in 0..500u32 {
        let mut r = [0.0f32; NR];
        r[0] = 4.0;
        r[1] = 0.01;
        r[2] = if n % 7 == 0 { 1.0 } else { 0.0 };
        let mut x = [0.0f32; 62];
        if let Ok(v) = std::env::var("NAVBISECT") { let p: Vec<f32> = v.split(',').map(|t| t.parse().unwrap()).collect(); x[58] = p[0]; x[61] = p[1]; }
        x[0] = match n % 5 { 0 => 0.0, 1 => rng.range(-0.5, 0.5), 2 => 150.0, _ => rng.range(-2.0, 2.0) };
        x[1] = rng.range(-0.5, 0.5);
        x[2] = match n % 4 { 0 => 1.44, 1 => 0.3, 2 => f32::NAN, _ => rng.range(0.5, 2.0) };
        x[3] = (n % 4) as f32;
        x[4] = rng.range(-15.0, 15.0);
        x[5] = rng.range(40.0, 75.0);
        x[6] = rng.range(-1.2, 1.2);
        x[7] = match n % 3 { 0 => 0.0, 1 => 1.0, _ => 2.0 };
        x[8] = rng.range(-0.5, 0.5); x[9] = rng.range(-0.4, 0.4); x[10] = rng.range(-3.1, 3.1);
        x[11] = match n % 4 { 0 => 0.0, 1 => 1.0, 2 => 2.0, _ => 1.0 };
        for a in 0..3usize { for k in 0..4usize { x[12 + a * 4 + k] = if k == 0 { rng.range(-0.1, 0.1) } else if k == a + 1 { rng.range(0.9, 1.1) } else { rng.range(-0.05, 0.05) }; } }
        x[24] = rng.range(-0.02, 0.02); x[25] = rng.range(-0.02, 0.02); x[26] = rng.range(-0.02, 0.02); x[27] = rng.range(0.0, 0.01);
        x[28] = rng.range(-1.0, 1.0); x[29] = rng.range(-1.0, 1.0); x[30] = rng.range(-10.5, -9.0); x[31] = rng.range(0.0, 0.4);
        x[32] = rng.range(0.2, 0.5); x[33] = rng.range(-0.1, 0.1); x[34] = rng.range(0.3, 0.6); x[35] = rng.range(0.0, 0.02);
        x[36] = rng.range(-1.0, 1.0); x[37] = rng.range(-1.0, 1.0); x[38] = rng.range(-0.3, 0.3); x[39] = rng.range(0.0, 0.3);
        x[40] = rng.range(-3.0, 3.0);
        x[41] = if n % 2 == 0 { 0.0 } else { rng.range(-0.002, 0.002) };
        x[42] = (rng.next() % 300) as f32;
        x[43] = if n % 3 == 0 { 99999.0 } else { x[42] + (rng.next() % 2000) as f32 };
        x[44] = (rng.next() % 4 + 1) as f32 * 50.0;
        x[45] = (rng.next() % 50) as f32 + 25.0;
        x[46] = rng.range(0.5, 40.0);
        let c0 = (rng.next() % 600) as f32;
        x[47] = c0;
        x[48] = if n % 5 == 0 { 99999.0 } else { c0 + (rng.next() % 2000 + 1100) as f32 };
        x[49] = match n % 3 { 0 => 1.0, 1 => 0.6, _ => 0.12 };
        x[50] = c0 + (rng.next() % 1400) as f32 + 800.0;
        x[51] = rng.range(20.0, 40.0); x[52] = rng.range(0.0, 3.0);
        x[53] = (rng.next() % 600) as f32;
        x[54] = if n % 4 == 0 { x[53] + (rng.next() % 1500 + 300) as f32 } else { 0.0 };
        x[55] = if n % 6 == 0 { (rng.next() % 1000) as f32 } else { 99999.0 };
        x[56] = if n % 9 == 0 { (rng.next() % 1000) as f32 } else { 99999.0 };
        x[57] = rng.range(1500.0, 2600.0).floor();
        x[59] = (rng.next() % 800) as f32; x[60] = x[59] + 200.0;
        if n % 5 == 0 {
            // volle Lernfolge: schnelle Kreise rechts, dann links, dann Ausstieg -> Kalibrierberechnung wird ausgeloest
            x[47] = 0.0; x[48] = 2300.0; x[49] = 2.5; x[50] = 1700.0; x[57] = 2600.0; x[42] = 0.0; x[43] = 0.0;
            x[55] = 99999.0; x[56] = 99999.0; x[11] = if n % 10 == 0 { 2.0 } else { 1.0 }; x[7] = 2.0; x[53] = 0.0; x[54] = 0.0; x[4] = rng.range(-5.0, 5.0); x[5] = rng.range(55.0, 70.0);
        }
        for (i, v) in x.iter().enumerate() { r[4 + i] = *v; }
        v.push(r);
    }
    super::nav2::gen(rng, &mut v);
    v
}

pub fn write_inputs(dir: &str, v: &[[f32; NR]]) {
    let mut buf = vec![];
    for r in v { for x in r { buf.extend(x.to_le_bytes()); } }
    std::fs::File::create(format!("{dir}/nav_in.bin")).unwrap().write_all(&buf).unwrap();
}

fn rd(path: &str) -> Vec<f32> {
    let b = std::fs::read(path).unwrap();
    b.chunks_exact(4).map(|c| f32::from_le_bytes([c[0], c[1], c[2], c[3]])).collect()
}

pub fn cmp_with(b: &mut Bench, recs: &[[f32; NR]], reference: impl Fn(usize, &[f32; NR]) -> [f32; NR]) -> usize {
    for (i, r) in recs.iter().enumerate() {
        let rust = run(r);
        let cpp = reference(i, r);
        let name: &'static str = Box::leak(format!("nav.{}", NAMES[r[0] as usize]).into_boxed_str());
        if std::env::var("NAVDBG").is_ok() {
            let diffs: Vec<usize> = (0..NR).filter(|&k| rust[k].to_bits() != cpp[k].to_bits() && !(rust[k].is_nan() && cpp[k].is_nan())).collect();
            if !diffs.is_empty() && std::env::var("NAVDBGID").map(|v| name.contains(v.as_str())).unwrap_or(true) && DBGN.fetch_add(1, std::sync::atomic::Ordering::Relaxed) < 400 {
                println!("DBG {} rec#{} diffidx {:?}", name, i, &diffs[..diffs.len().min(12)]);
                for &k in diffs.iter().take(12) { println!("   [{}] rust={:?} ({:#010x}) cpp={:?} ({:#010x})", k, rust[k], rust[k].to_bits(), cpp[k], cpp[k].to_bits()); }
                println!("   in={:?}", &r[..24]);
                if std::env::var("NAVFULL").is_ok() { println!("   RUST={:?}\n   CPP ={:?}", &rust[..48], &cpp[..48]); }
            }
        }
        b.cmp(name, &format!("rec={:?}", &r[..40]), &rust, &cpp);
    }
    recs.len()
}

pub fn cmp_device(dir: &str, b: &mut Bench) -> usize {
    let inp = rd(&format!("{dir}/nav_in.bin"));
    let out = rd(&format!("{dir}/{}", std::env::var("NAVOUT").unwrap_or_else(|_| "nav_out.bin".into())));
    let n = inp.len() / NR;
    assert_eq!(out.len(), n * NR, "nav_out.bin unvollstaendig");
    let recs: Vec<[f32; NR]> = (0..n).map(|i| { let mut r = [0.0; NR]; r.copy_from_slice(&inp[NR * i..NR * i + NR]); r }).collect();
    // update_experimental() ist im Firmware-Zweig auskommentiert (AHRS.cpp: //update_experimental) und enthaelt eine
    // double-Rechnung (cross*0.005); sie wird nur gegen die Host-Referenz geprueft, nicht gegen das Geraet.
    let o3_skip = !cfg!(feature = "o0");
    let skipped = recs.iter().filter(|r| r[0] as i32 == 4 && r[2] > 0.5).count();
    println!("Geraete-Orakel: {skipped} AHRS-Faelle mit update_experimental (nicht in der Firmware aktiv) uebersprungen");
    cmp_with(b, &recs, |i, r| { let mut o = [0.0; NR]; o.copy_from_slice(&out[NR * i..NR * i + NR]); if (r[0] as i32 == 4 && r[2] > 0.5) || (o3_skip && r[0] as i32 >= 8) { return run(r); } o })
}

/// Abdeckung: wie viele Faelle erreichen die interessanten Zweige (damit "0 Abweichungen" etwas bedeutet)
pub fn coverage(recs: &[[f32; NR]]) {
    let (mut dir, mut dir_valid, mut at, mut at_ev, mut v_total, mut v_gnss, mut v_nan, mut v_active_gnss) = (0, 0, 0, 0, 0, 0, 0, 0);
    let mut dens_corr_changed = 0;
    let (mut ah_total, mut ah_circ, mut ah_learn, mut ah_trig, mut ah_ext, mut ah_finite, mut ah_dg) = (0, 0, 0, 0, 0, 0, 0);
    for r in recs {
        let o = run(r);
        match r[0] as i32 {
            1 => {
                if r[3] > 0.5 { dir += 1; if o[100] > 0.0 { dir_valid += 1; } } else { at += 1; if o[100] > 0.0 { at_ev += 1; } if o[103] != 1.0 { dens_corr_changed += 1; } }
            }
            4 => {
                ah_total += 1;
                if (0..6).any(|k| o[40 * k + 27] == 2.0) { ah_circ += 1; }
                if o[242] > 0.0 { ah_learn += 1; }
                if o[240] > 0.0 { ah_trig += 1; }
                if o[243] > 0.0 { ah_ext += 1; }
                if o[240..247].iter().all(|v| v.is_finite()) && (0..240).all(|k| o[k].is_finite()) { ah_finite += 1; }
                if (0..6).any(|k| o[40 * k + 29] != 0.0) { ah_dg += 1; }
            }
            3 => {
                v_total += 1;
                if o[242] > 0.5 { v_gnss += 1; }
                if (0..240).any(|k| o[k].is_nan()) { v_nan += 1; }
                if o[2 + 8 * 29].is_finite() && o[1 + 8 * 29] != 0.0 { v_active_gnss += 1; }
            }
            _ => {}
        }
    }
    println!("Abdeckung: Dichte direkt {}/{} mit gueltiger Messung, ueber Atmosphaere {}/{} mit Ereignis ({} Faktor geaendert); Variometer {} Faelle, {} erreichen GNSS-Zweig, {} mit NaN-Ausgabe, {} mit endlichem GNSS-Vario",
        dir_valid, dir, at_ev, at, dens_corr_changed, v_total, v_gnss, v_nan, v_active_gnss);

    // Abdeckung Einheit 5
    let (mut cc_tot, mut cc_ok, mut cc_ok2, mut cc_status0, mut cc_ext) = (0, 0, 0, 0, 0);
    let (mut w_tot, mut w_circ, mut w_corr, mut w_tune) = (0, 0, 0, 0);
    let (mut s_tot, mut s_done) = (0, 0);
    let (mut a_tot, mut a_land, mut a_air) = (0, 0, 0);
    let (mut g_tot, mut g_early, mut g_calc, mut g_upd) = (0, 0, 0, 0);
    let (mut so_tot, mut so_ok, mut so_changed) = (0, 0, 0);
    let (mut nv_tot, mut nv_air, mut nv_circ, mut nv_land, mut nv_wind, mut nv_ok, mut nv_spd, mut nv_mag, mut nv_vario, mut nv_fin) = (0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
    for r in recs {
        let id = r[0] as i32;
        if id < 5 { continue; }
        let o = run(r);
        match id {
            5 => { cc_tot += 1; if o[0] > 0.5 { cc_ok += 1; } if o[40] > 0.5 || o[80] > 0.5 { cc_ok2 += 1; } if (r[1] as i32 >> 1) & 3 == 0 && o[0] > 0.5 { cc_status0 += 1; } if (r[1] as i32 & 1) == 1 && o[0] > 0.5 { cc_ext += 1; } }
            8 => { w_tot += 1; if r[4 + 5] < 400.0 && (0..10).any(|k| o[17 * k + 6..17 * k + 9].iter().any(|v| *v != 0.0) && o[17 * k + 3] != o[17 * k]) { w_circ += 1; } if (0..10).any(|k| o[17 * k + 11..17 * k + 14].iter().any(|v| *v != 0.0)) { w_corr += 1; } if r[4 + 10] < 400.0 { w_tune += 1; } }
            9 => { s_tot += 1; if (0..20).any(|k| o[5 * k + 3] == 1.0) { s_done += 1; } }
            10 => { a_tot += 1; if o[100] > 0.0 { a_land += 1; } if (0..20).any(|k| o[2 * k] == 1.0) { a_air += 1; } }
            11 => { g_tot += 1; if o[0] > 0.5 { g_early += 1; } if o[1] > 0.5 { g_calc += 1; } if o[2] > 0.5 { g_upd += 1; } }
            7 => { so_tot += 1; if (r[1] as i32) == 0 && o[0] == 1.0 { so_ok += 1; } if (r[1] as i32) == 1 && (o[0] > 0.5 || o[13] > 0.5) { so_changed += 1; } }
            12 => {
                nv_tot += 1;
                let sn = |k: usize, j: usize| o[40 * k + j];
                if (0..6).any(|k| sn(k, 33) > 0.5) { nv_air += 1; }
                if (0..6).any(|k| sn(k, 20) == 2.0) { nv_circ += 1; }
                if (0..6).any(|k| sn(k, 36) > 0.5) { nv_land += 1; }
                if (0..6).any(|k| sn(k, 13) != 0.0 || sn(k, 14) != 0.0) { nv_wind += 1; }
                if (0..6).any(|k| sn(k, 31) == 0.0 && sn(k, 33) > 0.5) { nv_ok += 1; }
                if (0..6).any(|k| sn(k, 34) > 0.5) { nv_spd += 1; }
                if (0..6).any(|k| sn(k, 35) > 0.5) { nv_mag += 1; }
                if (0..6).any(|k| sn(k, 11) != 0.0 && sn(k, 11).is_finite()) { nv_vario += 1; }
                if (0..6).all(|k| (0..40).all(|j| sn(k, j).is_finite())) { nv_fin += 1; }
            }
            _ => {}
        }
    }
    println!("Abdeckung Navigator: {} Faelle, {} in der Luft, {} mit Kreisflug, {} mit Landung, {} mit Wind, {} fehlerfrei in der Luft, {} Geschw.-Genauigkeit schlecht, {} Magnet-Stoerung, {} mit Vario, {} durchweg endlich",
        nv_tot, nv_air, nv_circ, nv_land, nv_wind, nv_ok, nv_spd, nv_mag, nv_vario, nv_fin);
    println!("Abdeckung Einheit 5: calculate() {} Faelle, {} liefern Erfolg (davon {} mit 2./3. Runde, {} mit Orientierungsstandard, {} extern); Wind {} Faelle ({} mit Kreisflug-Ausgabe, {} mit Korrektur, {} mit tune); soaring_averager {} ({} mit vollem Kreis); airborne {} ({} mit Landung, {} in der Luft); gyro {} ({} frueh, {} calculate, {} Gain); sensor_orientation setup-Erfolg {}/{} Rotationen mit Aenderung {}",
        cc_tot, cc_ok, cc_ok2, cc_status0, cc_ext, w_tot, w_circ, w_corr, w_tune, s_tot, s_done, a_tot, a_land, a_air, g_tot, g_early, g_calc, g_upd, so_ok, so_tot, so_changed);
    println!("Abdeckung AHRS: {} Faelle, {} erreichen CIRCLING, {} lernen Sektoren (extern {}), {} loesen die Kalibrierberechnung aus, {} mit D-GNSS-Kursabweichung, {} mit durchweg endlichen Ausgaben",
        ah_total, ah_circ, ah_learn, ah_ext, ah_trig, ah_dg, ah_finite);
}
