//! NAV-Pruefstand Teil 2 (Einheit 5): compass_calibrator_3D::calculate, earth_induction_model, sensor_orientation_setup
//! (spaeter wind_observer & Co.). Eintraege wie in nav.rs: 256 Floats [id,p0,p1,p2,252 Werte] -> 256 Floats (cpp/nav2_ref.cpp).
use super::Rng;
use larus_algo::matrix::Matrix3;
use larus_algo::nav_ahrs::CompassCalibrator3D;
use larus_algo::nav_misc::*;
use larus_algo::nav_ahrs::FlightState;
use larus_algo::nav_wind::*;
use larus_algo::nav_ahrs::AhrsConfig;
use larus_algo::nav_navigator::*;
use larus_algo::Float3Vector;

pub const NAMES: [&str; 8] = ["calibrator_calc", "earth_induction", "sensor_orientation", "wind_observer", "soaring_averager", "airborne_detector", "gyro_gain_adjust", "navigator"];
const NR: usize = 256;
const M_PI_F: f32 = 3.14159265358979323846;

fn nz(i: u32, ch: u32) -> f32 { super::nav::nz(i, ch) }

fn sector_heading(s: u32, defaults: bool) -> (f32, bool) {
    let r = 40.0f32 / M_PI_F / 2.0 / 2.0;
    if defaults { return ((s as f32 + 0.5) / (r * 2.0), false); }
    (((s % 20) as f32 + 0.5) / r, s >= 20)
}

fn put12(q: &mut [f32], p: &[f32; 12]) { q[..12].copy_from_slice(p); }
fn arr12(x: &[f32]) -> [f32; 12] { let mut a = [0.0f32; 12]; a.copy_from_slice(&x[..12]); a }
fn mat9(x: &[f32]) -> Matrix3 { let mut m = Matrix3::default(); for i in 0..9 { m.e[i / 3][i % 3] = x[i]; } m }

pub fn run(rec: &[f32; NR]) -> [f32; NR] {
    let id = rec[0] as i32;
    let (p0, p1, p2) = (rec[1], rec[2], rec[3]);
    let x = &rec[4..];
    let mut out = [0.0f32; NR];
    match id {
        5 => {
            let ext = (p0 as i32 & 1) != 0;
            let st = (p0 as i32 >> 1) & 3;
            let mut cc = if ext { CompassCalibrator3D::new_external() } else { CompassCalibrator3D::new() };
            let params = arr12(&x[240..]);
            if st == 0 { cc.set_current_parameters(&params, true); }
            else if st == 1 || st == 3 { cc.set_current_parameters(&params, false); }
            if st == 3 { cc.set_current_parameters(&params, false); }
            let (mag_dist, err) = (p1, p2);
            for round in 0..3u32 {
                let o = &mut out[40 * round as usize..40 * round as usize + 40];
                let mut obs = [[0.0f32; 3]; 40];
                let mut expd = [[0.0f32; 3]; 40];
                let amp = if round == 0 { 0.0f32 } else { 0.01f32 };
                for s in 0..40usize {
                    for k in 0..3usize {
                        obs[s][k] = x[3 * s + k] + amp * nz(s as u32 + 100 * round, k as u32);
                        expd[s][k] = x[120 + 3 * s + k] + (amp * 0.1f32) * nz(s as u32 + 100 * round, 3 + k as u32);
                    }
                }
                let defaults = cc.calibration_status as i32 == 1;
                let mut trues = 0u32;
                for s in 0..40u32 {
                    let (h, right) = sector_heading(s, defaults);
                    if cc.learn(&Float3Vector::new(obs[s as usize]), &Float3Vector::new(expd[s as usize]), h, right, err, mag_dist) { trues += 1; }
                }
                { let (h, right) = sector_heading(0, defaults);
                  if cc.learn(&Float3Vector::new(obs[0]), &Float3Vector::new(expd[0]), h, right, err, mag_dist) { trues += 1; } }
                o[34] = cc.populated_sectors as f32; o[35] = cc.mag_disturbance_sum; o[36] = cc.last_sector_collected as f32;
                let r = cc.calculate();
                o[0] = if r { 1.0 } else { 0.0 }; o[1] = cc.calibration_status as i32 as f32; o[2] = cc.buffer_used_for_calibration as f32; o[3] = trues as f32;
                for i in 0..12 { o[4 + i] = cc.c[0][i / 4][i % 4]; o[16 + i] = cc.c[1][i / 4][i % 4]; }
                let c0 = cc.calibrate(&Float3Vector::new(obs[0]));
                let c1 = cc.calibrate(&Float3Vector::new(obs[1]));
                for k in 0..3 { o[28 + k] = c0[k]; o[31 + k] = c1[k]; }
                o[37] = cc.populated_sectors as f32;
            }
        }
        6 => {
            for e in 0..63usize {
                let lat = x[4 * e] as f64 + x[4 * e + 1] as f64 * 1e-5;
                let lon = x[4 * e + 2] as f64 + x[4 * e + 3] as f64 * 1e-5;
                let v = get_induction_data_at(lat, lon);
                out[3 * e] = v.declination; out[3 * e + 1] = v.inclination; out[3 * e + 2] = if v.valid { 1.0 } else { 0.0 };
            }
        }
        7 => {
            let mode = p0 as i32;
            let mut cc = CompassCalibrator3D::new();
            let mut ecc = CompassCalibrator3D::new_external();
            if mode == 0 {
                let flags = p1 as i32;
                let store = ParamStore {
                    mag: if flags & 1 != 0 { Some(arr12(x)) } else { None },
                    ext_mag: if flags & 2 != 0 { Some(arr12(&x[12..])) } else { None },
                    roll: x[24], pitch: x[25], yaw: x[26],
                };
                setup_compass_calibrator_3d(&store, &mut cc, &mut ecc);
                out[0] = cc.calibration_status as i32 as f32; out[1] = cc.buffer_used_for_calibration as f32;
                if let Some(p) = cc.get_current_parameters() { put12(&mut out[2..], p); }
                out[14] = ecc.calibration_status as i32 as f32; out[15] = ecc.buffer_used_for_calibration as f32;
                if let Some(p) = ecc.get_current_parameters() { put12(&mut out[16..], p); }
                out[28] = CompassCalibrator3D::is_plausible(&arr12(x), 1.0) as i32 as f32;
                out[29] = CompassCalibrator3D::is_plausible(&arr12(&x[12..]), 48.0) as i32 as f32;
                out[30] = CompassCalibrator3D::is_plausible(&arr12(&x[12..]), 1.0) as i32 as f32;
            } else if mode == 1 {
                let flags = p1 as i32;
                let (om, nm) = (mat9(x), mat9(&x[9..]));
                let mut store = ParamStore::default();
                if flags & 8 == 0 { cc.set_current_parameters(&arr12(&x[18..]), flags & 1 == 0); }
                ecc.set_current_parameters(&arr12(&x[30..]), flags & 2 == 0);
                cc.populated_sectors = 7; ecc.populated_sectors = 9;
                rotate_compass_calibration(&om, &nm, flags & 4 != 0, &mut store, &mut cc, &mut ecc);
                if let Some(p) = store.mag { out[0] = 1.0; put12(&mut out[1..], &p); }
                if let Some(p) = store.ext_mag { out[13] = 1.0; put12(&mut out[14..], &p); }
                out[26] = cc.populated_sectors as f32; out[27] = ecc.populated_sectors as f32;
                out[28] = cc.calibration_status as i32 as f32; out[29] = ecc.calibration_status as i32 as f32;
                let mut pr = arr12(&x[18..]);
                CompassCalibrator3D::rotate_parameters(&mut pr, &mat9(&x[42..]));
                put12(&mut out[30..], &pr);
                out[42] = CompassCalibrator3D::is_plausible(&arr12(&x[30..]), 1.0) as i32 as f32;
            } else if mode == 2 {
                let mut store = ParamStore::default();
                if p1 as i32 & 1 != 0 { store.mag = Some(arr12(&x[6..])); }
                rotate_stored_compass_calibration(&[x[0], x[1], x[2]], &[x[3], x[4], x[5]], &mut store);
                if let Some(p) = store.mag { out[0] = 1.0; put12(&mut out[1..], &p); }
            } else if mode == 3 {
                out[0] = wing_tilt_is_sufficient(Float3Vector::new([x[0], x[1], x[2]]), Float3Vector::new([x[3], x[4], x[5]])) as i32 as f32;
            }
            let _ = p2;
        }

        8 => {
            let mut w = WindObserver::new(p2, p0, p1);
            let base = [x[0], x[1], x[2]]; let amp = x[3];
            let (mut n10, c0, c1, tl) = (x[4] as u32, x[5] as u32, x[6] as u32, x[7] as u32);
            let (yrate, yaw0, tune_step, tune_wind, tune_mean) = (x[8], x[9], x[10] as u32, x[11], x[12]);
            let (calm_until, spike, tilt, g0, g1) = (x[13] as u32, x[14] as u32, x[15], x[16] as u32, x[17] as u32);
            if n10 > 400 { n10 = 400; } if n10 < 10 { n10 = 10; }
            let interval = n10 / 10; let mut snap = 0usize;
            for k in 0..n10 {
                for j in 0..10u32 {
                    let i = k * 10 + j;
                    let mut wv = Float3Vector::default();
                    for c in 0..3usize { wv[c] = if k < calm_until { 0.0 } else { base[c] + amp * nz(i, c as u32) }; }
                    if i == spike { wv[0] = wv[0] + 40.0; }
                    w.process_at_100hz(wv);
                }
                let mut st = FlightState::StraightFlight;
                if k >= c0 && k < c0 + tl { st = FlightState::Transition; }
                else if k >= c0 + tl && k < c1 { st = FlightState::Circling; }
                else if k >= c1 && k < c1 + tl { st = FlightState::Transition; }
                if k >= g0 && k < g1 { st = FlightState::OnGround; }
                let yaw = yaw0 + yrate * k as f32;
                let (sy, cy) = (larus_algo::fmath::sin(yaw), larus_algo::fmath::cos(yaw));
                let mut m = Matrix3::default();
                m.e[0][0] = cy; m.e[0][1] = -sy; m.e[0][2] = tilt;
                m.e[1][0] = sy; m.e[1][1] = cy; m.e[1][2] = 0.0;
                m.e[2][0] = -tilt; m.e[2][1] = 0.0; m.e[2][2] = 1.0;
                if k == tune_step { w.tune(tune_wind, tune_mean); }
                w.process_at_10hz(&AhrsView { circling_state: st, yaw, body2nav: m });
                if k % interval == interval - 1 && snap < 10 {
                    let q = &mut out[17 * snap..17 * snap + 17];
                    let (a, b, mm, cw, sc) = (w.get_instant_value(), w.get_average_value(), w.get_measurement(), w.get_corrected_wind(), w.get_speed_compensator_wind());
                    let mut n = 0;
                    for c in 0..3 { q[n] = a[c]; n += 1; }
                    for c in 0..3 { q[n] = b[c]; n += 1; }
                    for c in 0..3 { q[n] = mm[c]; n += 1; }
                    q[n] = w.get_crosswind(); n += 1; q[n] = w.get_headwind(); n += 1;
                    for c in 0..3 { q[n] = cw[c]; n += 1; }
                    for c in 0..3 { q[n] = sc[c]; n += 1; }
                    snap += 1;
                }
            }
        }
        9 => {
            let ty = p0 as i32; let fstop = p1;
            let base = [x[0], x[1], x[2]]; let amp = x[3];
            let mut n = x[4] as u32; if n > 2000 { n = 2000; } if n < 20 { n = 20; }
            let (c0, c1, h0, hrate, tune_step, tune_f, tr0, tr1) = (x[5] as u32, x[6] as u32, x[7], x[8], x[9] as u32, x[10], x[11] as u32, x[12] as u32);
            let interval = n / 20; let mut snap = 0usize;
            let mut a0 = SoaringAverager::<f32, false>::new(fstop); let mut a1 = SoaringAverager::<Float3Vector, true>::new(fstop);
            let mut a2 = SoaringAverager::<f32, true>::new(fstop); let mut a3 = SoaringAverager::<Float3Vector, false>::new(fstop);
            for i in 0..n {
                let mut v = Float3Vector::default();
                for c in 0..3usize { v[c] = base[c] + amp * nz(i, c as u32); }
                let sc = v[0];
                let heading = h0 + hrate * i as f32;
                let st = if i >= c0 && i < c1 { FlightState::Circling } else if i >= tr0 && i < tr1 { FlightState::Transition } else { FlightState::StraightFlight };
                if i == tune_step { a0.tune(tune_f); a1.tune(tune_f); a2.tune(tune_f); a3.tune(tune_f); }
                let (o3, o1): (Float3Vector, f32);
                match ty {
                    0 => { a0.update(sc, heading, st); o1 = a0.get_output(); o3 = Float3Vector::new([o1, 0.0, 0.0]); }
                    1 => { a1.update(v, heading, st); o3 = a1.get_output(); o1 = if a1.circle_completed() { 1.0 } else { 0.0 }; }
                    2 => { a2.update(sc, heading, st); o1 = a2.get_output(); o3 = Float3Vector::new([o1, 0.0, 0.0]); }
                    _ => { a3.update(v, heading, st); o3 = a3.get_output(); o1 = if a3.circle_completed() { 1.0 } else { 0.0 }; }
                }
                if i % interval == interval - 1 && snap < 20 {
                    let q = &mut out[5 * snap..5 * snap + 5];
                    q[0] = o3[0]; q[1] = o3[1]; q[2] = o3[2];
                    q[3] = match ty { 0 => a0.circle_completed() as i32 as f32, 2 => a2.circle_completed() as i32 as f32, _ => o1 };
                    q[4] = i as f32; snap += 1;
                }
            }
        }
        10 => {
            let mut d = AirborneDetector::new();
            let mut n = x[0] as u32; if n > 5000 { n = 5000; }
            let (pu, pd) = (x[1], x[2]); let mut interval = n / 20; if interval == 0 { interval = 1; }
            let (mut snap, mut landings, i_flip) = (0usize, 0u32, x[3] as u32);
            let mut crit_sum = 0u32;
            for i in 0..n {
                let up = if i < i_flip { pu } else { pd };
                let rr = (nz(i, 7) + 1.0) * 0.5;
                let t2 = up + (1.0 + -up) * 0.5;
                let crit = if rr < up { 3u32 } else if rr < t2 { 0 } else { 1 };
                crit_sum += crit;
                d.report_to_be_airborne(crit);
                if d.detect_just_landed() { if landings < 20 { out[40 + landings as usize] = i as f32; } landings += 1; }
                if i % interval == interval - 1 && snap < 20 { out[2 * snap] = d.is_airborne() as i32 as f32; out[2 * snap + 1] = d.airborne_counter() as f32; snap += 1; }
            }
            out[100] = landings as f32; out[101] = crit_sum as f32; out[102] = d.is_airborne() as i32 as f32; out[103] = d.airborne_counter() as f32;
        }
        12 => {
            let n = (p0 as u32).clamp(60, 4000);
            let cfg = NavigatorConfig {
                ahrs: AhrsConfig { ant_slave_down: x[41], ant_slave_right: x[42], ant_baselength: x[43], gnss_configuration: x[44] },
                vario_p_tc: x[45], vario_tc: x[46], wind_tc: x[47], mean_wind_tc: x[48], vario_int_tc: x[49],
            };
            let mut nv = Navigator::new(cfg);
            nv.update_magnetic_induction_data(x[38], x[39]);
            nv.set_earth_rotation(x[37]);
            nv.set_gnss_type(GnssType::from_index(x[40] as i32 as u32));
            let acc0 = Float3Vector::new([x[60], x[61], x[62]]);
            let mag0 = Float3Vector::new([x[31], x[32], x[33]]);
            if x[50] < 0.5 { nv.set_from_euler(x[51], x[52], x[53]); } else { nv.set_from_acc_mag(&acc0, &mag0); }
            nv.initialize_qff_density_metering(x[55]);
            let (fix0, fix1, hv0, hv1) = (x[8] as u32, x[9] as u32, x[11] as u32, x[12] as u32);
            let (out0, out1) = (x[58] as u32, x[59] as u32);
            let (pit0, pit1, spike, negs) = (x[4] as u32, x[5] as u32, x[6] as u32, x[7] as u32);
            let (turn0, turn1, per, pvalid) = (x[26] as u32, x[27] as u32, x[35] as u32, x[54] as u32);
            let (reset_at, tune_at) = (x[56] as i32, x[57] as i32);
            let land = x[69] as u32;
            let t0 = (x[20] as i32) * 3600000 + (x[21] as i32) * 60000 + (x[22] as i32) * 1000;
            let mut landings = 0u32;
            let mut snap = 0usize;
            let mut nv_cfg_tune = false;
            let _ = &mut nv_cfg_tune;
            for i in 0..n {
                nv.update_pressure(x[0] + x[1] * nz(i, 0));
                let mut dyn_p = if i >= pit0 && i < pit1 { x[2] + x[3] * nz(i, 1) } else { 0.0 };
                if i >= pit0 && i < pit1 && x[72] != 0.0 { dyn_p = dyn_p + x[72] * ((i - pit0) as f32); }
                if i >= x[73] as u32 { dyn_p = x[74]; }
                if i >= land { dyn_p = 0.0; }
                if i == spike { dyn_p = 6000.0; }
                if i == negs { dyn_p = -50.0; }
                nv.update_pitot(dyn_p);
                if i as i32 == reset_at { nv.reset_altitude(x[17] + x[18] * (i as f32)); }
                if i as i32 == tune_at { nv.cfg.vario_tc = x[67]; nv.cfg.mean_wind_tc = x[68]; nv.tune(); }
                if i % 10 == 9 {
                    let mut g = GnssCoordinates::default();
                    let fix: u32 = if i >= fix0 && i < fix1 && !(i >= out0 && i < out1) { if i >= hv0 && i < hv1 { 3 } else { 1 } } else if x[10] > 0.5 { 2 } else { 0 };
                    g.sat_fix_type = fix as u8;
                    for c in 0..3 { g.velocity[c] = if i >= land { 0.0 } else { x[13 + c] + x[16] * nz(i, 2 + c as u32) }; }
                    g.gnss_msl_altitude = x[17] + x[18] * (i as f32);
                    g.speed_acc = x[19];
                    let tot = t0 + (i as i32) * 10;
                    g.hour = ((tot / 3600000) % 24) as u8; g.minute = ((tot / 60000) % 60) as u8; g.second = ((tot / 1000) % 60) as u8;
                    g.nano = (tot % 1000) * 1000000 + (x[23] as i32);
                    g.rel_pos_heading = x[24] + x[25] * (i as f32);
                    nv.update_gnss_data(&g);
                }
                let mut acc = Float3Vector::default(); let mut gyro = Float3Vector::default();
                let mut mag = Float3Vector::default(); let mut xmag = Float3Vector::default();
                for c in 0..3usize {
                    let cu = c as u32;
                    acc[c] = x[60 + c] + x[29] * nz(i, 5 + cu);
                    gyro[c] = x[63 + c] + x[30] * nz(i, 8 + cu);
                    mag[c] = x[31 + c] + x[34] * nz(i, 11 + cu);
                    xmag[c] = x[31 + c] * x[36] + x[34] * nz(i, 14 + cu);
                }
                if i >= turn0 && i < turn1 { gyro[2] = gyro[2] + x[28]; }
                let xvalid = per != 0 && (i % per) < per / 2;
                nv.update_at_100hz(&acc, &mag, &gyro, &xmag, xvalid);
                if i % 10 == 9 && nv.update_at_10hz(i < pvalid) { landings += 1; }
                let dbg = x[70] > 0.5;
                let take = snap < 6 && (if dbg { i == x[71 + snap] as u32 } else { (i + 1) % (n / 6) == 0 });
                if take && dbg {
                    let q = &mut out[40 * snap..40 * snap + 40];
                    let mut k = 0;
                    let mut put = |v: f32| { q[k] = v; k += 1; };
                    for c in 0..3 { put(nv.ahrs.acceleration_nav_frame_ins[c]); }
                    for c in 0..3 { put(nv.gnss_velocity_3d[c]); }
                    put(nv.gnss_negative_altitude); put(nv.tas); put(nv.ias);
                    let w = nv.internal_wind_observer.get_speed_compensator_wind();
                    for c in 0..3 { put(w[c]); }
                    put(nv.variometer.get_vario_gnss()); put(nv.variometer.get_vario_pressure());
                    put(nv.variometer.get_speed_compensation_gnss());
                    for c in 0..4u32 { put(nv.variometer.get_speed_compensation(c)); }
                    put(nv.variometer.get_filtered_gnss_altitude()); put(nv.variometer.get_effective_vertical_acceleration());
                    put(nv.variometer.gnss_availability_counter as f32);
                    put(nv.atmosphere.get_tas_from_ias_by_pressure(nv.ias)); put(nv.atmosphere.get_negative_pressure_altitude());
                    for c in 0..4 { put(nv.variometer.kalman_vario_gnss.x[c]); }
                    for c in 0..2 { put(nv.variometer.kalman_v_a_observer_n.get_x(c)); }
                    for c in 0..2 { put(nv.variometer.kalman_v_a_observer_e.get_x(c)); }
                    put(nv.variometer.get_active_vario());
                    snap += 1;
                } else if take {
                    let q = &mut out[40 * snap..40 * snap + 40];
                    let mut k = 0;
                    let mut put = |v: f32| { q[k] = v; k += 1; };
                    let d = nv.report_data();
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
                    put(landings as f32);
                    put(nv.get_pressure_altitude());
                    snap += 1;
                }
            }
        }
        11 => {
            let mut g = GyroGainAdjust::new();
            let (mut nr, mut nl) = (p0 as u32, p1 as u32); if nr > 9000 { nr = 9000; } if nl > 9000 { nl = 9000; }
            let (slope, offset, noise, scale, gain) = (p2 as f64, x[0] as f64, x[1] as f64, x[2] as f64, x[3] as f64);
            let early = x[4] as u32; let mut early_ok = false;
            let total = nr + nl; let (mut ir, mut il) = (0u32, 0u32);
            for i in 0..total {
                let right = (ir < nr) && ((il >= nl) || (nz(i, 9) > 0.0));
                let mag = scale * (0.05f64 + (nz(i, 1).abs()) as f64);
                let value = if right { mag } else { -mag };
                if right { ir += 1; } else { il += 1; }
                let corr = slope * value + offset + noise * nz(i, 2) as f64;
                g.learn(value, corr);
                if i == early { early_ok = g.calculate(); }
            }
            let c1 = g.calculate();
            let mut g1 = gain; let u1 = g.update_gain(&mut g1);
            let c2 = g.calculate();
            let mut g2 = g1; let u2 = g.update_gain(&mut g2);
            out[0] = early_ok as i32 as f32; out[1] = c1 as i32 as f32; out[2] = u1 as i32 as f32; out[3] = c2 as i32 as f32; out[4] = u2 as i32 as f32;
            out[5] = g1 as f32; out[6] = (g1 - (g1 as f32) as f64) as f32; out[7] = g2 as f32; out[8] = (g2 - (g2 as f32) as f64) as f32;
            out[9] = g.samples_right() as f32; out[10] = g.samples_left() as f32; out[11] = ir as f32; out[12] = il as f32;
        }
        _ => {}
    }
    out
}

// ------------------------------------------------------------------ Eingaben

fn rot_from_euler(r: f64, p: f64, y: f64) -> [f32; 9] {
    let (sr, cr, sp, cp, sy, cy) = (r.sin(), r.cos(), p.sin(), p.cos(), y.sin(), y.cos());
    let m = [cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy,
             cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy,
             -sp, sr * cp, cr * cp];
    // Zeilen = Koerperachsen im Nav-Rahmen: transponiert, damit es (naeherungsweise) wie eine Montage-Abbildung aussieht
    let mut o = [0.0f32; 9];
    for i in 0..3 { for j in 0..3 { o[3 * i + j] = m[3 * j + i] as f32; } }
    o
}

fn unit_vec(rng: &mut Rng) -> [f32; 3] {
    loop {
        let v = [rng.range(-1.0, 1.0), rng.range(-1.0, 1.0), rng.range(-1.0, 1.0)];
        let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        if n > 0.2 && n < 1.0 { return [v[0] / n, v[1] / n, v[2] / n]; }
    }
}

fn plausible_params(rng: &mut Rng, unit: f32) -> [f32; 12] {
    let r = rot_from_euler(rng.range(-3.1, 3.1) as f64, rng.range(-1.5, 1.5) as f64, rng.range(-3.1, 3.1) as f64);
    let mut p = [0.0f32; 12];
    for a in 0..3 {
        p[4 * a] = rng.range(-0.3, 0.3);
        for k in 0..3 { p[4 * a + 1 + k] = r[3 * a + k] / unit * rng.range(0.9, 1.1); }
    }
    p
}

pub fn gen(rng: &mut Rng, v: &mut Vec<[f32; NR]>) {
    // 5: calculate()
    for n in 0..700u32 {
        let mut r = [0.0f32; NR];
        r[0] = 5.0;
        let ext = n % 5 == 0;
        let unit = if ext { 48.0f32 } else { 1.0f32 };
        let st = match n % 8 { 0 | 1 => 0, 2 | 3 => 1, 4 => 2, 5 => 3, 6 => 1, _ => 0 };
        r[1] = (ext as u32 + 2 * st) as f32;
        r[2] = match n % 6 { 0 => 0.0, 1 => 0.2, 2 => rng.range(0.0, 0.1), 3 => 0.05, _ => rng.range(0.0, 0.04) };
        r[3] = rng.range(0.0, 1.0);
        let truth = plausible_params(rng, unit);
        let mode = n % 13;
        let noise = match mode { 4 => 0.5, 5 => 0.2, 6 => 0.05, _ => rng.range(0.0, 0.02) };
        let mut x = [0.0f32; 252];
        let same = unit_vec(rng);
        for s in 0..40usize {
            let ob = if mode == 7 { same } else { unit_vec(rng) };
            let ob = [ob[0] * unit, ob[1] * unit, ob[2] * unit];
            let mut ex = [0.0f32; 3];
            for a in 0..3 {
                ex[a] = truth[4 * a] + truth[4 * a + 1] * ob[0] + truth[4 * a + 2] * ob[1] + truth[4 * a + 3] * ob[2] + noise * rng.range(-1.0, 1.0);
            }
            if mode == 8 { ex = [0.0; 3]; }
            for k in 0..3 { x[3 * s + k] = ob[k]; x[120 + 3 * s + k] = ex[k]; }
            if mode == 9 && s == 17 { x[3 * s] = f32::NAN; }
            if mode == 10 && s < 3 { x[3 * s + 1] = x[3 * s]; x[3 * s + 2] = x[3 * s]; }
            if mode == 11 { x[3 * s + 2] = x[3 * s + 1] * 0.5 + x[3 * s] * 0.25; } // fast singulaer
            if mode == 12 { x[120 + 3 * s] = x[120 + 3 * s] * 400.0; }
        }
        let old = if n % 7 == 3 { [0.0f32; 12] } else { plausible_params(rng, unit) };
        x[240..252].copy_from_slice(&old);
        for (i, val) in x.iter().enumerate() { r[4 + i] = *val; }
        v.push(r);
    }
    // 6: earth_induction_model
    for n in 0..500u32 {
        let mut r = [0.0f32; NR];
        r[0] = 6.0;
        for e in 0..63usize {
            let kind = (n as usize + e) % 11;
            let (lat, lon) = match kind {
                0 => (rng.range(-90.0, 90.0), rng.range(-180.0, 180.0)),
                1 => (rng.range(-90.0, 90.0), rng.range(-180.0, 180.0)),
                2 => ((rng.next() % 37) as f32 * 5.0 - 90.0, (rng.next() % 73) as f32 * 5.0 - 180.0),
                3 => (90.0, 180.0),
                4 => (-90.0, -180.0),
                5 => (rng.range(-90.0, 90.0), 180.0),
                6 => (90.0001, rng.range(-180.0, 180.0)),
                7 => (rng.range(-90.0, 90.0), -180.0001),
                8 => (f32::NAN, rng.range(-180.0, 180.0)),
                9 => (rng.range(-90.0, 90.0), f32::INFINITY),
                _ => (rng.range(40.0, 56.0), rng.range(-10.0, 25.0)),
            };
            let (lf, ln) = if kind == 2 { (rng.range(-1.0, 1.0), rng.range(-1.0, 1.0)) } else { (rng.range(-1.0, 1.0), rng.range(-1.0, 1.0)) };
            r[4 + 4 * e] = lat; r[4 + 4 * e + 1] = if kind == 2 && e % 2 == 0 { 0.0 } else { lf * 100.0 };
            r[4 + 4 * e + 2] = lon; r[4 + 4 * e + 3] = if kind == 2 && e % 2 == 0 { 0.0 } else { ln * 100.0 };
        }
        v.push(r);
    }
    // 7: sensor_orientation_setup
    for n in 0..2000u32 {
        let mut r = [0.0f32; NR];
        r[0] = 7.0;
        let mode = n % 4;
        r[1] = mode as f32; // wird unten je Modus ueberschrieben (p1)
        let mut x = [0.0f32; 252];
        match mode {
            0 => {
                let unit = 1.0;
                let flags = (n / 4) % 4;
                r[1] = 0.0; r[2] = flags as f32;
                let good = plausible_params(rng, unit);
                let goodx = plausible_params(rng, 48.0);
                let bad = [f32::NAN; 12];
                for i in 0..12 {
                    x[i] = match (n / 16) % 4 { 0 => good[i], 1 => good[i] * 300.0, 2 => if i % 4 == 0 { 20.0 } else { good[i] }, _ => bad[i] };
                    x[12 + i] = match (n / 64) % 3 { 0 => goodx[i], 1 => goodx[i] * 100.0, _ => good[i] };
                }
                x[24] = rng.range(-0.5, 0.5); x[25] = rng.range(-0.5, 0.5); x[26] = rng.range(-3.1, 3.1);
            }
            1 => {
                r[1] = 1.0; r[2] = ((n / 4) % 16) as f32;
                let a = [rng.range(-0.5, 0.5) as f64, rng.range(-0.5, 0.5) as f64, rng.range(-3.1, 3.1) as f64];
                let d = if (n / 64) % 4 == 0 { 0.0 } else { match (n / 64) % 4 { 1 => 1e-5, 2 => 0.02, _ => 0.4 } };
                let b = [a[0] + d * rng.range(-1.0, 1.0) as f64, a[1] + d * rng.range(-1.0, 1.0) as f64, a[2] + d * rng.range(-1.0, 1.0) as f64];
                x[0..9].copy_from_slice(&rot_from_euler(a[0], a[1], a[2]));
                x[9..18].copy_from_slice(&rot_from_euler(b[0], b[1], b[2]));
                x[18..30].copy_from_slice(&plausible_params(rng, 1.0));
                x[30..42].copy_from_slice(&plausible_params(rng, 48.0));
                let rr = rot_from_euler(rng.range(-3.0, 3.0) as f64, rng.range(-1.5, 1.5) as f64, rng.range(-3.0, 3.0) as f64);
                x[42..51].copy_from_slice(&rr);
            }
            2 => {
                r[1] = 2.0; r[2] = if n % 8 < 6 { 1.0 } else { 0.0 };
                let a = [rng.range(-0.5, 0.5), rng.range(-0.5, 0.5), rng.range(-3.1, 3.1)];
                let d = match (n / 8) % 4 { 0 => 0.0, 1 => 1e-5, 2 => 0.02, _ => 0.4 };
                x[0..3].copy_from_slice(&a);
                for k in 0..3 { x[3 + k] = a[k] + d * rng.range(-1.0, 1.0); }
                x[6..18].copy_from_slice(&plausible_params(rng, 1.0));
            }
            _ => {
                r[1] = 3.0;
                let l = unit_vec(rng);
                let ang = match (n / 4) % 5 { 0 => 0.0f32, 1 => 0.0523, 2 => 0.0524, 3 => 0.2, _ => 1.0 } * rng.range(0.9, 1.1);
                let mut rv = [l[0] + ang * 0.7, l[1] - ang * 0.3, l[2] + ang * 0.5];
                if (n / 4) % 7 == 0 { rv = [l[0] * 3.0, l[1] * 3.0, l[2] * 3.0]; }
                x[0..3].copy_from_slice(&[l[0] * 9.81, l[1] * 9.81, l[2] * 9.81]);
                x[3..6].copy_from_slice(&rv);
            }
        }
        // p0 = Modus, p1 = Flags
        let mode_f = r[1]; let flags_f = r[2];
        r[1] = mode_f; r[2] = flags_f;
        for (i, val) in x.iter().enumerate() { r[4 + i] = *val; }
        v.push(r);
    }

    // 8: wind_observer
    for n in 0..500u32 {
        let mut r = [0.0f32; NR];
        r[0] = 8.0;
        r[1] = match n % 5 { 0 => 5.0, 1 => 0.2, 2 => 0.0, 3 => rng.range(0.0, 20.0), _ => 30.0 };   // WIND_TC
        r[2] = match n % 4 { 0 => 30.0, 1 => 0.2, 2 => rng.range(0.0, 120.0), _ => 3000.0 };           // MEAN_WIND_TC
        r[3] = match n % 3 { 0 => 0.1, 1 => rng.range(0.02, 0.5), _ => 0.2 };                          // wind_average_TC
        let mut x = [0.0f32; 252];
        let calm = n % 7 == 0;
        x[0] = if calm { 0.0 } else { rng.range(-15.0, 15.0) }; x[1] = if calm { 0.0 } else { rng.range(-15.0, 15.0) }; x[2] = if calm { 0.0 } else { rng.range(-1.0, 1.0) };
        x[3] = if calm { 0.0 } else { rng.range(0.0, 3.0) };
        x[4] = rng.range(100.0, 400.0).floor();
        x[5] = rng.range(5.0, 120.0).floor();
        x[6] = x[5] + rng.range(40.0, 250.0).floor();
        x[7] = rng.range(0.0, 6.0).floor();
        x[8] = rng.range(-0.45, 0.45); x[9] = rng.range(-3.1, 3.1);
        x[10] = if n % 3 == 0 { rng.range(10.0, 300.0).floor() } else { 99999.0 };
        x[11] = rng.range(0.0, 30.0); x[12] = rng.range(0.0, 100.0);
        x[13] = if n % 5 == 1 { rng.range(0.0, 60.0).floor() } else { 0.0 };
        x[14] = if n % 9 == 0 { rng.range(0.0, 3000.0).floor() } else { 99999.0 };
        x[15] = rng.range(-0.2, 0.2);
        x[16] = if n % 6 == 0 { rng.range(0.0, 300.0).floor() } else { 99999.0 }; x[17] = x[16] + rng.range(1.0, 30.0).floor();
        for (i, val) in x.iter().enumerate() { r[4 + i] = *val; }
        v.push(r);
    }
    // 9: soaring_flight_averager
    for n in 0..800u32 {
        let mut r = [0.0f32; NR];
        r[0] = 9.0;
        r[1] = (n % 4) as f32;
        r[2] = match n % 5 { 0 => 0.025, 1 => 0.1, 2 => rng.range(0.001, 0.45), 3 => 0.0, _ => 0.6 };
        let mut x = [0.0f32; 252];
        x[0] = rng.range(-5.0, 5.0); x[1] = rng.range(-5.0, 5.0); x[2] = rng.range(-5.0, 5.0); x[3] = rng.range(0.0, 2.0);
        x[4] = rng.range(100.0, 2000.0).floor();
        x[5] = rng.range(0.0, 300.0).floor(); x[6] = x[5] + rng.range(0.0, 900.0).floor();
        x[7] = rng.range(-8.0, 8.0); x[8] = if n % 3 == 0 { rng.range(-0.02, 0.02) } else { rng.range(-0.3, 0.3) };
        x[9] = if n % 3 == 1 { rng.range(10.0, 800.0).floor() } else { 99999.0 }; x[10] = rng.range(0.001, 0.4);
        x[11] = rng.range(0.0, 1500.0).floor(); x[12] = x[11] + rng.range(0.0, 60.0).floor();
        for (i, val) in x.iter().enumerate() { r[4 + i] = *val; }
        v.push(r);
    }
    // 10: airborne_detector
    for n in 0..300u32 {
        let mut r = [0.0f32; NR];
        r[0] = 10.0;
        let mut x = [0.0f32; 252];
        x[0] = rng.range(500.0, 5000.0).floor();
        x[1] = match n % 4 { 0 => 0.9, 1 => 0.6, 2 => rng.range(0.0, 1.0), _ => 0.97 };
        x[2] = match n % 3 { 0 => 0.05, 1 => rng.range(0.0, 0.3), _ => 0.0 };
        x[3] = rng.range(50.0, 3000.0).floor();
        for (i, val) in x.iter().enumerate() { r[4 + i] = *val; }
        v.push(r);
    }
    // 11: gyro_gain_adjust
    for n in 0..80u32 {
        let mut r = [0.0f32; NR];
        r[0] = 11.0;
        r[1] = match n % 6 { 0 => 6000.0, 1 => 5999.0, 2 | 3 | 4 => rng.range(6000.0, 8500.0).floor(), _ => 100.0 };
        r[2] = match n % 5 { 0 => 6000.0, 1 | 2 => rng.range(6000.0, 8500.0).floor(), 3 => 5999.0, _ => rng.range(5000.0, 8000.0).floor() };
        r[3] = rng.range(-0.1, 0.1);
        let mut x = [0.0f32; 252];
        x[0] = rng.range(-0.05, 0.05); x[1] = rng.range(0.0, 0.02); x[2] = if n % 7 == 0 { 0.0 } else { rng.range(0.1, 3.0) }; x[3] = rng.range(0.9, 1.1);
        x[4] = if n % 4 == 0 { 12100.0 } else { 99999.0 };
        for (i, val) in x.iter().enumerate() { r[4 + i] = *val; }
        v.push(r);
    }
    // 12: navigator
    for m in 0..300u32 {
        let mut r = [0.0f32; NR];
        r[0] = 12.0;
        let n = rng.range(600.0, 4000.0).floor();
        r[1] = n;
        let mut x = [0.0f32; 252];
        let nf = n;
        x[0] = rng.range(85000.0, 101000.0); x[1] = rng.range(0.0, 5.0);
        x[2] = if m % 7 == 0 { rng.range(0.0, 100.0) } else { rng.range(150.0, 1200.0) }; x[3] = rng.range(0.0, 40.0);
        x[4] = rng.range(0.0, 200.0).floor(); x[5] = if m % 5 == 0 { rng.range(300.0, nf).floor() } else { 99999.0 };
        x[6] = if m % 4 == 0 { rng.range(0.0, nf).floor() } else { 99999.0 };
        x[7] = if m % 6 == 0 { rng.range(0.0, nf).floor() } else { 99999.0 };
        x[8] = rng.range(0.0, 300.0).floor(); x[9] = if m % 9 == 0 { rng.range(500.0, nf).floor() } else { 99999.0 };
        x[10] = if m % 3 == 0 { 1.0 } else { 0.0 };
        x[11] = x[8] + rng.range(0.0, 400.0).floor(); x[12] = if m % 2 == 0 { 99999.0 } else { x[11] + rng.range(100.0, 800.0).floor() };
        x[13] = rng.range(-40.0, 40.0); x[14] = rng.range(-40.0, 40.0); x[15] = rng.range(-3.0, 3.0); x[16] = rng.range(0.0, 0.3);
        x[17] = rng.range(0.0, 3000.0); x[18] = if m % 4 == 2 { rng.range(-0.3, 0.3) } else { rng.range(-0.01, 0.01) }; x[19] = rng.range(0.02, 0.6);
        x[20] = rng.range(0.0, 20.0).floor(); x[21] = rng.range(0.0, 59.0).floor(); x[22] = rng.range(0.0, 59.0).floor(); x[23] = rng.range(-500000.0, 500000.0).floor();
        x[24] = rng.range(-3.0, 3.0); x[25] = rng.range(-0.001, 0.001);
        x[26] = rng.range(200.0, 1200.0).floor(); x[27] = x[26] + rng.range(300.0, 1500.0).floor(); x[28] = rng.range(-0.5, 0.5);
        x[29] = rng.range(0.0, 0.2); x[30] = rng.range(0.0, 0.02);
        for c in 0..3 { x[31 + c] = rng.range(-1.0, 1.0); }
        x[34] = rng.range(0.0, 0.05); x[35] = match m % 3 { 0 => 0.0, 1 => 7.0, _ => 20.0 }; x[36] = rng.range(0.9, 1.1);
        x[37] = rng.range(0.5, 1.0); x[38] = rng.range(-5.0, 15.0); x[39] = rng.range(55.0, 70.0);
        x[40] = (m % 5) as f32; x[41] = rng.range(-10.0, 10.0); x[42] = rng.range(-10.0, 10.0);
        x[43] = if m % 11 == 0 { 0.0 } else { rng.range(0.5, 3.0) }; x[44] = rng.range(0.0, 4.0).floor();
        x[45] = rng.range(0.5, 5.0); x[46] = rng.range(0.5, 5.0); x[47] = rng.range(0.1, 10.0); x[48] = rng.range(5.0, 60.0); x[49] = rng.range(5.0, 60.0);
        x[50] = (m % 2) as f32; x[51] = rng.range(-0.3, 0.3); x[52] = rng.range(-0.3, 0.3); x[53] = rng.range(-3.0, 3.0);
        x[54] = match m % 4 { 1 => 1500.0, 2 => 0.0, _ => 99999.0 }; x[55] = rng.range(0.0, 3000.0);
        x[56] = if m % 3 == 0 { rng.range(0.0, 300.0).floor() } else { -1.0 };
        x[57] = if m % 4 == 0 { rng.range(300.0, 1500.0).floor() } else { -1.0 };
        if m % 3 == 1 { x[58] = rng.range(400.0, 1000.0).floor(); x[59] = x[58] + rng.range(50.0, 400.0).floor(); } else { x[58] = 99999.0; x[59] = 99999.0; }
        x[60] = rng.range(-1.5, 1.5); x[61] = rng.range(-1.5, 1.5); x[62] = -9.81 + rng.range(-0.5, 0.5);
        for c in 0..3 { x[63 + c] = rng.range(-0.01, 0.01); }
        x[67] = rng.range(0.5, 5.0); x[68] = rng.range(5.0, 60.0);
        x[72] = if m % 5 == 3 { rng.range(0.5, 4.0) } else { 0.0 };
        if m % 5 == 3 { x[8] = 99999.0; x[4] = 0.0; x[2] = rng.range(100.0, 300.0); x[5] = 99999.0; }
        x[73] = if m % 6 == 4 { rng.range(500.0, 1500.0).floor() } else { 99999.0 };
        x[74] = match m % 3 { 0 => 55.0, 1 => 67.0, _ => 20.0 };
        x[69] = if m % 3 == 2 { rng.range(nf * 0.15, nf * 0.35).floor() } else { 99999.0 };
        for (i, val) in x.iter().enumerate() { r[4 + i] = *val; }
        v.push(r);
    }
    // Eingrenzung (NAVBISECT="m1,m2"): Kopien der Navigator-Eintraege m mit Schnappschuss-Abstand j=10..n/6
    if let Ok(list) = std::env::var("NAVBISECT") {
        let base = v.len() - 300;
        for ms in list.split(',') {
            let m: usize = ms.trim().parse().unwrap();
            let orig = v[base + m];
            let n0 = orig[1] as u32;
            for r6 in 0..16u32 {
                let mut r = orig;
                r[4 + 70] = 1.0;
                for q in 0..6u32 { r[4 + 71 + q as usize] = (840 + 6 * r6 + q) as f32; }
                v.push(r);
            }
            let mut j = 10u32;
            while j <= n0 / 6 {
                let mut r = orig; r[1] = (6 * j) as f32; v.push(r);
                j += 2;
            }
        }
    }
}
