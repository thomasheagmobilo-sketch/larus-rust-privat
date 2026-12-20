//! extern-"C"-Huelle um `larus_algo` fuer die gemischte Firmware (C++ ruft Rust).
//! Zustand liegt im C++-Objekt (`alignas(8) uint8_t buf[SIZE]`), Rust belegt nie Speicher (kein alloc).
//! Groessen stehen in `larus_rs.h` und werden hier per `const _` abgesichert.
#![no_std]

use larus_algo::nav_basic::{Atmosphere, Variometer};
use larus_algo::vector::Float3Vector;
use core::mem::{align_of, size_of};
use core::ptr;

pub const ATMOSPHERE_SIZE: usize = 256;
pub const VARIOMETER_SIZE: usize = 184;
const _: () = assert!(size_of::<Atmosphere>() == ATMOSPHERE_SIZE);
const _: () = assert!(align_of::<Atmosphere>() <= 8 && align_of::<Variometer>() <= 8);

#[cfg(not(test))]
#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    // wie Error_Handler in der Firmware: stehenbleiben, der Watchdog loest den Reset aus
    loop {}
}

#[inline(always)]
unsafe fn v3(p: *const f32) -> Float3Vector { Float3Vector::new([*p, *p.add(1), *p.add(2)]) }

// ------------------------------------------------------------------ atmosphere_t

#[no_mangle] pub unsafe extern "C" fn larus_atmosphere_init(a: *mut Atmosphere, p_abs: f32) { ptr::write(a, Atmosphere::new(p_abs)); }
#[no_mangle] pub unsafe extern "C" fn larus_atmosphere_update_density(a: *mut Atmosphere, alt: f32, valid: bool) { (*a).update_density(alt, valid) }
#[no_mangle] pub unsafe extern "C" fn larus_atmosphere_initialize(a: *mut Atmosphere, alt: f32) { (*a).initialize(alt) }
#[no_mangle] pub unsafe extern "C" fn larus_atmosphere_refresh_density_metering_on_ground(a: *mut Atmosphere, alt: f32) { (*a).refresh_density_metering_on_ground(alt) }
#[no_mangle] pub unsafe extern "C" fn larus_atmosphere_set_pressure(a: *mut Atmosphere, p: f32) { (*a).set_pressure(p) }
#[no_mangle] pub unsafe extern "C" fn larus_atmosphere_get_pressure(a: *const Atmosphere) -> f32 { (*a).get_pressure() }
#[no_mangle] pub unsafe extern "C" fn larus_atmosphere_get_std_density(a: *const Atmosphere, alt: f32) -> f32 { (*a).get_std_density(alt) }
#[no_mangle] pub unsafe extern "C" fn larus_atmosphere_get_pressure_density(a: *const Atmosphere, sp: f32) -> f32 { (*a).get_pressure_density(sp) }
#[no_mangle] pub unsafe extern "C" fn larus_atmosphere_get_tas_from_ias_by_pressure(a: *const Atmosphere, ias: f32) -> f32 { (*a).get_tas_from_ias_by_pressure(ias) }
#[no_mangle] pub unsafe extern "C" fn larus_atmosphere_get_density(a: *const Atmosphere) -> f32 { (*a).get_density() }
#[no_mangle] pub unsafe extern "C" fn larus_atmosphere_get_negative_pressure_altitude(a: *const Atmosphere) -> f32 { (*a).get_negative_pressure_altitude() }
#[no_mangle] pub unsafe extern "C" fn larus_atmosphere_get_tas_from_dynamic_pressure(a: *const Atmosphere, q: f32) -> f32 { (*a).get_tas_from_dynamic_pressure(q) }
#[no_mangle] pub unsafe extern "C" fn larus_atmosphere_get_ias_from_dynamic_pressure(a: *const Atmosphere, q: f32) -> f32 { (*a).get_ias_from_dynamic_pressure(q) }
#[no_mangle] pub unsafe extern "C" fn larus_atmosphere_get_qff(a: *const Atmosphere) -> f32 { (*a).get_qff() }
/// liefert 0 oder den Wert, mit dem C++ `signal_logger_event(AIR_DENSITY_MODIFIED | wert)` ruft (0x100/0x200)
#[no_mangle] pub unsafe extern "C" fn larus_atmosphere_air_density_metering(a: *mut Atmosphere, pressure: f32, msl: f32) -> u32 { (*a).air_density_metering(pressure, msl) }

// ------------------------------------------------------------------ variometer_t

#[no_mangle] pub unsafe extern "C" fn larus_variometer_init(v: *mut Variometer, vario_p_tc: f32, vario_tc: f32) { ptr::write(v, Variometer::new(vario_p_tc, vario_tc)); }
#[no_mangle] pub unsafe extern "C" fn larus_variometer_tune(v: *mut Variometer, vario_p_tc: f32, vario_tc: f32) { (*v).tune(vario_p_tc, vario_tc) }
#[no_mangle] pub unsafe extern "C" fn larus_variometer_update_at_100hz(
    v: *mut Variometer, gnss_velocity: *const f32, ahrs_acceleration: *const f32, heading_vector: *const f32,
    gnss_negative_altitude: f32, negative_pressure_altitude: f32, tas: f32, wind: *const f32, gnss_fix_available: bool,
) {
    (*v).update_at_100hz(&v3(gnss_velocity), &v3(ahrs_acceleration), &v3(heading_vector), gnss_negative_altitude, negative_pressure_altitude, tas, &v3(wind), gnss_fix_available)
}
#[no_mangle] pub unsafe extern "C" fn larus_variometer_reset(v: *mut Variometer, pressure_altitude: f32, gnss_altitude: f32) { (*v).reset(pressure_altitude, gnss_altitude) }
#[no_mangle] pub unsafe extern "C" fn larus_variometer_get_speed_compensation(v: *const Variometer, index: u32) -> f32 { (*v).get_speed_compensation(index) }
#[no_mangle] pub unsafe extern "C" fn larus_variometer_get_speed_compensation_ias(v: *const Variometer) -> f32 { (*v).get_speed_compensation_ias() }
#[no_mangle] pub unsafe extern "C" fn larus_variometer_get_speed_compensation_gnss(v: *const Variometer) -> f32 { (*v).get_speed_compensation_gnss() }
#[no_mangle] pub unsafe extern "C" fn larus_variometer_get_vario_uncompensated_gnss(v: *const Variometer) -> f32 { (*v).get_vario_uncompensated_gnss() }
#[no_mangle] pub unsafe extern "C" fn larus_variometer_get_vario_pressure(v: *const Variometer) -> f32 { (*v).get_vario_pressure() }
#[no_mangle] pub unsafe extern "C" fn larus_variometer_get_vario_gnss(v: *const Variometer) -> f32 { (*v).get_vario_gnss() }
#[no_mangle] pub unsafe extern "C" fn larus_variometer_gnss_altitude_is_current(v: *const Variometer) -> bool { (*v).gnss_altitude_is_current() }
#[no_mangle] pub unsafe extern "C" fn larus_variometer_get_filtered_gnss_altitude(v: *const Variometer) -> f32 { (*v).get_filtered_gnss_altitude() }
#[no_mangle] pub unsafe extern "C" fn larus_variometer_get_effective_vertical_acceleration(v: *const Variometer) -> f32 { (*v).get_effective_vertical_acceleration() }
#[no_mangle] pub unsafe extern "C" fn larus_variometer_get_active_vario(v: *const Variometer) -> f32 { (*v).get_active_vario() }

// ------------------------------------------------------------------ navigator_t (Feature `navigator`)
// Der ganze NAV-Pfad in Rust (AHRS, Wind, Variometer, Atmosphaere, Airborne). In der C++-Firmware haelt navigator_t
// (Huellenklasse, LARUS_RS_NAVIGATOR) nur einen Puffer; Konfigurationswerte liest die Huelle aus configuration().
// NICHT in Rust: compass_calibrator_3D::calculate() und das Schreiben ins EEPROM (C++-Globals), siehe ERGEBNIS.md 18.
#[cfg(feature = "navigator")]
pub mod nav {
    use larus_algo::nav_ahrs::{AhrsConfig, CalField, CompassCalibrator3D, MagCalcData};
    use larus_algo::nav_navigator::{GnssCoordinates, GnssType, Navigator, NavigatorConfig};
    use larus_algo::vector::Float3Vector;
    use core::ptr;
    pub const NAVIGATOR_SIZE: usize = 3808;
    const _: () = assert!(core::mem::align_of::<Navigator>() <= 8);
    const _: () = assert!(core::mem::size_of::<Navigator>() == NAVIGATOR_SIZE);
    unsafe fn v3(p: *const f32) -> Float3Vector { Float3Vector::new([*p, *p.add(1), *p.add(2)]) }
    unsafe fn cfgof(cfg: *const f32) -> NavigatorConfig {
        NavigatorConfig {
            ahrs: AhrsConfig { ant_slave_down: *cfg, ant_slave_right: *cfg.add(1), ant_baselength: *cfg.add(2), gnss_configuration: *cfg.add(3) },
            vario_p_tc: *cfg.add(4), vario_tc: *cfg.add(5), wind_tc: *cfg.add(6), mean_wind_tc: *cfg.add(7), vario_int_tc: *cfg.add(8),
        }
    }
    #[no_mangle] pub unsafe extern "C" fn larus_navigator_init(n: *mut Navigator, cfg: *const f32) { Navigator::init_at(n, cfgof(cfg)); }
    #[no_mangle] pub unsafe extern "C" fn larus_navigator_tune(n: *mut Navigator, cfg: *const f32) { (*n).set_config(cfgof(cfg)); (*n).tune() }
    #[no_mangle] pub unsafe extern "C" fn larus_navigator_update_magnetic_induction_data(n: *mut Navigator, d: f32, i: f32) { (*n).update_magnetic_induction_data(d, i) }
    #[no_mangle] pub unsafe extern "C" fn larus_navigator_set_earth_rotation(n: *mut Navigator, lat: f32) { (*n).set_earth_rotation(lat) }
    #[no_mangle] pub unsafe extern "C" fn larus_navigator_set_gnss_type(n: *mut Navigator, t: u32) { (*n).set_gnss_type(GnssType::from_index(t)) }
    #[no_mangle] pub unsafe extern "C" fn larus_navigator_get_pressure_altitude(n: *const Navigator) -> f32 { (*n).get_pressure_altitude() }
    #[no_mangle] pub unsafe extern "C" fn larus_navigator_get_speed_accuracy_bad_status(n: *const Navigator) -> bool { (*n).get_speed_accuracy_bad_status() }
    #[no_mangle] pub unsafe extern "C" fn larus_navigator_get_magnetic_disturbance_bad_status(n: *const Navigator) -> bool { (*n).get_magnetic_disturbance_bad_status() }
    #[no_mangle] pub unsafe extern "C" fn larus_navigator_get_system_error_condition(n: *const Navigator, avail: bool) -> bool { (*n).get_system_error_condition(avail) }
    #[no_mangle] pub unsafe extern "C" fn larus_navigator_is_airborne(n: *const Navigator) -> bool { (*n).is_airborne() }
    #[no_mangle] pub unsafe extern "C" fn larus_navigator_get_gnss_speed(n: *const Navigator) -> f32 { (*n).get_gnss_speed() }
    #[no_mangle] pub unsafe extern "C" fn larus_navigator_get_gnss_track(n: *const Navigator) -> f32 { (*n).get_gnss_track() }
    #[no_mangle] pub unsafe extern "C" fn larus_navigator_initialize_qff(n: *mut Navigator, alt: f32) { (*n).initialize_qff_density_metering(alt) }
    #[no_mangle] pub unsafe extern "C" fn larus_navigator_feed_qff(n: *mut Navigator, p: f32, alt: f32) { (*n).feed_qff_density_metering(p, alt) }
    #[no_mangle] pub unsafe extern "C" fn larus_navigator_set_from_acc_mag(n: *mut Navigator, acc: *const f32, mag: *const f32) { (*n).set_from_acc_mag(&v3(acc), &v3(mag)) }
    #[no_mangle] pub unsafe extern "C" fn larus_navigator_set_from_euler(n: *mut Navigator, r: f32, p: f32, y: f32) { (*n).set_from_euler(r, p, y) }
    #[no_mangle] pub unsafe extern "C" fn larus_navigator_reset_altitude(n: *mut Navigator, alt: f32) { (*n).reset_altitude(alt) }
    #[no_mangle] pub unsafe extern "C" fn larus_navigator_update_at_100hz(n: *mut Navigator, acc: *const f32, mag: *const f32, gyro: *const f32, xmag: *const f32, xvalid: bool) {
        (*n).update_at_100hz(&v3(acc), &v3(mag), &v3(gyro), &v3(xmag), xvalid)
    }
    #[no_mangle] pub unsafe extern "C" fn larus_navigator_update_gnss(n: *mut Navigator, alt: f32, vel: *const f32, acc: f32, h: u8, m: u8, s: u8, fix: u8, nano: i32, rel: f32) {
        let c = GnssCoordinates { gnss_msl_altitude: alt, velocity: v3(vel), speed_acc: acc, hour: h, minute: m, second: s, sat_fix_type: fix, nano, rel_pos_heading: rel };
        (*n).update_gnss_data(&c)
    }
    #[no_mangle] pub unsafe extern "C" fn larus_navigator_update_at_10hz(n: *mut Navigator, static_valid: bool) -> bool { (*n).update_at_10hz(static_valid) }
    #[no_mangle] pub unsafe extern "C" fn larus_navigator_take_event(n: *mut Navigator) -> u32 { let c = (*n).pending_event; (*n).pending_event = 0; c }
    /// Rueckgabe: Bit 0 = `mag` (12 Werte) speichern, Bit 1 = `ext` speichern (AHRS_type::write_calibration_into_EEPROM)
    #[no_mangle] pub unsafe extern "C" fn larus_navigator_calibration_to_store(n: *mut Navigator, mag: *mut f32, ext: *mut f32) -> u32 {
        let (m, e) = (*n).ahrs.calibration_to_store();
        let mut r = 0u32;
        if let Some(a) = m { for i in 0..12 { *mag.add(i) = a[i]; } r |= 1; }
        if let Some(a) = e { for i in 0..12 { *ext.add(i) = a[i]; } r |= 2; }
        r
    }
    #[no_mangle] pub unsafe extern "C" fn larus_navigator_update_pressure(n: *mut Navigator, p: f32) { (*n).update_pressure(p) }
    #[no_mangle] pub unsafe extern "C" fn larus_navigator_update_pitot(n: *mut Navigator, p: f32) { (*n).update_pitot(p) }
    /// Die beiden Kalibrierer liegen ausserhalb (C++-Globals in der mag_calc-Region); Zeiger einsetzen
    #[no_mangle] pub unsafe extern "C" fn larus_navigator_set_calibrators(n: *mut Navigator, a: *mut CompassCalibrator3D, b: *mut CompassCalibrator3D) {
        (*n).ahrs.compass_calibrator = CalField(a);
        (*n).ahrs.external_compass_calibrator = CalField(b);
    }
    pub const CALIBRATOR_SIZE: usize = 2680;
    const _: () = assert!(core::mem::size_of::<CompassCalibrator3D>() <= CALIBRATOR_SIZE);
    const _: () = assert!(core::mem::size_of::<MagCalcData>() == 1408);
    #[no_mangle] pub unsafe extern "C" fn larus_cal_init(c: *mut CompassCalibrator3D, external: bool) { (*c).init_in_place(external) }
    #[no_mangle] pub unsafe extern "C" fn larus_cal_start_learning(c: *mut CompassCalibrator3D) { (*c).start_learning() }
    #[no_mangle] pub unsafe extern "C" fn larus_cal_set_parameters(c: *mut CompassCalibrator3D, p: *const f32, defaults: bool) {
        let a = &*(p as *const [f32; 12]); (*c).set_current_parameters(a, defaults)
    }
    #[no_mangle] pub unsafe extern "C" fn larus_cal_get_parameters(c: *const CompassCalibrator3D) -> *const f32 {
        match (*c).get_current_parameters() { Some(p) => p.as_ptr(), None => ptr::null() }
    }
    #[no_mangle] pub unsafe extern "C" fn larus_cal_is_measured(c: *const CompassCalibrator3D) -> bool { (*c).is_measured() }
    #[no_mangle] pub unsafe extern "C" fn larus_cal_available(c: *const CompassCalibrator3D) -> bool { (*c).available() }
    #[no_mangle] pub unsafe extern "C" fn larus_cal_calculate(c: *mut CompassCalibrator3D, tmp: *mut MagCalcData) -> bool { (*c).calculate_with(&mut *tmp) }
    #[no_mangle] pub unsafe extern "C" fn larus_cal_calibrate(c: *const CompassCalibrator3D, i: *const f32, o: *mut f32) {
        let r = (*c).calibrate(&v3(i)); *o = r.e[0]; *o.add(1) = r.e[1]; *o.add(2) = r.e[2];
    }
    #[no_mangle] pub unsafe extern "C" fn larus_cal_learn(c: *mut CompassCalibrator3D, obs: *const f32, exp: *const f32, heading: f32, right: bool, margin: f32, dist: f32) -> bool {
        (*c).learn(&v3(obs), &v3(exp), heading, right, margin, dist)
    }
    #[no_mangle] pub unsafe extern "C" fn larus_cal_is_plausible(p: *const f32, unit: f32) -> bool { CompassCalibrator3D::is_plausible(&*(p as *const [f32; 12]), unit) }
    /// rotation: 9 Werte zeilenweise
    #[no_mangle] pub unsafe extern "C" fn larus_cal_rotate_parameters(p: *mut f32, rot: *const f32) {
        let mut m = larus_algo::matrix::Matrix3::default();
        for i in 0..3 { for j in 0..3 { m.e[i][j] = *rot.add(i * 3 + j); } }
        CompassCalibrator3D::rotate_parameters(&mut *(p as *mut [f32; 12]), &m)
    }
    /// Zaehler der Rechen-Anforderungen (false / true) seit dem letzten Abruf, danach auf 0
    #[no_mangle] pub unsafe extern "C" fn larus_navigator_take_calc_requests(n: *mut Navigator, which: u32) -> u32 {
        let v = (*n).ahrs.trigger_calls[which as usize]; (*n).ahrs.trigger_calls[which as usize] = 0; v
    }
    /// Kompass-Kalibrierparameter (12 Werte) aus den C++-Globals uebernehmen (nach setup_compass_calibrator_3d)
    #[no_mangle] pub unsafe extern "C" fn larus_navigator_set_compass(n: *mut Navigator, external: bool, p: *const f32, using_defaults: bool) {
        let mut a = [0.0f32; 12];
        for i in 0..12 { a[i] = *p.add(i); }
        if external { (*n).ahrs.external_compass_calibrator.set_current_parameters(&a, using_defaults) }
        else { (*n).ahrs.compass_calibrator.set_current_parameters(&a, using_defaults) }
    }
    /// 36 Werte: TAS IAS gs track euler[3] q[4] vario vario_avg user_wind[3] user_wind_avg[3] eff_vert_acc flight_mode
    /// turn_rate slip pitch G p_alt mag_disturbance air_density nav_induction[3]
    #[no_mangle] pub unsafe extern "C" fn larus_navigator_report(n: *const Navigator, o: *mut f32) {
        let d = (*n).report_data();
        let mut k = 0usize;
        let mut put = |x: f32| { *o.add(k) = x; k += 1; };
        put(d.tas); put(d.ias); put(d.ground_speed); put(d.ground_track);
        put(d.euler.roll); put(d.euler.pitch); put(d.euler.yaw);
        for i in 0..4 { put(d.q[i]); }
        put(d.vario); put(d.vario_average);
        for i in 0..3 { put(d.user_wind[i]); }
        for i in 0..3 { put(d.user_wind_average[i]); }
        put(d.effective_vertical_acceleration); put(d.flight_mode); put(d.turn_rate); put(d.slip_angle); put(d.pitch_angle);
        put(d.g_load); put(d.pressure_altitude); put(d.magnetic_disturbance); put(d.air_density);
        for i in 0..3 { put(d.nav_induction[i]); }
    }
}
