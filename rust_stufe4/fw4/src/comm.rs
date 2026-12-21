//! Kommunikations-Aufgabe (Communicator) der Larus-Firmware in Rust: Organizer/Navigator aus `larus_algo` je 100-Hz-Zyklus,
//! Ablauf wie `Communication/communicator.cpp`. Die Namen der Speicher-Objekte entsprechen der C++-Firmware, damit der
//! Renode-Wiedergabe-Haken (replay.py) sie unveraendert verwenden kann.
#![allow(non_upper_case_globals, static_mut_refs)]
use core::mem::MaybeUninit;
use larus_algo::nav_misc::ParamStore;
use larus_algo::nav_navigator::{GnssCoordinates, GnssType, StateVector};
use larus_algo::nav_organizer::{Conf, DGnssCoordinates, Host, MeasurementData, Organizer};
use larus_algo::vector::Float3Vector;

pub const GNSS_AVAILABLE: u32 = 0x1;
pub const D_GNSS_AVAILABLE: u32 = 0x2;

#[repr(C)]
pub struct Observations {
    pub acc: [f32; 3], pub gyro: [f32; 3], pub mag: [f32; 3],
    pub pitot_pressure: f32, pub static_pressure: f32, pub static_sensor_temperature: f32, pub supply_voltage: f32,
}
#[repr(C, align(8))]
pub struct RawCoordinates(pub [u8; 72]);   // D_GNSS_coordinates_t der C++-Firmware

#[no_mangle] pub static mut observations: Observations = Observations { acc: [0.0; 3], gyro: [0.0; 3], mag: [0.0; 3], pitot_pressure: 0.0, static_pressure: 0.0, static_sensor_temperature: 0.0, supply_voltage: 0.0 };
#[no_mangle] pub static mut coordinates: RawCoordinates = RawCoordinates([0; 72]);
#[no_mangle] pub static mut external_magnetometer: [f32; 3] = [0.0; 3];
#[no_mangle] pub static mut GNSS_new_data_ready: u8 = 0;
#[no_mangle] pub static mut state_vector: [f32; 34] = [0.0; 34];
#[no_mangle] pub static mut system_state: u32 = 0;
#[no_mangle] pub static mut LOGGER_EVENTS: u32 = 0;
#[no_mangle] pub static mut LAST_EVENT: u32 = 0;
/// nicht initialisiert (Renode-RAM ist 0): Wert != 0 ueberschreibt GNSS_CONFIGURATION (Simulator-Hilfe)
#[link_section = ".uninit.GNSS_CFG_OVERRIDE"]
#[no_mangle] pub static mut GNSS_CFG_OVERRIDE: MaybeUninit<f32> = MaybeUninit::uninit();

pub struct FwHost { store: ParamStore }

fn gnss_cfg() -> f32 {
    let o = unsafe { core::ptr::read_volatile(GNSS_CFG_OVERRIDE.as_ptr()) };
    if o >= 1.0 && o <= 4.0 { o } else { crate::config::conf(Conf::GnssConfiguration) }
}

impl Host for FwHost {
    fn config(&self, id: Conf) -> f32 {
        match id {
            Conf::GnssConfiguration => { let o = unsafe { core::ptr::read_volatile(GNSS_CFG_OVERRIDE.as_ptr()) }; if o >= 1.0 && o <= 4.0 { o } else { crate::config::conf(id) } }
            _ => crate::config::conf(id),
        }
    }
    fn write_eeprom_value(&mut self, id: Conf, value: f32) -> bool { crate::config::write_conf(id, value) }
    fn param_store(&mut self) -> &mut ParamStore { &mut self.store }
    fn acc_calibration(&self) -> Option<[f32; 6]> { None }
    fn store_acc_calibration(&mut self, _c: &[f32; 6]) {}
    fn signal_event(&mut self, code: u32) { unsafe { LAST_EVENT = code; LOGGER_EVENTS += 1; } }
    fn system_state(&self) -> u32 { unsafe { core::ptr::read_volatile(&raw const system_state) } }
    fn set_state(&mut self, mask: u32) { unsafe { let p = &raw mut system_state; core::ptr::write_volatile(p, core::ptr::read_volatile(p) | mask); } }
    fn clear_state(&mut self, mask: u32) { unsafe { let p = &raw mut system_state; core::ptr::write_volatile(p, core::ptr::read_volatile(p) & !mask); } }
}

static mut ORG: MaybeUninit<Organizer<FwHost>> = MaybeUninit::uninit();
static mut STATE: Cycle = Cycle { have_first_fix: false, gnss_watchdog: 0, sync10: 10 };
struct Cycle { have_first_fix: bool, gnss_watchdog: u32, sync10: u32 }

fn f32_at(b: &[u8; 72], o: usize) -> f32 { f32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]) }
fn f64_at(b: &[u8; 72], o: usize) -> f64 { let mut a = [0u8; 8]; a.copy_from_slice(&b[o..o + 8]); f64::from_le_bytes(a) }
pub fn dgnss_from_raw(b: &[u8; 72]) -> DGnssCoordinates {
    DGnssCoordinates {
        c: GnssCoordinates {
            gnss_msl_altitude: f32_at(b, 16),
            velocity: Float3Vector::new([f32_at(b, 20), f32_at(b, 24), f32_at(b, 28)]),
            speed_acc: f32_at(b, 32),
            hour: b[39], minute: b[40], second: b[41], sat_fix_type: b[43],
            nano: i32::from_le_bytes([b[44], b[45], b[46], b[47]]),
            rel_pos_heading: f32_at(b, 64),
        },
        latitude: f64_at(b, 0), longitude: f64_at(b, 8),
    }
}
fn meas() -> MeasurementData {
    let o = unsafe { &*(&raw const observations) };
    MeasurementData { acc: Float3Vector::new(o.acc), gyro: Float3Vector::new(o.gyro), mag: Float3Vector::new(o.mag),
                      pitot_pressure: o.pitot_pressure, static_pressure: o.static_pressure }
}
fn org() -> &'static mut Organizer<FwHost> { unsafe { &mut *((&raw mut ORG) as *mut Organizer<FwHost>) } }
fn coords() -> DGnssCoordinates { dgnss_from_raw(unsafe { &(*(&raw const coordinates)).0 }) }

/// Haken fuer Renode: aufgerufen vor `initialize_after_first_measurement` und am Anfang jedes 100-Hz-Zyklus
#[no_mangle] #[inline(never)] pub extern "C" fn larus_replay_init() { unsafe { core::arch::asm!("nop"); } }
#[no_mangle] #[inline(never)] pub extern "C" fn larus_replay_cycle() { unsafe { core::arch::asm!("nop", "nop"); } }

/// `organizer.update_at_100_Hz (observations, system_state, external_magnetometer)`; der Wert `sys` (Register r2) ist der Haken-Eingriffspunkt
#[no_mangle] #[inline(never)]
pub extern "C" fn larus_update_at_100_Hz(o: *mut Organizer<FwHost>, m: *const MeasurementData, sys: u32, x: *const Float3Vector) {
    unsafe { (*o).update_at_100_hz(&*m, sys, &*x) }
}

/// Vor dem ersten Messwert (communicator_runnable bis zur 1-s-Wartezeit)
pub fn init_before() {
    // Aufbau direkt im Zielspeicher (kein 3,8-KB-Temporaerwert auf dem Stack), Felder wie Organizer::new
    use larus_algo::nav_ahrs::AhrsConfig;
    use larus_algo::nav_navigator::{Navigator, NavigatorConfig};
    use larus_algo::nav_organizer::{Attitude, VaDest, VectorAverageCollection};
    use larus_algo::matrix::Matrix3;
    unsafe {
        let p = (&raw mut ORG) as *mut Organizer<FwHost>;
        let h = FwHost { store: ParamStore { mag: None, ext_mag: None, roll: 0.0, pitch: 0.0, yaw: 0.0 } };
        let cfg = NavigatorConfig {
            ahrs: AhrsConfig { ant_slave_down: h.config(Conf::AntSlaveDown), ant_slave_right: h.config(Conf::AntSlaveRight),
                               ant_baselength: h.config(Conf::AntBaselength), gnss_configuration: h.config(Conf::GnssConfiguration) },
            vario_p_tc: h.config(Conf::VarioPTc), vario_tc: h.config(Conf::VarioTc), wind_tc: h.config(Conf::WindTc),
            mean_wind_tc: h.config(Conf::MeanWindTc), vario_int_tc: h.config(Conf::VarioIntTc),
        };
        Navigator::init_at(core::ptr::addr_of_mut!((*p).navigator), cfg);
        core::ptr::addr_of_mut!((*p).host).write(h);
        core::ptr::addr_of_mut!((*p).sensor_mapping).write(Matrix3::default());
        core::ptr::addr_of_mut!((*p).sensor_mapping_valid).write(false);
        core::ptr::addr_of_mut!((*p).fine_tuning_applied).write(false);
        core::ptr::addr_of_mut!((*p).pitot_offset).write(0.0);
        core::ptr::addr_of_mut!((*p).pitot_span).write(0.0);
        core::ptr::addr_of_mut!((*p).accelerometer_offset).write(Float3Vector::default());
        core::ptr::addr_of_mut!((*p).accelerometer_gain).write(Float3Vector::new([1.0, 1.0, 1.0]));
        core::ptr::addr_of_mut!((*p).qnh_offset).write(0.0);
        core::ptr::addr_of_mut!((*p).magnetic_induction_update_counter).write(0);
        core::ptr::addr_of_mut!((*p).system_error_counter).write(0);
        core::ptr::addr_of_mut!((*p).va_dest).write(VaDest::None);
        core::ptr::addr_of_mut!((*p).va_sum).write(Float3Vector::default());
        core::ptr::addr_of_mut!((*p).va_counter).write(0);
        core::ptr::addr_of_mut!((*p).collection).write(VectorAverageCollection::default());
        core::ptr::addr_of_mut!((*p).fine_tune_sensor_attitude_in_progress).write(false);
        core::ptr::addr_of_mut!((*p).acceleration_calibration_time_to_go).write(larus_algo::nav_organizer::ACCELERATION_CALIBRATION_TIMEOUT);
        core::ptr::addr_of_mut!((*p).attitude_in_progress).write(Attitude::Invalid);
        core::ptr::addr_of_mut!((*p).acceleration_sums).write([0.0; 6]);
        core::ptr::addr_of_mut!((*p).acceleration_measurement_complete).write(0);
        core::ptr::addr_of_mut!((*p).acceleration_count_down).write(0);
        core::ptr::addr_of_mut!((*p).samples_outside).write(0);
    }
    let o = org();
    o.initialize_before_measurement();
    let t = gnss_cfg();
    let t = if t >= 1.0 && t <= 4.0 { (t + 0.5) as u32 } else { 1 };
    o.navigator.set_gnss_type(GnssType::from_index(t));
}
/// Nach der 1-s-Wartezeit
pub fn init_after() {
    unsafe { GNSS_new_data_ready = 0; }
    larus_replay_init();
    let c = coords(); let m = meas();
    org().initialize_after_first_measurement(&c, &m);
    unsafe { STATE.sync10 = 10; }
}

fn sys_set(m: u32) { unsafe { let p = &raw mut system_state; core::ptr::write_volatile(p, core::ptr::read_volatile(p) | m); } }
fn sys_clear(m: u32) { unsafe { let p = &raw mut system_state; core::ptr::write_volatile(p, core::ptr::read_volatile(p) & !m); } }

fn report(d: &StateVector) {
    let mut k = 0usize;
    let sv = unsafe { &mut *(&raw mut state_vector) };
    let mut put = |x: f32| { sv[k] = x; k += 1; };
    put(d.ias); put(d.tas); put(d.ground_speed); put(d.ground_track); put(d.vario); put(d.vario_average);
    for i in 0..3 { put(d.user_wind[i]); }
    for i in 0..3 { put(d.user_wind_average[i]); }
    put(d.flight_mode);
    for i in 0..4 { put(d.q[i]); }
    put(d.euler.roll); put(d.euler.pitch); put(d.euler.yaw);
    put(d.effective_vertical_acceleration); put(d.turn_rate); put(d.slip_angle); put(d.pitch_angle); put(d.g_load);
    put(d.pressure_altitude); put(d.air_density); put(d.magnetic_disturbance);
    put(0.0); put(0.0); put(0.0);   // nav_acc_gnss: auch in C++ report_data nicht gefuellt
    for i in 0..3 { put(d.nav_induction[i]); }
}

/// Ein 100-Hz-Zyklus (Rumpf der Hauptschleife des Communicators)
pub fn cycle() {
    larus_replay_cycle();
    let st = unsafe { &mut *(&raw mut STATE) };
    let o = org();
    let new_data = unsafe { let p = &raw mut GNSS_new_data_ready; let v = core::ptr::read_volatile(p) != 0; core::ptr::write_volatile(p, 0); v };
    if new_data {
        sys_set(GNSS_AVAILABLE);
        let c = coords();
        o.update_gnss_data(&c);
        let cfg = gnss_cfg();
        if cfg > 1.0 && cfg != 3.0 { sys_set(D_GNSS_AVAILABLE); }
        if !st.have_first_fix && (c.c.sat_fix_type & 1) != 0 {
            st.have_first_fix = true;
            o.update_magnetic_induction_data(c.latitude, c.longitude);
        }
        st.gnss_watchdog = 0;
    } else if st.gnss_watchdog < 20 {
        st.gnss_watchdog += 1;
    } else {
        unsafe { (*(&raw mut coordinates)).0[43] = 0; }
        sys_clear(GNSS_AVAILABLE | D_GNSS_AVAILABLE);
        if st.gnss_watchdog < 100 { st.gnss_watchdog += 1; if st.gnss_watchdog == 100 { let c = coords(); o.update_gnss_data(&c); } }
    }
    let m = meas();
    o.on_new_pressure_data(m.static_pressure, m.pitot_pressure);
    let xm = unsafe { Float3Vector::new(*(&raw const external_magnetometer)) };
    let sys = unsafe { core::ptr::read_volatile(&raw const system_state) };
    larus_update_at_100_Hz(o as *mut _, &m as *const _, sys, &xm as *const _);
    o.manage_attitude_setup_in_progress(&m.acc);
    st.sync10 -= 1;
    if st.sync10 == 0 {
        st.sync10 = 10;
        let c = coords();
        o.update_at_10hz(&c, &m);
    }
    report(&o.report_data());
}

// ---- Stack-Hochwassermarke (Fuellmuster 0xA5 zwischen Ende des statischen RAMs und dem aktuellen Stackzeiger) ----
extern "C" { static __euninit: u32; }
#[no_mangle] pub static mut STACK_USED_MAX: u32 = 0;
#[no_mangle] pub static mut STACK_FREE_MIN: u32 = 0;
const STACK_TOP: u32 = 0x2002_0000;
pub fn stack_paint() {
    let low = unsafe { &__euninit as *const u32 as u32 };
    let sp: u32; unsafe { core::arch::asm!("mov {}, sp", out(reg) sp); }
    let mut a = low;
    while a + 64 < sp { unsafe { core::ptr::write_volatile(a as *mut u32, 0xA5A5_A5A5); } a += 4; }
}
pub fn stack_scan() {
    let low = unsafe { &__euninit as *const u32 as u32 };
    let mut a = low;
    while a < STACK_TOP && unsafe { core::ptr::read_volatile(a as *const u32) } == 0xA5A5_A5A5 { a += 4; }
    unsafe { STACK_USED_MAX = STACK_TOP - a; STACK_FREE_MIN = a - low; }
}
