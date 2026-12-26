//! Kommunikations-Aufgabe (Communicator) der Larus-Firmware in Rust: Organizer/Navigator aus `larus_algo` je 100-Hz-Zyklus,
//! Ablauf wie `Communication/communicator.cpp`. Die Namen der Speicher-Objekte entsprechen der C++-Firmware, damit der
//! Renode-Wiedergabe-Haken (replay.py) sie unveraendert verwenden kann.
#![allow(non_upper_case_globals, static_mut_refs)]
use core::mem::MaybeUninit;
use larus_algo::nav_misc::ParamStore;
use larus_algo::nav_navigator::{GnssCoordinates, GnssType, StateVector};
use larus_algo::nav_organizer::{Command, Conf, DGnssCoordinates, Host, MeasurementData, Organizer};
use larus_gnss::{Receiver, Watchdog};
use larus_algo::vector::Float3Vector;

pub const HORIZON_NOT_AVAILABLE: u32 = 0x10000;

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
/// nicht initialisiert (Renode-RAM ist 0): Wert != 0 ueberschreibt GNSS_CONFIGURATION. Nur im Wiedergabe-Bau: auf echter Hardware
/// ist nicht initialisiertes RAM nach dem Einschalten zufaellig.
#[cfg(feature = "replay")]
#[link_section = ".uninit.GNSS_CFG_OVERRIDE"]
#[no_mangle] pub static mut GNSS_CFG_OVERRIDE: MaybeUninit<f32> = MaybeUninit::uninit();

/// die letzten Ereignisse; mehrere je Zyklus gehen nicht verloren (C++: Queue mit 3 Plaetzen)
pub const EVENTS: usize = 8;
pub static mut EVENT_RING: [u32; EVENTS] = [0; EVENTS];

/// `permanent_data_file` fuer die Kalibrierungen: `store` ist die Arbeitskopie, `saved` der Stand im EEPROM
pub struct FwHost { store: ParamStore, saved: ParamStore }
impl FwHost {
    fn load() -> Self {
        use crate::config::*;
        let s = ParamStore { mag: read_block(MAG_SENSOR_XFER_MATRIX), ext_mag: read_block(EXT_MAG_SENSOR_XFER_MATRIX), roll: 0.0, pitch: 0.0, yaw: 0.0 };
        FwHost { store: s, saved: s }
    }
    /// geaenderte Kompass-Matrizen ins EEPROM (Landung, Lagekalibrierung)
    fn save(&mut self) {
        use crate::config::*;
        let bits = |p: &Option<[f32; 12]>| p.map(|a| a.map(f32::to_bits));
        if bits(&self.store.mag) != bits(&self.saved.mag) { if let Some(p) = &self.store.mag { let _ = write_block(MAG_SENSOR_XFER_MATRIX, p); } }
        if bits(&self.store.ext_mag) != bits(&self.saved.ext_mag) { if let Some(p) = &self.store.ext_mag { let _ = write_block(EXT_MAG_SENSOR_XFER_MATRIX, p); } }
        self.saved = self.store;
    }
}

/// wie `flight_event_queue`: Ereignis fuer den Logger
pub fn signal_event(code: u32) { unsafe { LAST_EVENT = code; EVENT_RING[LOGGER_EVENTS as usize % EVENTS] = code; LOGGER_EVENTS = LOGGER_EVENTS.wrapping_add(1); } }
/// `write_configuration_data_now`: der Logger schreibt die Kopfsaetze samt EEPROM erneut
pub static mut write_configuration_data_now: bool = false;
/// `perform_after_landing_actions`: der Logger schliesst die Datei und beginnt eine neue
pub static mut LANDED: bool = false;
/// Empfaenger laut Konfiguration, beim Start festgelegt
pub fn receiver() -> Receiver { unsafe { STATE.receiver } }

fn gnss_cfg() -> f32 {
    #[cfg(feature = "replay")]
    { let o = unsafe { core::ptr::read_volatile(GNSS_CFG_OVERRIDE.as_ptr()) }; if o >= 1.0 && o <= 4.0 { return o; } }
    crate::config::conf(Conf::GnssConfiguration)
}

impl Host for FwHost {
    fn config(&self, id: Conf) -> f32 {
        match id {
            Conf::GnssConfiguration => gnss_cfg(),
            _ => crate::config::conf(id),
        }
    }
    fn write_eeprom_value(&mut self, id: Conf, value: f32) -> bool { crate::config::write_conf(id, value) }
    fn param_store(&mut self) -> &mut ParamStore {
        // setup_compass_calibrator_3D liest die Einbaulage frisch aus dem EEPROM (fehlend: 0)
        self.store.roll = crate::config::read(1).unwrap_or(0.0);
        self.store.pitch = crate::config::read(2).unwrap_or(0.0);
        self.store.yaw = crate::config::read(3).unwrap_or(0.0);
        &mut self.store
    }
    fn acc_calibration(&self) -> Option<[f32; 6]> { crate::config::read_block(crate::config::ACCELEROMETER_CALIBRATION) }
    fn store_acc_calibration(&mut self, c: &[f32; 6]) { let _ = crate::config::write_block(crate::config::ACCELEROMETER_CALIBRATION, c); }
    fn signal_event(&mut self, code: u32) { signal_event(code); }
    fn system_state(&self) -> u32 { unsafe { core::ptr::read_volatile(&raw const system_state) } }
    fn set_state(&mut self, mask: u32) { unsafe { let p = &raw mut system_state; core::ptr::write_volatile(p, core::ptr::read_volatile(p) | mask); } }
    fn clear_state(&mut self, mask: u32) { unsafe { let p = &raw mut system_state; core::ptr::write_volatile(p, core::ptr::read_volatile(p) & !mask); } }
}

static mut ORG: MaybeUninit<Organizer<FwHost>> = MaybeUninit::uninit();
static mut STATE: Cycle = Cycle { have_first_fix: false, gnss_watchdog: None, sync10: 10, receiver: Receiver::M9n };
/// `receiver`: beim Start gerundeter Empfaengertyp; der Rohwert (z. B. 1.4) entschied sonst anders als der Navigator
struct Cycle { have_first_fix: bool, gnss_watchdog: Option<Watchdog>, sync10: u32, receiver: Receiver }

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
        let h = FwHost::load();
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
    report_horizon_availability();
    let o = org();
    o.initialize_before_measurement();
    let r = Receiver::from_config(gnss_cfg());
    unsafe { STATE.receiver = r; }
    o.navigator.set_gnss_type(GnssType::from_index(r as u32));
}
/// Nach der 1-s-Wartezeit
pub fn init_after() {
    unsafe { (*(&raw mut coordinates)).0[43] = 0; GNSS_new_data_ready = 0; }   // GNSS.clear_sat_fix_type
    crate::gnss::clear_fix();
    larus_replay_init();
    let c = coords(); let m = meas();
    org().initialize_after_first_measurement(&c, &m);
    unsafe { STATE.sync10 = 10; }
}

/// `report_horizon_avalability` (communicator.cpp): Wettbewerbssperre des kuenstlichen Horizonts (HorizBlockUntil, Kennung 34)
fn report_horizon_availability() {
    const HORIZON: u32 = 34;
    const YEAR_2000: f32 = 3.12969516e-34;
    let until = crate::config::read(HORIZON).unwrap_or(0.0).to_bits();
    if until < 2000 * 65536 + 256 + 2 { sys_clear(HORIZON_NOT_AVAILABLE); return; }
    let c = unsafe { &(*(&raw const coordinates)).0 };
    if c[43] & 1 == 0 { sys_set(HORIZON_NOT_AVAILABLE); return; }   // ohne Fix kein Datum
    let date = (c[36] as u32 + 2000) * 65536 + c[37] as u32 * 256 + c[38] as u32;
    if date > until {
        sys_clear(HORIZON_NOT_AVAILABLE);
        let _ = crate::config::write(HORIZON, YEAR_2000);
    } else { sys_set(HORIZON_NOT_AVAILABLE); }
}

/// Ersatz fuer die Aufgabe MAG_CALC (magnetic_matrix_calculator.cpp): die im Kreisflug gesammelten Messungen auswerten.
/// Ohne diesen Aufruf bleibt der Kompass fuer immer bei den Vorgaben.
#[no_mangle] pub static mut COMPASS_CALCULATIONS: u32 = 0;
/// laengste Rechenzeit in Mikrosekunden
#[no_mangle] pub static mut COMPASS_MAX_US: u32 = 0;
fn calculate_compass(o: &mut Organizer<FwHost>) {
    use larus_algo::nav_ahrs::MagCalcData;
    const MAG_CALIBRATION_DONE: u32 = 1;
    const EXT_MAG_CALIBRATION_DONE: u32 = 2;
    static mut TMP: MagCalcData = MagCalcData { solution: [0.0; 16], transposed: [0.0; 160], to_invert: [0.0; 16], mapping: [0.0; 160] };
    let calls = core::mem::take(&mut o.navigator.ahrs.trigger_calls);
    if calls == [0, 0] { return; }
    let t = crate::hw::micros();
    let tmp = unsafe { &mut *(&raw mut TMP) };
    if calls[0] != 0 {
        let ok = o.navigator.ahrs.compass_calibrator.calculate_with(tmp);
        o.host.signal_event(MAG_CALIBRATION_DONE | if ok { 0x100 } else { 0 });
    }
    if calls[1] != 0 {
        let ok = o.navigator.ahrs.external_compass_calibrator.calculate_with(tmp);
        o.host.signal_event(EXT_MAG_CALIBRATION_DONE | if ok { 0x100 } else { 0 });
    }
    unsafe { COMPASS_CALCULATIONS += 1; COMPASS_MAX_US = COMPASS_MAX_US.max(crate::hw::micros().wrapping_sub(t)); }
}

/// Teil von cfgtest: Kalibrierungen und Horizontsperre ueber einen Neustart des EEPROM-Dateisystems
#[cfg(feature = "cfgtest")]
pub fn calibration_selftest(chk: &mut dyn FnMut(bool, &str)) {
    let m: [f32; 12] = [0.1, 1.0, 0.0, 0.0, 0.2, 0.0, 1.0, 0.0, 0.3, 0.0, 0.0, 1.0];
    let a: [f32; 6] = [0.01, 1.0, 0.02, 1.01, 0.03, 0.99];
    let mut h = FwHost::load();
    chk(h.store.mag.is_none() && h.acc_calibration().is_none(), "Kalibrierung anfangs leer");
    chk((h.param_store().roll - 10.0 * core::f32::consts::PI / 180.0).abs() < 1e-6, "Einbaulage im ParamStore");
    h.param_store().mag = Some(m); h.save(); h.store_acc_calibration(&a);
    crate::config::reopen();
    let h = FwHost::load();
    chk(h.store.mag == Some(m) && h.store.ext_mag.is_none() && h.acc_calibration() == Some(a), "Kalibrierung nach Neustart");
    let (a, b) = ([0.0f32; 3], [0.0f32, 0.0, core::f32::consts::FRAC_PI_2]);
    crate::config::rotate_compass(&a, &b);
    let r = FwHost::load().store.mag.unwrap_or([0.0; 12]);
    chk((r[0] - m[0]).abs() > 0.05, "Einbaulage per ini dreht die Kompass-Matrix");
    crate::config::rotate_compass(&b, &a);
    let r = FwHost::load().store.mag.unwrap_or([0.0; 12]);
    chk(r.iter().zip(m.iter()).all(|(x, y)| (x - y).abs() < 1e-5), "zurueckgedreht wie vorher");
    let blocked = || unsafe { system_state } & HORIZON_NOT_AVAILABLE != 0;
    let date = |y: u8, mo: u8, d: u8, fix: u8| unsafe { let c = &mut (*(&raw mut coordinates)).0; c[36] = y; c[37] = mo; c[38] = d; c[43] = fix; };
    date(0, 0, 0, 0); report_horizon_availability(); chk(blocked(), "Horizont gesperrt ohne Fix");
    date(27, 5, 7, 1); report_horizon_availability(); chk(blocked(), "Horizont gesperrt am letzten Tag");
    date(27, 5, 8, 1); report_horizon_availability(); chk(!blocked(), "Horizont frei am Tag danach");
    date(0, 0, 0, 0); report_horizon_availability(); chk(!blocked(), "Sperre im EEPROM aufgehoben");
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

fn configuration_changed() {
    report_horizon_availability();
    unsafe { write_configuration_data_now = true; }
}

/// Ein 100-Hz-Zyklus (Rumpf der Hauptschleife des Communicators)
pub fn cycle() {
    larus_replay_cycle();
    let st = unsafe { &mut *(&raw mut STATE) };
    let o = org();
    let new_data = unsafe { let p = &raw mut GNSS_new_data_ready; let v = core::ptr::read_volatile(p) != 0; core::ptr::write_volatile(p, 0); v };
    let w = st.gnss_watchdog.get_or_insert_with(Watchdog::default).cycle(new_data, st.receiver);
    sys_set(w.set_state);
    if w.clear_fix { unsafe { (*(&raw mut coordinates)).0[43] = 0; } crate::gnss::clear_fix(); }
    sys_clear(w.clear_state);
    if w.update_navigator { let c = coords(); o.update_gnss_data(&c); }
    if new_data && !st.have_first_fix {
        let c = coords();
        if (c.c.sat_fix_type & 1) != 0 {
            st.have_first_fix = true;
            o.update_magnetic_induction_data(c.latitude, c.longitude);
            report_horizon_availability();
        }
    }
    let m = meas();
    o.on_new_pressure_data(m.static_pressure, m.pitot_pressure);
    let xm = unsafe { Float3Vector::new(*(&raw const external_magnetometer)) };
    let sys = unsafe { core::ptr::read_volatile(&raw const system_state) };
    larus_update_at_100_Hz(o as *mut _, &m as *const _, sys, &xm as *const _);

    // externe Befehle, hoechstens einer je Zyklus
    if let Some(command) = unsafe { crate::cmd::COMMANDS.receive() } {
        signal_event(larus_cmd::command_event(command));
        if o.on_command(Command::from_index(command as u32), &coords(), &m) { o.host.save(); configuration_changed(); }
    }
    // neue Einbauwinkel: nicht im Flug, die Merke wartet bis zur Landung
    if !crate::cmd::airborne() && unsafe { core::mem::take(&mut crate::cmd::ORIENTATION_CHANGED) } {
        o.initialize_before_measurement();
        o.initialize_after_first_measurement(&coords(), &m);
        // die mitgedrehte Kompass-Matrix gleich ins EEPROM (sensor_orientation_setup.cpp:103): neue Winkel mit alter Matrix nach
        // einem Ausschalten ergaeben einen falschen Kurs
        o.host.save();
        configuration_changed();
    }
    if o.manage_attitude_setup_in_progress(&m.acc) { o.host.save(); configuration_changed(); }
    calculate_compass(o);
    st.sync10 -= 1;
    if st.sync10 == 0 {
        st.sync10 = 10;
        let c = coords();
        if o.update_at_10hz(&c, &m) { o.host.save(); unsafe { LANDED = true; } }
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
