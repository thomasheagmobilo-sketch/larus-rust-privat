//! Der 100-Hz-Messzyklus: IMU lesen, Druecke, Navigator, Ausgaben, Log-Saetze in den Zwischenspeicher.
//! C++ hat dafuer eigene Aufgaben mit hoher Prioritaet; die Karte (Logger, WLAN-Verbindung) laeuft dort daneben mit niedriger.
//! Hier ruft der Kartentreiber `poll` auf, solange die Karte beschaeftigt ist (sd.rs): ein langsamer Kartenzugriff haelt die
//! Messung nicht an. Das ist kein Interrupt, der Zyklus laeuft nur an diesen festen Stellen. Er greift selbst nie auf die Karte zu.
#![allow(static_mut_refs)]
use crate::{adc, bluetooth, can_out, cmd, comm, gnss, hw, mic, mti, ms5611, nmea_out, panel, pitot};
use crate::{state_clear, state_set, CYCLES, MS5611_STATIC_AVAILABLE, MTI_SENSOR_AVAILABLE, PITOT_SENSOR_AVAILABLE};
use core::sync::atomic::Ordering;

pub struct Sensors { pub ms: ms5611::Ms5611, pub pitot: pitot::Pitot }
static mut SENSORS: Option<Sensors> = None;
static mut IMU: ([u8; mti::BUF], mti::MtiValues) = ([0; mti::BUF], mti::MtiValues { acc: [0.0; 3], gyro: [0.0; 3], mag: [0.0; 3] });
static mut SEEN: u32 = 0;
static mut COUNT: u32 = 0;
/// die IMU liefert Daten (zwischen `start` und `stop`)
static mut RUNNING: bool = false;
static mut ACTIVE: bool = false;
/// Zyklen, die waehrend eines Kartenzugriffs liefen
#[no_mangle] pub static mut CYCLES_NESTED: u32 = 0;
/// verpasste IMU-Messungen (DRDY-Flanken ohne eigenen Zyklus)
#[no_mangle] pub static mut IMU_MISSED: u32 = 0;

pub fn init(s: Sensors) { unsafe { SENSORS = Some(s); } }
pub fn start(seen: u32) { unsafe { SEEN = seen; RUNNING = true; } }
pub fn active() -> bool { unsafe { ACTIVE } }
pub fn stop() -> u32 { unsafe { RUNNING = false; SEEN } }

/// aus dem Kartentreiber
pub fn poll_nested() { if poll() { unsafe { CYCLES_NESTED += 1; } } else { mic::service(); } }

/// Zyklus rechnen, falls die IMU neue Daten hat
fn poll() -> bool {
    unsafe {
        if !RUNNING || ACTIVE { return false; }
        let edges = mti::DRDY_EDGES.load(Ordering::Relaxed);
        if edges == SEEN { return false; }
        IMU_MISSED += edges.wrapping_sub(SEEN).wrapping_sub(1);
        SEEN = edges;
        ACTIVE = true;
        cycle();
        COUNT = COUNT.wrapping_add(1);
        ACTIVE = false;
    }
    true
}

/// Hauptschleife: auf den naechsten Zyklus warten; false = die IMU liefert nichts mehr
pub fn wait(timeout_ms: u32) -> bool {
    /// so oft hintereinander ohne Flanke lesen, dann gilt die IMU doch als ausgefallen
    const WITHOUT_EDGE: u32 = 3;
    static mut STUCK: u32 = 0;
    let (mut t, n) = (hw::millis(), unsafe { COUNT });
    let mut forced = false;
    loop {
        // der Zyklus kann auch in `background` gelaufen sein (WLAN-Verbindung auf der Karte)
        if poll() || unsafe { COUNT } != n { if !forced { unsafe { STUCK = 0; } } return true; }
        if hw::millis().wrapping_sub(t) >= timeout_ms {
            // DRDY steht noch auf 1, weil nach einem Stau eine weitere Nachricht wartet: dann kommt keine neue Flanke
            if forced || unsafe { STUCK } >= WITHOUT_EDGE || !mti::drdy_line() { unsafe { STUCK = 0; } return false; }
            forced = true;
            unsafe { STUCK += 1; }
            mti::DRDY_EDGES.fetch_add(1, Ordering::Relaxed);
            t = hw::millis();
        }
        crate::background();
        // ein angefangener Mikrofon-Block wird Stueck fuer Stueck weitergerechnet, dazwischen wieder die IMU
        if !mic::busy() { cortex_m::asm::wfi(); }
    }
}

/// Drucksensoren: je 10 ms ein Schritt, wie die eigenen Aufgaben der C++-Firmware
unsafe fn pressures(s: &mut Sensors) {
    if s.ms.poll() { state_set(MS5611_STATIC_AVAILABLE); } else { state_clear(MS5611_STATIC_AVAILABLE); }
    match s.pitot.poll() {
        pitot::PitotResult::Value(p) => { comm::observations.pitot_pressure = p; state_set(PITOT_SENSOR_AVAILABLE); }
        pitot::PitotResult::Failed { available } => { if !available { comm::observations.pitot_pressure = 0.0; state_clear(PITOT_SENSOR_AVAILABLE); } }
    }
    if s.ms.pressure_octapascal > 0 { comm::observations.static_pressure = s.ms.pressure(); comm::observations.static_sensor_temperature = s.ms.temperature(); }
}
/// solange die IMU ausfaellt: Druecke und Spannung alle 10 ms aus den Warteschleifen (crate::background)
pub fn without_imu() {
    static mut LAST: u32 = 0;
    static mut STEPS: u32 = 0;
    unsafe {
        let now = hw::millis();
        if RUNNING || ACTIVE || now.wrapping_sub(LAST) < 10 { return; }
        let Some(s) = SENSORS.as_mut() else { return };
        LAST = now;
        ACTIVE = true;
        pressures(s);
        STEPS = STEPS.wrapping_add(1);
        if STEPS % 10 == 0 { comm::observations.supply_voltage = adc::supply_voltage(); }
        ACTIVE = false;
    }
}

unsafe fn cycle() {
    let Some(s) = SENSORS.as_mut() else { return };
    hw::wdt_feed();
    let (buf, v) = &mut IMU;
    mti::read_data(buf, v);
    state_set(MTI_SENSOR_AVAILABLE);
    comm::observations.acc = v.acc; comm::observations.gyro = v.gyro; comm::observations.mag = v.mag;
    pressures(s);
    if CYCLES % 10 == 0 { comm::observations.supply_voltage = adc::supply_voltage(); }
    CYCLES += 1;
    gnss::poll();
    cmd::service();
    bluetooth::service();
    // Organizer/Navigator: nach 1 s stabiler Messung starten (wie communicator_runnable)
    if CYCLES == 100 { comm::init_after(); nmea_out::start(); bluetooth::start(); }
    if CYCLES > 100 {
        #[cfg(feature = "sd")]
        let new_gnss = comm::GNSS_new_data_ready != 0;
        comm::cycle(); nmea_out::service(); panel::service(); can_out::poll(); can_out::cycle(CYCLES);
        #[cfg(feature = "sd")]
        crate::storage::record(new_gnss);
        #[cfg(feature = "usb")]
        crate::usb::poll();
        if CYCLES % 50 == 0 { comm::stack_scan(); }
    }
    #[cfg(feature = "crashinject")]
    if CYCLES == 600 && crate::crash::LAST_CRASH_KIND == 0 { core::arch::asm!("udf #0"); }
    #[cfg(feature = "hanginject")]
    if CYCLES == 600 && crate::crash::LAST_CRASH_KIND == 0 { hw::puts("HAENGER\r\n"); loop { core::hint::spin_loop(); } }
}
