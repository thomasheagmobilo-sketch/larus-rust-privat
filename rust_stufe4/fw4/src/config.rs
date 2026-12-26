//! Konfiguration im EEPROM (Flash-Seiten 10/11) wie `EEPROM_data_file_implementation.cpp`: ein 32-Bit-Float je Kennung
//! (`configuration()`, `write_EEPROM_value()`), Vorgabewerte (`ensure_EEPROM_parameter_integrity`) und die ini-Datei der SD-Karte.
#![allow(static_mut_refs)]
use crate::flash::InternalFlash;
use larus_algo::nav_organizer::Conf;
use larus_eeprom::{recover_and_initialize_flash, EepromFs, ImportLegacy, LOWEST_UNUSED_EEPROM_ID as N};

mod ini { include!("../../ini_parse.rs"); }
pub use ini::PARAMS;

static mut FS: EepromFs<N> = EepromFs::<N>::new(0, 0);
static mut READY: bool = false;
#[no_mangle] pub static mut CFG_WRITES: u32 = 0;
/// nicht gespeicherte Werte (Seite voll oder Flash-Fehler)
#[no_mangle] pub static mut CFG_WRITE_ERRORS: u32 = 0;

pub fn ready() -> bool { unsafe { READY } }

/// Start: Flash-Wiederherstellung, fehlende Werte mit Vorgaben fuellen. Rueckgabe: false bei Flash-Fehler
pub fn init() -> bool {
    let mut f = InternalFlash;
    unsafe {
        READY = false;
        // Werte im Format der allerersten Firmware werden uebernommen
        let table = PARAMS.each_ref().map(|p| (p.id, p.default));
        // nach einem Flash-Fehler ein zweiter Versuch (C++: ASSERT, Neustart), danach laeuft die Box mit Vorgaben
        let mut ok = false;
        for _ in 0..2 {
            crate::hw::wdt_feed();
            FS = EepromFs::<N>::new(0, 0);
            ok = recover_and_initialize_flash(&mut FS, &mut f, &mut ImportLegacy(&table)).is_ok();
            if ok { break; }
            f.clear_errors();
        }
        if !ok { return false; }
        READY = true;
    }
    ensure_integrity()
}

pub fn read(id: u32) -> Option<f32> {
    if !ready() { return None; }
    let mut w = [0u32; 1];
    if unsafe { FS.retrieve_words(&InternalFlash, id as usize, 1, &mut w) } { Some(f32::from_bits(w[0])) } else { None }
}
/// wie `configuration()`: Float der Groesse 1, sonst direktes 8-Bit-Objekt, sonst 0
pub fn get(id: u32) -> f32 {
    if let Some(v) = read(id) { return v; }
    match unsafe { FS.retrieve_u8(&InternalFlash, id as usize) } { Some((_, b)) => b as f32, None => 0.0 }
}
pub fn write(id: u32, v: f32) -> bool { write_words(id, &[v.to_bits()]) }
fn write_words(id: u32, words: &[u32]) -> bool {
    if !ready() { return false; }
    let mut f = InternalFlash;
    unsafe {
        // Seitenwechsel nur beim Start (recover_and_initialize_flash), wie im Original: das Loeschen eines 128-KB-Sektors haelt die
        // CPU 1 bis 2 s an. 3/4 einer Seite sind beim Start frei; ist sie voll, wird der Wert nicht gespeichert.
        if let Ok(true) = FS.store_slice(&mut f, id as usize, words) { CFG_WRITES += 1; return true; }
        CFG_WRITE_ERRORS += 1;
        crate::hw::puts("CONFIG: nicht gespeichert, Kennung "); crate::hw::put_u32(id); crate::hw::puts("\r\n");
        false
    }
}
/// Mehrwort-Parameter (Kompass- und Beschleunigungskalibrierung), Kennungen wie persistent_data.h
pub const MAG_SENSOR_XFER_MATRIX: u32 = 50;
pub const EXT_MAG_SENSOR_XFER_MATRIX: u32 = 51;
pub const ACCELEROMETER_CALIBRATION: u32 = 53;
pub fn read_block<const L: usize>(id: u32) -> Option<[f32; L]> {
    if !ready() { return None; }
    let mut w = [0u32; L];
    if unsafe { FS.retrieve_words(&InternalFlash, id as usize, L, &mut w) } { Some(w.map(f32::from_bits)) } else { None }
}
pub fn write_block<const L: usize>(id: u32, v: &[f32; L]) -> bool { write_words(id, &v.map(f32::to_bits)) }

/// EEPROM_FILE fuer den Log-Kopf: die aktuellen Saetze hintereinander in Kennungsreihenfolge (wie import_all_data in eine leere Seite)
#[cfg(feature = "sd")]
pub fn dump(out: &mut [u32]) -> usize {
    use larus_eeprom::Flash;
    let mut n = 0;
    if !ready() { return 0; }
    let f = InternalFlash;
    for id in 1..N {
        let Some(node) = (unsafe { FS.node_of(id) }) else { continue };
        let size = ((f.read(node) >> 8) & 0xff) as usize;
        if size == 0 || size == 0xff || n + size > out.len() { continue; }
        for k in 0..size { out[n] = f.read(node + k); n += 1; }
    }
    n
}
fn ensure_integrity() -> bool {
    for p in PARAMS.iter() { if read(p.id).is_none() && !write(p.id, p.default) { return false; } }
    let mut value = 0.0f32;
    if let Some(v) = read(40) { value = v; }
    if read(40).is_some() && !(value >= 1.0 && value <= 4.0) && !write(40, 1.0) { return false; }
    if let Some(v) = read(41) { value = v; }
    if !(value >= 0.5) { if !write(41, 1.0) { return false; } }
    true
}

/// Organizer-Konfiguration; ohne Flash-Start (Wiedergabe-Betrieb) die festen Vorgaben
fn map(id: Conf) -> (u32, f32) {
    match id {
        Conf::SensTiltRoll => (1, 0.0), Conf::SensTiltPitch => (2, 0.0), Conf::SensTiltYaw => (3, 0.0),
        Conf::PitotOffset => (4, 0.0), Conf::PitotSpan => (5, 1.0), Conf::QnhOffset => (6, 0.0),
        Conf::VarioTc => (30, 2.0), Conf::VarioIntTc => (31, 30.0), Conf::WindTc => (32, 5.0), Conf::MeanWindTc => (33, 30.0),
        Conf::VarioPTc => (35, 3.0),
        Conf::GnssConfiguration => (40, 1.0), Conf::AntBaselength => (41, 1.0), Conf::AntSlaveDown => (42, 0.0), Conf::AntSlaveRight => (43, 0.0),
    }
}
pub fn conf(id: Conf) -> f32 { let (eid, default) = map(id); if ready() { get(eid) } else { default } }
/// ohne Flash-Start (Wiedergabe) wird nichts gespeichert, aber Erfolg gemeldet wie bisher
pub fn write_conf(id: Conf, v: f32) -> bool { if ready() { write(map(id).0, v) } else { true } }

#[cfg(feature = "sd")]
extern "C" {
    fn larus_ini_open(name: *const u8) -> i32;
    fn larus_ini_getc() -> i32;
    fn larus_ini_close();
    fn larus_file_unlink(name: *const u8) -> i32;
    fn larus_file_rename(a: *const u8, b: *const u8) -> i32;
}
#[cfg(feature = "sd")]
pub fn rotate_compass(old_angles: &[f32; 3], new_angles: &[f32; 3]) {
    let mut s = larus_algo::nav_misc::ParamStore { mag: read_block(MAG_SENSOR_XFER_MATRIX), ext_mag: None, roll: 0.0, pitch: 0.0, yaw: 0.0 };
    let before = s.mag;
    larus_algo::nav_misc::rotate_stored_compass_calibration(old_angles, new_angles, &mut s);
    if let Some(m) = &s.mag { if s.mag != before { let _ = write_block(MAG_SENSOR_XFER_MATRIX, m); } }
}
/// `larus_sensor_config.ini` von der Karte lesen und anwenden; bei Erfolg in `.ini.used` umbenennen (wie uSD_handler.cpp).
/// Rueckgabe: Datei war vorhanden und vollstaendig angewendet
#[cfg(feature = "sd")]
pub fn read_ini_from_sd() -> bool {
    const NAME: &[u8] = b"larus_sensor_config.ini\0";
    if unsafe { larus_ini_open(NAME.as_ptr()) } != 0 { return false; }
    let angles = || Some([read(1)?, read(2)?, read(3)?]);
    let old_angles = angles();
    // -1 = Dateiende, -2 = Lesefehler: dann ist nur ein Teil angewendet, die Datei bleibt fuer den naechsten Start stehen
    let mut read_error = false;
    let used = ini::read_init_file(|| { let c = unsafe { larus_ini_getc() }; if c == -2 { read_error = true; } if c < 0 { None } else { Some(c as u8) } },
                                   &mut |id| read(id), &mut |id, v| write(id, v));
    let used = used && !read_error;
    if read_error { crate::hw::puts("ini: Lesefehler, Datei bleibt\r\n"); }
    unsafe { larus_ini_close(); }
    // neue Einbaulage: die gespeicherte Kompass-Matrix muss mitdrehen (uSD_handler.cpp)
    if let (Some(a), Some(b)) = (old_angles, angles()) { rotate_compass(&a, &b); }
    if used {
        unsafe { larus_file_unlink(b"larus_sensor_config.ini.used\0".as_ptr()); larus_file_rename(NAME.as_ptr(), b"larus_sensor_config.ini.used\0".as_ptr()); }
    }
    used
}

#[cfg(feature = "cfgtest")]
extern "C" { fn larus_file_put(name: *const u8, p: *const u8, n: u32) -> i32; }
#[cfg(feature = "cfgtest")]
#[no_mangle] pub static mut CFGTEST_RESULT: u32 = 0;
#[cfg(feature = "cfgtest")]
pub fn reopen() { unsafe { FS = EepromFs::<N>::new(0, 0); READY = false; } let _ = init(); }
/// Selbsttest (Feature cfgtest): Vorgaben, ini lesen, Umbenennen, Neustart des Dateisystems
#[cfg(feature = "cfgtest")]
pub fn selftest() {
    use crate::hw::{put_hex, puts, put_u32};
    let mut fail = 0u32;
    let mut chk = |ok: bool, what: &str| { if !ok { fail += 1; puts("FEHLER: "); puts(what); puts("\r\n"); } };
    chk(crate::sd::init(), "sd");
    chk(init(), "init");
    chk(conf(Conf::VarioTc) == 2.0 && conf(Conf::WindTc) == 5.0 && conf(Conf::PitotSpan) == 1.0 && conf(Conf::GnssConfiguration) == 1.0, "Vorgaben");
    let ini_text = b"# Test\r\nVario_TC = 3\r\n  Wind_TC=7\r\nSensTilt_Roll = 10\r\nPitot_Offset = -12.5\r\nHorizBlockUntil = 2027-05-07\r\nMean_Wind_TC = abc\r\nVario_TCx = 9\r\n";
    chk(unsafe { larus_file_put(b"larus_sensor_config.ini\0".as_ptr(), ini_text.as_ptr(), ini_text.len() as u32) } == 0, "ini schreiben");
    chk(read_ini_from_sd(), "ini gelesen");
    chk(conf(Conf::VarioTc) == 3.0 && conf(Conf::WindTc) == 7.0, "Zeitkonstanten");
    chk(conf(Conf::PitotOffset) == -12.5, "Pitot");
    let roll = conf(Conf::SensTiltRoll);
    chk((roll - 10.0 * core::f32::consts::PI / 180.0).abs() < 1e-6, "Winkel");
    chk(conf(Conf::MeanWindTc) == 30.0 && conf(Conf::VarioIntTc) == 30.0, "unveraendert");
    chk(get(34).to_bits() == ((2027u32 << 16) | (5 << 8) | 7), "HorizBlockUntil");
    chk(!read_ini_from_sd(), "ini nur einmal (umbenannt)");
    // Neustart: Dateisystem neu aus dem Flash aufbauen
    unsafe { FS = EepromFs::<N>::new(0, 0); READY = false; }
    chk(init(), "neustart");
    chk(conf(Conf::VarioTc) == 3.0 && conf(Conf::PitotOffset) == -12.5 && get(34).to_bits() == ((2027u32 << 16) | (5 << 8) | 7), "Werte nach Neustart");
    crate::comm::calibration_selftest(&mut chk);
    puts("CFGTEST Schreibzugriffe "); put_u32(unsafe { CFG_WRITES }); puts(" roll="); put_hex(roll.to_bits()); puts("\r\n");
    puts(if fail == 0 { "CFGTEST OK\r\n" } else { "CFGTEST FEHLER\r\n" });
    unsafe { CFGTEST_RESULT = if fail == 0 { 1 } else { 2 }; }
}
