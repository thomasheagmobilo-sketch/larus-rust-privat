//! Speicher-Teil der Gesamtfirmware (Feature sd): ini lesen, Absturzbericht schreiben, .lrsx-Log mitschreiben.
//! Ablauf wie uSD_handler.cpp, aber vereinfacht: kein eigener Logger-Task und kein Doppelpuffer; `f_write` laeuft in der Hauptschleife.
//! Nach einem Kartenfehler wird die Karte wie in `recover_card` neu angemeldet und eine neue Datei begonnen, in Schritten je Zyklus.
//! Sperre zur WLAN-Verbindung (fatfs_lock): beim Loggen gehoert die Karte dem Logger (`logging_active`), waehrend einer
//! Uebertragung (`LINK_LOCK`) wartet er.
#![allow(static_mut_refs)]
use alloc::vec::Vec;
use larus_link::Flags;
use crate::comm;
use crate::hw::{millis, puts, put_u32, rd};
use crate::sd::{self, Init};
use crate::sdlog::{self, LogFile};
use larus_algo::persistent::append_record;


#[no_mangle] pub static mut SDLOG_BYTES: u32 = 0;
#[no_mangle] pub static mut SDLOG_ERRORS: u32 = 0;
/// nach einem Schreibfehler doch noch ordentlich geschlossene Dateien
#[no_mangle] pub static mut SDLOG_SAVED: u32 = 0;
/// laengste Dauer eines Log-Schreibzugriffs in ms (Zyklus = 10 ms)
#[no_mangle] pub static mut SDLOG_MAX_MS: u32 = 0;

extern "C" {
    fn larus_log_sync() -> i32;
    fn larus_mkdir(name: *const u8) -> i32;
    fn larus_exists(name: *const u8) -> i32;
    fn larus_unmount();
    fn larus_link_stat(name: *const u8, is_dir: *mut u8) -> i32;
    fn larus_file_put(name: *const u8, p: *const u8, n: u32) -> i32;
}

/// f_sync-Abstand in ms. C++: U_SD_WRITE_TO_SYNC_FACTOR, "f_sync about every 6s: lost at most that much on power off".
/// Vorher 1000 (10 s); dazu kam, dass vor dem ersten f_sync die ganze Datei verloren war (Absturz nach 6 s: Datei mit 0 Byte).
const SYNC_MS: u32 = 5000;

/// so viele Fehlschlaege hintereinander (ohne erfolgreiches f_sync dazwischen) beenden das Log, wie im Original
const LOG_FAILURE_LIMIT: u32 = 5;
/// Pause vor dem neuen Anlauf nach einem Fehler; ohne Karte seltener fragen
const RETRY_MS: u32 = 2_000;
const NO_CARD_MS: u32 = 5_000;
/// SD_FULL_RETRY_ITERATIONS
const SD_FULL_RETRY_MS: u32 = 10_000;

/// die globalen Flags aus uSD_handler.cpp
pub static mut FLAGS: Flags = Flags { airborne: false, logging_active: false, logging_paused_by_user: false,
    logging_force_start: false, logging_stopped_sd_full: false, logger_directory_created: false, crash_pending: false };
/// `sd_card_mounted`
pub static mut MOUNTED: bool = false;
/// die WLAN-Verbindung haelt die Karte
pub static mut LINK_LOCK: bool = false;
/// der Logger arbeitet gerade (seine Kartenzugriffe koennen in Warteschleifen fuehren)
pub static mut BUSY: bool = false;

#[derive(Clone, Copy, PartialEq, Eq)]
enum State {
    /// Karte bereit, keine Datei offen: auf den ersten Fix warten (der Dateiname ist die GNSS-Zeit)
    Ready,
    Logging,
    /// bis zum Zeitpunkt warten, dann neuer Anlauf
    Pause { since: u32, ms: u32 },
    Init,
    /// aufgegeben (LOG_FAILURE_LIMIT)
    Dead,
}
pub struct Storage {
    state: State, log: Option<LogFile>, failures: u32, synced: u32, opened: u32, full_since: Option<u32>, was_airborne: bool,
    /// der erste Fix war schon da (uSD_handler.cpp:632 wartet nur einmal): danach geht das Log auch ohne Fix in einer neuen Datei weiter
    had_fix: bool,
}
/// Zahl der begonnenen Log-Dateien
#[no_mangle] pub static mut SDLOG_FILES: u32 = 0;

/// Nach config::init(), vor dem Organizer: Karte starten, alten Absturz melden, ini anwenden
/// (die ini wirkt nur beim Start, deshalb hier bis zu 3 Anlaeufe; danach versucht es `cycle` weiter)
pub fn start() -> Storage {
    let mut s = Storage { state: State::Ready, log: None, failures: 0, synced: 0, opened: 0, full_since: None, was_airborne: false, had_fix: false };
    if !(0..3).any(|_| sd::init()) {
        puts("SD fehlt: vorerst kein Log, keine ini\r\n");
        s.pause(NO_CARD_MS);
        return s;
    }
    let after_crash = crate::crash::unplanned_pending(); // vor card_ready: das schreibt und loescht den Bericht
    card_ready();
    crate::update::from_card(after_crash);
    let _ = crate::update::digest();   // einmal rechnen, solange die 100-Hz-Schleife noch nicht laeuft
    // Freiplatz jetzt zaehlen: ohne gueltiges FSINFO liest f_getfree die ganze FAT (Sekunden). Danach merkt FatFs sich den Wert,
    // und die Pruefung vor jeder neuen Log-Datei haelt die 100-Hz-Schleife nicht an.
    let _ = crate::link::has_room_for_logging();
    if crate::config::read_ini_from_sd() { puts("ini angewendet\r\n"); }
    s
}
use crate::hw::unique_id as uid;
/// Karte ist (wieder) da: ausstehenden Absturzbericht schreiben, Ordner anlegen
fn card_ready() {
    if let Some(d) = crate::crash::pending_for_writing() {
        let rc = sdlog::write_crash_report(&d, crate::crash::Snapshot::load().filter(|_| d.kind != 4).as_ref(), uid()[0]);
        // erst loeschen, wenn die Datei auf der Karte steht
        if rc == 0 { crate::crash::written(); }
        puts("CRASHDUMP geschrieben rc="); put_u32(rc as u32); puts("\r\n");
    }
    unsafe {
        FLAGS.logger_directory_created = larus_mkdir(b"logger\0".as_ptr()) == 0;
        FLAGS.logging_stopped_sd_full = false;   // vielleicht eine andere Karte
        // "sensor.readings" (nur eine Datei): statt NMEA die Sensorwerte im Klartext (uSD_handler.cpp)
        let mut is_dir = 0u8;
        crate::nmea_out::DUMP_REQUESTED = larus_link_stat(b"sensor.readings\0".as_ptr(), &mut is_dir) == 0 && is_dir == 0;
        MOUNTED = true;
    }
    crate::panel::card(true);   // bis zum ersten Schreibzugriff (uSD_handler.cpp:532)
}

impl Storage {
    fn pause(&mut self, ms: u32) { self.state = State::Pause { since: millis(), ms }; }
    /// Schreibfehler: Datei wenn moeglich schliessen, Karte abmelden, spaeter neu anlaufen
    fn failed(&mut self) {
        unsafe { RECORDING = false; }
        if let Some(mut f) = self.log.take() {
            // nach einem Fehler ist die Karte abgemeldet und das Schliessen scheiterte sofort: dieselbe Karte noch einmal anmelden,
            // damit Laenge und Verzeichniseintrag stimmen (sonst fehlen bis zu SYNC_MS)
            if (sd::ready() || sd::reconnect_same_card()) && f.close() { unsafe { SDLOG_SAVED += 1; } }
        }
        unsafe { SDLOG_ERRORS += 1; larus_unmount(); FLAGS.logging_active = false; MOUNTED = false; }
        crate::panel::card(false);
        sd::invalidate();
        self.failures += 1;
        if self.failures >= LOG_FAILURE_LIMIT { puts("Log: aufgegeben\r\n"); self.state = State::Dead; }
        else { puts("Log: Fehler, neuer Anlauf\r\n"); self.pause(RETRY_MS); }
    }
    /// ohne Schreibfehler verloren (ein Zugriff der Verbindung schlug fehl): abmelden und neu anlaufen
    fn lost(&mut self) {
        unsafe { larus_unmount(); MOUNTED = false; }
        crate::panel::card(false);
        sd::invalidate();
        self.full_since = None;
        self.pause(NO_CARD_MS);
    }
    /// Rest des Zwischenspeichers schreiben (flexible_log_file_implementation.cpp:31), dann schliessen
    fn close_log(&mut self) -> bool {
        unsafe { RECORDING = false; }
        let Some(mut f) = self.log.take() else { return true };
        let written = drain(&mut f);
        let closed = f.close() || (sd::reconnect_same_card() && f.close());
        unsafe { FLAGS.logging_active = false; }
        written && closed
    }
    /// Datei ordentlich schliessen (Landung, Pause durch den Nutzer)
    fn finish(&mut self) {
        self.state = State::Ready;
        if !self.close_log() { self.failed(); }
    }
    /// verlangter Neustart (crash::user_reset): Log schliessen, der Karte wie im Original 100 ms Zeit lassen (uSD_helpers.cpp:319).
    /// Nur aus der Hauptschleife, nie mitten in einem Kartenzugriff.
    pub fn shutdown(&mut self) -> ! {
        unsafe { BUSY = true; }
        let _ = self.close_log();
        unsafe { larus_unmount(); }
        let t = millis();
        while millis().wrapping_sub(t) < 100 { cortex_m::asm::wfi(); }
        cortex_m::peripheral::SCB::sys_reset();
    }
    fn init_result(&mut self, r: Init) {
        match r {
            Init::Busy => self.state = State::Init,
            Init::Ready => { puts("SD bereit\r\n"); card_ready(); self.state = State::Ready; }
            Init::NoCard => self.pause(NO_CARD_MS),      // gezogen: kein Fehlschlag
            Init::Failed => self.failed(),
        }
    }
    fn open(&mut self) {
        unsafe { FLAGS.logging_force_start = false; comm::LANDED = false; }
        if !crate::link::has_room_for_logging() {
            unsafe { FLAGS.logging_stopped_sd_full = true; }
            self.full_since = Some(millis());
            return;
        }
        unsafe { FLAGS.logging_stopped_sd_full = false; }
        self.full_since = None;
        let b = unsafe { &(*(&raw const comm::coordinates)).0 };
        let t = sdlog::unix_time(b[36], b[37], b[38], b[39], b[40], b[41]);
        eeprom_dump(t);   // wie uSD_handler.cpp: vor dem Log, ein Fehlschlag haelt das Log nicht auf
        let mut name = [0u8; 40];
        name[..7].copy_from_slice(b"logger/");
        let mut base = [0u8; 40];
        let len = sdlog::format_time(&mut base, t, ".lrsx");
        name[7..7 + len].copy_from_slice(&base[..len]);
        // wie uSD_handler.cpp: "Without new GNSS data the time stamp repeats: never overwrite a file." -> _01 .. _99 anhaengen
        let stem = 7 + len - 5;
        let mut number = 1u32;
        while number < 100 && unsafe { larus_exists(name.as_ptr()) } == 1 {
            name[stem] = b'_'; name[stem + 1] = b'0' + (number / 10) as u8; name[stem + 2] = b'0' + (number % 10) as u8;
            name[stem + 3..stem + 8].copy_from_slice(b".lrsx"); name[stem + 8] = 0;
            number += 1;
        }
        let end = name.iter().position(|&c| c == 0).unwrap_or(name.len() - 1);
        let f = LogFile::open(&name[..end + 1]);
        let opened = f.is_open();
        self.log = Some(f);
        if !opened { self.failed(); return; }
        // ab jetzt sammelt `record`; der erste Satz ist der Kopf (uSD_handler.cpp:773 setzt den Merker vor dem Oeffnen genau einmal)
        unsafe { HEAD = 0; TAIL = 0; OVERRUN = false; comm::write_configuration_data_now = true; RECORDING = true; }
        // Kopf beim naechsten Durchlauf sofort sichern: sonst bleibt die Datei bis zum ersten f_sync leer (Verzeichniseintrag mit Laenge 0)
        self.synced = millis().wrapping_sub(SYNC_MS);
        self.opened = millis();
        self.state = State::Logging;
        unsafe { FLAGS.logging_active = true; SDLOG_FILES += 1; }
        puts("Log offen\r\n");
    }

    /// aus der Hauptschleife: Zwischenspeicher auf die Karte schreiben, Datei oeffnen und schliessen
    pub fn cycle(&mut self) {
        unsafe { BUSY = true; }
        self.step();
        unsafe { BUSY = false; }
    }
    fn step(&mut self) {
        if crate::crash::reset_requested() { self.shutdown(); }
        let airborne = crate::cmd::airborne();
        // eine vergessene Pause darf den naechsten Flug nicht kosten
        if airborne && !self.was_airborne && self.state != State::Logging { unsafe { FLAGS.logging_paused_by_user = false; } }
        self.was_airborne = airborne;
        let landed = unsafe { core::mem::take(&mut comm::LANDED) };
        if unsafe { LINK_LOCK } { return; }
        match self.state {
            State::Logging => {}
            State::Ready => {
                // ohne offene Datei greift niemand auf die Karte zu: das Ziehen meldet nur der Schalter (uSD_handler.cpp:638, 688)
                if !sd::ready() || (!airborne && crate::panel::card_pulled()) { self.lost(); return; }
                // Karte ohne brauchbares Dateisystem: angemeldet bleiben und ohne Zeitgrenze auf "Format" warten (uSD_handler.cpp:591)
                if !unsafe { FLAGS.logger_directory_created } { return; }
                let waiting = unsafe { FLAGS.logging_paused_by_user }
                    || self.full_since.is_some_and(|t| millis().wrapping_sub(t) < SD_FULL_RETRY_MS);
                // wie das Original ohne Zeitgrenze: ohne ersten Fix gibt es keinen Dateinamen; spaeter gilt die letzte Zeit (_01 .. _99)
                self.had_fix |= unsafe { (*(&raw const comm::coordinates)).0[43] & 1 != 0 };
                if !waiting && self.had_fix { self.open(); }
                return;
            }
            State::Pause { since, ms } => { if millis().wrapping_sub(since) >= ms { let r = sd::init_start(); self.init_result(r); } return; }
            State::Init => { let r = sd::init_poll(); self.init_result(r); return; }
            State::Dead => return,
        }
        let Some(f) = self.log.as_mut() else { return };
        let t0 = millis();
        let mut ok = drain(f);
        if ok && f.bytes != 0 && millis().wrapping_sub(self.synced) >= SYNC_MS {
            self.synced = millis();
            crate::panel::card(true);
            ok = unsafe { larus_log_sync() } == 0;
            crate::panel::card(false);
            // nicht schon beim Kopf (uSD_handler.cpp:807: erst nach 5 Puffern): sonst griffe LOG_FAILURE_LIMIT nie
            if ok && millis().wrapping_sub(self.opened) >= SYNC_MS { self.failures = 0; }
        }
        unsafe {
            SDLOG_BYTES = f.bytes;
            SDLOG_MAX_MS = SDLOG_MAX_MS.max(millis().wrapping_sub(t0));
        }
        if !ok { self.failed(); }
        // overrun_detected: Datei schliessen und eine neue beginnen
        else if landed || unsafe { FLAGS.logging_paused_by_user || OVERRUN } { self.finish(); }
    }
}

/// `write_EEPROM_dump`: eeprom/<Zeit>.EEPROM, nur wenn es den Ordner eeprom gibt (im Original scheitert sonst das Oeffnen).
/// Der Text steht vor dem ersten Kartenzugriff in einem festen Puffer: der Messzyklus darf die Arena dabei zuruecksetzen.
fn eeprom_dump(time: u32) {
    use crate::config::*;
    use crate::nmea_out::dump_text::*;
    let mut is_dir = 0u8;
    if unsafe { larus_link_stat(b"eeprom\0".as_ptr(), &mut is_dir) } != 0 || is_dir == 0 { return; }
    let mut base = [0u8; 40];
    let len = sdlog::format_time(&mut base, time, "");
    let mut name = [0u8; 40];
    name[..7].copy_from_slice(b"eeprom/");
    name[7..7 + len].copy_from_slice(&base[..len]);
    let end = 7 + len;
    let params: [EepromParam; PARAMS.len()] = core::array::from_fn(|i| {
        let p = &PARAMS[i];
        EepromParam { name: p.name, angle: p.angle, date: p.id == 34, value: read(p.id) }
    });
    let contents = EepromContents {
        path: &name[..end], firmware_digest: crate::update::digest(), firmware: sdlog::FW_STRING,
        uid: uid(), params: &params,
        mag: read_block(MAG_SENSOR_XFER_MATRIX), ext_mag: read_block(EXT_MAG_SENSOR_XFER_MATRIX),
        acc: read_block(ACCELEROMETER_CALIBRATION), option_bytes: rd(0x1FFF_C000) as u16,
    };
    let mut buf = [0u8; EEPROM_TEXT_MAX];
    let n = {
        let mut v = Vec::with_capacity(EEPROM_TEXT_MAX);
        eeprom_text(&contents, &mut v);
        let n = v.len().min(buf.len());
        buf[..n].copy_from_slice(&v[..n]);
        n
    };
    crate::nmea_out::reset();
    name[end..end + 8].copy_from_slice(b".EEPROM\0");
    if unsafe { larus_file_put(name.as_ptr(), buf.as_ptr(), n as u32) } != 0 { puts("EEPROM-Auszug: Fehler\r\n"); }
}

// ---- Zwischenspeicher zwischen Messzyklus und Karte (C++: Doppelpuffer in flexible_log_file_implementation.cpp) ----
/// Worte; bei rund 2000 Worten je Sekunde reicht er fuer 2 s
const RING: usize = 4096;
static mut WORDS: [u32; RING] = [0; RING];
/// HEAD bewegt nur `record`, TAIL nur `drain`. Beide laufen im Vordergrund, `record` aber auch mitten in einem Schreibzugriff von `drain`.
static mut HEAD: usize = 0;
static mut TAIL: usize = 0;
static mut RECORDING: bool = false;
static mut OVERRUN: bool = false;
/// Log-Saetze gingen verloren, weil die Karte zu lange brauchte
#[no_mangle] pub static mut SDLOG_OVERRUNS: u32 = 0;
/// groesster Fuellstand in Worten
#[no_mangle] pub static mut SDLOG_RING_PEAK: u32 = 0;
struct Recorder { old_state: u32, events: u32 }
static mut REC: Recorder = Recorder { old_state: 0, events: 0 };

/// ganz oder gar nicht: halbe Saetze machten den Rest der Datei unlesbar
fn push(v: &[u32]) {
    unsafe {
        let used = (HEAD + RING - TAIL) % RING;
        if OVERRUN || used + v.len() >= RING {
            if !OVERRUN { OVERRUN = true; SDLOG_OVERRUNS += 1; }
            return;
        }
        for &w in v { WORDS[HEAD] = w; HEAD = (HEAD + 1) % RING; }
        SDLOG_RING_PEAK = SDLOG_RING_PEAK.max((used + v.len()) as u32);
    }
}
fn drain(f: &mut LogFile) -> bool {
    loop {
        // `record` kann waehrend des Schreibens HEAD weiterbewegen, nie in den Bereich TAIL..end hinein
        let (from, head) = unsafe { (TAIL, core::ptr::read_volatile(&raw const HEAD)) };
        if from == head { return true; }
        let end = if head > from { head } else { RING };
        let ok = f.write(unsafe { core::slice::from_raw_parts((&raw const WORDS as *const u32).add(from), end - from) });
        unsafe { TAIL = end % RING; }
        if !ok { return false; }
    }
}

/// aus dem Messzyklus nach dem Organizer (communicator.cpp "write log file"); `new_gnss`: in diesem Zyklus kamen neue GNSS-Daten
pub fn record(new_gnss: bool) {
    // MICROPHONE_DATA: auch ohne Log-Datei leeren, alte Saetze duerfen nicht in der naechsten landen
    let mic = crate::mic::take();
    if !unsafe { RECORDING } { return; }
    let rec = unsafe { &mut REC };
    let state = unsafe { comm::system_state };
    // neue Datei oder neue Konfiguration: Kopfsaetze samt EEPROM
    if unsafe { core::mem::take(&mut comm::write_configuration_data_now) } {
        let mut ee = [0u32; 256];
        let words = crate::config::dump(&mut ee);
        rec.old_state = state;
        push(&sdlog::header(uid(), &crate::update::digest(), &ee[..words], state));
        crate::nmea_out::reset();
    }
    let mut v: Vec<u32> = Vec::with_capacity(64);
    if state != rec.old_state { rec.old_state = state; append_record(sdlog::SENSOR_STATUS, &[state], &mut v); }
    let obs = unsafe { &*((&raw const comm::observations) as *const [u32; 13]) };
    append_record(sdlog::BASIC_SENSOR_DATA, obs, &mut v);
    if state & larus_cmd::EXTERNAL_MAGNETOMETER_AVAILABLE != 0 {
        append_record(sdlog::MAGNETOMETER_DATA, &unsafe { *(&raw const comm::external_magnetometer) }.map(f32::to_bits), &mut v);
    }
    if new_gnss {
        let c = unsafe { &*((&raw const comm::coordinates) as *const [u32; 18]) };
        if (c[10] >> 24) & 3 == 3 { append_record(sdlog::D_GNSS_DATA, c, &mut v); }
        // sizeof(GNSS_coordinates_t) = 56: 52 Byte Daten, wegen der double-Felder aufgefuellt; im Original steht dort relPosNED[0]
        else { append_record(sdlog::GNSS_DATA, &c[..sdlog::GNSS_WORDS], &mut v); }
    }
    let events = unsafe { comm::LOGGER_EVENTS };
    // hoechstens so viele wie im Ring stehen; aeltere waeren ueberschrieben
    if events.wrapping_sub(rec.events) > comm::EVENTS as u32 { rec.events = events.wrapping_sub(comm::EVENTS as u32); }
    while rec.events != events {
        append_record(sdlog::FLIGHT_EVENT, &[unsafe { comm::EVENT_RING[rec.events as usize % comm::EVENTS] }], &mut v);
        rec.events = rec.events.wrapping_add(1);
    }
    push(&v);
    // nach allen anderen Saetzen des Zyklus, wie in communicator.cpp
    for r in mic.into_iter().flatten() {
        v.clear();
        append_record(larus_mic::MICROPHONE_DATA, &r.words(), &mut v);
        push(&v);
    }
    crate::nmea_out::reset();
}
