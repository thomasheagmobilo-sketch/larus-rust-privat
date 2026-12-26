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

const UID: u32 = 0x1FFF_7A10;

#[no_mangle] pub static mut SDLOG_BYTES: u32 = 0;
#[no_mangle] pub static mut SDLOG_ERRORS: u32 = 0;
/// laengste Dauer eines Log-Schreibzugriffs in ms (Zyklus = 10 ms)
#[no_mangle] pub static mut SDLOG_MAX_MS: u32 = 0;

extern "C" {
    fn larus_log_sync() -> i32;
    fn larus_mkdir(name: *const u8) -> i32;
    fn larus_exists(name: *const u8) -> i32;
    fn larus_unmount();
}

/// f_sync-Abstand in 100-Hz-Zyklen. C++: U_SD_WRITE_TO_SYNC_FACTOR, "f_sync about every 6s: lost at most that much on power off".
/// Vorher 1000 (10 s); dazu kam, dass vor dem ersten f_sync die ganze Datei verloren war (Absturz nach 6 s: Datei mit 0 Byte).
const SYNC_CYCLES: u32 = 500;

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
pub struct Storage { state: State, log: Option<LogFile>, failures: u32, old_state: u32, events: u32, sync: u32, full_since: Option<u32>, was_airborne: bool }
/// Zahl der begonnenen Log-Dateien
#[no_mangle] pub static mut SDLOG_FILES: u32 = 0;

/// Nach config::init(), vor dem Organizer: Karte starten, alten Absturz melden, ini anwenden
/// (die ini wirkt nur beim Start, deshalb hier bis zu 3 Anlaeufe; danach versucht es `cycle` weiter)
pub fn start() -> Storage {
    let mut s = Storage { state: State::Ready, log: None, failures: 0, old_state: 0, events: 0, sync: 0, full_since: None, was_airborne: false };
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
fn uid() -> [u32; 4] { [rd(UID), rd(UID + 4), rd(UID + 8), 0] }
/// Karte ist (wieder) da: ausstehenden Absturzbericht schreiben, Ordner anlegen
fn card_ready() {
    if let Some(d) = crate::crash::pending_for_writing() {
        let c = d.date;
        let t = if c[7] & 1 != 0 { sdlog::unix_time(c[0], c[1], c[2], c[3], c[4], c[5]) } else { 0 };
        let rc = sdlog::write_crash_report(&d, t, rd(UID));
        // erst loeschen, wenn die Datei auf der Karte steht
        if rc == 0 { crate::crash::written(); }
        puts("CRASHDUMP geschrieben rc="); put_u32(rc as u32); puts("\r\n");
    }
    unsafe {
        FLAGS.logger_directory_created = larus_mkdir(b"logger\0".as_ptr()) == 0;
        FLAGS.logging_stopped_sd_full = false;   // vielleicht eine andere Karte
        MOUNTED = true;
    }
}

impl Storage {
    fn pause(&mut self, ms: u32) { self.state = State::Pause { since: millis(), ms }; }
    /// Schreibfehler: Datei wenn moeglich schliessen, Karte abmelden, spaeter neu anlaufen
    fn failed(&mut self) {
        if let Some(mut f) = self.log.take() { f.close(); }
        unsafe { SDLOG_ERRORS += 1; larus_unmount(); FLAGS.logging_active = false; MOUNTED = false; }
        sd::invalidate();
        self.failures += 1;
        if self.failures >= LOG_FAILURE_LIMIT { puts("Log: aufgegeben\r\n"); self.state = State::Dead; }
        else { puts("Log: Fehler, neuer Anlauf\r\n"); self.pause(RETRY_MS); }
    }
    /// ohne Schreibfehler verloren (ein Zugriff der Verbindung schlug fehl): abmelden und neu anlaufen
    fn lost(&mut self) {
        unsafe { larus_unmount(); MOUNTED = false; }
        sd::invalidate();
        self.full_since = None;
        self.pause(NO_CARD_MS);
    }
    /// Datei ordentlich schliessen (Landung, Pause durch den Nutzer)
    fn finish(&mut self) {
        let ok = self.log.take().map_or(true, |mut f| f.close());
        unsafe { FLAGS.logging_active = false; }
        self.state = State::Ready;
        if !ok { self.failed(); }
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
        // der Kopf enthaelt die Konfiguration schon, eine aeltere Merke waere ein zweiter Kopf (uSD_handler.cpp:773 setzt sie genau einmal)
        unsafe { comm::write_configuration_data_now = false; }
        let mut f = LogFile::open(&name[..end + 1]);
        let mut ee = [0u32; 256];
        let words = crate::config::dump(&mut ee);
        let state = unsafe { comm::system_state };
        // SHA256 der Firmware wird hier nicht berechnet (Nullen)
        if !sdlog::header(&mut f, uid(), &crate::update::digest(), &ee[..words], state) { self.log = Some(f); self.failed(); return; }
        // Kopf sofort sichern: sonst bleibt die Datei bis zum ersten f_sync leer (Verzeichniseintrag mit Laenge 0)
        if unsafe { larus_log_sync() } != 0 { self.log = Some(f); self.failed(); return; }
        self.old_state = state;
        self.log = Some(f);
        self.sync = 0;
        self.state = State::Logging;
        unsafe { FLAGS.logging_active = true; SDLOG_FILES += 1; }
        puts("Log offen\r\n");
    }

    /// je 100-Hz-Zyklus nach dem Organizer; `new_gnss`: in diesem Zyklus kamen neue GNSS-Daten
    pub fn cycle(&mut self, new_gnss: bool) {
        unsafe { BUSY = true; }
        self.step(new_gnss);
        unsafe { BUSY = false; }
    }
    fn step(&mut self, new_gnss: bool) {
        let airborne = crate::cmd::airborne();
        // eine vergessene Pause darf den naechsten Flug nicht kosten
        if airborne && !self.was_airborne && self.state != State::Logging { unsafe { FLAGS.logging_paused_by_user = false; } }
        self.was_airborne = airborne;
        let landed = unsafe { core::mem::take(&mut comm::LANDED) };
        if unsafe { LINK_LOCK } { return; }
        match self.state {
            State::Logging => {}
            State::Ready => {
                if !sd::ready() { self.lost(); return; }
                let waiting = unsafe { FLAGS.logging_paused_by_user }
                    || self.full_since.is_some_and(|t| millis().wrapping_sub(t) < SD_FULL_RETRY_MS);
                // wie das Original ohne Zeitgrenze: ohne Fix gibt es keinen Dateinamen
                if !waiting && unsafe { (*(&raw const comm::coordinates)).0[43] & 1 != 0 } { self.open(); }
                return;
            }
            State::Pause { since, ms } => { if millis().wrapping_sub(since) >= ms { let r = sd::init_start(); self.init_result(r); } return; }
            State::Init => { let r = sd::init_poll(); self.init_result(r); return; }
            State::Dead => return,
        }
        let Some(f) = self.log.as_mut() else { return };
        let t0 = millis();
        // neue Konfiguration (communicator.cpp `write_configuration`): Kopfsaetze samt EEPROM erneut, vor `v` (setzt die Arena zurueck)
        let mut head = true;
        if unsafe { core::mem::take(&mut comm::write_configuration_data_now) } {
            let mut ee = [0u32; 256];
            let words = crate::config::dump(&mut ee);
            let state = unsafe { comm::system_state };
            self.old_state = state;
            head = sdlog::header(f, uid(), &crate::update::digest(), &ee[..words], state);
        }
        let ok = head && {
            let mut v: Vec<u32> = Vec::with_capacity(64);
            let state = unsafe { comm::system_state };
            if state != self.old_state { self.old_state = state; append_record(sdlog::SENSOR_STATUS, &[state], &mut v); }
            let obs = unsafe { &*((&raw const comm::observations) as *const [u32; 13]) };
            append_record(sdlog::BASIC_SENSOR_DATA, obs, &mut v);
            if state & larus_cmd::EXTERNAL_MAGNETOMETER_AVAILABLE != 0 {
                append_record(sdlog::MAGNETOMETER_DATA, &unsafe { *(&raw const comm::external_magnetometer) }.map(f32::to_bits), &mut v);
            }
            if new_gnss {
                let c = unsafe { &*((&raw const comm::coordinates) as *const [u32; 18]) };
                if (c[10] >> 24) & 3 == 3 { append_record(sdlog::D_GNSS_DATA, c, &mut v); }
                else { append_record(sdlog::GNSS_DATA, &c[..13], &mut v); }
            }
            let events = unsafe { comm::LOGGER_EVENTS };
            // hoechstens so viele wie im Ring stehen; aeltere waeren ueberschrieben
            if events.wrapping_sub(self.events) > comm::EVENTS as u32 { self.events = events.wrapping_sub(comm::EVENTS as u32); }
            while self.events != events {
                append_record(sdlog::FLIGHT_EVENT, &[unsafe { comm::EVENT_RING[self.events as usize % comm::EVENTS] }], &mut v);
                self.events = self.events.wrapping_add(1);
            }
            f.write(&v)
        };
        crate::nmea_out::reset();
        self.sync += 1;
        let mut ok = ok;
        if ok && self.sync >= SYNC_CYCLES {
            self.sync = 0;
            crate::panel::card(true);
            ok = unsafe { larus_log_sync() } == 0;
            crate::panel::card(false);
            if ok { self.failures = 0; }
        }
        unsafe {
            SDLOG_BYTES = f.bytes;
            SDLOG_MAX_MS = SDLOG_MAX_MS.max(millis().wrapping_sub(t0));
        }
        if !ok { self.failed(); }
        else if landed || unsafe { FLAGS.logging_paused_by_user } { self.finish(); }
    }
}
