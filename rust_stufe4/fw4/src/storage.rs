//! Speicher-Teil der Gesamtfirmware (Feature sd): ini lesen, Absturzbericht schreiben, .lrsx-Log mitschreiben.
//! Ablauf wie communicator.cpp, aber vereinfacht: kein eigener Logger-Task und kein Doppelpuffer; `f_write` laeuft in der Hauptschleife.
#![allow(static_mut_refs)]
use alloc::vec::Vec;
use crate::comm;
use crate::hw::{millis, puts, put_u32, rd};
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
}

/// f_sync-Abstand in 100-Hz-Zyklen. C++: U_SD_WRITE_TO_SYNC_FACTOR, "f_sync about every 6s: lost at most that much on power off".
/// Vorher 1000 (10 s); dazu kam, dass vor dem ersten f_sync die ganze Datei verloren war (Absturz nach 6 s: Datei mit 0 Byte).
const SYNC_CYCLES: u32 = 500;

pub struct Storage { log: Option<LogFile>, tried: bool, old_state: u32, events: u32, n: u32 }

/// Nach config::init(), vor dem Organizer: Karte starten, alten Absturz melden, ini anwenden
pub fn start() -> Option<Storage> {
    if !crate::sd::init() { puts("SD fehlt: kein Log, keine ini\r\n"); return None; }
    unsafe {
        if crate::crash::LAST_CRASH_KIND != 0 {
            let d = crate::crash::LAST_CRASH;
            let rc = sdlog::write_crash_report(&d, 0, rd(UID));
            puts("CRASHDUMP geschrieben rc="); put_u32(rc as u32); puts("\r\n");
        }
    }
    if crate::config::read_ini_from_sd() { puts("ini angewendet\r\n"); }
    unsafe { larus_mkdir(b"logger\0".as_ptr()); }
    Some(Storage { log: None, tried: false, old_state: 0, events: 0, n: 0 })
}

impl Storage {
    fn open(&mut self) {
        self.tried = true;
        let b = unsafe { &(*(&raw const comm::coordinates)).0 };
        let t = if b[43] & 1 != 0 { sdlog::unix_time(b[36], b[37], b[38], b[39], b[40], b[41]) } else { 0 };
        let mut name = [0u8; 40];
        name[..7].copy_from_slice(b"logger/");
        let mut base = [0u8; 40];
        let len = sdlog::format_time(&mut base, t, ".lrsx");
        name[7..7 + len].copy_from_slice(&base[..len]);
        // wie uSD_handler.cpp: "Without new GNSS data the time stamp repeats: never overwrite a file." -> _01 .. _99 anhaengen
        // (ohne Fix heisst jede Datei 700101_000000.lrsx; vorher ueberschrieb FA_CREATE_ALWAYS das Log des letzten Starts)
        let stem = 7 + len - 5;
        let mut number = 1u32;
        while number < 100 && unsafe { larus_exists(name.as_ptr()) } == 1 {
            name[stem] = b'_'; name[stem + 1] = b'0' + (number / 10) as u8; name[stem + 2] = b'0' + (number % 10) as u8;
            name[stem + 3..stem + 8].copy_from_slice(b".lrsx"); name[stem + 8] = 0;
            number += 1;
        }
        let end = name.iter().position(|&c| c == 0).unwrap_or(name.len() - 1);
        let mut f = LogFile::open(&name[..end + 1]);
        let uid = [rd(UID), rd(UID + 4), rd(UID + 8), 0];
        let mut ee = [0u32; 256];
        let words = crate::config::dump(&mut ee);
        let state = unsafe { comm::system_state };
        // SHA256 der Firmware wird hier nicht berechnet (Nullen)
        if !sdlog::header(&mut f, uid, &[0; 32], &ee[..words], state) { unsafe { SDLOG_ERRORS += 1; } return; }
        // Kopf sofort sichern: sonst bleibt die Datei bis zum ersten f_sync leer (Verzeichniseintrag mit Laenge 0)
        if unsafe { larus_log_sync() } != 0 { unsafe { SDLOG_ERRORS += 1; } return; }
        self.old_state = state;
        self.log = Some(f);
        puts("Log offen\r\n");
    }

    /// je 100-Hz-Zyklus nach dem Organizer; `new_gnss`: in diesem Zyklus kamen neue GNSS-Daten
    pub fn cycle(&mut self, new_gnss: bool) {
        self.n += 1;
        if !self.tried {
            let fix = unsafe { (*(&raw const comm::coordinates)).0[43] & 1 != 0 };
            if fix || self.n >= 3000 { self.open(); }
            return;
        }
        let Some(f) = self.log.as_mut() else { return };
        let t0 = millis();
        let ok = {
            let mut v: Vec<u32> = Vec::with_capacity(64);
            let state = unsafe { comm::system_state };
            if state != self.old_state { self.old_state = state; append_record(sdlog::SENSOR_STATUS, &[state], &mut v); }
            let obs = unsafe { &*((&raw const comm::observations) as *const [u32; 13]) };
            append_record(sdlog::BASIC_SENSOR_DATA, obs, &mut v);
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
        let ok = ok && (self.n % SYNC_CYCLES != 0 || unsafe { larus_log_sync() } == 0);
        unsafe {
            SDLOG_BYTES = f.bytes;
            SDLOG_MAX_MS = SDLOG_MAX_MS.max(millis().wrapping_sub(t0));
            if !ok { SDLOG_ERRORS += 1; }
        }
        if !ok { puts("Log: Schreibfehler, abgebrochen\r\n"); self.log = None; }
    }
}
