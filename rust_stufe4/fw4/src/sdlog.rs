//! Log im .lrsx-Format (flexible_log_file) und Absturzbericht (Text) auf der SD-Karte.
//! Satzformat: larus_algo::persistent::append_record (in Stufe 0 gegen flexible_log_file.cpp geprueft); die Saetze eines Zyklus werden
//! in einen kleinen Vec (Arena aus nmea_out, danach zurueckgesetzt) gebaut und mit einem f_write angehaengt.
#![allow(static_mut_refs)]
use alloc::vec::Vec;
use crate::crash::CrashDump;
use crate::hw::{puts, put_hex};
use larus_algo::persistent::append_record;

extern "C" {
    fn larus_log_open(name: *const u8) -> i32;
    fn larus_log_write(p: *const u8, n: u32) -> i32;
    fn larus_log_close() -> i32;
    fn larus_file_put(name: *const u8, p: *const u8, n: u32) -> i32;
}
// Satzarten (flexible_file_format.h)
pub const FILE_FORMAT_VERSION: u32 = 1;
pub const LARUS_DESCRIPTION: u32 = 10;
pub const EEPROM_FILE: u32 = 11;
pub const SENSOR_STATUS: u32 = 14;
pub const FLIGHT_EVENT: u32 = 15;
pub const BASIC_SENSOR_DATA: u32 = 20;
pub const MAGNETOMETER_DATA: u32 = 21;
pub const GNSS_DATA: u32 = 30;
pub const D_GNSS_DATA: u32 = 31;
pub const FLASH_DUMP_SECTION: u32 = 43;
/// eigene Kennung (wie im NMEA-Satz PLARF): frueher stand hier die Version der C++-Firmware, solche Logs waeren falsch zugeordnet worden
pub const FW_STRING: &str = concat!("fw4-", env!("CARGO_PKG_VERSION"));
const _: () = assert!(FW_STRING.len() < 32);

fn words(p: &[u8]) -> impl Iterator<Item = u32> + '_ { p.chunks(4).map(|c| { let mut b = [0u8; 4]; b[..c.len()].copy_from_slice(c); u32::from_le_bytes(b) }) }

pub struct LogFile { ok: bool, pub bytes: u32 }
impl LogFile {
    /// `name` muss mit 0 enden
    pub fn open(name: &[u8]) -> LogFile { LogFile { ok: unsafe { larus_log_open(name.as_ptr()) } == 0, bytes: 0 } }
    pub fn write(&mut self, v: &[u32]) -> bool {
        if !self.ok { return false; }
        crate::panel::card(true);
        let r = unsafe { larus_log_write(v.as_ptr() as *const u8, (v.len() * 4) as u32) };
        crate::panel::card(false);
        if r != 0 { self.ok = false; return false; }
        self.bytes += (v.len() * 4) as u32; true
    }
    pub fn is_open(&self) -> bool { self.ok }
    pub fn close(&mut self) -> bool { let r = unsafe { larus_log_close() } == 0; self.ok = false; r }
}

/// Kopfsaetze wie communicator.cpp: FILE_FORMAT_VERSION, LARUS_DESCRIPTION (Firmware 32 B, Hardware-ID 16 B, SHA256 32 B), EEPROM_FILE, SENSOR_STATUS
pub fn header(uid: [u32; 4], sha: &[u8; 32], eeprom: &[u32], status: u32) -> Vec<u32> {
    let mut v: Vec<u32> = Vec::with_capacity(eeprom.len() + 40);
    append_record(FILE_FORMAT_VERSION, &[1], &mut v);
    let mut desc = [0u8; 80];
    desc[..FW_STRING.len()].copy_from_slice(FW_STRING.as_bytes());
    for (i, u) in uid.iter().enumerate() { desc[32 + 4 * i..36 + 4 * i].copy_from_slice(&u.to_le_bytes()); }
    desc[48..80].copy_from_slice(sha);
    let dw: Vec<u32> = words(&desc).collect();
    append_record(LARUS_DESCRIPTION, &dw, &mut v);
    append_record(EEPROM_FILE, eeprom, &mut v);
    append_record(SENSOR_STATUS, &[status], &mut v);
    v
}

// ---------------- Absturzbericht (Text wie write_pending_crash_report in uSD_helpers.cpp) ----------------
struct Txt { b: [u8; 768], n: usize }
impl Txt {
    fn s(&mut self, s: &str) { for &c in s.as_bytes() { self.b[self.n] = c; self.n += 1; } }
    fn nl(&mut self) { self.s("\r\n"); }
    fn x(&mut self, v: u32) { for i in (0..8).rev() { let d = ((v >> (4 * i)) & 15) as u8; self.b[self.n] = if d < 10 { b'0' + d } else { b'a' + d - 10 }; self.n += 1; } }
    fn dec(&mut self, v: u32) { let mut t = [0u8; 10]; let mut i = 10; let mut v = v; if v == 0 { self.s("0"); return; } while v > 0 { i -= 1; t[i] = b'0' + (v % 10) as u8; v /= 10; } for k in i..10 { self.b[self.n] = t[k]; self.n += 1; } }
    fn line(&mut self, label: &str, v: u32) { self.s(label); self.x(v); self.nl(); }
    fn d2(&mut self, v: u32) { let v = v % 100; self.b[self.n] = b'0' + (v / 10) as u8; self.b[self.n + 1] = b'0' + (v % 10) as u8; self.n += 2; }
}
/// Zeit in Sekunden seit 1970 (Hinnant) aus Datum/Uhrzeit des GNSS
fn days_from_civil(y: i32, m: u32, d: u32) -> i32 {
    let y = if m <= 2 { y - 1 } else { y };
    let era = if y >= 0 { y } else { y - 399 } / 400;
    let yoe = (y - era * 400) as u32;
    let doy = (153 * (if m > 2 { m - 3 } else { m + 9 }) + 2) / 5 + d - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146097 + doe as i32 - 719468
}
fn civil_from_days(z: i32) -> (i32, u32, u32) {
    let z = z + 719468;
    let era = if z >= 0 { z } else { z - 146096 } / 146097;
    let doe = (z - era * 146097) as u32;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    let y = yoe as i32 + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    (if m <= 2 { y + 1 } else { y }, m, d)
}
pub fn unix_time(year2000: u8, month: u8, day: u8, h: u8, mi: u8, s: u8) -> u32 {
    (days_from_civil(2000 + year2000 as i32, month as u32, day as u32) as u32).wrapping_mul(86400) + h as u32 * 3600 + mi as u32 * 60 + s as u32
}
/// Dateiname YYMMDD_HHMMSS (format_time), t = 0 -> 700101_000000
pub fn format_time(t: &mut [u8; 40], time: u32, ext: &str) -> usize {
    let mut x = Txt { b: [0; 768], n: 0 };
    let (y, m, d) = civil_from_days((time / 86400) as i32);
    let s = time % 86400;
    x.d2(y as u32); x.d2(m); x.d2(d); x.s("_"); x.d2(s / 3600); x.d2(s / 60 % 60); x.d2(s % 60); x.s(ext);
    t[..x.n].copy_from_slice(&x.b[..x.n]); t[x.n] = 0; x.n
}
/// Berichtstext: Firmware/Time/Hardware, Quelle/Zeile, Task, Register
pub fn crash_text(d: &CrashDump, time_known: bool, hw_id: u32, out: &mut [u8; 768]) -> usize {
    let mut x = Txt { b: [0; 768], n: 0 };
    x.s("Firmware: "); x.s(FW_STRING); x.nl();
    x.s("Time:     "); x.s(if time_known { "GNSS" } else { "unknown" }); x.nl();
    if d.kind == 5 { x.s("Reboot:   "); x.s(if d.info == 0 { d.source() } else { larus_cmd::RESET_REASON }); x.nl(); }
    x.s("Hardware: "); x.x(hw_id); x.nl();
    x.s(d.source()); x.s(" Line: "); x.dec(d.info); x.nl();
    x.s("Task:     "); x.s("main"); x.nl();
    x.line("IPSR:     ", d.ipsr);
    x.line("PC:       ", d.regs[6]);
    x.line("LR:       ", d.regs[5]);
    x.line("BusFA:    ", d.bfar);
    x.line("MemA:     ", d.mmfar);
    x.line("MemFS:    ", d.cfsr & 0xff);
    x.line("FPU_S:    ", 0);
    x.line("UsgFS:    ", d.cfsr >> 16);
    x.line("HardFS:   ", d.hfsr);
    out[..x.n].copy_from_slice(&x.b[..x.n]); x.n
}
/// schreibt <Zeit>.CRASHDUMP bzw. .REBOOT; Rueckgabe 0 = ok
pub fn write_crash_report(d: &CrashDump, time: u32, hw_id: u32) -> i32 {
    let mut name = [0u8; 40]; format_time(&mut name, time, if d.kind == 5 { ".REBOOT" } else { ".CRASHDUMP" });
    let mut buf = [0u8; 768]; let n = crash_text(d, time != 0, hw_id, &mut buf);
    unsafe { larus_file_put(name.as_ptr(), buf.as_ptr(), n as u32) }
}

/// `write_reboot_report`: <Zeit>.REBOOT sofort schreiben (der Bericht im RAM ueberlebt eine neue Firmware nicht)
pub fn write_reboot_report(reason: &str) {
    let c = unsafe { &(*(&raw const crate::comm::coordinates)).0 };
    let t = if c[43] & 1 != 0 && c[36] != 0 { unix_time(c[36], c[37], c[38], c[39], c[40], c[41]) } else { 0 };
    let mut name = [0u8; 40];
    format_time(&mut name, t, ".REBOOT");
    let mut x = Txt { b: [0; 768], n: 0 };
    x.s("Firmware: "); x.s(FW_STRING); x.nl();
    x.s("Time:     "); x.s(if t != 0 { "GNSS" } else { "unknown" }); x.nl();
    x.s("Reboot:   "); x.s(reason); x.nl();
    x.s("Hardware: "); x.x(crate::hw::rd(0x1FFF_7A10)); x.nl();
    if unsafe { larus_file_put(name.as_ptr(), x.b.as_ptr(), x.n as u32) } != 0 { puts("REBOOT-Bericht: Fehler\r\n"); }
}

// ---------------- Selbsttest ----------------
#[cfg(feature = "logtest")]
fn w(c: u32, k: u32) -> u32 { c.wrapping_mul(0x9E37_79B1) ^ k.wrapping_mul(0x85EB_CA6B) ^ 0x1234 }
#[cfg(feature = "logtest")]
#[no_mangle] pub static mut LOGTEST_RESULT: i32 = -1;
#[cfg(feature = "logtest")]
pub fn selftest() {
    puts("LOGTEST: SD init ... ");
    if !crate::sd::init() { puts("FEHLER\r\n"); return; }
    puts("ok\r\n");
    let mut f = LogFile::open(b"logger/260101_120000.lrsx\0");
    let uid = [0x1111_1111, 0x2222_2222, 0x3333_3333, 0x4444_4444];
    let mut sha = [0u8; 32]; for (i, b) in sha.iter_mut().enumerate() { *b = (i * 7 + 1) as u8; }
    let ee: [u32; 8] = core::array::from_fn(|i| w(0, i as u32));
    f.write(&header(uid, &sha, &ee, 0x299));
    crate::nmea_out::reset();
    for c in 1..=60u32 {
        let mut v: Vec<u32> = Vec::with_capacity(400);
        let b: [u32; 13] = core::array::from_fn(|k| w(c, k as u32));
        append_record(BASIC_SENSOR_DATA, &b, &mut v);
        if c % 10 == 0 {
            let g: [u32; 13] = core::array::from_fn(|k| w(c, 100 + k as u32)); append_record(GNSS_DATA, &g, &mut v);
        }
        if c % 20 == 0 {
            let g: [u32; 18] = core::array::from_fn(|k| w(c, 200 + k as u32)); append_record(D_GNSS_DATA, &g, &mut v);
        }
        if c % 25 == 0 { append_record(FLIGHT_EVENT, &[w(c, 300)], &mut v); }
        if c == 30 { let big: [u32; 300] = core::array::from_fn(|k| w(c, 400 + k as u32)); append_record(FLASH_DUMP_SECTION, &big, &mut v); }
        if c == 40 { append_record(SENSOR_STATUS, &[0x219], &mut v); }
        f.write(&v);
        crate::nmea_out::reset();
    }
    let ok = f.close();
    puts("LOGTEST Datei "); crate::hw::put_u32(f.bytes); puts(" Byte, close "); puts(if ok { "ok" } else { "FEHLER" }); puts("\r\n");
    // Absturzbericht mit festen Werten
    let mut d = CrashDump { kind: 2, regs: [1, 2, 3, 4, 5, 0x0800_1235, 0x0800_2468, 0x0100_0000], sp: 0x2001_FF00, ipsr: 3,
        cfsr: 0x0001_0082, hfsr: 0x4000_0000, mmfar: 0x2000_1234, bfar: 0xE000_0000, ms: 777, info: 42, ..crate::crash::blank() };
    d.set_file("src/storage.rs");
    let t = unix_time(26, 12, 20, 11, 30, 59);
    let r = write_crash_report(&d, t, 0xA1B2_C3D4);
    puts("LOGTEST Crashbericht rc="); put_hex(r as u32); puts("\r\n");
    unsafe { LOGTEST_RESULT = if ok && r == 0 { 0 } else { 1 }; }
    puts("LOGTEST FERTIG\r\n");
}
