//! UBX-Rahmen pruefen und in das C++-kompatible Koordinatenfeld schreiben (`Drivers/Custom/GNSS.cpp`).
//! Feld `D_GNSS_coordinates_t` (72 Byte): 0 latitude f64, 8 longitude f64, 16 MSL-Hoehe f32, 20 velocity [f32;3],
//! 32 speed_acc f32, 36 year, 37 month, 38 day, 39 hour, 40 minute, 41 second, 42 SATS, 43 sat_fix_type,
//! 44 nano i32, 48 geo_sep_dm i16, 50 pDOP u16, 52 relPosNED [f32;3], 64 relPosHeading f32, 68 Fuellbytes.
//!
//! Alle Funktionen erwarten mindestens die volle Rahmenlaenge (100 / 72 / 68 / 172 / 168 Byte), sonst `panic`.
//! Wird das Feld ohne Sperre gelesen: die C++-Firmware setzt SAT_HEADING erst nach dem Winkel und loescht es
//! davor; diese Reihenfolge haelt der Compiler hier nicht garantiert ein (normale Speicherzugriffe).
use crate::config::{Receiver, DAHEADING_FRAME, PVT_FRAME, RELPOS_FRAME};
use crate::{CARRIER_SOLUTION_MASK, SAT_FIX, SAT_HEADING};

pub type Coordinates = [u8; 72];

pub const PVT_PREAMBLE: u32 = 0x0701_62b5;
pub const RELPOSNED_PREAMBLE: u32 = 0x3c01_62b5;
pub const DAHEADING_PREAMBLE: u32 = 0x4501_62b5;

const FIX: usize = 43;
const REL_NED: usize = 52;
const REL_HEADING: usize = 64;
const DEG_E5_TO_RAD: f32 = 1.745329252e-7;

/// `GNSS_Result`; die Zahlenwerte sind die aus C++ (sie stehen in den Fehlerereignissen)
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum GnssResult { HaveFix = 0, NoFix = 1, Error1 = 2, Error2 = 3, Error3 = 4, Error4 = 5, Error5 = 6, Error6 = 7 }

impl GnssResult {
    pub fn is_error(self) -> bool { self >= GnssResult::Error1 }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Decoded {
    pub result: GnssResult,
    /// DOS-FAT-Zeit (`FAT_time`), nur wenn ein PVT-Datensatz gelesen wurde
    pub fat_time: Option<u64>,
    /// Ereigniswort fuer den Logger (`signal_GNSS_log_event`), nur bei falschem PVT-Kopf
    pub log_event: Option<u32>,
}

fn only(result: GnssResult) -> Decoded { Decoded { result, fat_time: None, log_event: None } }

fn u32_at(b: &[u8], o: usize) -> u32 { u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]) }
fn i32_at(b: &[u8], o: usize) -> i32 { u32_at(b, o) as i32 }
fn put_f32(c: &mut Coordinates, o: usize, v: f32) { c[o..o + 4].copy_from_slice(&v.to_le_bytes()); }

/// `checkSumCheck(data + 2, len)`: Laengenfeld und Fletcher-Pruefsumme
fn checksum_ok(data: &[u8], len: u8) -> bool {
    let b = &data[2..2 + len as usize + 6];
    if b[2] != len || b[3] != 0 { return false; }
    let (mut a, mut c) = (0u8, 0u8);
    for &x in &b[..len as usize + 4] { a = a.wrapping_add(x); c = c.wrapping_add(a); }
    a == b[len as usize + 4] && c == b[len as usize + 5]
}

/// `GNSS_type::clear_sat_fix_type`
pub fn clear_sat_fix_type(c: &mut Coordinates) { c[FIX] = 0; }

/// `GNSS_type::clear_heading`: fuer einen verstummten Heading-Empfaenger
pub fn clear_heading(c: &mut Coordinates) {
    c[FIX] &= !SAT_HEADING;
    put_f32(c, REL_HEADING, 0.0);
}

/// NAV-PVT (100 Byte), `GNSS_type::update`
pub fn update(c: &mut Coordinates, data: &[u8]) -> Decoded {
    if u32_at(data, 0) != PVT_PREAMBLE {
        // signal_GNSS_log_event: GNSS_LOG = 8
        let event = 8 | (((data[2] as u32) << 8 | data[3] as u32) << 8);
        return Decoded { result: GnssResult::Error1, fat_time: None, log_event: Some(event) };
    }
    if !checksum_ok(data, 92) {
        c[FIX] = 0;
        return only(GnssResult::Error2);
    }
    // uBlox_pvt: year 4, month 6, day 7, hour 8, min 9, sec 10, nano 16, fix_type 20, flags 21, num_SV 23, lon 24,
    // lat 28, height_ellip 32, height 36, speed 48, sAcc 68, pDOP 76
    let p = &data[6..6 + 92];
    let year = u16::from_le_bytes([p[4], p[5]]);
    // int-Arithmetik wie C++, danach vorzeichenrichtig auf 64 Bit
    let fat = ((year as i32 - 1980) << 25)
        .wrapping_add((p[6] as i32) << 21)
        .wrapping_add((p[7] as i32) << 16)
        .wrapping_add((p[8] as i8 as i32) << 11)
        .wrapping_add((p[9] as i8 as i32) << 5)
        .wrapping_add((p[10] as i8 as i32) >> 1);
    let fix_flags = p[21];
    c[42] = p[23];
    if p[20] == 3 { c[FIX] |= SAT_FIX; } else { c[FIX] &= !SAT_FIX; }
    c[FIX] &= !CARRIER_SOLUTION_MASK;
    c[FIX] |= fix_flags & CARRIER_SOLUTION_MASK;
    c[0..8].copy_from_slice(&(i32_at(p, 28) as f64 * 1e-7).to_le_bytes());
    c[8..16].copy_from_slice(&(i32_at(p, 24) as f64 * 1e-7).to_le_bytes());
    put_f32(c, 16, (i32_at(p, 36) as f64 * 0.001f32 as f64) as f32);
    // float -> int16 wie auf dem Cortex-M4: nach int32 (gesaettigt), davon die unteren 16 Bit
    let geo = (i32_at(p, 32).wrapping_sub(i32_at(p, 36)) as f32 * 0.01) as i32 as i16;
    c[48..50].copy_from_slice(&geo.to_le_bytes());
    c[50..52].copy_from_slice(&p[76..78]);
    c[36] = (year % 100) as u8;
    c[37..42].copy_from_slice(&p[6..11]);
    c[44..48].copy_from_slice(&p[16..20]);
    put_f32(c, 32, u32_at(p, 68) as f32 * 0.001);
    for i in 0..3 { put_f32(c, 20 + 4 * i, i32_at(p, 48 + 4 * i) as f32 * 0.001); }

    let result = if fix_flags & 1 == 0 {
        // report_dead_GNSS: Geschwindigkeit, Hoehe, Genauigkeit und Fix-Art auf 0
        c[16..36].fill(0);
        c[FIX] = 0;
        GnssResult::NoFix
    } else {
        GnssResult::HaveFix
    };
    Decoded { result, fat_time: Some(fat as i64 as u64), log_event: None }
}

/// `valid`: Winkel uebernehmen und SAT_HEADING setzen, sonst beides loeschen (Reihenfolge wie C++)
fn set_heading(c: &mut Coordinates, valid: bool, heading_e5_deg: i32) {
    if valid {
        put_f32(c, REL_HEADING, heading_e5_deg as f32 * DEG_E5_TO_RAD);
        c[FIX] |= SAT_HEADING;
    } else {
        clear_heading(c);
    }
}

/// X20D DA-Heading (68 Byte), `GNSS_type::update_delta_X20D`
pub fn update_delta_x20d(c: &mut Coordinates, data: &[u8]) -> Decoded {
    if u32_at(data, 0) != DAHEADING_PREAMBLE {
        c[FIX] &= !SAT_HEADING;
        return only(GnssResult::Error3);
    }
    if !checksum_ok(data, 60) {
        c[FIX] &= !SAT_HEADING;
        return only(GnssResult::Error4);
    }
    // uBlox_DAHEADING: relPosN 8, E 12, D 16, heading 24, flags 56
    let p = &data[6..6 + 60];
    for i in 0..3 { put_f32(c, REL_NED + 4 * i, 0.001 * i32_at(p, 8 + 4 * i) as f32); }
    set_heading(c, u32_at(p, 56) & 0x40 != 0, i32_at(p, 24));
    only(GnssResult::HaveFix)
}

/// Fused multiply-add in f32 (ein einziges Runden), wie `vfma.f32`: GCC zieht im Original (-O3, gnu++14) die
/// Rechnung `0.01f*a + 0.0001f*b` so zusammen. In f64 mit "round to odd", damit nicht doppelt gerundet wird.
pub(crate) fn fma32(a: f32, b: f32, c: f32) -> f32 {
    let p = a as f64 * b as f64; // exakt
    let c = c as f64;
    let mut s = p + c;
    let v = s - p;
    let err = (p - (s - v)) + (c - v);
    if err != 0.0 && s.to_bits() & 1 == 0 {
        let up = (err > 0.0) == (s > 0.0);
        s = f64::from_bits(if up { s.to_bits() + 1 } else { s.to_bits() - 1 });
    }
    s as f32
}

/// RELPOSNED der F9P/F9H (72 Byte), `GNSS_type::update_delta_F9x`
pub fn update_delta_f9x(c: &mut Coordinates, data: &[u8]) -> Decoded {
    if u32_at(data, 0) != RELPOSNED_PREAMBLE {
        c[FIX] &= !SAT_HEADING;
        return only(GnssResult::Error5);
    }
    if !checksum_ok(data, 64) {
        c[FIX] &= !SAT_HEADING;
        return only(GnssResult::Error6);
    }
    // uBlox_relpos_NED: relPosN 8, E 12, D 16 (cm), heading 24, HP N/E/D 32..34 (0,1 mm), flags 60
    let p = &data[6..6 + 64];
    for i in 0..3 {
        let hp = 0.0001 * (p[32 + i] as i8 as f32);
        put_f32(c, REL_NED + 4 * i, fma32(0.01, i32_at(p, 8 + 4 * i) as f32, hp));
    }
    let valid = u32_at(p, 60) & 0x1ff == 0x137;
    set_heading(c, valid, i32_at(p, 24));
    only(if valid { GnssResult::HaveFix } else { GnssResult::NoFix })
}

/// Zwei Datensaetze in einem Puffer (F9P+F9P, X20D), `GNSS_type::update_combined`. Die Reihenfolge ist beliebig;
/// beim ersten Fehler wird abgebrochen, sonst gilt das Ergebnis des zweiten Datensatzes.
/// `receiver` muss `F9pF9p` oder `X20d` sein (sonst `panic`, C++: `ASSERT`).
pub fn update_combined(c: &mut Coordinates, data: &[u8], receiver: Receiver) -> Decoded {
    let (preamble, len, delta): (u32, usize, fn(&mut Coordinates, &[u8]) -> Decoded) = match receiver {
        Receiver::F9pF9p => (RELPOSNED_PREAMBLE, RELPOS_FRAME, update_delta_f9x),
        Receiver::X20d => (DAHEADING_PREAMBLE, DAHEADING_FRAME, update_delta_x20d),
        _ => panic!("update_combined: Empfaenger ohne zweiten Datensatz"),
    };
    if u32_at(data, 0) == preamble {
        let h = delta(c, data);
        if h.result.is_error() { return h; }
        update(c, &data[len..])
    } else {
        let p = update(c, data);
        if p.result.is_error() { return p; }
        let h = delta(c, &data[PVT_FRAME..]);
        Decoded { result: h.result, ..p }
    }
}

/// `GNSS_PVT_data_updated`: darf der Communicator die Daten als neu melden?
pub fn pvt_data_updated(result: GnssResult, receiver: Receiver, buffer: &[u8]) -> bool {
    if result == GnssResult::Error1 || result == GnssResult::Error2 { return false; }
    let preamble = u32_at(buffer, 0);
    let heading_first = (receiver == Receiver::F9pF9p && preamble == RELPOSNED_PREAMBLE)
        || (receiver == Receiver::X20d && preamble == DAHEADING_PREAMBLE);
    !heading_first || !result.is_error()
}
