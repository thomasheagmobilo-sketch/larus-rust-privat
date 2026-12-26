//! M9N: gleiche Ergebnisse wie der heutige Treiber `fw4/src/gnss.rs`. Dessen Datei laesst sich nicht einbinden
//! (haengt an der Hardware), deshalb steht hier eine Kopie von `checksum_ok` bis `report_dead` (Stand 26.12.2026).
//! Bekannte Abweichungen (fw4 weicht dort vom C++-Original ab): Laengenfeld wird nicht geprueft, geo_sep saettigt.
#![allow(clippy::all)]
use larus_gnss::{parse, GnssResult};
const FRAME: usize = 100;
const PREAMBLE: u32 = 0x0701_62b5;

fn checksum_ok(b: &[u8; FRAME]) -> bool {
    // sizeof(uBlox_pvt) = 92; Pruefsumme ueber class..payload (ab Byte 2, 92+4 Byte), Ergebnis in Byte 98/99
    let (mut a, mut c) = (0u8, 0u8);
    for i in 2..2 + 92 + 4 { a = a.wrapping_add(b[i]); c = c.wrapping_add(a); }
    a == b[98] && c == b[99]
}
fn u32_at(b: &[u8], o: usize) -> u32 { u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]) }
fn i32_at(b: &[u8], o: usize) -> i32 { u32_at(b, o) as i32 }

/// Ergebnis: 0 = Fix, 1 = kein Fix (fix_flags bit 0 fehlt), 11 = Kopf falsch (GNSS_ERROR_1), 12 = Pruefsumme (GNSS_ERROR_2)
fn fw4_update(c: &mut [u8; 72], data: &[u8; FRAME]) -> u32 {
    if u32_at(data, 0) != PREAMBLE { return 11; }
    if !checksum_ok(data) { c[43] = 0; return 12; }
    let p = &data[6..6 + 92];
    // uBlox_pvt: year 4, month 6, day 7, hour 8, min 9, sec 10, valid 11, tAcc 12, nano 16, fix_type 20, flags 21, flags2 22, num_SV 23,
    // lon 24, lat 28, height_ellip 32, height 36, hAcc 40, vAcc 44, speed 48/52/56, gSpeed 60, gTrack 64, sAcc 68, headAcc 72, pDOP 76
    let fix_type = p[20]; let fix_flags = p[21];
    c[42] = p[23];
    if fix_type == 3 { c[43] |= 1; } else { c[43] &= !1; }
    c[43] &= !0xC0;
    c[43] |= fix_flags & 0xC0;
    let lat = (i32_at(p, 28) as f64) * 1e-7f64;
    let lon = (i32_at(p, 24) as f64) * 1e-7f64;
    let alt = ((i32_at(p, 36) as f64 * 0.001f32 as f64) as f32).to_le_bytes();
    let geo = (((i32_at(p, 32) - i32_at(p, 36)) as f32) * 0.01f32) as i16;
    c[0..8].copy_from_slice(&lat.to_le_bytes());
    c[8..16].copy_from_slice(&lon.to_le_bytes());
    c[16..20].copy_from_slice(&alt);
    let year = (p[4] as u16) | ((p[5] as u16) << 8);
    c[36] = (year % 100) as u8; c[37] = p[6]; c[38] = p[7]; c[39] = p[8]; c[40] = p[9]; c[41] = p[10];
    c[44..48].copy_from_slice(&p[16..20]);
    c[32..36].copy_from_slice(&((u32_at(p, 68) as f32) * 0.001f32).to_le_bytes());
    for i in 0..3 { c[20 + 4 * i..24 + 4 * i].copy_from_slice(&((i32_at(p, 48 + 4 * i) as f32) * 0.001f32).to_le_bytes()); }
    c[48..50].copy_from_slice(&geo.to_le_bytes());
    c[50] = p[76]; c[51] = p[77];
    if fix_flags & 1 == 0 { report_dead(c); 1 } else { 0 }
}

/// report_dead_GNSS: ohne gueltigen Fix Geschwindigkeit, Hoehe, Genauigkeit und Fix-Art auf 0
fn report_dead(c: &mut [u8; 72]) { c[16..36].fill(0); c[43] = 0; }

#[test]
fn m9n_like_fw4() {
    let mut x = 0x9e37_79b9_7f4a_7c15u64;
    let mut next = move || { x ^= x << 13; x ^= x >> 7; x ^= x << 17; x };
    let (mut old, mut new) = ([0u8; 72], [0u8; 72]);
    let mut seen = [0u32; 4];
    for case in 0..200_000 {
        let mut f = [0u8; FRAME];
        for b in f.iter_mut() { *b = next() as u8; }
        f[..6].copy_from_slice(&[0xb5, 0x62, 0x01, 0x07, 92, 0]);
        if case % 3 != 0 { f[6 + 20] = 3; f[6 + 21] |= 1; }
        // Hoehen in einem Bereich, in dem geo_sep_dm in int16 passt
        for o in [32, 36] { let v = (next() % 2_000_000) as i32 - 1_000_000; f[6 + o..10 + o].copy_from_slice(&v.to_le_bytes()); }
        let (mut a, mut c) = (0u8, 0u8);
        for i in 2..98 { a = a.wrapping_add(f[i]); c = c.wrapping_add(a); }
        f[98] = a; f[99] = c;
        match case % 16 { 1 => f[99] ^= 1, 2 => f[3] = 9, 4 => f[20] ^= 0x40, _ => {} }
        let want = fw4_update(&mut old, &f);
        let got = match parse::update(&mut new, &f).result {
            GnssResult::HaveFix => 0, GnssResult::NoFix => 1, GnssResult::Error1 => 11, GnssResult::Error2 => 12, r => panic!("{r:?}"),
        };
        assert_eq!((got, new), (want, old), "Fall {case}");
        seen[if want > 1 { want as usize - 9 } else { want as usize }] += 1;
    }
    assert!(seen.iter().all(|&n| n > 1000), "{seen:?}");
}
