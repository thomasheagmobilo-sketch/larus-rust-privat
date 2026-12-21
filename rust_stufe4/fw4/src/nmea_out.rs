//! NMEA-Ausgabe ohne Heap: `larus_algo::nmea` formatiert in `Vec<u8>`; hier liefert ein kleiner Arena-Allokator (feste 4 KB, nach jeder Zeile
//! zurueckgesetzt) den Speicher. Es gibt also keinen allgemeinen Heap, nur einen festen Puffer. Sendung ueber USART1 (PA9, 115200).
#![allow(static_mut_refs)]
use core::alloc::{GlobalAlloc, Layout};
use crate::hw::{gpio_af, modify, rd, wr, GPIOA, RCC_APB2ENR};

const SZ: usize = 4096;
#[repr(align(8))] struct Buf([u8; SZ]);
static mut BUF: Buf = Buf([0; SZ]);
static mut POS: usize = 0;
#[no_mangle] pub static mut ARENA_PEAK: u32 = 0;
pub struct Arena;
unsafe impl GlobalAlloc for Arena {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        let a = (POS + l.align() - 1) & !(l.align() - 1);
        if a + l.size() > SZ { return core::ptr::null_mut(); }
        POS = a + l.size();
        if POS as u32 > ARENA_PEAK { ARENA_PEAK = POS as u32; }
        BUF.0.as_mut_ptr().add(a)
    }
    unsafe fn dealloc(&self, _p: *mut u8, _l: Layout) {}
}
#[global_allocator] static A: Arena = Arena;
pub fn reset() { unsafe { POS = 0; } }

const USART1: u32 = 0x4001_1000;
pub fn init() {
    modify(RCC_APB2ENR, 0, 1 << 4);
    gpio_af(GPIOA, 9, 7, false, false);
    wr(USART1 + 8, 84_000_000 / 115_200);
    wr(USART1 + 0xC, (1 << 13) | (1 << 3));
}
fn send(l: &[u8]) { #[cfg(feature = "usb")] crate::usb::write(l); for &b in l { while rd(USART1) & 0x80 == 0 {} wr(USART1 + 4, b as u32); } }

fn raw_f32(b: &[u8; 72], o: usize) -> f32 { f32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]) }
fn coords() -> larus_algo::nmea::GnssCoordinates {
    let b = unsafe { &(*(&raw const crate::comm::coordinates)).0 };
    let mut a = [0u8; 8]; a.copy_from_slice(&b[0..8]); let lat = f64::from_le_bytes(a);
    a.copy_from_slice(&b[8..16]); let lon = f64::from_le_bytes(a);
    larus_algo::nmea::GnssCoordinates {
        latitude: lat, longitude: lon, gnss_msl_altitude: raw_f32(b, 16),
        year: b[36], month: b[37], day: b[38], hour: b[39], minute: b[40], second: b[41],
        sats_number: b[42], sat_fix_type: b[43], nano: i32::from_le_bytes([b[44], b[45], b[46], b[47]]),
        geo_sep_dm: i16::from_le_bytes([b[48], b[49]]),
    }
}

/// Je 100-Hz-Zyklus aufrufen: 10 Hz PLARV/PLARA/PLARW, 1 Hz RMC/GGA/PLARB (Zeitplan vereinfacht, nicht aus der C++-NMEA-Aufgabe uebernommen)
pub fn cycle(n: u32) {
    use larus_algo::nmea::*;
    use alloc::vec::Vec;
    let sv = unsafe { &*(&raw const crate::comm::state_vector) };
    let mut p: Vec<u8> = Vec::new();
    if n % 10 == 3 {
        format_plarv(sv[4], sv[5], sv[25], sv[1], sv[24], &mut p); send(&p); reset(); p = Vec::new();
        format_plara(sv[17], sv[18], sv[19], &mut p, true); send(&p); reset(); p = Vec::new();
    }
    if n % 100 == 50 {
        let c = coords();
        format_rmc(&c, sv[2], sv[3], &mut p); send(&p); reset(); p = Vec::new();
        format_gga(&c, &mut p); send(&p); reset(); p = Vec::new();
        format_plarb(unsafe { crate::comm::observations.supply_voltage }, &mut p); send(&p);
    }
    drop(p); reset();
}

/// Selbsttest (Feature nmeatest): gleiche Faelle wie host/nmea_cmp auf USART6
pub fn selftest(n: u32) {
    cases::run_cases(n, &mut |l: &[u8]| { if l.is_empty() { reset(); } for &b in l { crate::hw::putc(b); } });
    crate::hw::puts("NMEATEST FERTIG\r\n");
}

mod cases { include!("../../nmea_cases.rs"); }
