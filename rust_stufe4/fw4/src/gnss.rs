//! u-blox NAV-PVT ueber USART3 + DMA1 Strom 1 (Kanal 4), Typ M9N (100-Byte-Rahmen), wie `GNSS_driver.cpp` / `Drivers/Custom/GNSS.cpp::update`
//! (Original GPL-3, Dr. Klaus Schaefer; diese Bearbeitung nur lokal). Schreibt in das C++-kompatible Koordinatenfeld `comm::coordinates`.
//! F9P/X20D (172/168-Byte-Rahmen mit RELPOSNED) sind NICHT umgesetzt.
use crate::comm;
use crate::hw::{gpio_af, millis, modify, rd, wr, GPIOD, RCC_APB1ENR};
use core::sync::atomic::{AtomicU32, Ordering};

const USART3: u32 = 0x4000_4800;
const DMA1: u32 = 0x4002_6000;
const S1: u32 = DMA1 + 0x10 + 0x18;
pub const FRAME: usize = 100;
const PREAMBLE: u32 = 0x0701_62b5;

static HALF: AtomicU32 = AtomicU32::new(0);
static FULL: AtomicU32 = AtomicU32::new(0);
static mut RX: [u8; FRAME] = [0; FRAME];

#[no_mangle] pub static mut GNSS_FRAMES: u32 = 0;
#[no_mangle] pub static mut GNSS_ERRORS: u32 = 0;
#[no_mangle] pub static mut GNSS_TIMEOUTS: u32 = 0;
static mut ARM_MS: u32 = 0;
static HALF_MS: AtomicU32 = AtomicU32::new(0);
/// GNSS_driver.cpp: NEXT_PACKET_DELAY bis zum halben Rahmen, danach HALF_DATA_PACKET_TIMEOUT_MS bis zum ganzen
const NEXT_PACKET_MS: u32 = 250;
const HALF_PACKET_MS: u32 = 25;

pub fn init() {
    modify(RCC_APB1ENR, 0, 1 << 18);
    gpio_af(GPIOD, 8, 7, false, false);
    gpio_af(GPIOD, 9, 7, false, true);
    wr(USART3 + 8, 42_000_000 / 115_200);
    wr(USART3 + 0xC, (1 << 13) | (1 << 3) | (1 << 2));   // UE, TE, RE
    unsafe { cortex_m::peripheral::NVIC::unmask(stm32_metapac::Interrupt::DMA1_STREAM1); }
}

fn arm() {
    wr(S1, 0);
    let mut n = 0u32; while rd(S1) & 1 != 0 { n += 1; if n > 100_000 { break; } }
    wr(DMA1 + 8, 0x0F40);                                   // LIFCR Strom 1
    wr(S1 + 8, USART3 + 4);                                 // PAR
    wr(S1 + 0xC, core::ptr::addr_of!(RX) as u32);           // M0AR
    wr(S1 + 4, FRAME as u32);                               // NDTR
    wr(S1, (4 << 25) | (1 << 10) | (1 << 4) | (1 << 3));    // Kanal 4, MINC, TCIE, HTIE
    HALF.store(0, Ordering::Relaxed); FULL.store(0, Ordering::Relaxed);
    // wie HAL_UART_Receive_DMA (__HAL_UART_CLEAR_OREFLAG): SR, dann DR lesen. Sonst liefert ein altes Byte in DR (oder ein
    // stehendes ORE) sofort eine DMA-Anforderung und der ganze Rahmen ist um 1 Byte verschoben.
    let _ = rd(USART3); let _ = rd(USART3 + 4);
    modify(S1, 0, 1);                                       // EN
    modify(USART3 + 0x14, 0, 1 << 6);                       // CR3.DMAR
    unsafe { ARM_MS = millis(); }
}
fn abort() { modify(S1, 1, 0); modify(USART3 + 0x14, 1 << 6, 0); }

#[no_mangle]
pub extern "C" fn DMA1_STREAM1() {
    let lisr = rd(DMA1);
    if lisr & (1 << 10) != 0 { wr(DMA1 + 8, 1 << 10); HALF_MS.store(millis(), Ordering::Relaxed); HALF.fetch_add(1, Ordering::Relaxed); }
    if lisr & (1 << 11) != 0 { wr(DMA1 + 8, 1 << 11); FULL.fetch_add(1, Ordering::Relaxed); }
    if lisr & ((1 << 9) | (1 << 8) | (1 << 6)) != 0 { wr(DMA1 + 8, (1 << 9) | (1 << 8) | (1 << 6)); }
}

fn checksum_ok(b: &[u8; FRAME]) -> bool {
    // sizeof(uBlox_pvt) = 92; Pruefsumme ueber class..payload (ab Byte 2, 92+4 Byte), Ergebnis in Byte 98/99
    let (mut a, mut c) = (0u8, 0u8);
    for i in 2..2 + 92 + 4 { a = a.wrapping_add(b[i]); c = c.wrapping_add(a); }
    a == b[98] && c == b[99]
}
fn u32_at(b: &[u8], o: usize) -> u32 { u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]) }
fn i32_at(b: &[u8], o: usize) -> i32 { u32_at(b, o) as i32 }

/// Ergebnis: 0 = Fix, 1 = kein Fix (fix_flags bit 0 fehlt), 11 = Kopf falsch (GNSS_ERROR_1), 12 = Pruefsumme (GNSS_ERROR_2)
pub fn update(data: &[u8; FRAME]) -> u32 {
    let c = unsafe { &mut (*(&raw mut comm::coordinates)).0 };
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

static mut STATE: u8 = 0;
/// Aufgabenschritt (jeden 100-Hz-Zyklus aufrufen)
pub fn poll() {
    unsafe {
        if STATE == 0 { arm(); STATE = 1; return; }
        if FULL.load(Ordering::Relaxed) != 0 {
            abort();
            let frame = *core::ptr::addr_of!(RX);
            let r = update(&frame);
            GNSS_FRAMES += 1;
            if r >= 11 { GNSS_ERRORS += 1; } else { core::ptr::write_volatile(&raw mut comm::GNSS_new_data_ready, 1); }
            STATE = 0;
            return;
        }
        // Die kurze Frist ab dem halben Rahmen richtet einen verschobenen Empfang wieder aus: er laeuft in die Sendepause
        // zwischen zwei Rahmen. (Vorher 275 ms ab Start: bei 10 Hz nie abgelaufen, die Verschiebung blieb fuer immer.)
        let expired = if HALF.load(Ordering::Relaxed) == 0 { millis().wrapping_sub(ARM_MS) > NEXT_PACKET_MS }
                      else { millis().wrapping_sub(HALF_MS.load(Ordering::Relaxed)) > HALF_PACKET_MS };
        if expired { abort(); GNSS_TIMEOUTS += 1; STATE = 0; }
    }
}
