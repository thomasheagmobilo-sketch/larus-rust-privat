//! SD-Karte per SDIO (Abfragebetrieb, 4 Bit) und `diskio` fuer FatFs (C, aus der C++-Firmware). Nur im Simulator geprueft.
#![allow(static_mut_refs)]
use crate::hw::{gpio_af, millis, modify, put_hex, puts, rd, wr, GPIOC, GPIOD, RCC_APB2ENR};

const SDIO: u32 = 0x4001_2C00;
const POWER: u32 = SDIO; const CLKCR: u32 = SDIO + 4; const ARG: u32 = SDIO + 8; const CMD: u32 = SDIO + 0xC;
const RESP1: u32 = SDIO + 0x14; const DTIMER: u32 = SDIO + 0x24; const DLEN: u32 = SDIO + 0x28; const DCTRL: u32 = SDIO + 0x2C;
const STA: u32 = SDIO + 0x34; const ICR: u32 = SDIO + 0x38; const FIFO: u32 = SDIO + 0x80;

static mut RCA: u32 = 0;
static mut SDHC: bool = false;
static mut READY: bool = false;
static mut SECTORS: u32 = 0;
#[no_mangle] pub static mut SD_STATUS: u32 = 0;

fn command(idx: u32, arg: u32, resp: u32) -> Result<(), u32> {
    wr(ICR, 0x5FF);
    wr(ARG, arg);
    wr(CMD, idx | (resp << 6) | (1 << 10));
    let t = millis();
    loop {
        let s = rd(STA);
        if s & (1 << 2) != 0 { wr(ICR, 0x5FF); return Err(2); }          // CTIMEOUT
        if s & (1 << 6) != 0 || (resp == 0 && s & (1 << 7) != 0) { wr(ICR, 0x5FF); return Ok(()); } // CMDREND / CMDSENT
        if s & 1 != 0 && resp == 1 && idx == 41 { wr(ICR, 0x5FF); return Ok(()); }  // R3 hat keine CRC
        if s & 1 != 0 { wr(ICR, 0x5FF); return Err(1); }                 // CCRCFAIL
        if millis().wrapping_sub(t) > 500 { return Err(3); }
    }
}

pub fn init() -> bool {
    modify(RCC_APB2ENR, 0, 1 << 11);
    for p in 8..=12 { gpio_af(GPIOC, p, 12, false, true); }
    gpio_af(GPIOD, 2, 12, false, true);
    wr(POWER, 3);
    wr(CLKCR, (1 << 8) | 118);              // CLKEN, ca. 400 kHz (Initialisierung)
    crate::hw::delay_ms(2);
    if command(0, 0, 0).is_err() { return false; }
    let sd2 = command(8, 0x1AA, 1).is_ok();
    let mut ocr = 0u32;
    let t = millis();
    loop {
        if command(55, 0, 1).is_err() { return false; }
        let _ = command(41, 0x40FF_8000 | if sd2 { 0 } else { 0 }, 1);
        ocr = rd(RESP1);
        if ocr & (1 << 31) != 0 { break; }
        if millis().wrapping_sub(t) > 1000 { return false; }
    }
    unsafe { SDHC = ocr & (1 << 30) != 0; }
    if command(2, 0, 3).is_err() { return false; }
    if command(3, 0, 1).is_err() { return false; }
    let rca = rd(RESP1) >> 16;
    unsafe { RCA = rca; }
    if command(9, rca << 16, 3).is_err() { return false; }
    // CSD Version 2: C_SIZE = Bits 69:48
    let (r2, r3) = (rd(SDIO + 0x18), rd(SDIO + 0x1C));
    let c_size = ((r2 & 0x3F) << 16) | (r3 >> 16);
    unsafe { SECTORS = (c_size + 1) * 1024; }
    if command(7, rca << 16, 1).is_err() { return false; }
    if command(55, rca << 16, 1).is_err() { return false; }
    if command(6, 2, 1).is_err() { return false; }          // 4-Bit-Bus
    wr(CLKCR, 4 | (1 << 8) | (1 << 11));                      // 48/(4+2) = 8 MHz wie MX_SDIO_SD_Init, CLKEN, WIDBUS = 4 Bit
    if command(16, 512, 1).is_err() { return false; }
    unsafe { READY = true; SD_STATUS = 1; }
    true
}

/// DCRCFAIL, DTIMEOUT, TXUNDERR, RXOVERR, STBITERR: der Block ist nicht gueltig uebertragen
const DATA_ERR: u32 = (1 << 1) | (1 << 3) | (1 << 4) | (1 << 5) | (1 << 9);
fn data_error() -> bool { if rd(STA) & DATA_ERR != 0 { wr(DCTRL, 0); wr(ICR, 0x5FF); true } else { false } }

fn addr(sector: u32) -> u32 { if unsafe { SDHC } { sector } else { sector * 512 } }

fn read_block(sector: u32, out: &mut [u8]) -> bool {
    wr(DTIMER, 0xFFFF_FFFF); wr(DLEN, 512);
    wr(DCTRL, 1 | (1 << 1) | (9 << 4));       // DTEN, Richtung Karte->Host, 512 Byte
    if command(17, addr(sector), 1).is_err() { return false; }
    let t = millis();
    for i in 0..128 {
        while rd(STA) & (1 << 21) == 0 { if data_error() { return false; } if millis().wrapping_sub(t) > 500 { return false; } }
        let w = rd(FIFO);
        out[4 * i..4 * i + 4].copy_from_slice(&w.to_le_bytes());
    }
    while rd(STA) & (1 << 10) == 0 { if data_error() { return false; } if millis().wrapping_sub(t) > 500 { return false; } }
    if data_error() { return false; }
    wr(ICR, 0x5FF);
    true
}
fn write_block(sector: u32, data: &[u8]) -> bool {
    if command(24, addr(sector), 1).is_err() { return false; }
    wr(DTIMER, 0xFFFF_FFFF); wr(DLEN, 512);
    wr(DCTRL, 1 | (9 << 4));                   // DTEN, Richtung Host->Karte
    let t = millis();
    for i in 0..128 {
        while rd(STA) & (1 << 14) == 0 && rd(STA) & (1 << 18) == 0 { if data_error() { return false; } if millis().wrapping_sub(t) > 500 { return false; } }
        wr(FIFO, u32::from_le_bytes([data[4 * i], data[4 * i + 1], data[4 * i + 2], data[4 * i + 3]]));
    }
    while rd(STA) & (1 << 10) == 0 { if data_error() { return false; } if millis().wrapping_sub(t) > 500 { return false; } }
    if data_error() { return false; }
    wr(ICR, 0x5FF);
    // Programmierzeit der Karte abwarten (CMD13, Zustand "tran"). Zeitlimit nach SD-Spezifikation (Schreib-Busy SDHC 250 ms,
    // SDXC 500 ms). Vorher 1000 Abfragen: bei 24 MHz dauert CMD13 samt Antwort nur ca. 7 us -> nach ca. 7-10 ms "Fehler",
    // und ein Schreibfehler beendet das Log fuer den ganzen Flug.
    let rca = unsafe { RCA };
    let t = millis();
    loop {
        if command(13, rca << 16, 1).is_err() { return false; }
        if (rd(RESP1) >> 9) & 0xF == 4 { return true; }
        if millis().wrapping_sub(t) > 500 { return false; }
    }
}

// ---- diskio fuer FatFs ----
#[no_mangle] pub extern "C" fn disk_status(_p: u8) -> u8 { if unsafe { READY } { 0 } else { 1 } }
#[no_mangle] pub extern "C" fn disk_initialize(p: u8) -> u8 {
    if !unsafe { READY } { let _ = init(); }
    disk_status(p)
}
#[no_mangle] pub extern "C" fn get_fattime() -> u32 { (46 << 25) | (12 << 21) | (20 << 16) }
#[no_mangle] pub unsafe extern "C" fn disk_read(_p: u8, buf: *mut u8, sector: u32, count: u32) -> i32 {
    if !READY { return 3; }
    for i in 0..count {
        let b = core::slice::from_raw_parts_mut(buf.add(512 * i as usize), 512);
        if !read_block(sector + i, b) { return 1; }
    }
    0
}
#[no_mangle] pub unsafe extern "C" fn disk_write(_p: u8, buf: *const u8, sector: u32, count: u32) -> i32 {
    if !READY { return 3; }
    for i in 0..count {
        let b = core::slice::from_raw_parts(buf.add(512 * i as usize), 512);
        if !write_block(sector + i, b) { return 1; }
    }
    0
}
#[no_mangle] pub unsafe extern "C" fn disk_ioctl(_p: u8, cmd: u8, buf: *mut core::ffi::c_void) -> i32 {
    match cmd {
        0 => 0,
        1 => { *(buf as *mut u32) = SECTORS; 0 }
        2 => { *(buf as *mut u16) = 512; 0 }
        3 => { *(buf as *mut u32) = 8; 0 }
        _ => 4,
    }
}

extern "C" { fn larus_sd_logtest(records: u32) -> i32; }
#[no_mangle] pub static mut SD_TEST_RESULT: i32 = -1;
pub fn selftest() {
    puts("SD: init ... ");
    if !init() { puts("FEHLER\r\n"); unsafe { SD_TEST_RESULT = -2; } return; }
    puts("ok, Sektoren "); put_hex(unsafe { SECTORS }); puts("\r\n");
    let r = unsafe { larus_sd_logtest(300) };
    unsafe { SD_TEST_RESULT = r; }
    puts("SDTEST rc="); put_hex(r as u32); puts(if r == 0 { " OK\r\n" } else { " FEHLER\r\n" });
}
