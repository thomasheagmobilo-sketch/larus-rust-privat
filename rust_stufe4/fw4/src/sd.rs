//! SD-Karte per SDIO (Abfragebetrieb, 4 Bit) und `diskio` fuer FatFs (C, aus der C++-Firmware). Nur im Simulator geprueft.
#![allow(static_mut_refs)]
use crate::hw::{gpio_af, millis, modify, put_hex, puts, rd, wr, GPIOC, GPIOD, RCC_APB2ENR};

const SDIO: u32 = 0x4001_2C00;
const POWER: u32 = SDIO; const CLKCR: u32 = SDIO + 4; const ARG: u32 = SDIO + 8; const CMD: u32 = SDIO + 0xC;
const RESP1: u32 = SDIO + 0x14; const DTIMER: u32 = SDIO + 0x24; const DLEN: u32 = SDIO + 0x28; const DCTRL: u32 = SDIO + 0x2C;
const STA: u32 = SDIO + 0x34; const ICR: u32 = SDIO + 0x38; const FIFO: u32 = SDIO + 0x80;

/// alle statischen Flags loeschen: Bits 0 bis 10, einschliesslich STBITERRC (Bit 9). Ohne dieses Bit bliebe ein Startbitfehler
/// stehen und jeder weitere Block gaelte als fehlerhaft.
const ICR_ALL: u32 = 0x7FF;

static mut RCA: u32 = 0;
static mut SDHC: bool = false;
static mut READY: bool = false;
static mut SECTORS: u32 = 0;
#[no_mangle] pub static mut SD_STATUS: u32 = 0;

fn command(idx: u32, arg: u32, resp: u32) -> Result<(), u32> {
    wr(ICR, ICR_ALL);
    wr(ARG, arg);
    wr(CMD, idx | (resp << 6) | (1 << 10));
    let t = millis();
    loop {
        let s = rd(STA);
        if s & (1 << 2) != 0 { wr(ICR, ICR_ALL); return Err(2); }          // CTIMEOUT
        if s & (1 << 6) != 0 || (resp == 0 && s & (1 << 7) != 0) { wr(ICR, ICR_ALL); return Ok(()); } // CMDREND / CMDSENT
        if s & 1 != 0 && resp == 1 && idx == 41 { wr(ICR, ICR_ALL); return Ok(()); }  // R3 hat keine CRC
        if s & 1 != 0 { wr(ICR, ICR_ALL); return Err(1); }                 // CCRCFAIL
        if millis().wrapping_sub(t) > 500 { return Err(3); }
    }
}

/// Ergebnis eines Anlaufschritts
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum Init { Busy, Ready, NoCard, Failed }
static mut SD2: bool = false;
static mut INIT_START: u32 = 0;

pub fn init() -> bool {
    let mut r = init_start();
    // zwischen den Abfragen ruht der Bus: ein Anlauf mitten im Flug haelt die Messung nicht an
    while r == Init::Busy { crate::hw::wdt_feed(); crate::measure::poll_nested(); r = init_poll(); }
    r == Init::Ready
}
/// Kennung (CID) der zuletzt angemeldeten Karte
static mut CID: [u32; 4] = [0; 4];
/// Neuer Anlauf nach einem Fehler; true nur, wenn es noch dieselbe Karte ist. Eine offene Datei darf nie auf einer anderen landen.
pub fn reconnect_same_card() -> bool {
    let before = unsafe { CID };
    if init() && unsafe { CID } == before { return true; }
    invalidate();
    false
}
/// Karte gilt als abgemeldet, bis ein neuer Anlauf gelingt; Zugriffe scheitern bis dahin sofort statt mit Zeitueberschreitung
pub fn invalidate() { unsafe { READY = false; SD_STATUS = 0; } }
/// false: nicht angemeldet oder nach Fehlern aufgegeben
pub fn ready() -> bool { unsafe { READY } }

/// Anlauf beginnen: Schnittstelle neu starten, CMD0, CMD8. Danach `init_poll` bis zum Ende aufrufen (die Karte braucht dafuer bis zu 1 s).
pub fn init_start() -> Init {
    invalidate();
    modify(RCC_APB2ENR, 0, 1 << 11);
    wr(DCTRL, 0); wr(CLKCR, 0); wr(POWER, 0);
    for p in 8..=12 { gpio_af(GPIOC, p, 12, false, true); }
    gpio_af(GPIOD, 2, 12, false, true);
    wr(POWER, 3);
    wr(CLKCR, (1 << 8) | 118);              // CLKEN, ca. 400 kHz (Initialisierung)
    crate::hw::delay_ms(2);
    if command(0, 0, 0).is_err() { return Init::NoCard; }
    unsafe { SD2 = command(8, 0x1AA, 1).is_ok(); INIT_START = millis(); }
    Init::Busy
}
/// ein Schritt: ACMD41 abfragen; ist die Karte bereit, den Rest des Anlaufs erledigen
pub fn init_poll() -> Init {
    // ohne Antwort auf CMD55 steckt keine Karte
    if command(55, 0, 1).is_err() { return Init::NoCard; }
    // HCS (Bit 30) nur nach beantwortetem CMD8 (SD-Spezifikation 4.2.3)
    let _ = command(41, 0x00FF_8000 | if unsafe { SD2 } { 1 << 30 } else { 0 }, 1);
    let ocr = rd(RESP1);
    if ocr & (1 << 31) != 0 { return if init_finish(ocr) { Init::Ready } else { Init::Failed }; }
    if millis().wrapping_sub(unsafe { INIT_START }) > 1000 { Init::Failed } else { Init::Busy }
}
fn init_finish(ocr: u32) -> bool {
    #[cfg(feature = "cardfail")]
    unsafe { FAULT.1 = false; }
    unsafe { SDHC = ocr & (1 << 30) != 0; }
    if command(2, 0, 3).is_err() { return false; }
    unsafe { CID = [rd(RESP1), rd(SDIO + 0x18), rd(SDIO + 0x1C), rd(SDIO + 0x20)]; }
    if command(3, 0, 1).is_err() { return false; }
    let rca = rd(RESP1) >> 16;
    unsafe { RCA = rca; }
    if command(9, rca << 16, 3).is_err() { return false; }
    // Sektorzahl (f_mkfs) aus dem CSD. Version 2: C_SIZE = Bits 69:48. Version 1 (SDSC): C_SIZE 73:62,
    // C_SIZE_MULT 49:47, READ_BL_LEN 83:80
    let (r1, r2, r3) = (rd(RESP1), rd(SDIO + 0x18), rd(SDIO + 0x1C));
    let sectors = if r1 >> 30 == 0 {
        let c_size = ((r2 & 0x3FF) << 2) | (r3 >> 30);
        (c_size + 1) << (((r3 >> 15) & 7) + 2 + ((r2 >> 16) & 0xF)).saturating_sub(9)
    } else {
        ((((r2 & 0x3F) << 16) | (r3 >> 16)) + 1) * 1024
    };
    unsafe { SECTORS = sectors; }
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
fn data_error() -> bool { if rd(STA) & DATA_ERR != 0 { wr(DCTRL, 0); wr(ICR, ICR_ALL); true } else { false } }

fn addr(sector: u32) -> u32 { if unsafe { SDHC } { sector } else { sector * 512 } }

/// Uebertragungsfehler einzelner Bloecke wiederholen. Danach gilt die Karte als abgemeldet: der Logger baut sie neu auf (storage.rs),
/// und FatFs wartet nicht bei jedem weiteren Zugriff auf Zeitueberschreitungen.
fn with_retry(mut f: impl FnMut() -> bool) -> bool {
    let t = millis();
    for _ in 0..3 {
        crate::hw::wdt_feed();
        crate::measure::poll_nested();      // zwischen zwei Bloecken ruht der Bus
        if f() { return true; }
        unsafe { SD_RETRIES += 1; }
        if millis().wrapping_sub(t) > 1000 || !wait_tran(500) { break; }
    }
    invalidate();
    false
}
/// wiederholte Bloecke
#[no_mangle] pub static mut SD_RETRIES: u32 = 0;

/// bis zum ersten Datenwort (SD-Spezifikation: Lesen hoechstens 100 ms); waehrenddessen kann kein Messzyklus laufen, der FIFO liefe ueber
const READ_MS: u32 = 150;
/// Die Karte darf beim Schreiben lange beschaeftigt sein: der Messzyklus laeuft weiter. C++ wartet 30 s (sd_diskio.c:61); hier genuegt
/// weniger, nach 2 s ist der Zwischenspeicher voll und das Log geht ohnehin in einer neuen Datei weiter.
const WRITE_MS: u32 = 10_000;

fn read_block(sector: u32, out: &mut [u8]) -> bool {
    // Reste eines abgebrochenen Blocks (RXOVERR) wuerden sonst als erste Worte gelesen
    for _ in 0..64 { if rd(STA) & (1 << 21) == 0 { break; } let _ = rd(FIFO); }
    wr(DTIMER, 0xFFFF_FFFF); wr(DLEN, 512);
    wr(DCTRL, 1 | (1 << 1) | (9 << 4));       // DTEN, Richtung Karte->Host, 512 Byte
    if command(17, addr(sector), 1).is_err() { return false; }
    let t = millis();
    for i in 0..128 {
        while rd(STA) & (1 << 21) == 0 { if data_error() { return false; } if millis().wrapping_sub(t) > READ_MS { return false; } }
        let w = rd(FIFO);
        out[4 * i..4 * i + 4].copy_from_slice(&w.to_le_bytes());
    }
    while rd(STA) & (1 << 10) == 0 { if data_error() { return false; } if millis().wrapping_sub(t) > READ_MS { return false; } }
    if data_error() { return false; }
    wr(ICR, ICR_ALL);
    true
}
#[cfg(feature = "cardfail")]
static mut FAULT: (u32, bool) = (0, false);
fn write_block(sector: u32, data: &[u8]) -> bool {
    #[cfg(feature = "cardfail")]
    unsafe { FAULT.0 += 1; if FAULT.0 == 500 { FAULT.1 = true; } if FAULT.1 { return false; } }
    if command(24, addr(sector), 1).is_err() { return false; }
    wr(DTIMER, 0xFFFF_FFFF); wr(DLEN, 512);
    wr(DCTRL, 1 | (9 << 4));                   // DTEN, Richtung Host->Karte
    let t = millis();
    for i in 0..128 {
        while rd(STA) & (1 << 14) == 0 && rd(STA) & (1 << 18) == 0 { if data_error() { return false; } if millis().wrapping_sub(t) > 500 { return false; } }
        wr(FIFO, u32::from_le_bytes([data[4 * i], data[4 * i + 1], data[4 * i + 2], data[4 * i + 3]]));
    }
    // DBCKEND kommt erst, wenn die Karte nicht mehr beschaeftigt ist (RM0090, DPSM "Busy"). Der FIFO ist gefuellt: weiter messen.
    while rd(STA) & (1 << 10) == 0 {
        if data_error() { return false; }
        crate::hw::wdt_feed();
        crate::measure::poll_nested();
        if millis().wrapping_sub(t) > WRITE_MS { return false; }
    }
    if data_error() { return false; }
    wr(ICR, ICR_ALL);
    // Programmierzeit der Karte abwarten (CMD13, Zustand "tran")
    wait_tran(WRITE_MS)
}
fn wait_tran(limit: u32) -> bool {
    let rca = unsafe { RCA };
    let t = millis();
    // Pruefstand: jeder 100. Block braucht 300 ms, wie eine Karte beim internen Aufraeumen
    #[cfg(feature = "slowcard")]
    let hold = unsafe { static mut N: u32 = 0; N += 1; if N % 100 == 0 { 300 } else { 0 } };
    #[cfg(not(feature = "slowcard"))]
    let hold = 0;
    loop {
        if command(13, rca << 16, 1).is_err() { return false; }
        if (rd(RESP1) >> 9) & 0xF == 4 && millis().wrapping_sub(t) >= hold { return true; }
        crate::hw::wdt_feed();
        crate::measure::poll_nested();      // die Karte schreibt noch: Messung weiterlaufen lassen
        if millis().wrapping_sub(t) > limit { return false; }
    }
}

// ---- diskio fuer FatFs ----
#[no_mangle] pub extern "C" fn disk_status(_p: u8) -> u8 { if unsafe { READY } { 0 } else { 1 } }
#[no_mangle] pub extern "C" fn disk_initialize(p: u8) -> u8 {
    if !unsafe { READY } { let _ = init(); }
    disk_status(p)
}
/// Zeitstempel der Dateien: `FAT_time` des letzten PVT-Satzes (fatfs.cpp). Vorher 1.1.1980 (kleinstes FAT-Datum).
#[no_mangle] pub extern "C" fn get_fattime() -> u32 {
    let t = crate::gnss::FAT_TIME.load(core::sync::atomic::Ordering::Relaxed);
    if t != 0 { t } else { (1 << 21) | (1 << 16) }
}
#[no_mangle] pub unsafe extern "C" fn disk_read(_p: u8, buf: *mut u8, sector: u32, count: u32) -> i32 {
    if !READY { return 3; }
    for i in 0..count {
        let b = core::slice::from_raw_parts_mut(buf.add(512 * i as usize), 512);
        if !with_retry(|| read_block(sector + i, b)) { return 1; }
    }
    0
}
#[no_mangle] pub unsafe extern "C" fn disk_write(_p: u8, buf: *const u8, sector: u32, count: u32) -> i32 {
    if !READY { return 3; }
    for i in 0..count {
        let b = core::slice::from_raw_parts(buf.add(512 * i as usize), 512);
        if !with_retry(|| write_block(sector + i, b)) { return 1; }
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
