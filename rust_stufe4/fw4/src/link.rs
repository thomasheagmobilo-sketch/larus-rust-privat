//! Verbindung zum ESP32 (`wlan_link_handler.cpp`): SPI2 als Slave und Anschluss von `larus_link`.
//! SCK PB13, MISO PB14, MOSI PB15 (AF5), Chip-Select PB1 (EXTI1, beide Flanken), READY PA8, Empfang DMA1 Strom 3,
//! Senden DMA1 Strom 4 (beide Kanal 0). Mode 1, 8 Bit, MSB zuerst, Software-NSS.
//! Die Interrupts setzen nur READY und den Zustand; alles andere laeuft im Vordergrund (`service`).
//! Ablauf je Phase: READY low -> auf CS-Freigabe warten -> SPI2 ueber RCC zuruecksetzen -> DMA scharf -> READY high.
#![allow(static_mut_refs)]
use crate::hw::{gpio_af, gpio_in_pullup, gpio_out, gpio_read, gpio_write, micros, millis, modify, rd, wr, GPIOA, GPIOB, RCC_APB1ENR, RCC_APB2ENR, RCC};
use crate::storage::{BUSY as LOGGER_BUSY, FLAGS, LINK_LOCK, MOUNTED};
use crate::{can_out, cmd, comm, sd, sdlog};
use core::sync::atomic::{AtomicU8, Ordering};
use cortex_m::peripheral::NVIC;
use larus_link::protocol::{self, ft, HEADER_LEN, MAX_PAYLOAD};
use larus_link::{CanBus, Card, DirEntry, Env, Flags, FsError, Handler, MicRecord, Microphone, Mode, Outcome, StatusInfo, System};
use stm32_metapac::Interrupt;

const SPI2: u32 = 0x4000_3800;
const DMA1: u32 = 0x4002_6000;
const RX: u32 = DMA1 + 0x10 + 3 * 0x18;
const TX: u32 = DMA1 + 0x10 + 4 * 0x18;
const EXTI: u32 = 0x4001_3C00;
const SYSCFG: u32 = 0x4001_3800;
const RCC_APB1RSTR: u32 = RCC + 0x20;
const CS: u32 = 1; // PB1
const READY: u32 = 8; // PA8
/// Flags des Stroms 3 in LISR/LIFCR ab Bit 22, des Stroms 4 in HISR/HIFCR ab Bit 0
const RX_FLAGS: u32 = 22;

/// WLAN_LINK_HEADER_TIMEOUT_MS, WLAN_LINK_TRANSACTION_TIMEOUT_MS (auch fuer das Warten auf die CS-Freigabe)
const HEADER_TIMEOUT_MS: u32 = 2000;
const TIMEOUT_MS: u32 = 5000;
/// Rechenzeit je Aufruf; ein neues IMU-DRDY beendet ihn frueher
const BUDGET_US: u32 = 2000;

#[no_mangle] pub static mut LINK_FRAMES: u32 = 0;
#[no_mangle] pub static mut LINK_ERRORS: u32 = 0;
#[no_mangle] pub static mut LINK_TIMEOUTS: u32 = 0;
#[no_mangle] pub static mut LINK_MAX_US: u32 = 0;

const IDLE: u8 = 0;
const ARMED: u8 = 1;
const DONE: u8 = 2;
const FAILED: u8 = 3;
static SPI: AtomicU8 = AtomicU8::new(IDLE);

#[derive(Clone, Copy, PartialEq)]
enum Phase {
    Header,
    Payload(usize),
    /// `Outcome::Pending`: keine DMA, READY low
    Work,
    Response,
}
struct Link { phase: Phase, since: u32, reboot: bool }
static mut L: Link = Link { phase: Phase::Header, since: 0, reboot: false };
static mut RUNNING: bool = false;
static mut ACTIVE: bool = false;
// DMA-Ziele und Handler: statisch im SRAM (.bss), nie CCM
static mut H: Handler = Handler::new();
static mut HDR: [u8; HEADER_LEN] = [0; HEADER_LEN];
static mut PAYLOAD: [u8; MAX_PAYLOAD] = [0; MAX_PAYLOAD];
/// Antworten werden als Senden+Empfangen geschickt; der Empfang geht ohne MINC in dieses eine Byte
static mut DUMMY: u8 = 0;

pub fn init() {
    modify(RCC_APB1ENR, 0, 1 << 14);        // SPI2
    modify(RCC_APB2ENR, 0, 1 << 14);        // SYSCFG
    gpio_out(GPIOA, READY, false, false);   // low, bis eine DMA scharf ist
    for p in 13..=15 { gpio_af(GPIOB, p, 5, false, false); }
    // PB1 zuletzt (C++: Stoerflanken beim Start des ESP32)
    gpio_in_pullup(GPIOB, CS);
    modify(SYSCFG + 0x08, 0xF << 4, 1 << 4);   // EXTICR1: EXTI1 <- Port B
    modify(EXTI + 8, 0, 1 << CS);
    modify(EXTI + 0x0C, 0, 1 << CS);
    wr(EXTI + 0x14, 1 << CS);
    modify(EXTI, 0, 1 << CS);
    unsafe {
        NVIC::unmask(Interrupt::EXTI1);
        NVIC::unmask(Interrupt::DMA1_STREAM3);
        NVIC::unmask(Interrupt::DMA1_STREAM4);
        L.since = millis();
        RUNNING = true;
    }
}

fn ready(level: bool) { gpio_write(GPIOA, READY, level); }

#[no_mangle]
pub extern "C" fn EXTI1() {
    if rd(EXTI + 0x14) & (1 << CS) == 0 { return; }
    wr(EXTI + 0x14, 1 << CS);
    if !gpio_read(GPIOB, CS) { ready(false); return; }
    // freigegeben, aber die DMA ist nicht fertig: zu kurze Uebertragung
    if SPI.load(Ordering::SeqCst) == ARMED && rd(DMA1) & (1 << (RX_FLAGS + 5)) == 0 && rd(RX + 4) != 0 {
        ready(false);
        SPI.store(FAILED, Ordering::SeqCst);
    }
}
#[no_mangle]
pub extern "C" fn DMA1_STREAM3() {
    let f = (rd(DMA1) >> RX_FLAGS) & 0x3D;
    wr(DMA1 + 8, f << RX_FLAGS);
    if SPI.load(Ordering::SeqCst) != ARMED { return; }
    if f & 8 != 0 { ready(false); SPI.store(FAILED, Ordering::SeqCst); }          // TEIF
    else if f & 0x20 != 0 { ready(false); SPI.store(DONE, Ordering::SeqCst); }    // TCIF
}
#[no_mangle]
pub extern "C" fn DMA1_STREAM4() {
    let f = rd(DMA1 + 4) & 0x3D;
    wr(DMA1 + 0x0C, f);
    if f & 8 != 0 && SPI.load(Ordering::SeqCst) == ARMED { ready(false); SPI.store(FAILED, Ordering::SeqCst); }
}

fn disable(stream: u32) {
    modify(stream, 1, 0);
    let mut n = 0u32; while rd(stream) & 1 != 0 { n += 1; if n > 100_000 { break; } }
}

/// `arm_ready_for_header` / `arm_ready_and_receive` / `arm_ready_and_transmit`
unsafe fn arm(l: &mut Link, h: &Handler) {
    // erst wenn der ESP32 CS freigegeben hat (nach 5 s trotzdem, wie im Original)
    if !gpio_read(GPIOB, CS) && millis().wrapping_sub(l.since) < TIMEOUT_MS { return; }
    let (memory, len, tx) = match l.phase {
        Phase::Header => (HDR.as_mut_ptr(), HEADER_LEN, None),
        Phase::Payload(n) => (PAYLOAD.as_mut_ptr(), n, None),
        Phase::Response => (&raw mut DUMMY, h.response().len(), Some(h.response().as_ptr())),
        Phase::Work => return,
    };
    cortex_m::interrupt::free(|_| {
        disable(RX);
        disable(TX);
        wr(DMA1 + 8, 0x3D << RX_FLAGS);
        wr(DMA1 + 0x0C, 0x3D);
        modify(RCC_APB1RSTR, 0, 1 << 14);
        modify(RCC_APB1RSTR, 1 << 14, 0);
        wr(SPI2, 1 | (1 << 9));                      // CPHA (Mode 1), SSM mit SSI = 0, Slave
        wr(RX + 8, SPI2 + 0x0C);
        wr(RX + 0x0C, memory as u32);
        wr(RX + 4, len as u32);
        let minc = if tx.is_none() { 1 << 10 } else { 0 };
        wr(RX, minc | (1 << 4) | (1 << 2));          // Kanal 0, TCIE, TEIE
        if let Some(p) = tx {
            wr(TX + 8, SPI2 + 0x0C);
            wr(TX + 0x0C, p as u32);
            wr(TX + 4, len as u32);
            wr(TX, (1 << 10) | (1 << 6) | (1 << 2)); // Kanal 0, MINC, Speicher->SPI, TEIE
        }
        wr(SPI2 + 4, 1);                             // RXDMAEN
        modify(RX, 0, 1);
        if tx.is_some() { modify(TX, 0, 1); }
        modify(SPI2, 0, 1 << 6);                     // SPE
        if tx.is_some() { modify(SPI2 + 4, 0, 1 << 1); }
        wr(EXTI + 0x14, 1 << CS);                    // eine aeltere Freigabe gehoert nicht zu dieser Phase
        SPI.store(ARMED, Ordering::SeqCst);
        l.since = millis();
        ready(true);
    });
}

fn next(l: &mut Link, phase: Phase) {
    ready(false);
    l.phase = phase;
    l.since = millis();
    SPI.store(IDLE, Ordering::SeqCst);
}

/// Aus der 100-Hz-Schleife und aus allen Warteschleifen (crate::background)
pub fn service() {
    unsafe {
        // ACTIVE: Kartenzugriffe koennen warten und damit wieder hierher fuehren. LOGGER_BUSY: FatFs ist nicht reentrant.
        if !RUNNING || ACTIVE || LOGGER_BUSY { return; }
        ACTIVE = true;
        let t0 = micros();
        let edges = crate::mti::DRDY_EDGES.load(Ordering::Relaxed);
        while step() && micros().wrapping_sub(t0) < BUDGET_US && crate::mti::DRDY_EDGES.load(Ordering::Relaxed) == edges {}
        LINK_MAX_US = LINK_MAX_US.max(micros().wrapping_sub(t0));
        ACTIVE = false;
    }
}

/// `is_airborne()`; `crashfile` gibt es hier nicht: ein Absturz startet sofort neu
fn refresh_flags() {
    unsafe { FLAGS.airborne = cmd::airborne(); FLAGS.crash_pending = false; }
}

/// true: es gibt sofort weiter zu tun
unsafe fn step() -> bool {
    let l = &mut L;
    let h = &mut H;
    refresh_flags();
    bridge(h);
    let now = millis();
    // Karte bei einem Zugriff verloren: Uebertragung beenden, damit der Logger sie neu anmelden kann
    if l.phase == Phase::Header && h.session_active() && !sd::ready() { end_session(h, now); }
    let outcome = h.poll(&mut Env { card: &mut FatCard, sys: &mut Firmware, can: &mut Bus }, now);
    bridge(h);
    if l.phase == Phase::Work {
        apply(l, outcome);
        return true;
    }
    match SPI.load(Ordering::SeqCst) {
        IDLE => { arm(l, h); false }
        ARMED => {
            let limit = if l.phase == Phase::Header { HEADER_TIMEOUT_MS } else { TIMEOUT_MS };
            if millis().wrapping_sub(l.since) < limit { return false; }
            // Warten auf den naechsten Kopf ist normal
            if l.phase != Phase::Header || rd(RX + 4) != HEADER_LEN as u32 { LINK_TIMEOUTS += 1; }
            failed(l);
            true
        }
        FAILED => { LINK_ERRORS += 1; failed(l); true }
        _ => {
            match l.phase {
                Phase::Header => match h.on_header(&HDR) {
                    Some(0) => dispatch(l, h, 0),
                    Some(n) => next(l, Phase::Payload(n)),
                    // keine Antwort (Kopf-CRC, zu lang): der ESP32 wiederholt
                    None => { LINK_ERRORS += 1; next(l, Phase::Header); }
                },
                Phase::Payload(n) => dispatch(l, h, n),
                Phase::Response => { if l.reboot { restart(); } next(l, Phase::Header); }
                Phase::Work => {}
            }
            true
        }
    }
}

fn failed(l: &mut Link) {
    if l.reboot { restart(); }
    next(l, Phase::Header);
}

unsafe fn dispatch(l: &mut Link, h: &mut Handler, n: usize) {
    LINK_FRAMES += 1;
    // kurze Nutzlasten als Kopie: FatFs mkfs benutzt den Empfangspuffer als Arbeitsspeicher (wie im Original)
    let mut small = [0u8; 64];
    let payload: &[u8] = if n <= small.len() { small[..n].copy_from_slice(&PAYLOAD[..n]); &small[..n] } else { &PAYLOAD[..n] };
    refresh_flags();
    let outcome = h.on_payload(&mut Env { card: &mut FatCard, sys: &mut Firmware, can: &mut Bus }, payload, millis());
    bridge(h);
    if outcome == Outcome::Idle { next(l, Phase::Header); } else { apply(l, outcome); }
}

fn apply(l: &mut Link, outcome: Outcome) {
    match outcome {
        Outcome::Idle => {}
        Outcome::Pending => { ready(false); l.phase = Phase::Work; }
        Outcome::Reply => next(l, Phase::Response),
        Outcome::FirmwareStaged => {
            l.reboot = true;
            // die Karte bleibt bis zum Neustart abgemeldet (wlan_link_handler.cpp:1059): der Logger darf keine Datei mehr beginnen
            unsafe { crate::storage::LINK_LOCK = true; }
            next(l, Phase::Response);
        }
    }
}

/// Neustart fuer das Update: ACK ist gesendet, 100 ms warten. C++ kommt ueber den Watchdog zu `NVIC_SystemReset`,
/// ohne weiteren Bericht (*.REBOOT steht schon auf der Karte).
fn restart() -> ! {
    crate::hw::delay_ms(100);
    cortex_m::peripheral::SCB::sys_reset();
}

/// Die Uebertragung so beenden, wie es der ESP32 tun wuerde (Datei zu, Sperre frei). Nur zwischen zwei Anfragen.
fn end_session(h: &mut Handler, now: u32) {
    for t in [ft::UPLOAD_ABORT, ft::DOWNLOAD_END] {
        if h.on_header(&protocol::header(t, 0, 0)) == Some(0) {
            let _ = h.on_payload(&mut Env { card: &mut FatCard, sys: &mut Firmware, can: &mut Bus }, &[], now);
        }
    }
}

/// mitgeschnittene CAN-Frames uebergeben (Umweg ueber eine Schlange: der Handler kann gerade benutzt sein)
fn bridge(h: &mut Handler) {
    let active = h.can.active();
    if active != can_out::BRIDGE.load(Ordering::Relaxed) {
        while can_out::take_captured().is_some() {}
        let _ = can_out::take_lost();
        can_out::BRIDGE.store(active, Ordering::Relaxed);
    }
    h.can.lost(can_out::take_lost());
    while let Some(f) = can_out::take_captured() { h.can.capture(f.ms, f.id, f.dlc, &f.data, f.flags); }
}

// ---- CAN ----------------------------------------------------------------
struct Bus;
impl CanBus for Bus {
    fn ready(&mut self) -> bool { can_out::ready() }
    fn send(&mut self, id: u16, dlc: u8, data: &[u8; 8]) -> bool { can_out::send_unechoed(id, dlc, data) }
    fn tx_mailboxes_empty(&mut self) -> bool { can_out::tx_mailboxes_empty() }
}

// ---- Firmware -----------------------------------------------------------
struct Firmware;
impl System for Firmware {
    fn flags(&mut self) -> &mut Flags { unsafe { &mut FLAGS } }
    fn status_info(&mut self) -> StatusInfo<'_> {
        let b = unsafe { &(*(&raw const comm::coordinates)).0 };
        StatusInfo {
            sw_version: crate::update::SW_VERSION,
            git_tag: sdlog::FW_STRING.as_bytes(),
            gnss: [b[36], b[37], b[38], b[39], b[40], b[41]],
        }
    }
    fn microphone(&mut self) -> Microphone {
        let latest = crate::mic::latest().map(|r| MicRecord { record_count: r.record_count, enl: r.enl, status: r.status,
            enl_band_dbfs: r.enl_band_dbfs, broadband_dbfs: r.broadband_dbfs, peak_dbfs: r.peak_dbfs, band_dbfs: r.band_dbfs });
        Microphone { state: crate::mic::state(), latest }
    }
    fn prepare_firmware_reboot(&mut self) {
        sdlog::write_reboot_report("firmware update via WLAN");
        crate::update::allow_retry();
        crate::hw::delay_ms(100); // C++: vor dem Abmelden
    }
}

// ---- Karte (FatFs, fatfs/glue.c) -----------------------------------------
extern "C" {
    fn larus_link_open(name: *const u8, create: i32) -> i32;
    fn larus_link_close();
    fn larus_link_size() -> u32;
    fn larus_link_seek(offset: u32) -> i32;
    fn larus_link_read(p: *mut u8, n: u32) -> i32;
    fn larus_link_write(p: *const u8, n: u32) -> i32;
    fn larus_link_sync() -> i32;
    fn larus_link_stat(name: *const u8, is_dir: *mut u8) -> i32;
    fn larus_link_unlink(name: *const u8) -> i32;
    fn larus_link_opendir(name: *const u8) -> i32;
    fn larus_link_readdir(name: *mut u8, cap: u32, size: *mut u32, date: *mut u16, time: *mut u16, is_dir: *mut u8) -> i32;
    fn larus_link_closedir();
    fn larus_getfree(free: *mut u64, total: *mut u64) -> i32;
    fn larus_link_mkfs(work: *mut u8, n: u32) -> i32;
    fn larus_link_mount() -> i32;
    fn larus_unmount();
    fn larus_mkdir(name: *const u8) -> i32;
}

/// `LOGGING_MIN_FREE_BYTES` (uSD_handler.h)
const MIN_FREE_BYTES: u64 = 5 * 1024 * 1024;

/// `sd_card_has_room_for_logging`
pub fn has_room_for_logging() -> bool {
    let (mut free, mut total) = (0u64, 0u64);
    unsafe { larus_getfree(&mut free, &mut total) != 0 || free >= MIN_FREE_BYTES }
}

/// Pfad mit abschliessender Null; der Handler bildet hoechstens "logger/" + 48 Byte
fn c_path(path: &[u8]) -> Option<[u8; 64]> {
    let mut p = [0u8; 64];
    p.get_mut(..path.len())?.copy_from_slice(path);
    (path.len() < 64).then_some(p)
}
/// FRESULT: 4 = FR_NO_FILE, 7 = FR_DENIED
fn fs(r: i32) -> Result<(), FsError> {
    match r { 0 => Ok(()), 4 => Err(FsError::NoFile), 7 => Err(FsError::Denied), _ => Err(FsError::Other) }
}

struct FatCard;
impl Card for FatCard {
    fn mounted(&mut self) -> bool { unsafe { MOUNTED } }
    /// Beim Loggen haelt der Logger die Karte (C++: nach 500 ms Warten; hier kann er in der Zeit nicht freigeben).
    fn lock(&mut self) -> bool {
        unsafe {
            if FLAGS.logging_active || LOGGER_BUSY { return false; }
            LINK_LOCK = true;
        }
        true
    }
    fn unlock(&mut self) { unsafe { LINK_LOCK = false; } }
    fn open(&mut self, path: &[u8], mode: Mode) -> Result<(), FsError> {
        let p = c_path(path).ok_or(FsError::Other)?;
        fs(unsafe { larus_link_open(p.as_ptr(), (mode == Mode::Create) as i32) })
    }
    fn close(&mut self) { unsafe { larus_link_close() } }
    fn size(&mut self) -> u32 { unsafe { larus_link_size() } }
    fn seek(&mut self, offset: u32) -> Result<(), FsError> { fs(unsafe { larus_link_seek(offset) }) }
    fn read(&mut self, out: &mut [u8]) -> Result<usize, FsError> {
        let n = unsafe { larus_link_read(out.as_mut_ptr(), out.len() as u32) };
        usize::try_from(n).map_err(|_| FsError::Other)
    }
    fn write(&mut self, data: &[u8]) -> Result<usize, FsError> {
        let n = unsafe { larus_link_write(data.as_ptr(), data.len() as u32) };
        usize::try_from(n).map_err(|_| FsError::Other)
    }
    fn sync(&mut self) -> Result<(), FsError> { fs(unsafe { larus_link_sync() }) }
    fn stat(&mut self, path: &[u8]) -> Result<bool, FsError> {
        let p = c_path(path).ok_or(FsError::Other)?;
        let mut is_dir = 0u8;
        fs(unsafe { larus_link_stat(p.as_ptr(), &mut is_dir) })?;
        Ok(is_dir != 0)
    }
    fn unlink(&mut self, path: &[u8]) -> Result<(), FsError> {
        let p = c_path(path).ok_or(FsError::Other)?;
        fs(unsafe { larus_link_unlink(p.as_ptr()) })
    }
    fn open_dir(&mut self, root: bool) -> bool {
        let name: &[u8] = if root { b"\0" } else { b"logger\0" };
        unsafe { larus_link_opendir(name.as_ptr()) == 0 }
    }
    fn read_dir(&mut self, e: &mut DirEntry) -> bool {
        let mut is_dir = 0u8;
        let n = unsafe { larus_link_readdir(e.name.as_mut_ptr(), e.name.len() as u32, &mut e.size, &mut e.date, &mut e.time, &mut is_dir) };
        if n < 0 { return false; }
        e.name_len = (n as usize).min(e.name.len());
        e.is_dir = is_dir != 0;
        true
    }
    fn close_dir(&mut self) { unsafe { larus_link_closedir() } }
    fn free_space(&mut self) -> Option<(u64, u64)> {
        let (mut free, mut total) = (0u64, 0u64);
        (unsafe { larus_getfree(&mut free, &mut total) } == 0).then_some((free, total))
    }
    fn unmount(&mut self) { unsafe { larus_unmount() } }
    fn format(&mut self) -> bool { unsafe { larus_link_mkfs(PAYLOAD.as_mut_ptr(), MAX_PAYLOAD as u32) == 0 } }
    fn mount(&mut self) -> bool {
        let ok = unsafe { larus_link_mount() } == 0;
        if ok { unsafe { MOUNTED = true; } }
        ok
    }
    fn make_logger_dir(&mut self) -> bool { unsafe { larus_mkdir(b"logger\0".as_ptr()) == 0 } }
    fn has_room_for_logging(&mut self) -> bool { has_room_for_logging() }
}
