//! Mikrofon ICS-43434 an I2S3 (`microphone_driver.cpp`): WS PA15, CK PB3, SD PB5 (AF6), PLLI2S 51,2 MHz -> 8 kHz,
//! DMA1 Strom 0 Kanal 0 im Kreis, 2 x 128 Abtastungen (16 ms je Haelfte). Die Auswertung steht in `larus_mic`.
//! Der Interrupt zaehlt nur die fertigen Haelften. `service` (Hauptschleife, Warteschleifen) kopiert die letzte Haelfte
//! und rechnet je Aufruf hoechstens `CHUNK` Abtastungen. Statt eigener Aufgabe: ein langer Aufenthalt ohne
//! Warteschleife (Flash, freie Karte zaehlen) kostet Bloecke, sie stehen in `MIC_LOST`. Nicht auf Hardware getestet.
#![allow(static_mut_refs)]
use crate::hw::{gpio_af, gpio_analog, micros, millis, modify, rd, wr, GPIOA, GPIOB, RCC, RCC_APB1ENR, RCC_CFGR, RCC_CR};
use core::sync::atomic::{compiler_fence, AtomicBool, AtomicU32, Ordering};
use cortex_m::peripheral::NVIC;
use larus_mic::{select_block, Analysis, Detector, Record, State, Verdict, BLOCK_FRAMES, HALFWORDS_PER_FRAME};
use stm32_metapac::Interrupt;

const SPI3: u32 = 0x4000_3C00;
const CR2: u32 = SPI3 + 4; const SR: u32 = SPI3 + 8; const DR: u32 = SPI3 + 0xC; const I2SCFGR: u32 = SPI3 + 0x1C; const I2SPR: u32 = SPI3 + 0x20;
const DMA1: u32 = 0x4002_6000;
const STREAM: u32 = DMA1 + 0x10; // S0CR
const FLAGS: u32 = 0x3D;         // Strom 0 in LISR/LIFCR
const RCC_PLLI2SCFGR: u32 = RCC + 0x84;

// VCO 2 MHz (HSE / PLLM) * 128 = 256 MHz, / 5 = 51,2 MHz; fs = 51,2 MHz / (64 * 2 * 50)
const PLLI2SN: u32 = 128; const PLLI2SR: u32 = 5; const I2SDIV: u32 = 50;
const _: () = assert!(2_000_000 * PLLI2SN / PLLI2SR / (64 * 2 * I2SDIV) == larus_mic::SAMPLE_RATE_HZ as u32);

const HALF: usize = BLOCK_FRAMES * HALFWORDS_PER_FRAME;
const TIMEOUT_MS: u32 = 100;
/// der Anlauf (IMU, Karte) darf Bloecke kosten, ohne dass sie zaehlen
const LOST_AFTER_MS: u32 = 10_000;
/// Abtastungen je Aufruf (geschaetzt 0,3 ms)
const CHUNK: usize = 32;

/// verlorene DMA-Bloecke (ab 10 s nach dem Start)
#[no_mangle] pub static mut MIC_LOST: u32 = 0;
/// laengster Aufruf von `service` in Mikrosekunden
#[no_mangle] pub static mut MIC_MAX_US: u32 = 0;

// im SRAM (.bss): die DMA erreicht das CCM nicht
static mut BUF: [u16; 2 * HALF] = [0; 2 * HALF];
static HALVES: AtomicU32 = AtomicU32::new(0);
static ERROR: AtomicBool = AtomicBool::new(false);

struct Mic {
    running: bool,
    detector: Detector,
    block: [i32; BLOCK_FRAMES],
    /// naechste noch nicht gerechnete Abtastung in `block`
    next: usize,
    seen: u32,
    last: u32,
    /// C++: `microphone_record_queue` (2 Plaetze, voll: der neue Satz entfaellt)
    queue: [Option<Record>; 2],
    latest: Option<Record>,
}
static mut M: Mic = Mic { running: false, detector: Detector::new(State::NotBuilt), block: [0; BLOCK_FRAMES], next: BLOCK_FRAMES,
    seen: 0, last: 0, queue: [None; 2], latest: None };
static mut ANALYSIS: Analysis = Analysis::ZERO;

fn wait_until(f: impl Fn() -> bool) -> bool { (0..1_000_000).any(|_| f()) }

/// PLLI2S starten; false: rastet nicht ein (dann bleibt das Mikrofon aus)
fn clock() -> bool {
    modify(RCC_CR, 1 << 26, 0);
    wait_until(|| rd(RCC_CR) & (1 << 27) == 0);
    modify(RCC_CFGR, 1 << 23, 0); // I2SSRC: PLLI2S
    wr(RCC_PLLI2SCFGR, (PLLI2SN << 6) | (PLLI2SR << 28));
    modify(RCC_CR, 0, 1 << 26);
    wait_until(|| rd(RCC_CR) & (1 << 27) != 0)
}

/// nach gnss::init u. a.; nicht in Selbsttest und Wiedergabe
pub fn init() {
    let m = unsafe { &mut M };
    if !clock() { m.detector.state = State::Absent; return; }
    unsafe { ANALYSIS.setup(larus_mic::ENL_CENTER_FREQUENCY_HZ, larus_mic::ENL_DEFAULT_GAIN); }
    modify(RCC_APB1ENR, 0, 1 << 15); // SPI3
    // PA15, PB3, PB5 sind nach dem Reset JTAG; AF6 gibt sie frei, SWD (PA13/14) bleibt
    for (port, pin) in [(GPIOA, 15), (GPIOB, 3), (GPIOB, 5)] {
        gpio_af(port, pin, 6, false, false);
        modify(port + 0x08, 3 << (pin * 2), 0); // langsam
    }
    modify(GPIOB + 0x0C, 3 << 10, 2 << 10); // SD ist im anderen Platz hochohmig: nach 0 ziehen
    start();
    m.detector = Detector::new(State::Detecting);
    m.last = millis();
    m.running = true;
    unsafe { NVIC::unmask(Interrupt::DMA1_STREAM0); }
}

fn disable() {
    wr(I2SCFGR, 0);
    wr(CR2, 0);
    modify(STREAM, 1, 0);
    wait_until(|| rd(STREAM) & 1 == 0);
}

/// (wieder) anlaufen
fn start() {
    disable();
    let _ = rd(DR); // loescht RXNE und, mit dem Lesen von SR, OVR
    let _ = rd(SR);
    wr(DMA1 + 8, FLAGS);
    wr(STREAM + 8, DR);
    wr(STREAM + 0x0C, (&raw const BUF) as u32);
    wr(STREAM + 4, 2 * HALF as u32);
    wr(STREAM + 0x14, 0);
    // Kanal 0, Prioritaet hoch, 16 Bit, MINC, CIRC, TCIE, HTIE, TEIE
    wr(STREAM, (2 << 16) | (1 << 13) | (1 << 11) | (1 << 10) | (1 << 8) | (1 << 4) | (1 << 3) | (1 << 2));
    modify(STREAM, 0, 1);
    wr(I2SPR, I2SDIV);
    // Philips, 24 Bit in 32-Bit-Plaetzen, Master-Empfang
    wr(I2SCFGR, (1 << 11) | (3 << 8) | (1 << 1) | 1);
    wr(CR2, 1); // RXDMAEN
    modify(I2SCFGR, 0, 1 << 10); // I2SE: der erste Platz ist der linke
}

/// kein Mikrofon: Takte aus, Pins hochohmig (auf Geraeten ohne Mikrofon anders belegt)
fn stop(m: &mut Mic) {
    disable();
    NVIC::mask(Interrupt::DMA1_STREAM0);
    wr(DMA1 + 8, FLAGS);
    modify(RCC_APB1ENR, 1 << 15, 0);
    modify(RCC_CR, 1 << 26, 0);
    gpio_analog(GPIOA, 15);
    gpio_analog(GPIOB, 3);
    gpio_analog(GPIOB, 5);
    m.running = false;
    m.next = BLOCK_FRAMES;
}

#[no_mangle]
pub extern "C" fn DMA1_STREAM0() {
    let f = rd(DMA1) & FLAGS;
    wr(DMA1 + 8, f);
    if f & (1 << 3) != 0 { ERROR.store(true, Ordering::SeqCst); }
    let halves = ((f >> 4) & 1) + ((f >> 5) & 1);
    if halves != 0 { HALVES.fetch_add(halves, Ordering::SeqCst); }
}

/// es liegt noch ein angefangener Block vor (dann nicht schlafen)
pub fn busy() -> bool { unsafe { M.next < BLOCK_FRAMES } }

/// ein Schritt: neuen Block holen oder ein Stueck davon rechnen
pub fn service() {
    let m = unsafe { &mut M };
    if !m.running { return; }
    let t0 = micros();
    if m.next < BLOCK_FRAMES { chunk(m); } else { fetch(m); }
    unsafe { MIC_MAX_US = MIC_MAX_US.max(micros().wrapping_sub(t0)); }
}

fn fetch(m: &mut Mic) {
    let halves = HALVES.load(Ordering::SeqCst);
    let now = millis();
    let silent = halves == m.seen && now.wrapping_sub(m.last) > TIMEOUT_MS;
    if ERROR.swap(false, Ordering::SeqCst) || rd(SR) & (1 << 6) != 0 || silent {
        start();
        unsafe { ANALYSIS.reset(); }
        m.seen = HALVES.load(Ordering::SeqCst);
        m.last = now;
        return;
    }
    if halves == m.seen { return; }
    let missed = halves.wrapping_sub(m.seen) - 1;
    m.seen = halves;
    m.last = now;
    // je verspaetetem Aufwachen 1, wie microphone_driver.cpp:214
    if now >= LOST_AFTER_MS && missed != 0 { unsafe { MIC_LOST = MIC_LOST.saturating_add(1); } }
    // die Haelfte, in die die DMA gerade nicht schreibt, ist die letzte fertige
    let from = if rd(STREAM + 4) > HALF as u32 { HALF } else { 0 };
    compiler_fence(Ordering::SeqCst);
    if let Some(b) = unsafe { &BUF }.get(from..from + HALF).and_then(|b| b.try_into().ok()) {
        select_block(b, &mut m.block);
        m.next = 0;
    }
}

fn chunk(m: &mut Mic) {
    let end = (m.next + CHUNK).min(BLOCK_FRAMES);
    for i in m.next..end {
        let Some(&raw) = m.block.get(i) else { break };
        let Some(mut r) = (unsafe { ANALYSIS.update(raw) }) else { continue };
        match m.detector.judge(&mut r, unsafe { MIC_LOST }) {
            Verdict::Skip => {}
            Verdict::Publish => {
                m.latest = Some(r);
                if let Some(slot) = m.queue.iter_mut().find(|s| s.is_none()) { *slot = Some(r); }
            }
            Verdict::Stop => { stop(m); return; }
        }
    }
    m.next = end;
}

/// aelteste wartende Saetze fuers Log, die Schlange ist danach leer
#[cfg(feature = "sd")]
pub fn take() -> [Option<Record>; 2] { unsafe { core::mem::replace(&mut M.queue, [None; 2]) } }

/// `microphone_get_latest`
#[cfg(feature = "sd")]
pub fn latest() -> Option<Record> { unsafe { M.latest } }

/// `microphone_get_state`
#[cfg(feature = "sd")]
pub fn state() -> u8 { unsafe { M.detector.state as u8 } }
