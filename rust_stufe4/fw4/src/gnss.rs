//! GNSS-Empfang: `larus_gnss` an USART3 (DMA1 Strom 1, Kanal 4) und nur bei F9P+F9H an UART4 (DMA1 Strom 2, Kanal 4),
//! Pins und DMA wie `GNSS_driver.cpp:56-99` und `D_GNSS_driver.cpp:46-83`.
//! Die Treiber laufen in den DMA-Interrupts und im SysTick (alle Prioritaet 0, unterbrechen sich nicht) auf einer eigenen
//! Arbeitskopie. `poll` uebergibt sie im Vordergrund an `comm::coordinates`: alle Leser laufen ebenfalls im Vordergrund und
//! sehen so nie einen halben Datensatz (Heading-Bit und Heading-Wert kommen zusammen).
#![allow(static_mut_refs)]
use crate::comm;
use crate::hw::{gpio_af, millis, modify, rd, wr, GPIOA, GPIOD, RCC_APB1ENR};
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use cortex_m::peripheral::NVIC;
use larus_cmd::Fifo;
use larus_gnss::config::{BUFFER_LEN, RELPOS_FRAME};
use larus_gnss::{Action, Actions, Coordinates, Event, PrimaryDriver, Receiver, SecondDriver};
use stm32_metapac::Interrupt;

const U3: u32 = 0x4000_4800;
const UART4: u32 = 0x4000_4C00;
const DMA1: u32 = 0x4002_6000;
const PCLK1: u32 = 42_000_000;

struct Port { uart: u32, stream: u32, flags: u32, prio: u32 }
const P1: Port = Port { uart: U3, stream: DMA1 + 0x10 + 0x18, flags: 6, prio: 1 };       // Strom 1, mittel
const P2: Port = Port { uart: UART4, stream: DMA1 + 0x10 + 2 * 0x18, flags: 16, prio: 2 };   // Strom 2, hoch

#[no_mangle] pub static mut GNSS_FRAMES: u32 = 0;
#[no_mangle] pub static mut GNSS_ERRORS: u32 = 0;
#[no_mangle] pub static mut GNSS_TIMEOUTS: u32 = 0;
/// DOS-FAT-Zeit des letzten PVT-Satzes (C++: `FAT_time`), 0 = noch keiner
pub static FAT_TIME: AtomicU32 = AtomicU32::new(0);

static mut RX1: [u8; BUFFER_LEN] = [0; BUFFER_LEN];
static mut RX2: [u8; RELPOS_FRAME] = [0; RELPOS_FRAME];
static RUNNING: AtomicBool = AtomicBool::new(false);
static mut TX: &[u8] = &[];

/// Zustand der Interrupts; der Vordergrund greift nur mit gesperrten Interrupts zu
struct State {
    first: Option<PrimaryDriver>, second: Option<SecondDriver>,
    c: Coordinates, dirty: bool, ready: bool, set: u32, clear: u32, events: Fifo<u32, 8>,
}
static mut S: State = State { first: None, second: None, c: [0; 72], dirty: false, ready: false, set: 0, clear: 0, events: Fifo::new() };

pub fn init(receiver: Receiver) {
    modify(RCC_APB1ENR, 0, 1 << 18);
    gpio_af(GPIOD, 8, 7, false, false);
    gpio_af(GPIOD, 9, 7, false, true);
    wr(U3 + 0xC, (1 << 13) | (1 << 3) | (1 << 2));   // UE, TE, RE
    let second = larus_gnss::config::secondary(receiver).is_some();
    if second {
        modify(RCC_APB1ENR, 0, 1 << 19);
        gpio_af(GPIOA, 0, 8, false, true);
        gpio_af(GPIOA, 1, 8, false, true);
        wr(UART4 + 0xC, (1 << 13) | (1 << 3) | (1 << 2));
    }
    cortex_m::interrupt::free(|_| unsafe {
        S.first = Some(PrimaryDriver::new(receiver));
        run(false, Event::Start);
        if second { S.second = Some(SecondDriver::new()); run(true, Event::Start); }
        RUNNING.store(true, Ordering::Relaxed);
        NVIC::unmask(Interrupt::DMA1_STREAM1);
        NVIC::unmask(Interrupt::USART3);
        if second { NVIC::unmask(Interrupt::DMA1_STREAM2); }
    });
}

fn abort(p: &Port) {
    modify(p.stream, 1, 0);
    let mut n = 0u32; while rd(p.stream) & 1 != 0 { n += 1; if n > 100_000 { break; } }
    modify(p.uart + 0x14, 1 << 6, 0);                       // CR3.DMAR
    wr(DMA1 + 8, 0x3D << p.flags);                          // LIFCR: das Abschalten setzt TCIF
}
fn arm(p: &Port, buffer: u32, n: usize) {
    abort(p);
    wr(p.stream + 8, p.uart + 4);                           // PAR
    wr(p.stream + 0xC, buffer);                             // M0AR
    wr(p.stream + 4, n as u32);                             // NDTR
    wr(p.stream, (4 << 25) | (p.prio << 16) | (1 << 10) | (1 << 4) | (1 << 3) | (1 << 2));   // Kanal 4, MINC, TCIE, HTIE, TEIE
    // wie HAL_UART_Receive_DMA (__HAL_UART_CLEAR_OREFLAG): SR, dann DR lesen. Sonst liefert ein altes Byte in DR (oder ein
    // stehendes ORE) sofort eine DMA-Anforderung und der ganze Rahmen ist um 1 Byte verschoben.
    let _ = rd(p.uart); let _ = rd(p.uart + 4);
    modify(p.stream, 0, 1);                                 // EN
    modify(p.uart + 0x14, 0, 1 << 6);                       // CR3.DMAR
}

/// Ein Ereignis an einen Treiber, Aktionen in der gelieferten Reihenfolge. Nur aus Interrupts bzw. mit gesperrten Interrupts.
unsafe fn run(second: bool, event: Event) {
    let now = millis();
    let (port, buffer, a): (&Port, u32, Actions) = if second {
        let Some(d) = S.second.as_mut() else { return };
        (&P2, core::ptr::addr_of!(RX2) as u32, d.handle(event, now, &*core::ptr::addr_of!(RX2), &mut S.c))
    } else {
        let Some(d) = S.first.as_mut() else { return };
        (&P1, core::ptr::addr_of!(RX1) as u32, d.handle(event, now, &*core::ptr::addr_of!(RX1), &mut S.c))
    };
    if a.is_empty() { return; }
    S.dirty = true;
    let (mut aborted, mut timeout) = (false, false);
    for &act in a.iter() {
        match act {
            Action::SetBaud(b) => wr(port.uart + 8, (PCLK1 + b / 2) / b),
            Action::Transmit(m) => { TX = m; modify(port.uart + 0xC, 0, 1 << 7); }   // TXEIE (nur USART3)
            Action::Arm(n) => arm(port, buffer, n),
            Action::Abort => { aborted = true; abort(port); }
            Action::DataReady => S.ready = true,
            Action::SetState(m) => { S.set |= m; S.clear &= !m; }
            Action::ClearState(m) => { S.clear |= m; S.set &= !m; }
            Action::Log(e) => {
                // DEBUGGER_DATA (6) | Punkt << 8: 1, 2 = Zeitablauf, 3 = fehlerhafte Daten
                if e == 0x0106 || e == 0x0206 { timeout = true; GNSS_TIMEOUTS += 1; }
                if e & 0xffff == 0x0306 { GNSS_ERRORS += 1; }
                S.events.send(e);
            }
            Action::FatTime(t) => FAT_TIME.store(t as u32, Ordering::Relaxed),
        }
    }
    if !second && aborted && !timeout { GNSS_FRAMES += 1; }
}

/// je Millisekunde aus dem SysTick
pub fn tick() {
    if RUNNING.load(Ordering::Relaxed) { unsafe { run(false, Event::Tick); run(true, Event::Tick); } }
}

fn dma(p: &Port, second: bool) {
    let f = (rd(DMA1) >> p.flags) & 0x3D;
    if f == 0 { return; }
    wr(DMA1 + 8, f << p.flags);
    // je Interrupt genau ein Ereignis (TEIF 3, HTIF 4, TCIF 5)
    let event = if f & 8 != 0 { Event::Error } else if f & 0x20 != 0 { Event::Full } else if f & 0x10 != 0 { Event::Half } else { return };
    unsafe { run(second, event); }
}
#[no_mangle] pub extern "C" fn DMA1_STREAM1() { dma(&P1, false); }
#[no_mangle] pub extern "C" fn DMA1_STREAM2() { dma(&P2, true); }

/// F9P-Konfiguration senden wie `HAL_UART_Transmit_IT`
#[no_mangle]
pub extern "C" fn USART3() {
    if rd(U3) & (1 << 7) == 0 { return; }
    unsafe {
        match TX.split_first() {
            Some((&b, rest)) => { wr(U3 + 4, b as u32); TX = rest; }
            None => modify(U3 + 0xC, 1 << 7, 0),
        }
    }
}

/// Vordergrund (100-Hz-Schleife und Warteschleifen): Ergebnisse der Interrupts uebergeben
pub fn poll() {
    let (ready, set, clear) = cortex_m::interrupt::free(|_| unsafe {
        if !S.dirty { return (false, 0, 0); }
        S.dirty = false;
        comm::coordinates.0 = S.c;
        (core::mem::take(&mut S.ready), core::mem::take(&mut S.set), core::mem::take(&mut S.clear))
    });
    unsafe {
        let p = &raw mut comm::system_state;
        core::ptr::write_volatile(p, (core::ptr::read_volatile(p) | set) & !clear);
        if ready { core::ptr::write_volatile(&raw mut comm::GNSS_new_data_ready, 1); }
    }
    while let Some(e) = cortex_m::interrupt::free(|_| unsafe { S.events.receive() }) { comm::signal_event(e); }
}

/// `coordinates.sat_fix_type = SAT_FIX_NONE` auch in der Arbeitskopie; noch nicht uebergebene neue Daten bleiben
pub fn clear_fix() {
    cortex_m::interrupt::free(|_| unsafe { if !S.dirty { larus_gnss::parse::clear_sat_fix_type(&mut S.c); } });
}
