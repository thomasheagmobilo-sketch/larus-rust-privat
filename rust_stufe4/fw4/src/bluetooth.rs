//! Bluetooth-Modul HM-19 an USART6 (PC6 TX, PC7 RX), Reset BL_RESETB = PD7, wie `Communication/bluetooth_HM19.cpp`.
//! Statt einer eigenen Aufgabe ein Zustandsautomat: `service()` wartet nie. Senden mit DMA2 Strom 7, Kanal 5 (das Original
//! sendet im Interrupt), Empfang im USART6-Interrupt. Auf derselben TX-Leitung liegt die Debug-Ausgabe: sie schweigt, solange
//! der Treiber die Schnittstelle braucht, und kommt wieder, wenn das Modul beim Anlauf nicht geantwortet hat.
#![allow(static_mut_refs)]
use crate::hw::{debug_mute, gpio_af, gpio_out, gpio_write, millis, modify, puts, rd, wr, GPIOC, GPIOD, USART6 as U6};
use larus_cmd::Fifo;

const RESETB: u32 = 7;                      // PD7
const DMA2: u32 = 0x4002_6400;
const STREAM: u32 = DMA2 + 0x10 + 7 * 0x18; // S7CR
const HIFCR: u32 = DMA2 + 0x0C;
const FLAGS: u32 = 0x3D << 22;              // Merker von Strom 7
const RX_ON: u32 = (1 << 2) | (1 << 5);     // RE, RXNEIE
const OUT_SIZE: usize = 1024;

/// C++: UART6_RX_QUEUE_SIZE 64, bei voller Schlange faellt das Byte weg
static mut RX: Fifo<u8, 64> = Fifo::new();
static mut OUT: [u8; OUT_SIZE] = [0; OUT_SIZE];   // .bss im SRAM, nie CCM
/// NMEA-Bloecke, die ausfielen, weil der vorige noch nicht gesendet war (das Original wartet stattdessen)
#[no_mangle] pub static mut BT_BUSY: u32 = 0;

/// AT, Name, 115200 Baud, Reset (alles bei 9600); zuletzt Reset bei 115200
const CMD: [&[u8]; 5] = [b"AT", b"AT+NAMEMIKE", b"AT+BAUD7", b"AT+RESET", b"AT+RESET"];

#[derive(Clone, Copy)]
enum State {
    Off,
    ResetLow { first: bool },        // 200 ms
    ResetHigh { first: bool },       // 50 ms
    Wake,                            // 500 ms, dann 9600 Baud
    Before { c: usize },             // 50 ms, Empfang leeren, Befehl senden
    Answer { c: usize, det: u8 },    // 'O' ... 'K'; 500 ms Ruhe = keine Antwort
    Drain { c: usize },              // Rest der Antwort
    Fast,                            // 500 ms, dann 115200 Baud
    Settle,                          // 500 + 500 ms
    Listen,                          // OK+CONN / OK+LOST; 5 s Ruhe ohne Verbindung = Reset
}

struct Driver { state: State, t: u32, connected: bool, seen: bool, det: u8 }
static mut D: Driver = Driver { state: State::Off, t: 0, connected: false, seen: false, det: 0 };

/// Wie MPU_initialization.cpp: Modul im Reset halten, es ueberhoert so die Startmeldungen
pub fn hold_reset() { gpio_out(GPIOD, RESETB, false, false); }

/// Anlauf beginnen (aus der Hauptschleife)
pub fn start() {
    modify(U6 + 0xC, 0, RX_ON);
    gpio_af(GPIOC, 7, 8, false, false);
    unsafe {
        cortex_m::peripheral::NVIC::unmask(stm32_metapac::Interrupt::USART6);
        D.state = State::ResetLow { first: true };
        D.t = millis();
    }
    gpio_write(GPIOD, RESETB, false);
}

#[no_mangle]
pub extern "C" fn USART6() {
    let sr = rd(U6);
    if sr & ((1 << 5) | (1 << 3)) != 0 {      // RXNE, ORE: SR dann DR lesen loescht beides
        let b = rd(U6 + 4) as u8;
        if sr & (1 << 5) != 0 { unsafe { RX.send(b); } }
    }
}
fn receive() -> Option<u8> { cortex_m::interrupt::free(|_| unsafe { RX.receive() }) }

/// EN, solange TCIF7 (HISR Bit 27) fehlt: Renode loescht EN am Ende nicht
fn sending() -> bool { rd(STREAM) & 1 != 0 && rd(DMA2 + 4) & (1 << 27) == 0 }
fn send(data: &[u8]) {
    if data.is_empty() || data.len() > OUT_SIZE { return; }
    if sending() { unsafe { BT_BUSY += 1; } return; }
    unsafe { OUT[..data.len()].copy_from_slice(data); }
    cortex_m::asm::dsb();
    modify(STREAM, 1, 0);
    wr(HIFCR, FLAGS);
    wr(STREAM + 0x08, U6 + 4);                                  // PAR
    wr(STREAM + 0x0C, (&raw const OUT) as u32);                     // M0AR
    wr(STREAM + 0x04, data.len() as u32);                           // NDTR
    modify(U6 + 0x14, 0, 1 << 7);                               // CR3.DMAT
    wr(STREAM, (5 << 25) | (1 << 10) | (1 << 6) | 1);               // Kanal 5, MINC, Speicher -> Peripherie, EN
}

/// Bluetooth_Transmit(): nur mit verbundenem Geraet
pub fn transmit(block: &[u8]) { if unsafe { D.connected } { send(block); } }

fn baud(rate: u32) { wr(U6 + 8, (84_000_000 + rate / 2) / rate); }

/// Antworten "OK+CONN" / "OK+LOST" erkennen, Zeichen fuer Zeichen wie BLE_runnable
fn parse(d: &mut Driver, b: u8) {
    if b == b'+' { d.det = 1; }
    if b == b'C' && d.det == 1 { d.det = 2; }
    if b == b'O' && d.det == 2 { d.det = 3; }
    if b == b'N' && d.det == 3 { d.det = 4; }
    // wie im Original: schon das erste 'N' meldet die Verbindung
    if b == b'N' && d.det == 4 { d.det = 0; link(d, true); }
    if b == b'L' && d.det == 1 { d.det = 2; }
    if b == b'O' && d.det == 2 { d.det = 3; }
    if b == b'S' && d.det == 3 { d.det = 4; }
    if b == b'T' && d.det == 4 { d.det = 0; link(d, false); }
}
fn link(d: &mut Driver, connected: bool) {
    d.connected = connected;
    d.seen = true;
    debug_mute(true);
}

/// Ein Schritt, wenige us: nichts hier wartet
pub fn service() {
    let d = unsafe { &mut *(&raw mut D) };
    let now = millis();
    // erst nach MEHR als ms Millisekunden: mindestens die volle Wartezeit
    let over = |ms: u32, t: u32| now.wrapping_sub(t) > ms;
    let next = match d.state {
        State::Off => return,
        State::ResetLow { first } => {
            if !over(200, d.t) { return; }
            // ab hier hoert das Modul mit; beim Reset im Betrieb nur schweigen, wenn es eines gibt
            if first || d.seen { debug_mute(true); }
            gpio_write(GPIOD, RESETB, true);
            State::ResetHigh { first }
        }
        State::ResetHigh { first } => {
            if !over(50, d.t) { return; }
            if first { State::Wake } else { State::Listen }
        }
        State::Wake => {
            if !over(500, d.t) { return; }
            baud(9600);
            State::Before { c: 0 }
        }
        State::Before { c } => {
            if !over(50, d.t) { return; }
            for _ in 0..64 { if receive().is_none() { break; } }
            send(CMD[c]);
            State::Answer { c, det: 0 }
        }
        State::Answer { c, mut det } => {
            let mut got = false;
            let mut ok = false;
            for _ in 0..64 {
                let Some(b) = receive() else { break };
                got = true;
                if b == b'O' && det == 0 { det = 1; }
                if b == b'K' && det == 1 { ok = true; break; }
            }
            if got { d.t = now; }
            if ok { d.seen = true; d.state = State::Drain { c }; return; }
            if got || !over(500, d.t) { d.state = State::Answer { c, det }; return; }
            after(c, false)
        }
        State::Drain { c } => {
            let mut got = false;
            for _ in 0..64 { if receive().is_none() { break; } got = true; }
            if got { d.t = now; }
            if got || !over(1, d.t) { return; }
            after(c, true)
        }
        State::Fast => {
            if !over(500, d.t) { return; }
            baud(115_200);
            State::Before { c: 4 }
        }
        State::Settle => {
            if !over(1000, d.t) { return; }
            // Modul hat nie geantwortet: Schnittstelle an die Debug-Ausgabe zurueck, zugehoert wird weiter
            if !d.seen {
                wr(U6 + 0x14, 0);
                debug_mute(false);
                puts("\r\n");
            }
            State::Listen
        }
        State::Listen => {
            let mut got = false;
            for _ in 0..64 { let Some(b) = receive() else { break }; got = true; parse(d, b); }
            if got { d.t = now; }
            if got || !over(5000, d.t) { return; }
            if d.connected { d.t = now; return; }
            gpio_write(GPIOD, RESETB, false);
            State::ResetLow { first: false }
        }
    };
    d.state = next;
    d.t = now;
}

/// Ablauf von Bluetooth_Init() nach Befehl `c`
fn after(c: usize, ok: bool) -> State {
    match c {
        0 if !ok => State::Fast,
        0..=2 => State::Before { c: c + 1 },
        3 => State::Fast,
        _ => State::Settle,
    }
}
