//! NMEA-Ausgabe ohne Heap: `larus_algo::nmea` formatiert in `Vec<u8>`; hier liefert ein kleiner Arena-Allokator (feste 4 KB, nach jeder Zeile
//! zurueckgesetzt) den Speicher. Es gibt also keinen allgemeinen Heap, nur einen festen Puffer. Sendung ueber USART1 (PA9) und USART2 (PA2), 38400 Baud,
//! im Interrupt: die Hauptschleife wartet nie auf die Schnittstelle.
#![allow(static_mut_refs)]
use core::alloc::{GlobalAlloc, Layout};
use crate::hw::{gpio_af, millis, modify, rd, wr, GPIOA, RCC_APB1ENR, RCC_APB2ENR};
use larus_cmd::Fifo;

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

#[cfg_attr(not(feature = "sd"), allow(dead_code))]   // der EEPROM-Auszug braucht die Karte
pub mod dump_text { include!("../../dump_text.rs"); }
/// `dump_sensor_readings`: die Datei sensor.readings liegt auf der Karte (storage.rs); gilt ab `start`
pub static mut DUMP_REQUESTED: bool = false;
/// gesetzt: statt NMEA der Klartextblock mit den Sensorwerten
static mut DUMP: Option<dump_text::SensorDump> = None;
static mut DUMP_COUNT: u32 = 0;

const U1: u32 = 0x4001_1000;
const U2: u32 = 0x4000_4400;
const BAUD: u32 = 38_400;
const CR1_ON: u32 = (1 << 13) | (1 << 3);   // UE, TE
const TXEIE: u32 = 1 << 7;
/// RE, RXNEIE: Empfang nur auf USART1 (PA10, NMEA_listener.cpp)
const RX_ON: u32 = (1 << 2) | (1 << 5);
/// C++: UART1_RX_QUEUE_SIZE 128, bei voller Schlange faellt das Byte weg
static mut RX: Fifo<u8, 128> = Fifo::new();
static mut RX_READY: bool = false;
#[no_mangle] pub static mut UART1_RX_DROPPED: u32 = 0;
pub fn rx_ready() -> bool { unsafe { RX_READY } }
pub fn rx_take() -> Option<u8> { cortex_m::interrupt::free(|_| unsafe { RX.receive() }) }

/// Sendeblock, den beide Schnittstellen im Interrupt abarbeiten (C++: DMA). Laenge 0 = frei.
const BLOCK: usize = 1024;
static mut OUT: [u8; BLOCK] = [0; BLOCK];
static mut OUT_LEN: usize = 0;
static mut SENT: [usize; 2] = [0; 2];
static mut ACTIVE: bool = false;
/// Bloecke, die ausfielen, weil der vorige noch nicht gesendet war
#[no_mangle] pub static mut NMEA_BUSY: u32 = 0;

/// USART1 (PA9) und USART2 (PA2) mit 38400 Baud wie usart_1_driver.cpp / usart_2_driver.cpp
pub fn init() {
    modify(RCC_APB2ENR, 0, 1 << 4);
    modify(RCC_APB1ENR, 0, 1 << 17);
    gpio_af(GPIOA, 9, 7, false, false);
    gpio_af(GPIOA, 10, 7, false, false);
    gpio_af(GPIOA, 2, 7, false, false);
    wr(U1 + 8, (84_000_000 + BAUD / 2) / BAUD);
    wr(U2 + 8, (42_000_000 + BAUD / 2) / BAUD);
    wr(U1 + 0xC, CR1_ON);
    wr(U2 + 0xC, CR1_ON);
    unsafe {
        cortex_m::peripheral::NVIC::unmask(stm32_metapac::Interrupt::USART1);
        cortex_m::peripheral::NVIC::unmask(stm32_metapac::Interrupt::USART2);
        ACTIVE = true; NEXT_MS = millis();
    }
}
unsafe fn isr(port: usize, usart: u32, cr1: u32) {
    // TXE zaehlt nur mit TXEIE: sonst weckt ein Empfang auch den Sendeteil
    if rd(usart) & 0x80 == 0 || rd(usart + 0xC) & TXEIE == 0 { return; }
    let k = SENT[port];
    if k < OUT_LEN { wr(usart + 4, OUT[k] as u32); core::ptr::write_volatile(&raw mut SENT[port], k + 1); }
    if k + 1 >= OUT_LEN { wr(usart + 0xC, cr1); }
}
/// USART1: CR1 mit Empfang, sobald `start` ihn freigegeben hat
unsafe fn u1_cr1() -> u32 { if RX_READY { CR1_ON | RX_ON } else { CR1_ON } }
#[no_mangle]
pub extern "C" fn USART1() {
    unsafe {
        let sr = rd(U1);
        if RX_READY && sr & ((1 << 5) | (1 << 3)) != 0 {      // RXNE, ORE: SR dann DR lesen loescht beides
            let b = rd(U1 + 4) as u8;
            if sr & (1 << 5) != 0 && !RX.send(b) { UART1_RX_DROPPED += 1; }
        }
        isr(0, U1, u1_cr1());
    }
}
#[no_mangle] pub extern "C" fn USART2() { unsafe { isr(1, U2, CR1_ON) } }
fn busy() -> bool { unsafe { (0..2).any(|k| core::ptr::read_volatile(&raw const SENT[k]) < OUT_LEN) } }
fn send(l: &[u8]) {
    #[cfg(feature = "usb")] crate::usb::write(l);
    if l.is_empty() || l.len() > BLOCK { return; }
    // Bluetooth auch dann, wenn USART1/2 noch belegt sind (NMEA_Output.cpp)
    crate::bluetooth::transmit(l);
    send_uart(l);
}
/// nur USART1/2; `l` hoechstens BLOCK lang
fn send_uart(l: &[u8]) {
    if busy() { unsafe { NMEA_BUSY += 1; } return; }
    cortex_m::interrupt::free(|_| unsafe {
        OUT[..l.len()].copy_from_slice(l);
        OUT_LEN = l.len();
        SENT = [0; 2];
        wr(U1 + 0xC, u1_cr1() | TXEIE);
        wr(U2 + 0xC, CR1_ON | TXEIE);
    });
}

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

const PERIOD_MS: u32 = 250;      // NMEA_REPORTING_PERIOD
const DECIMATION: u32 = 6;       // NMEA_DECIMATION_RATIO
static mut NEXT_MS: u32 = 0;
static mut COUNT: u32 = DECIMATION;
static mut RUNNING: bool = false;
/// NMEA_task.resume(): erst nach dem Anlauf des Organizers senden
pub fn start() {
    cortex_m::interrupt::free(|_| unsafe {
        RUNNING = true; NEXT_MS = millis();
        if DUMP_REQUESTED { DUMP = Some(dump_text::SensorDump::new()); }
        // wie USART_1_Init in der NMEA-Aufgabe: ab jetzt wird auch empfangen
        RX_READY = true;
        modify(U1 + 0xC, 0, RX_ON);
    });
}

/// Schleife `dump_sensor_readings` der C++-Aufgabe: mit 100 Hz mitteln, mit 2 Hz den Klartextblock an USB und USART1/2 senden.
/// Bluetooth bekommt dabei nichts, PLARS entfaellt. USB wird nur mit dem Feature usb bedient (das Original erzwingt es).
fn dump_service(d: &mut dump_text::SensorDump) {
    // wie synchronous_timer: Rueckstand nachholen, nach langem Halt neu ansetzen
    let now = millis();
    unsafe { if (now.wrapping_sub(NEXT_MS) as i32) > 500 { NEXT_MS = now; } }
    while unsafe { (now.wrapping_sub(NEXT_MS) as i32) >= 0 } {
        unsafe { NEXT_MS = NEXT_MS.wrapping_add(10); }
        let o = unsafe { &*(&raw const crate::comm::observations) };
        let sv = unsafe { &*(&raw const crate::comm::state_vector) };
        let induction = [sv[31], sv[32], sv[33]];
        d.decimate(o.static_pressure, o.supply_voltage, sv[19], induction);
        unsafe {
            DUMP_COUNT += 1;
            if DUMP_COUNT < 50 { continue; }
            DUMP_COUNT = 0;
        }
        let b = unsafe { &(*(&raw const crate::comm::coordinates)).0 };
        let r = dump_text::Reading {
            id: crate::hw::unique_id()[0], firmware: concat!("fw4-", env!("CARGO_PKG_VERSION")),
            acc: o.acc, gyro: o.gyro, mag: o.mag, pitot_pressure: o.pitot_pressure, temperature: o.static_sensor_temperature,
            sats: b[42], speed_acc: raw_f32(b, 32), hour: b[39], minute: b[40], second: b[41], sat_fix_type: b[43],
            rel_pos_ned: [raw_f32(b, 52), raw_f32(b, 56), raw_f32(b, 60)], rel_pos_heading: raw_f32(b, 64),
            nav_induction: induction, magnetic_disturbance: sv[27],
        };
        let mut p = alloc::vec::Vec::with_capacity(dump_text::SENSOR_TEXT_MAX);
        d.format(&r, &mut p);
        #[cfg(feature = "usb")] crate::usb::write(&p);
        if p.len() <= BLOCK { send_uart(&p); }
        drop(p); reset();
    }
}

/// Zeitplan der C++-Aufgabe (NMEA_Output.cpp): alle 250 ms Lage, Vario und (mit Fix) Wind, jedes 6. Mal dazu RMC, GGA, PLARB, PLARD,
/// mittlerer Wind (mit Fix) und PLARF. Ohne IMU entfallen die schnellen Zeilen, Kurs und Geschwindigkeit kommen dann vom Empfaenger.
/// Laeuft nach der Uhr und auch aus den Warteschleifen des Sensor-Neustarts (crate::background).
pub fn service() {
    use larus_algo::nmea::*;
    use alloc::vec::Vec;
    unsafe {
        if !ACTIVE || !RUNNING { return; }
        if let Some(d) = DUMP.as_mut() { dump_service(d); return; }
        if (millis().wrapping_sub(NEXT_MS) as i32) < 0 { return; }
        NEXT_MS = NEXT_MS.wrapping_add(PERIOD_MS);
        if (millis().wrapping_sub(NEXT_MS) as i32) > 0 { NEXT_MS = millis().wrapping_add(PERIOD_MS); }
    }
    let sv = unsafe { &*(&raw const crate::comm::state_vector) };
    let state = unsafe { crate::comm::system_state };
    let imu = state & crate::MTI_SENSOR_AVAILABLE != 0;
    let c = coords();
    let fix = c.sat_fix_type & 1 != 0;
    let mut p: Vec<u8> = Vec::with_capacity(BLOCK);
    if imu {
        if state & crate::comm::HORIZON_NOT_AVAILABLE == 0 { format_plara(sv[17], sv[18], sv[19], &mut p, true); }
        else { format_plara(0.0, 0.0, sv[19], &mut p, false); }
        format_plarv(sv[4], sv[5], sv[25], sv[1], sv[24], &mut p);
        if fix { format_plarw(sv[6], sv[7], b'I', &mut p); }
    }
    let slow = unsafe { COUNT -= 1; let s = COUNT == 0; if s { COUNT = DECIMATION; } s };
    if slow {
        let (mut speed, mut track) = (sv[2], sv[3]);
        if !imu {
            let b = unsafe { &(*(&raw const crate::comm::coordinates)).0 };
            let (north, east) = (raw_f32(b, 20), raw_f32(b, 24));
            speed = if fix { larus_algo::fmath::sqrt(north * north + east * east) } else { 0.0 };
            track = if fix { larus_algo::cmsis::atan2_fw(east, north) } else { 0.0 };
        }
        format_rmc(&c, speed, track, &mut p);
        format_gga(&c, &mut p);
        format_plarb(unsafe { crate::comm::observations.supply_voltage }, &mut p);
        format_plard(sv[26], b'M', &mut p);
        if imu && fix { format_plarw(sv[9], sv[10], b'A', &mut p); }
        format_plarf(concat!("fw4-", env!("CARGO_PKG_VERSION")).as_bytes(), &mut p);
    }
    // am CAN empfangene Einstellungen als PLARS wiedergeben (NMEA_Output.cpp: nach den langsamen Zeilen)
    while let Some(s) = unsafe { crate::cmd::SETTINGS.receive() } { format_plars(s.value, s.kind as u32, &mut p); }
    send(&p);
    drop(p); reset();
}

/// Selbsttest (Feature nmeatest): gleiche Faelle wie host/nmea_cmp auf USART6
pub fn selftest(n: u32) {
    cases::run_cases(n, &mut |l: &[u8]| { if l.is_empty() { reset(); } for &b in l { crate::hw::putc(b); } });
    crate::hw::puts("NMEATEST FERTIG\r\n");
}

mod cases { include!("../../nmea_cases.rs"); }
