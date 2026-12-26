//! Xsens MTi-1 ueber SPI1 (MTSSP) im Abfragebetrieb. Ablauf und Datenabbildung wie `xSense/mti1.cpp` (GPL-3, Dr. Klaus Schaefer).
use crate::hw::{delay_ms, gpio_af, gpio_in, gpio_out, gpio_read, gpio_write, millis, modify, rd, wr, GPIOA, GPIOD, RCC_APB2ENR};
use core::sync::atomic::{AtomicU32, Ordering};

pub static DRDY_EDGES: AtomicU32 = AtomicU32::new(0);

const SPI1: u32 = 0x4001_3000;
const EXTI: u32 = 0x4001_3C00;
const SYSCFG: u32 = 0x4001_3800;
const CS: u32 = 4; // PA4
const PSEL0: u32 = 10; const PSEL1: u32 = 11; const DRDY: u32 = 12; const NRST: u32 = 13; // Port D

pub const CONFIG_DATA: [u8; 16] = [0x40, 0x20, 0x00, 0x64, 0x80, 0x20, 0x00, 0x64, 0xC0, 0x20, 0x00, 0x64, 0xE0, 0x20, 0x00, 0x00];

pub struct MtiValues { pub acc: [f32; 3], pub gyro: [f32; 3], pub mag: [f32; 3] }

pub fn init_ports_and_reset() {
    modify(RCC_APB2ENR, 0, (1 << 12) | (1 << 14)); // SPI1, SYSCFG
    gpio_af(GPIOA, 5, 5, false, false);
    gpio_af(GPIOA, 6, 5, false, false);
    gpio_af(GPIOA, 7, 5, false, false);
    gpio_out(GPIOA, CS, false, true);
    gpio_out(GPIOD, PSEL0, false, false);
    gpio_out(GPIOD, PSEL1, false, true);
    gpio_out(GPIOD, NRST, true, true);
    gpio_in(GPIOD, DRDY);
    // SPI1: Master, Mode 3 (CPOL=1, CPHA=1), 8 Bit, Software-NSS, 84 MHz/128 = 656 kHz wie MX_SPI1_Init (MTi-1: hoechstens 2 MHz)
    wr(SPI1, 0);
    wr(SPI1, 1 | (1 << 1) | (1 << 2) | (6 << 3) | (1 << 8) | (1 << 9));
    modify(SPI1, 0, 1 << 6);
    // EXTI12 <- PD12 (EXTICR4 Feld 0 = Port D = 3), steigende Flanke
    modify(SYSCFG + 0x14, 0xF, 3);
    modify(EXTI + 8, 0, 1 << 12);
    modify(EXTI, 0, 1 << 12);
    unsafe { cortex_m::peripheral::NVIC::unmask(stm32_metapac::Interrupt::EXTI15_10); }
    gpio_write(GPIOD, NRST, false);
    delay_ms(20);
    gpio_write(GPIOD, NRST, true);
    delay_ms(1);
}

#[no_mangle]
pub extern "C" fn EXTI15_10() {
    wr(EXTI + 0x14, 1 << 12);
    DRDY_EDGES.fetch_add(1, Ordering::Relaxed);
}

pub fn drdy_line() -> bool { gpio_read(GPIOD, DRDY) }

/// Wartet auf eine DRDY-Flanke (wie MTi_ready.wait): true bei Flanke, false bei Zeitablauf
pub fn wait_drdy(seen: &mut u32, timeout_ms: u32) -> bool {
    let t = millis();
    loop {
        let e = DRDY_EDGES.load(Ordering::Relaxed);
        if e != *seen { *seen = e; return true; }
        if millis().wrapping_sub(t) >= timeout_ms { return false; }
        crate::background();
        cortex_m::asm::wfi();
    }
}

fn xfer(b: u8) -> u8 {
    while rd(SPI1 + 8) & (1 << 1) == 0 {}
    wr(SPI1 + 0xC, b as u32);
    while rd(SPI1 + 8) & 1 == 0 {}
    rd(SPI1 + 0xC) as u8
}

/// Freigeben erst, wenn das letzte Bit draussen ist (BSY), danach Pause: das Original hat zwischen zwei Uebertragungen DMA-Ende,
/// Interrupt und Aufgabenwechsel (spi.cpp:79), die IMU braucht Zeit, bis sie den naechsten Auftrag annimmt.
fn cs(low: bool) {
    if low { gpio_write(GPIOA, CS, false); return; }
    let mut n = 0u32;
    while rd(SPI1 + 8) & (1 << 7) != 0 { n += 1; if n > 1000 { break; } }
    gpio_write(GPIOA, CS, true);
    cortex_m::asm::delay(168 * 10);
}

/// Steuernachricht (Opcode 3): MID, LEN, Daten, Pruefsumme
pub fn send_xbus(mid: u8, data: &[u8]) {
    cs(true);
    xfer(3); xfer(0); xfer(0); xfer(0);
    xfer(mid); xfer(data.len() as u8);
    let mut sum: u32 = 0xff + mid as u32 + data.len() as u32;
    for &b in data { xfer(b); sum += b as u32; }
    xfer((0u32.wrapping_sub(sum)) as u8);
    cs(false);
}

fn read_pipe_status() -> (u16, u16) {
    cs(true);
    xfer(4); xfer(0); xfer(0); xfer(0);
    let n0 = xfer(0) as u16; let n1 = xfer(0) as u16; let m0 = xfer(0) as u16; let m1 = xfer(0) as u16;
    cs(false);
    (n0 | (n1 << 8), m0 | (m1 << 8))
}

fn read_pipe(opcode: u8, buf: &mut [u8]) {
    cs(true);
    xfer(opcode); xfer(0); xfer(0); xfer(0);
    for b in buf.iter_mut() { *b = xfer(0); }
    cs(false);
}

pub const BUF: usize = 128;
/// readDataFrom_MTI: puffer = [0xFA, 0xFF, Pipe-Inhalt...]; bei Messrahmen werden die Werte in `v` uebernommen.
pub fn read_data(buf: &mut [u8; BUF], v: &mut MtiValues) -> bool {
    let (ns, ms) = read_pipe_status();
    buf[0] = 0xFA; buf[1] = 0xFF;
    let mut got = false;
    if ns != 0 && (ns as usize) < BUF - 1 { read_pipe(5, &mut buf[2..2 + ns as usize]); }
    if ms != 0 && (ms as usize) < BUF - 1 {
        read_pipe(6, &mut buf[2..2 + ms as usize]);
        if buf[4] == 0x40 && buf[0x13] == 0x80 && buf[0x22] == 0xC0 {
            let f = |o: usize| f32::from_bits(u32::from_be_bytes([buf[o], buf[o + 1], buf[o + 2], buf[o + 3]]));
            let x = f(0x07); if x.is_finite() { v.acc[0] = -x; }
            let x = f(0x0b); if x.is_finite() { v.acc[1] = x; }
            let x = f(0x0f); if x.is_finite() { v.acc[2] = -x; }
            let isnormal = |x: f32| x.is_finite() && x != 0.0 && x.abs() >= f32::MIN_POSITIVE;
            let x = f(0x16); v.gyro[0] = if isnormal(x) { -x } else { 0.0 };
            let x = f(0x1a); v.gyro[1] = if isnormal(x) { x } else { 0.0 };
            let x = f(0x1e); v.gyro[2] = if isnormal(x) { -x } else { 0.0 };
            let x = f(0x25); if x.is_finite() { v.mag[0] = -x; }
            let x = f(0x29); if x.is_finite() { v.mag[1] = x; }
            let x = f(0x2d); if x.is_finite() { v.mag[2] = -x; }
            got = true;
        }
    }
    got
}

pub fn config_ok(data: &[u8]) -> bool {
    let mut counter = 0;
    while counter < CONFIG_DATA.len() && CONFIG_DATA[counter] == data[counter] { counter += 1; }
    counter == CONFIG_DATA.len() - 2
}

/// Initialisierungsablauf wie `run()` in mti1.cpp bis zum Beginn der Messschleife; false = Neustart noetig
pub fn bring_up(seen: &mut u32, v: &mut MtiValues) -> bool {
    let mut buf = [0u8; BUF];
    init_ports_and_reset();
    delay_ms(400);
    if !drdy_line() { return false; }
    read_data(&mut buf, v);
    delay_ms(20);
    loop {
        send_xbus(0xC0, &[]);                       // ReqOutputConfig
        if !wait_drdy(seen, 400) { return false; }
        read_data(&mut buf, v);
        if config_ok(&buf[4..]) { break; }
        send_xbus(0x30, &[]);                       // GotoConfig
        delay_ms(20);
        send_xbus(0xC0, &CONFIG_DATA);              // SetOutputConfig
        if !wait_drdy(seen, 400) { return false; }
        read_data(&mut buf, v);
        if config_ok(&buf[2..]) { break; }
    }
    send_xbus(0x10, &[]);                           // GotoMeasurement
    if !wait_drdy(seen, 400) { return false; }
    read_data(&mut buf, v);
    for _ in 0..5 {
        if !wait_drdy(seen, 400) { return false; }
        read_data(&mut buf, v);
    }
    true
}
