//! Grundausstattung: Register-Zugriff, Takt (168 MHz), SysTick-Millisekunden, GPIO, Debug-UART (USART6).
use core::ptr::{read_volatile, write_volatile};
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use cortex_m::peripheral::syst::SystClkSource;

#[inline(always)] pub fn rd(a: u32) -> u32 { unsafe { read_volatile(a as *const u32) } }
#[inline(always)] pub fn wr(a: u32, v: u32) { unsafe { write_volatile(a as *mut u32, v) } }
#[inline(always)] pub fn modify(a: u32, clear: u32, set: u32) { wr(a, (rd(a) & !clear) | set) }

pub const RCC: u32 = 0x4002_3800;
pub const RCC_CR: u32 = RCC;
pub const RCC_PLLCFGR: u32 = RCC + 4;
pub const RCC_CFGR: u32 = RCC + 8;
pub const RCC_AHB1ENR: u32 = RCC + 0x30;
#[cfg(feature = "usb")]
pub const RCC_AHB2ENR: u32 = RCC + 0x34;
pub const RCC_APB1ENR: u32 = RCC + 0x40;
pub const RCC_APB2ENR: u32 = RCC + 0x44;
pub const FLASH_ACR: u32 = 0x4002_3C00;
pub const GPIOA: u32 = 0x4002_0000;
pub const GPIOB: u32 = 0x4002_0400;
pub const GPIOC: u32 = 0x4002_0800;
pub const GPIOD: u32 = 0x4002_0C00;
pub const USART6: u32 = 0x4001_1400;

/// `UNIQUE_ID` (MPU_initialization.cpp): XOR der drei Worte vorneweg
pub fn unique_id() -> [u32; 4] {
    let w = [rd(0x1FFF_7A10), rd(0x1FFF_7A14), rd(0x1FFF_7A18)];
    [w[0] ^ w[1] ^ w[2], w[0], w[1], w[2]]
}

static MS: AtomicU32 = AtomicU32::new(0);
pub fn millis() -> u32 { MS.load(Ordering::Relaxed) }

/// aus dem SysTick (crash.rs): Millisekunde zaehlen; Rueckgabe: Zeit seit `wdt_feed`
pub fn tick() -> u32 { MS.fetch_add(1, Ordering::Relaxed); millis().wrapping_sub(FED.load(Ordering::Relaxed)) }
static FED: AtomicU32 = AtomicU32::new(0);

/// Mikrosekunden seit Start (SysTick-Zaehler; laeuft nach 71 min ueber, nur Differenzen benutzen)
pub fn micros() -> u32 {
    loop {
        let a = millis();
        let c = rd(0xE000_E018);
        if millis() == a { return a.wrapping_mul(1000).wrapping_add((SYSTICK_RELOAD - c) / 168); }
    }
}
const SYSTICK_RELOAD: u32 = 168_000 - 1;

/// Quarz der Sensorbox: 16 MHz (stm32f4xx_hal_conf.h HSE_VALUE, SystemClock_Config: M=8, N=168, P=2, Q=7).
/// Renode bildet die PLL nicht nach: ein falscher Wert faellt dort nicht auf, deshalb die Pruefung zur Uebersetzungszeit.
pub const HSE_HZ: u32 = 16_000_000;
const PLL_M: u32 = 8; const PLL_N: u32 = 168; const PLL_P: u32 = 2; const PLL_Q: u32 = 7;
const VCO: u32 = HSE_HZ / PLL_M * PLL_N;
const _: () = assert!(HSE_HZ / PLL_M == 2_000_000 && VCO >= 100_000_000 && VCO <= 432_000_000);
const _: () = assert!(VCO / PLL_P == 168_000_000 && VCO / PLL_Q == 48_000_000);

/// HSE 16 MHz -> PLL 168 MHz (M=8, N=168, P=2, Q=7), APB1 /4 = 42 MHz, APB2 /2 = 84 MHz
pub fn clock_init(syst: &mut cortex_m::peripheral::SYST) {
    modify(RCC_CR, 0, 1 << 16);
    let mut n = 0u32;
    // Quarz oder PLL kommen nicht: neu anfangen (C++: Error_Handler, Neustart). Mit dem internen Takt waeren alle Baudraten und Zeiten falsch.
    while rd(RCC_CR) & (1 << 17) == 0 { n += 1; if n > 1_000_000 { cortex_m::peripheral::SCB::sys_reset(); } }
    modify(RCC_APB1ENR, 0, 1 << 28);
    wr(FLASH_ACR, 5 | (1 << 8) | (1 << 9) | (1 << 10));
    modify(RCC_CFGR, (7 << 10) | (7 << 13), (5 << 10) | (4 << 13));
    wr(RCC_PLLCFGR, PLL_M | (PLL_N << 6) | ((PLL_P / 2 - 1) << 16) | (1 << 22) | (PLL_Q << 24));
    modify(RCC_CR, 0, 1 << 24);
    n = 0;
    while rd(RCC_CR) & (1 << 25) == 0 { n += 1; if n > 1_000_000 { cortex_m::peripheral::SCB::sys_reset(); } }
    modify(RCC_CFGR, 3, 2);
    n = 0;
    while (rd(RCC_CFGR) >> 2) & 3 != 2 { n += 1; if n > 1_000_000 { cortex_m::peripheral::SCB::sys_reset(); } }
    syst.set_clock_source(SystClkSource::Core);
    syst.set_reload(SYSTICK_RELOAD);
    syst.clear_current();
    syst.enable_counter();
    syst.enable_interrupt();
}

pub fn delay_ms(ms: u32) { wdt_feed(); let t = millis(); while millis().wrapping_sub(t) < ms { crate::background(); cortex_m::asm::wfi(); } wdt_feed(); }

/// Unabhaengiger Watchdog (IWDG, LSI): nachladen. Harmlos, solange er nicht gestartet ist.
pub const IWDG: u32 = 0x4000_3000;
#[inline(always)] pub fn wdt_feed() { wr(IWDG, 0xAAAA); FED.store(millis(), Ordering::Relaxed); }

pub fn gpio_clock_all() {
    // GPIOA..D, DMA1, DMA2
    modify(RCC_AHB1ENR, 0, 0xF | (1 << 21) | (1 << 22));
}

fn set2(port: u32, off: u32, pin: u32, v: u32) { modify(port + off, 3 << (pin * 2), v << (pin * 2)); }

pub fn gpio_af(port: u32, pin: u32, af: u32, open_drain: bool, pullup: bool) {
    set2(port, 0x00, pin, 2);                      // MODER = Alternate
    let reg = port + 0x20 + (pin / 8) * 4;
    modify(reg, 0xF << ((pin % 8) * 4), af << ((pin % 8) * 4));
    set2(port, 0x08, pin, 3);                      // sehr schnell
    modify(port + 4, 1 << pin, if open_drain { 1 << pin } else { 0 });
    set2(port, 0x0C, pin, if pullup { 1 } else { 0 });
}
pub fn gpio_out(port: u32, pin: u32, open_drain: bool, level: bool) {
    gpio_write(port, pin, level);
    set2(port, 0x00, pin, 1);
    set2(port, 0x08, pin, 3);
    modify(port + 4, 1 << pin, if open_drain { 1 << pin } else { 0 });
}
pub fn gpio_analog(port: u32, pin: u32) { set2(port, 0x0C, pin, 0); set2(port, 0x00, pin, 3); }
pub fn gpio_in_pullup(port: u32, pin: u32) { set2(port, 0x0C, pin, 1); set2(port, 0x00, pin, 0); }
pub fn gpio_in(port: u32, pin: u32) { set2(port, 0x00, pin, 0); }
pub fn gpio_write(port: u32, pin: u32, level: bool) { wr(port + 0x18, if level { 1 << pin } else { 1 << (pin + 16) }); }
pub fn gpio_read(port: u32, pin: u32) -> bool { rd(port + 0x10) & (1 << pin) != 0 }

// ---- Debug-Ausgabe USART6 (PC6) ----
pub fn debug_init() {
    modify(RCC_APB2ENR, 0, 1 << 5);
    gpio_af(GPIOC, 6, 8, false, false);
    wr(USART6 + 8, 84_000_000 / 115_200);
    wr(USART6 + 0xC, (1 << 13) | (1 << 3));
}
/// Gesetzt, solange der Bluetooth-Treiber die Schnittstelle braucht (bluetooth.rs): Text faellt dann weg
static MUTE: AtomicBool = AtomicBool::new(false);
pub fn debug_mute(on: bool) { MUTE.store(on, Ordering::SeqCst); }
/// Absturz: die Schnittstelle sofort zurueckholen (DMA2 Strom 7 aus, Debug-Einstellungen)
pub fn debug_take() {
    wr(0x4002_6400 + 0x10 + 7 * 0x18, 0);
    wr(USART6 + 0x14, 0);
    debug_init();
    debug_mute(false);
}
pub fn putc(c: u8) {
    if MUTE.load(Ordering::SeqCst) { return; }
    let mut n = 0u32;
    while rd(USART6) & (1 << 7) == 0 { n += 1; if n > 100_000 { return; } }
    wr(USART6 + 4, c as u32);
}
pub fn puts(s: &str) { for b in s.bytes() { putc(b); } }
pub fn put_u32(mut v: u32) {
    let mut b = [0u8; 10]; let mut i = 10;
    if v == 0 { putc(b'0'); return; }
    while v > 0 { i -= 1; b[i] = b'0' + (v % 10) as u8; v /= 10; }
    for k in i..10 { putc(b[k]); }
}
pub fn put_hex(v: u32) { for s in (0..8).rev() { let d = ((v >> (s * 4)) & 15) as u8; putc(if d < 10 { b'0' + d } else { b'a' + d - 10 }); } }
