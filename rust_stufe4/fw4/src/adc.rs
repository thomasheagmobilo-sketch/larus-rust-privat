//! Versorgungsspannung ueber ADC1 (Einzelwandlung, wie adc_sense.cpp: Faktor 11 * 3,3 V / 4096).
//! Kanal 10 (PC0), 3 Takte Abtastzeit, ADC-Takt PCLK2/4 = 21 MHz wie MX_ADC1_Init der C++-Firmware.
use crate::hw::{gpio_analog, modify, rd, wr, GPIOC, RCC_APB2ENR};
const ADC1: u32 = 0x4001_2000;
pub fn init() {
    modify(RCC_APB2ENR, 0, 1 << 8);
    gpio_analog(GPIOC, 0);
    modify(ADC1 + 0x304, 3 << 16, 1 << 16);   // CCR.ADCPRE = PCLK2/4 (mehr als 36 MHz sind nicht zulaessig)
    modify(ADC1 + 0x0C, 7, 0);                // SMPR1: Kanal 10, 3 Takte
    wr(ADC1 + 0x2C, 0);                       // SQR1: eine Wandlung
    wr(ADC1 + 0x34, 10);                      // SQR3: Kanal 10
    wr(ADC1 + 0x08, 1);                // ADON
}
pub fn supply_voltage() -> f32 {
    wr(ADC1 + 0x08, rd(ADC1 + 0x08) | 1 | 0x4000_0000);   // ADON + SWSTART
    let mut n = 0u32;
    while rd(ADC1) & 2 == 0 { n += 1; if n > 100_000 { return 0.0; } }
    let v = rd(ADC1 + 0x4C) & 0xFFF;
    v as f32 * (11.0f32 * 3.3f32 / 4096.0f32)
}
