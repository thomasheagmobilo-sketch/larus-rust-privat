//! Versorgungsspannung ueber ADC1 (Einzelwandlung, wie adc_sense.cpp: Faktor 11 * 3,3 V / 4096).
//! Kanalnummer/Abtastzeit aus der CubeMX-Initialisierung der C++-Firmware sind hier NICHT uebernommen (nur im Simulator geprueft).
use crate::hw::{modify, rd, wr, RCC_APB2ENR};
const ADC1: u32 = 0x4001_2000;
pub fn init() {
    modify(RCC_APB2ENR, 0, 1 << 8);
    wr(ADC1 + 0x08, 1);                // ADON
}
pub fn supply_voltage() -> f32 {
    wr(ADC1 + 0x08, rd(ADC1 + 0x08) | 1 | 0x4000_0000);   // ADON + SWSTART
    let mut n = 0u32;
    while rd(ADC1) & 2 == 0 { n += 1; if n > 100_000 { return 0.0; } }
    let v = rd(ADC1 + 0x4C) & 0xFFF;
    v as f32 * (11.0f32 * 3.3f32 / 4096.0f32)
}
