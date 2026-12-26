//! MS5611 (I2C2, Adresse 0xEE), Wandlung/Rechnung bytegenau wie `Drivers/Custom/ms5611.cpp` (GPL-3, Maximilian Betz).
use crate::hw::{delay_ms, micros};
use crate::i2c;


const ADDR: u8 = 0xEE;
const CMD_RESET: u8 = 0x1E;
const CMD_CONV: u8 = 0x40;
const D1_4096: u8 = 0x08;
const D2_4096: u8 = 0x10 | 0x08;

pub struct Ms5611 {
    prom: [u16; 8],
    pub pressure_octapascal: i32,
    pub temperature_centi: i32,
    adc_t: u32,
    adc_p: u32,
    measure_temperature: bool,
    conv_start: u32,
    phase: Phase,
    wait: u32,
}

/// Zustand des Wiederanlaufs in 10-ms-Schritten (die C++-Aufgabe wartet dafuer mit delay())
#[derive(Clone, Copy, PartialEq)]
enum Phase { Running, Pause, Prom, FirstT, FirstP }
/// laengste Wandlungszeit bei OSR 4096 (Datenblatt 9,04 ms); vorher gelesen liefert der ADC 0
const CONVERSION_US: u32 = 9_100;
const RETRY_CYCLES: u32 = 100;

fn bus() -> u32 { crate::i2c::I2C2 }

impl Ms5611 {
    pub const fn new() -> Self { Ms5611 { prom: [0; 8], pressure_octapascal: 0, temperature_centi: 0, adc_t: 0, adc_p: 0, measure_temperature: false, conv_start: 0, phase: Phase::Running, wait: 0 } }
    pub fn pressure(&self) -> f32 { self.pressure_octapascal as f32 * 0.125 }
    pub fn temperature(&self) -> f32 { self.temperature_centi as f32 * 0.01 }

    fn crc4(&mut self) -> u8 {
        let mut n_rem: u32 = 0;
        let crc_read = self.prom[7];
        self.prom[7] &= 0xff00;
        for cnt in 0..16usize {
            if cnt % 2 == 1 { n_rem ^= (self.prom[cnt >> 1] & 0x00ff) as u32; } else { n_rem ^= (self.prom[cnt >> 1] >> 8) as u32; }
            for _ in 0..8 { if n_rem & 0x8000 != 0 { n_rem = (n_rem << 1) ^ 0x3000; } else { n_rem <<= 1; } }
        }
        n_rem = 0x000f & (n_rem >> 12);
        self.prom[7] = crc_read;
        n_rem as u8
    }

    fn read24(&self) -> Option<u32> {
        self.try_read24().ok()
    }
    fn try_read24(&self) -> Result<u32, i2c::I2cError> {
        let mut b = [0u8; 3];
        i2c::read_register(bus(), ADDR, 0x00, &mut b)?;
        Ok(((b[0] as u32) << 16) | ((b[1] as u32) << 8) | b[2] as u32)
    }
    fn start_conv(&mut self, cmd: u8) -> bool { self.conv_start = micros(); i2c::write(bus(), ADDR, &[CMD_CONV | cmd]).is_ok() }
    fn start_pressure(&mut self) -> bool { self.start_conv(D1_4096 & 0x0f) }
    fn start_temperature(&mut self) -> bool { self.start_conv(D2_4096 & 0x1f) }

    fn calibrate(&mut self, d1: u32, d2: u32) {
        let p = &self.prom;
        let d1 = d1 as i64; let d2 = d2 as i64;
        let dt = d2 - ((p[5] as u32) << 8) as i64;
        let mut off = ((p[2] as i64) << 16) + ((dt * p[4] as i64) >> 7);
        let mut sens = ((p[1] as i64) << 15) + ((dt * p[3] as i64) >> 8);
        let mut celsius = ((dt * p[6] as i64) >> 23) + 2000;
        if celsius < 2000 {
            let t2 = (dt * dt) >> 31;
            let mut temp = celsius - 2000;
            let mut off2 = (5 * temp * temp) >> 1;
            let mut sens2 = (5 * temp * temp) >> 2;
            if celsius < -1500 {
                temp = celsius + 1500;
                off2 += 7 * temp * temp;
                sens2 += (11 * temp * temp) >> 1;
            }
            celsius -= t2; off -= off2; sens -= sens2;
        }
        if celsius > -5000 && celsius < 10000 { self.temperature_centi = celsius as i32; }
        let pressure_raw = ((((d1 * sens) >> 21) - off) >> 12) as i32;
        if pressure_raw > 80000 && pressure_raw < 880000 { self.pressure_octapascal = pressure_raw; }
    }

    pub fn initialize(&mut self) -> bool {
        if i2c::write(bus(), ADDR, &[CMD_RESET]).is_err() { return false; }
        delay_ms(5);
        if !self.read_prom() { return false; }
        if !self.start_temperature() { return false; }
        delay_ms(15);
        // getRawDx: Wandlung erneut starten, 10 ms warten, lesen
        let _ = i2c::write(bus(), ADDR, &[CMD_CONV | D2_4096 & 0x1f]);
        delay_ms(10);
        self.adc_t = match self.read24() { Some(v) => v, None => 0xffff_ffff };
        if !self.start_pressure() { return false; }
        delay_ms(15);
        let _ = i2c::write(bus(), ADDR, &[CMD_CONV | D1_4096 & 0x1f]);
        delay_ms(10);
        self.adc_p = match self.read24() { Some(v) => v, None => 0xffff_ffff };
        let (p, t) = (self.adc_p, self.adc_t);
        self.calibrate(p, t);
        if !self.start_temperature() { return false; }
        self.measure_temperature = true;
        delay_ms(15);
        self.phase = Phase::Running;
        true
    }
    fn read_prom(&mut self) -> bool {
        for j in 0..8u8 {
            let mut b = [0u8; 2];
            if i2c::read_register(bus(), ADDR, 0xA0 + j * 2, &mut b).is_err() { return false; }
            self.prom[j as usize] = ((b[0] as u16) << 8) + b[1] as u16;
        }
        let expected = (self.prom[7] & 0x000f) as u8;
        self.crc4() == expected
    }

    /// Sensor ausgefallen: Bus neu starten und nach 1 s einen neuen Anlauf beginnen
    pub fn fail(&mut self) { self.phase = Phase::Pause; self.wait = RETRY_CYCLES; }

    /// je 100-Hz-Zyklus: Messschritt oder, nach einem Ausfall, ein Schritt des Wiederanlaufs. Die uebrige Firmware laeuft weiter
    /// (in der C++-Firmware steht nur die Aufgabe P_ABS). Rueckgabe: Sensor verfuegbar
    pub fn poll(&mut self) -> bool {
        match self.phase {
            Phase::Running => {
                if self.update() { return true; }
                // C++: sofort neu initialisieren, erst nach einem Fehlschlag 1 s warten
                self.phase = Phase::Pause; self.wait = 0;
            }
            Phase::Pause => {
                if self.wait > 0 { self.wait -= 1; return false; }
                i2c::init(bus());
                if i2c::write(bus(), ADDR, &[CMD_RESET]).is_ok() { self.phase = Phase::Prom; } else { self.fail(); }
            }
            Phase::Prom => { if self.read_prom() && self.start_temperature() { self.phase = Phase::FirstT; } else { self.fail(); } }
            Phase::FirstT => {
                if !self.conversion_done() { return false; }
                match self.read24() { Some(v) if self.start_pressure() => { self.adc_t = v; self.phase = Phase::FirstP; } _ => self.fail() }
            }
            Phase::FirstP => {
                if !self.conversion_done() { return false; }
                match self.read24() {
                    Some(v) if self.start_temperature() => {
                        self.adc_p = v;
                        let t = self.adc_t; self.calibrate(v, t);
                        self.measure_temperature = true;
                        self.phase = Phase::Running;
                        return true;
                    }
                    _ => self.fail(),
                }
            }
        }
        false
    }
    fn conversion_done(&self) -> bool { micros().wrapping_sub(self.conv_start) >= CONVERSION_US }

    /// ein Messschritt (alle 10 ms); false = Busfehler (Neuinitialisierung)
    fn update(&mut self) -> bool {
        // Folgt ein Zyklus dicht auf einen langen (SD-Schreiben, Flash), ist die Wandlung noch nicht fertig: naechstes Mal lesen
        if !self.conversion_done() { return true; }
        let mut tmp = 0xffff_ffffu32;
        let mut errors = 0;
        while tmp == 0xffff_ffff {
            tmp = match self.try_read24() {
                Ok(v) => v,
                // klemmender Bus: Wiederholen kostet nur Messzyklen, der Neuanlauf gibt den Bus frei (free_bus)
                Err(i2c::I2cError::Timeout) => return false,
                Err(_) => 0xffff_ffff,
            };
            errors += 1;
            if errors > 4 { return false; }
        }
        if self.measure_temperature {
            self.adc_t = tmp;
            // ohne gestartete Wandlung laege beim naechsten Lesen kein neuer Wert vor
            if !self.start_pressure() && !self.start_pressure() { return false; }
            self.measure_temperature = false;
        } else {
            self.adc_p = tmp;
            let (p, t) = (self.adc_p, self.adc_t);
            self.calibrate(p, t);
            if !self.start_temperature() && !self.start_temperature() { return false; }
            self.measure_temperature = true;
        }
        true
    }
}
