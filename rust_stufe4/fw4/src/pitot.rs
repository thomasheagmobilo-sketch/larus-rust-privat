//! Pitot-Sensor HCLA 1 PSI (I2C1, 0x28), wie `Drivers/Custom/i2c1_sensors.cpp`.
use crate::i2c;


const ADDR: u8 = 0x28 << 1;
const SPAN: f32 = 0.5261;
const OFFSET: i32 = 1638;
/// "then the sensor counts as missing, after ~0.5s": jeder Fehler kostet einen Neustart von 210 ms
pub const FAILURE_LIMIT: u32 = 3;
const RESTART_CYCLES: u32 = 20;

pub struct Pitot { failures: u32, pause: u32 }
pub enum PitotResult { Value(f32), Failed { available: bool } }

impl Pitot {
    pub const fn new() -> Self { Pitot { failures: 0, pause: 0 } }
    fn read_raw(&self) -> Option<u32> {
        let mut d = [0u8; 2];
        i2c::read(crate::i2c::I2C1, ADDR, &mut d).ok()?;
        Some(((d[0] as u32) << 8) | d[1] as u32)
    }
    fn failed(&mut self) -> PitotResult {
        self.failures = (self.failures + 1).min(FAILURE_LIMIT);
        PitotResult::Failed { available: self.failures < FAILURE_LIMIT }
    }
    /// `I2C_Init` und erste, verworfene Messung (Start und Neustart); danach 10 ms bis zum ersten Messwert
    pub fn restart(&mut self) -> PitotResult {
        i2c::init(crate::i2c::I2C1);
        if self.read_raw().is_none() { self.failed() } else { PitotResult::Failed { available: self.failures < FAILURE_LIMIT } }
    }
    /// je 10-ms-Zyklus ein Lesevorgang; nach einem Fehler 200 ms Pause und Neustart des Busses wie im Original
    pub fn poll(&mut self) -> PitotResult {
        if self.pause > 0 {
            self.pause -= 1;
            if self.pause == 0 { return self.restart(); }
            return PitotResult::Failed { available: self.failures < FAILURE_LIMIT };
        }
        match self.read_raw() {
            Some(raw) if raw & 0xC000 == 0 => {
                self.failures = 0;
                PitotResult::Value(((raw as i32 - OFFSET) as f32) * SPAN)
            }
            _ => { self.pause = RESTART_CYCLES; self.failed() }
        }
    }
}
