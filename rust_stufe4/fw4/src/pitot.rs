//! Pitot-Sensor HCLA 1 PSI (I2C1, 0x28), wie `Drivers/Custom/i2c1_sensors.cpp`.
use crate::i2c;


const ADDR: u8 = 0x28 << 1;
const SPAN: f32 = 0.5261;
const OFFSET: i32 = 1638;
pub const FAILURE_LIMIT: u32 = 3;

pub struct Pitot { pub failures: u32 }
pub enum PitotResult { Value(f32), Failed { available: bool } }

impl Pitot {
    pub const fn new() -> Self { Pitot { failures: 0 } }
    /// ein Lesevorgang; Value = gueltig, sonst Fehlzaehler (nach 3 Fehlern: Sensor gilt als fehlend)
    pub fn read(&mut self) -> PitotResult {
        let mut d = [0u8; 2];
        if i2c::read(crate::i2c::I2C1, ADDR, &mut d).is_ok() && (d[0] & 0xC0) == 0 {
            let raw = ((d[0] as u32) << 8) | d[1] as u32;
            self.failures = 0;
            PitotResult::Value(((raw as i32 - OFFSET) as f32) * SPAN)
        } else {
            self.failures += 1;
            if self.failures >= FAILURE_LIMIT { self.failures = FAILURE_LIMIT; PitotResult::Failed { available: false } }
            else { PitotResult::Failed { available: true } }
        }
    }
}
