//! Alt-Import: Einstellungen der allerersten Firmware (ST-Emulation: je Wort Kennung << 16 | 16-Bit-Wert, der letzte Eintrag gilt)
//! wie `import_legacy_EEPROM_data` in EEPROM_data_file_implementation.cpp und `EEPROM_convert` in persistent_data.cpp.
use crate::{rd, EepromFs, Flash, LegacyImport, RecoverError, ERASED_WORD};

/// HORIZON wird nicht uebernommen
const HORIZON: u32 = 34;

/// Parametertabelle (Kennung, Vorgabe) in der Reihenfolge von PERSISTENT_DATA
pub struct ImportLegacy<'a>(pub &'a [(u32, f32)]);

/// `EEPROM_convert` in Leserichtung; None: unbekannte Kennung
pub fn convert(id: u32, raw: u16) -> Option<f32> {
    let i = raw as i16 as f32;
    Some(match id {
        0 | 40 | 17 | HORIZON => raw as f32,
        6 | 4 => i,
        5 => i / 32768.0 + 1.0,
        41..=43 => i * 0.001,
        1..=3 => i / 32768.0 * core::f32::consts::PI,
        30 | 35 | 31 | 32 | 33 => raw as f32 / 655.36,
        _ => return None,
    })
}

/// `import_raw_EEPROM_data`: juengster Eintrag vor dem ersten geloeschten Wort
fn raw<F: Flash>(f: &F, id: u32, from: usize, words: usize) -> Option<u16> {
    if rd(f, from) & 0xffff == 0xEEEE { return None; }   // angefangener Seitentausch
    (from..from + words).map(|w| rd(f, w)).take_while(|&v| v != ERASED_WORD).filter(|v| v >> 16 == id).last().map(|v| v as u16)
}

impl<F: Flash, const N: usize> LegacyImport<F, N> for ImportLegacy<'_> {
    fn import(&mut self, fs: &mut EepromFs<N>, f: &mut F, from: usize, words: usize) -> Result<(), RecoverError> {
        for &(id, default) in self.0 {
            if id == HORIZON { continue; }
            let value = raw(f, id, from, words).and_then(|r| convert(id, r)).unwrap_or(default);
            // abgelehnte Werte wie im Original ohne Folgen: ensure_EEPROM_parameter_integrity ergaenzt danach die Vorgabe
            fs.store_slice(f, id as usize, &[value.to_bits()])?;
        }
        Ok(())
    }
}
