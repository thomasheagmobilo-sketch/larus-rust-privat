//! GNSS-Empfaenger der Larus-Sensorbox: M9N, F9P+F9P (Moving Base), F9P+F9H (zweiter Empfaenger) und X20D.
//! Reine Logik ohne Hardwarezugriff, ohne Speicherverwaltung, ohne Abhaengigkeiten.
//! Portiert aus der Larus-Firmware von Dr. Klaus Schaefer (Copyright 2021, GPL-3.0); diese Bearbeitung
//! GPL-3.0-or-later, nur lokal.
//!
//! Drei Schichten: [`parse`] (Rahmen -> Koordinatenfeld), [`driver`] (Zustandsautomat: Ereignisse rein, Aktionen raus),
//! [`config`] (Werte je Empfaenger mit C++-Fundstelle).
//!
//! | Rust | C++ |
//! |---|---|
//! | `parse::update` | `GNSS_type::update` + `report_dead_GNSS` (`Drivers/Custom/GNSS.cpp`) |
//! | `parse::update_delta_x20d` | `GNSS_type::update_delta_X20D` |
//! | `parse::update_delta_f9x` | `GNSS_type::update_delta_F9x` |
//! | `parse::update_combined` | `GNSS_type::update_combined` |
//! | `parse::pvt_data_updated` | `GNSS_PVT_data_updated` |
//! | `parse::clear_heading` / `clear_sat_fix_type` | gleichnamig in `GNSS.h` |
//! | `driver::PrimaryDriver` | `USART_3_runnable` (`Communication/GNSS_driver.cpp`) |
//! | `driver::SecondDriver` | `USART_4_runnable` (`Communication/D_GNSS_driver.cpp`) |
//! | `Receiver::from_config`, `driver::Watchdog` | `communicator_runnable` (`Communication/communicator.cpp`) |
//!
//! Nicht portiert: `SUPPORT_D_GNSS_ACCURACY` (in der Firmware nirgends eingeschaltet), LED-Muster.
#![cfg_attr(not(test), no_std)]

pub mod config;
pub mod driver;
pub mod parse;

pub use config::{Receiver, Uart};
pub use driver::{Action, Actions, Event, PrimaryDriver, SecondDriver, Watchdog, WatchdogStep};
pub use parse::{Coordinates, Decoded, GnssResult};

/// Bits in `sat_fix_type` (GNSS.h)
pub const SAT_FIX_NONE: u8 = 0;
pub const SAT_FIX: u8 = 1;
pub const SAT_HEADING: u8 = 2;
pub const CARRIER_SOLUTION_MASK: u8 = 0xC0;
/// Bits im Systemzustand (system_state.h)
pub const GNSS_AVAILABLE: u32 = 0x1;
pub const D_GNSS_AVAILABLE: u32 = 0x2;

#[cfg(test)]
mod tests;
