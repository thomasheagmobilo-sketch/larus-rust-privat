//! Leuchtdioden und Kartenschalter: PD3 GNSS, PD4 Karte, PD5 Lebenszeichen, PD6 (rot) Sensor fehlt, PC13 Karte steckt.
//! communicator.cpp (GNSS, rot), watchdog_handler.cpp (Lebenszeichen, Karte neu eingesteckt), flexible_log_file_implementation.cpp (PD4)
#![allow(static_mut_refs)]
use crate::hw::{gpio_in, modify, gpio_out, gpio_read, gpio_write, millis, GPIOC, GPIOD};
use crate::{comm, cmd};
use larus_gnss::Receiver;

const GNSS_LED: u32 = 3;
const CARD_LED: u32 = 4;
const ALIVE_LED: u32 = 5;
const ERROR_LED: u32 = 6;
/// MTi | GNSS | MS5611 | Staudruck (system_state.h, essential_sensors_mask)
const ESSENTIAL: u32 = crate::MTI_SENSOR_AVAILABLE | larus_gnss::GNSS_AVAILABLE | crate::MS5611_STATIC_AVAILABLE | crate::PITOT_SENSOR_AVAILABLE;

struct Panel { last: u32, ticks: u32, without_card: u32, inserted: bool, on_ground: u32, seen: bool }
static mut P: Panel = Panel { last: 0, ticks: 0, without_card: 0, inserted: false, on_ground: 0, seen: false };

pub fn init() {
    for p in [GNSS_LED, CARD_LED, ALIVE_LED, ERROR_LED] { gpio_out(GPIOD, p, false, false); }
    // GPS_RESETN (aktiv low): freigeben wie MPU_initialization.cpp:480, sonst bleibt der Empfaenger im Reset. Kein Low-Impuls:
    // gleich danach gehen die Konfigurationssaetze an den F9P.
    gpio_out(GPIOD, 15, false, true);
    gpio_in(GPIOC, 13);
    modify(GPIOC + 0x0C, 3 << 26, 2 << 26);   // Pulldown: 1 = Karte steckt
    // die Karte wird vorher angemeldet (storage::start): LED an bis zum ersten Schreibzugriff (uSD_handler.cpp:532)
    #[cfg(feature = "sd")]
    card(unsafe { crate::storage::MOUNTED });
}
/// der Schalter meldet seit gut 0,5 s keine Karte. Nur glaubhaft, wenn er schon einmal eine gemeldet hat.
#[cfg(feature = "sd")]
pub fn card_pulled() -> bool { unsafe { P.seen && P.without_card >= 12 } }
#[cfg(feature = "sd")]
pub fn card(on: bool) { gpio_write(GPIOD, CARD_LED, on); }

/// aus der Hauptschleife und allen Warteschleifen; arbeitet alle 10 ms
pub fn service() {
    let p = unsafe { &mut P };
    let now = millis();
    if now.wrapping_sub(p.last) < 10 { return; }
    p.last = now;
    p.ticks = p.ticks.wrapping_add(1);

    let fix = unsafe { (*(&raw const comm::coordinates)).0[43] } & 3;
    let n = p.ticks & 0xff;
    // 1 = Fix: kurzer Blitz je 2,56 s; 3 = Fix und Richtung (nur mit zwei Antennen): Doppelblitz
    let lit = match (fix, comm::receiver()) {
        (1, _) => n & 0xe0 == 0xe0,
        (3, r) if r != Receiver::M9n => n & 0xa0 == 0xa0,
        _ => false,
    };
    gpio_write(GPIOD, GNSS_LED, lit);

    let need = ESSENTIAL | if comm::receiver() != Receiver::M9n { larus_gnss::D_GNSS_AVAILABLE } else { 0 };
    gpio_write(GPIOD, ERROR_LED, unsafe { comm::system_state } & need != need);

    if p.ticks % 4 != 0 { return; }      // 40 ms: Takt der Watchdog-Aufgabe
    gpio_write(GPIOD, ALIVE_LED, p.ticks & 0x40 != 0);
    if gpio_read(GPIOC, 13) {
        p.seen = true;
        if p.without_card >= 25 { p.inserted = true; }
        p.without_card = 0;
        // Neustart liest Einstellungen und Update der neuen Karte; nie im Flug, und erst 2 s nach der Landung
        p.on_ground = if cmd::airborne() { 0 } else { p.on_ground + 1 };
        if p.inserted && p.on_ground > 50 { crate::crash::user_reset("SD card inserted", 0); }
    } else if p.without_card < 25 { p.without_card += 1; }
}
