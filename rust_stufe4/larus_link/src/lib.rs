//! STM32-Seite der SPI-Verbindung zum ESP32 ("wlan_link": Web-Oberflaeche, Dateiliste, Herunter-/Hochladen) und CAN-Bruecke.
//! Portierung von `Communication/wlan_link_protocol.{h,cpp}`, `wlan_link_handler.{h,cpp}` und `CAN_bridge.{h,cpp}`
//! (Larus Flight Sensor Firmware) von Dr. Klaus Schaefer (GPL-3.0); diese Bearbeitung GPL-3.0-or-later, nur lokal.
//!
//! Reine Logik: kein Hardwarezugriff, kein Heap, keine Abhaengigkeiten. SD-Karte, Flugzustand und CAN kommen ueber
//! [`Card`], [`System`] und [`CanBus`]; die Zeit (ms) wird als Argument uebergeben. SPI, READY-Leitung (PA8),
//! Chip-Select (PB1) und das Zuruecksetzen von SPI2 bleiben beim Aufrufer (C++: `arm_*()`, `reset_spi2_hardware()`,
//! `wlan_link_cs_edge()`).
//!
//! Ablauf je Anfrage: [`Handler::on_header`] -> Nutzlast empfangen -> [`Handler::on_payload`] -> bei
//! [`Outcome::Pending`] so lange [`Handler::poll`] -> [`Handler::response`] senden.
//!
//! | C++ | Rust |
//! |---|---|
//! | `wlan_link_crc16_ccitt`, `wlan_link_crc32_init/_update` | [`protocol::crc16_ccitt`], [`protocol::crc32_init`], [`protocol::crc32_update`] |
//! | `wlan_link_crc32_hw_compute` | [`protocol::crc32_padded`] |
//! | `wlan_link_request_length_ok`, `wlan_link_rx_length` | [`protocol::request_length_ok`], [`protocol::rx_length`] |
//! | `fill_header`, `transmit_staged_frame` | [`protocol::header`], [`protocol::seal_frame`] |
//! | `send_frame`, `send_staged_frame`, `send_ack`, `send_nack` | `Handler::send`, `send_staged`, `ack`, `nack` |
//! | `wlan_link_handler_runnable` (Schleife) | [`Handler::on_header`], [`Handler::on_payload`], [`Handler::poll`] |
//! | `dispatch_frame` | `Handler::dispatch` |
//! | `handle_upload_begin/_chunk/_abort` | `upload_begin`, `upload_chunk`, `discard_upload` |
//! | `handle_upload_end` | `upload_end`, `verify_step` |
//! | `handle_list_request`, `invalidate_list_dir_cache` | `list_request`, `list_step`, `close_dir` |
//! | `handle_download_begin/_chunk_request/_end`, `end_download_session` | `download_begin`, `chunk_request`, `end_download` |
//! | `download_prefetch_runnable`, `send_download_chunk_response` | `prefetch_step`, `chunk_response` |
//! | `handle_status_request`, `handle_microphone_request` | `status`, `microphone` |
//! | `handle_delete_request`, `handle_format_request`, `logger_needs_the_card` | `delete`, `format`, `logger_needs_card` |
//! | `handle_stop/start_logging_request` | direkt in `dispatch` |
//! | `handle_can_exchange` | `can_exchange` |
//! | `filename_is_valid_bin_image`, `..._safe_relative`, `..._plain`, `make_file_path`, `..._lrsx_extension` | [`names`] |
//! | `can_bridge_capture/_tap`, `can_bridge_exchange`, `can_bridge_check_idle` | [`CanBridge::capture`], [`CanBridge::start`] + [`CanBridge::step`], [`CanBridge::check_idle`] |
//!
//! Abweichungen (nur Ablauf, nicht die Bytes auf der Leitung): lange Arbeiten laufen in Schritten (Pruefen nach dem
//! Hochladen, Verzeichnis durchsuchen, CAN senden, Vorauslesen beim Herunterladen). Formatieren blockiert wie im
//! Original in einem Aufruf. Das Installieren eines Updates ist nicht Teil: [`Outcome::FirmwareStaged`].
//! Die CAN-Empfangsschlange ist statisch, `WLAN_LINK_CAN_STATUS_NO_MEMORY` kommt daher nicht vor.
//! Das Statusfeld mit der Git-Version ist hinter dem Text mit Nullen gefuellt (C++: zufaelliger Stapelinhalt).
#![cfg_attr(not(test), no_std)]

pub mod bridge;
pub mod handler;
pub mod protocol;

pub use bridge::{CanBridge, CanBus};
pub use handler::{names, Card, DirEntry, Env, Flags, FsError, Handler, MicRecord, Microphone, Mode, Outcome, StatusInfo, System};

#[cfg(test)]
mod tests;
