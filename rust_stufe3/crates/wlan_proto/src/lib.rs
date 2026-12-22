//! SPI-Protokoll ESP32 (Master) <-> STM32 (Slave), Rust-Portierung von
//! `wlan_link_protocol.{h,cpp}` und `wlan_link_client.cpp` (Larus, GPL-3.0).
//! no_std; die drei grossen Puffer liegen auf dem Heap (`alloc`), damit weder `Link` beim Verschieben noch ein Aufruf
//! mehrere KB Stack braucht. Hardwarezugriff nur ueber das Trait [`Hal`].
#![no_std]
extern crate alloc;
use alloc::{vec, vec::Vec};

pub const CHUNK_SIZE: usize = 4096;
pub const MAX_FILENAME: usize = 48;
pub const SPI_MAX_DMA_LEN: u32 = 4000;
pub const READY_TIMEOUT_MS: u32 = 3000;
pub const RETRY_COUNT: u32 = 3;
pub const FORMAT_RESPONSE_TIMEOUT_MS: u32 = 60000;
pub const DOWNLOAD_CHUNK_RESPONSE_TIMEOUT_MS: u32 = 6000;
pub const SPI_SETTLE_US: u32 = 0;
pub const FORMAT_TOKEN: u32 = 0x4C61_7246;
pub const MIC_BANDS: usize = 21;
pub const CAN_MAX_SEND: usize = 80;
pub const CAN_MAX_CAPTURED: usize = 128;
pub const CAN_FRAME_LEN: usize = 20;
pub const HEADER_LEN: usize = 16;

pub mod ft {
    pub const UPLOAD_BEGIN: u8 = 0x01;
    pub const UPLOAD_CHUNK: u8 = 0x02;
    pub const UPLOAD_END: u8 = 0x03;
    pub const UPLOAD_ABORT: u8 = 0x04;
    pub const STATUS_REQUEST: u8 = 0x10;
    pub const LIST_REQUEST: u8 = 0x11;
    pub const DOWNLOAD_BEGIN: u8 = 0x12;
    pub const DOWNLOAD_CHUNK_REQUEST: u8 = 0x13;
    pub const DOWNLOAD_END: u8 = 0x14;
    pub const DELETE_REQUEST: u8 = 0x15;
    pub const FORMAT_REQUEST: u8 = 0x16;
    pub const STOP_LOGGING_REQUEST: u8 = 0x17;
    pub const START_LOGGING_REQUEST: u8 = 0x18;
    pub const MICROPHONE_REQUEST: u8 = 0x19;
    pub const ROOT_LIST_REQUEST: u8 = 0x1A;
    pub const ROOT_DOWNLOAD_BEGIN: u8 = 0x1B;
    pub const ROOT_DELETE_REQUEST: u8 = 0x1C;
    pub const CAN_EXCHANGE: u8 = 0x1D;
    pub const ACK: u8 = 0x81;
    pub const NACK: u8 = 0x82;
    pub const DATA: u8 = 0x83;
}

pub mod nack {
    pub const HEADER_CRC: u8 = 0x01;
    pub const PAYLOAD_CRC: u8 = 0x02;
    pub const OUT_OF_SEQUENCE: u8 = 0x03;
    pub const NO_SD_CARD: u8 = 0x04;
    pub const VERSION_REJECTED: u8 = 0x05;
    pub const LOGGING_ACTIVE: u8 = 0x06;
    pub const FILE_NOT_FOUND: u8 = 0x07;
    pub const BAD_FORMAT_TOKEN: u8 = 0x08;
    pub const NOT_IMPLEMENTED: u8 = 0x09;
    pub const INTERNAL_ERROR: u8 = 0x0A;
    pub const BAD_FILENAME: u8 = 0x0B;
    pub const SD_CARD_BUSY: u8 = 0x0C;
    pub const SD_CARD_FULL: u8 = 0x0D;
    pub const BAD_REQUEST: u8 = 0x0E;
}

pub mod can_status {
    pub const MORE_PENDING: u8 = 0x01;
    pub const RATE_LIMITED: u8 = 0x04;
}

/// CRC16/CCITT-FALSE (Kopf).
pub fn crc16_ccitt(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &b in data {
        crc ^= (b as u16) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 { (crc << 1) ^ 0x1021 } else { crc << 1 };
        }
    }
    crc
}

pub fn crc32_init() -> u32 {
    0xFFFF_FFFF
}

/// STM32-Hardware-CRC-kompatibel: Woerter, je Wort Bytes von hinten (big-endian aus LE-Speicher).
/// `data.len()` muss ein Vielfaches von 4 sein (wie im Original; Rest wird ignoriert).
pub fn crc32_update(mut crc: u32, data: &[u8]) -> u32 {
    let mut i = 0;
    while i + 4 <= data.len() {
        for k in (0..4).rev() {
            crc ^= (data[i + k] as u32) << 24;
            for _ in 0..8 {
                crc = if crc & 0x8000_0000 != 0 { (crc << 1) ^ 0x04C1_1DB7 } else { crc << 1 };
            }
        }
        i += 4;
    }
    crc
}

/// CRC ueber `data` mit Auffuellen des Rests auf ein Wort mit Nullen (wie `checkPayloadTrailerCrc32`).
pub fn crc32_padded(data: &[u8]) -> u32 {
    crc32_padded_from(crc32_init(), data)
}
pub fn crc32_padded_from(crc: u32, data: &[u8]) -> u32 {
    let aligned = data.len() & !3;
    let mut crc = crc32_update(crc, &data[..aligned]);
    if aligned != data.len() {
        let mut p = [0u8; 4];
        p[..data.len() - aligned].copy_from_slice(&data[aligned..]);
        crc = crc32_update(crc, &p);
    }
    crc
}

/// Rahmenkopf (16 Byte, little endian).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Header {
    pub frame_type: u8,
    pub reserved0: [u8; 3],
    pub sequence_no: u32,
    pub payload_length: u32,
    pub header_crc16: u16,
    pub reserved1: u16,
}

impl Header {
    pub fn to_bytes(&self) -> [u8; 16] {
        let mut b = [0u8; 16];
        b[0] = self.frame_type;
        b[1..4].copy_from_slice(&self.reserved0);
        b[4..8].copy_from_slice(&self.sequence_no.to_le_bytes());
        b[8..12].copy_from_slice(&self.payload_length.to_le_bytes());
        b[12..14].copy_from_slice(&self.header_crc16.to_le_bytes());
        b[14..16].copy_from_slice(&self.reserved1.to_le_bytes());
        b
    }
    pub fn from_bytes(b: &[u8; 16]) -> Header {
        Header {
            frame_type: b[0],
            reserved0: [b[1], b[2], b[3]],
            sequence_no: u32::from_le_bytes([b[4], b[5], b[6], b[7]]),
            payload_length: u32::from_le_bytes([b[8], b[9], b[10], b[11]]),
            header_crc16: u16::from_le_bytes([b[12], b[13]]),
            reserved1: u16::from_le_bytes([b[14], b[15]]),
        }
    }
    /// Anfragekopf mit berechneter CRC16.
    pub fn request(frame_type: u8, seq: u32, payload_len: u16) -> Header {
        let mut h = Header { frame_type, reserved0: [0; 3], sequence_no: seq, payload_length: payload_len as u32, header_crc16: 0, reserved1: 0 };
        h.header_crc16 = crc16_ccitt(&h.to_bytes()[..12]);
        h
    }
}

/// Hardware-/Zeit-Abstraktion. Auf dem ESP32 spi/GPIO/FreeRTOS, im Test ein Nachspieler.
pub trait Hal {
    /// READY-Leitung (IO27) lesen.
    fn ready(&mut self) -> bool;
    /// Chip-Select (IO5): `true` = aktiv (Pegel low).
    fn cs(&mut self, asserted: bool);
    /// Eine DMA-Uebertragung (<= SPI_MAX_DMA_LEN). `false` bei Treiberfehler.
    fn spi(&mut self, tx: Option<&[u8]>, rx: Option<&mut [u8]>, len: usize) -> bool;
    fn delay_us(&mut self, us: u32);
    fn delay_ms(&mut self, ms: u32);
    fn yield_now(&mut self);
    fn millis(&mut self) -> u32;
    /// SPI-Bus abbauen und neu initialisieren (Peripherie-Reset).
    fn reset_spi_bus(&mut self);
    fn random(&mut self) -> u32;
    /// Diagnosezeile (Standard: verwerfen).
    fn log(&mut self, _args: core::fmt::Arguments) {}
}

// ---- Nutzlast-Huellen (byte-genau wie die gepackten C-Strukturen) ----
pub const STATUS_LEN: usize = 63;
pub const STATUS_LEGACY_LEN: usize = 62;
pub const LIST_LEN: usize = 60;
pub const MIC_LEN: usize = 112;
pub const CAN_RESP_LEN: usize = 12;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Status(pub [u8; STATUS_LEN]);
impl Status {
    pub fn zeroed() -> Status { Status([0; STATUS_LEN]) }
    pub fn sd_card_present(&self) -> bool { self.0[0] != 0 }
    pub fn sd_free_bytes(&self) -> u64 { u64::from_le_bytes(self.0[1..9].try_into().unwrap()) }
    pub fn sd_total_bytes(&self) -> u64 { u64::from_le_bytes(self.0[9..17].try_into().unwrap()) }
    pub fn airborne(&self) -> bool { self.0[17] != 0 }
    pub fn logging_active(&self) -> bool { self.0[18] != 0 }
    pub fn logging_paused_by_user(&self) -> bool { self.0[19] != 0 }
    pub fn current_sw_version(&self) -> u32 { u32::from_le_bytes(self.0[20..24].try_into().unwrap()) }
    pub fn git_tag_info(&self) -> &[u8] { &self.0[24..56] }
    pub fn gnss(&self) -> [u8; 6] { self.0[56..62].try_into().unwrap() }
    pub fn logging_stopped_sd_full(&self) -> bool { self.0[62] != 0 }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct ListEntry(pub [u8; LIST_LEN]);
impl ListEntry {
    pub fn zeroed() -> ListEntry { ListEntry([0; LIST_LEN]) }
    pub fn has_entry(&self) -> bool { self.0[0] != 0 }
    pub fn file_size(&self) -> u32 { u32::from_le_bytes(self.0[4..8].try_into().unwrap()) }
    pub fn fat_date(&self) -> u16 { u16::from_le_bytes(self.0[8..10].try_into().unwrap()) }
    pub fn fat_time(&self) -> u16 { u16::from_le_bytes(self.0[10..12].try_into().unwrap()) }
    pub fn filename(&self) -> &[u8] { &self.0[12..60] }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Microphone(pub [u8; MIC_LEN]);
impl Microphone {
    pub fn zeroed() -> Microphone { Microphone([0; MIC_LEN]) }
    pub fn available(&self) -> bool { self.0[0] != 0 }
    pub fn state(&self) -> u8 { self.0[1] }
    pub fn record_count(&self) -> u32 { self.u32_at(4) }
    pub fn enl(&self) -> u32 { self.u32_at(8) }
    pub fn status(&self) -> u32 { self.u32_at(12) }
    pub fn f32_at(&self, o: usize) -> f32 { f32::from_le_bytes(self.0[o..o + 4].try_into().unwrap()) }
    fn u32_at(&self, o: usize) -> u32 { u32::from_le_bytes(self.0[o..o + 4].try_into().unwrap()) }
    pub fn enl_band_dbfs(&self) -> f32 { self.f32_at(16) }
    pub fn broadband_dbfs(&self) -> f32 { self.f32_at(20) }
    pub fn peak_dbfs(&self) -> f32 { self.f32_at(24) }
    pub fn band_dbfs(&self, i: usize) -> f32 { self.f32_at(28 + 4 * i) }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct CanFrame {
    pub timestamp_ms: u32,
    pub id: u32,
    pub dlc: u8,
    pub flags: u8,
    pub data: [u8; 8],
}
impl CanFrame {
    pub fn to_bytes(&self) -> [u8; CAN_FRAME_LEN] {
        let mut b = [0u8; CAN_FRAME_LEN];
        b[0..4].copy_from_slice(&self.timestamp_ms.to_le_bytes());
        b[4..8].copy_from_slice(&self.id.to_le_bytes());
        b[8] = self.dlc;
        b[9] = self.flags;
        b[12..20].copy_from_slice(&self.data);
        b
    }
    pub fn from_bytes(b: &[u8]) -> CanFrame {
        CanFrame { timestamp_ms: u32::from_le_bytes(b[0..4].try_into().unwrap()), id: u32::from_le_bytes(b[4..8].try_into().unwrap()), dlc: b[8], flags: b[9], data: b[12..20].try_into().unwrap() }
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub struct CanResponse {
    pub frame_count: u16,
    pub status: u8,
    pub dropped: u32,
    pub sent: u16,
    pub rejected: u16,
}
impl CanResponse {
    pub fn to_bytes(&self) -> [u8; CAN_RESP_LEN] {
        let mut b = [0u8; CAN_RESP_LEN];
        b[0..2].copy_from_slice(&self.frame_count.to_le_bytes());
        b[2] = self.status;
        b[4..8].copy_from_slice(&self.dropped.to_le_bytes());
        b[8..10].copy_from_slice(&self.sent.to_le_bytes());
        b[10..12].copy_from_slice(&self.rejected.to_le_bytes());
        b
    }
    pub fn from_bytes(b: &[u8]) -> CanResponse {
        CanResponse { frame_count: u16::from_le_bytes([b[0], b[1]]), status: b[2], dropped: u32::from_le_bytes(b[4..8].try_into().unwrap()), sent: u16::from_le_bytes(b[8..10].try_into().unwrap()), rejected: u16::from_le_bytes(b[10..12].try_into().unwrap()) }
    }
}

/// Dateiname in ein 48-Byte-Feld (wie `strncpy(dst, src, 47)` auf nullgefuelltem Feld).
pub fn name_field(name: &[u8]) -> [u8; MAX_FILENAME] {
    let mut f = [0u8; MAX_FILENAME];
    let mut n = 0;
    while n < name.len() && n < MAX_FILENAME - 1 && name[n] != 0 {
        f[n] = name[n];
        n += 1;
    }
    f
}

const RESP_BUF: usize = 8 + CHUNK_SIZE + 4;
const CAN_REQ_BUF: usize = 4 + CAN_MAX_SEND * CAN_FRAME_LEN;
const CAN_RESP_BUF: usize = CAN_RESP_LEN + CAN_MAX_CAPTURED * CAN_FRAME_LEN + 4;

/// SPI-Master-Client (Gegenstueck zu `WlanLinkClient`).
pub struct Link<H: Hal> {
    pub hal: H,
    next_seq: u32,
    chunk_buf: Vec<u8>,
    can_req: Vec<u8>,
    can_resp: Vec<u8>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reply {
    pub ok: bool,
    /// NACK-Grund, falls ein NACK kam (sonst unveraendert gelassen vom Aufrufer).
    pub nack: Option<u8>,
}

impl<H: Hal> Link<H> {
    pub fn new(hal: H) -> Self {
        Link { hal, next_seq: 0, chunk_buf: vec![0; RESP_BUF], can_req: vec![0; CAN_REQ_BUF], can_resp: vec![0; CAN_RESP_BUF] }
    }

    /// `begin()`: Sequenznummer zufaellig starten.
    pub fn begin(&mut self) {
        self.hal.cs(false);
        self.next_seq = self.hal.random();
        let _ = self.hal.ready();
    }

    fn take_seq(&mut self) -> u32 {
        let s = self.next_seq;
        self.next_seq = self.next_seq.wrapping_add(1);
        s
    }

    pub fn wait_for_link_ready(&mut self, timeout_ms: u32) -> bool {
        let start = self.hal.millis();
        while self.hal.millis().wrapping_sub(start) < timeout_ms {
            if self.hal.ready() {
                return true;
            }
            self.hal.delay_us(50);
            self.hal.yield_now();
        }
        false
    }

    fn spi_transfer(&mut self, mut tx: Option<&[u8]>, mut rx: Option<&mut [u8]>, mut len: u32) -> bool {
        while len > 0 {
            let chunk = if len < SPI_MAX_DMA_LEN { len } else { SPI_MAX_DMA_LEN } as usize;
            let t = tx.as_deref().map(|t| &t[..chunk]);
            let ok = match rx.as_deref_mut() {
                Some(r) => self.hal.spi(t, Some(&mut r[..chunk]), chunk),
                None => self.hal.spi(t, None, chunk),
            };
            if !ok {
                return false;
            }
            if let Some(t) = tx {
                tx = Some(&t[chunk..]);
            }
            if let Some(r) = rx.take() {
                rx = Some(&mut r[chunk..]);
            }
            len -= chunk as u32;
        }
        true
    }

    fn drain(&mut self, count: u32) {
        self.spi_transfer(None, None, count);
    }

    /// Ein Versuch ohne Wiederholung. `resp` ist der Antwortpuffer; seine Laenge entspricht
    /// `respPayloadCapacity` des Originals.
    #[allow(clippy::too_many_arguments)]
    fn exchange_once(&mut self, frame_type: u8, seq: u32, req_payload: &[u8], req_trailer: Option<[u8; 4]>, resp: &mut [u8], extra_trailer: u32, resp_timeout_ms: u32, verify_crc32: bool) -> Option<Header> {
        let capacity = resp.len();
        if !self.wait_for_link_ready(READY_TIMEOUT_MS) {
            return None;
        }
        let req_header = Header::request(frame_type, seq, req_payload.len() as u16);
        self.hal.cs(true);
        self.hal.delay_us(SPI_SETTLE_US);
        let header_buf = req_header.to_bytes();
        let header_ok = self.spi_transfer(Some(&header_buf), None, 16);
        self.hal.cs(false);
        if !header_ok {
            return None;
        }
        if !req_payload.is_empty() || req_trailer.is_some() {
            if !self.wait_for_link_ready(READY_TIMEOUT_MS) {
                return None;
            }
            self.hal.cs(true);
            self.hal.delay_us(SPI_SETTLE_US);
            let mut ok = true;
            if !req_payload.is_empty() {
                ok = self.spi_transfer(Some(req_payload), None, req_payload.len() as u32);
            }
            if ok {
                if let Some(t) = req_trailer {
                    if !req_payload.is_empty() {
                        self.hal.delay_us(SPI_SETTLE_US);
                    }
                    ok = self.spi_transfer(Some(&t), None, 4);
                }
            }
            self.hal.cs(false);
            if !ok {
                return None;
            }
        }
        if !self.wait_for_link_ready(resp_timeout_ms) {
            return None;
        }
        self.hal.cs(true);
        self.hal.delay_us(SPI_SETTLE_US);
        let mut rh = [0xAAu8; 16];
        if !self.spi_transfer(None, Some(&mut rh), 16) {
            self.drain(capacity as u32);
            self.hal.cs(false);
            return None;
        }
        let rhdr = Header::from_bytes(&rh);
        let computed = crc16_ccitt(&rh[..12]);
        if computed != rhdr.header_crc16 {
            self.drain(capacity as u32);
            self.hal.cs(false);
            return None;
        }
        let bytes_to_read = rhdr.payload_length.wrapping_add(extra_trailer);
        if rhdr.payload_length as usize > capacity || bytes_to_read as usize > capacity {
            let total = rhdr.payload_length as u64 + extra_trailer as u64;
            self.drain(if total < 8192 { total as u32 } else { 8192 });
            self.hal.cs(false);
            return None;
        }
        if bytes_to_read > 0 {
            self.hal.delay_us(SPI_SETTLE_US);
            for b in resp[..bytes_to_read as usize].iter_mut() {
                *b = 0;
            }
            if !self.spi_transfer(None, Some(&mut resp[..bytes_to_read as usize]), bytes_to_read) {
                self.drain(bytes_to_read);
                self.hal.cs(false);
                return None;
            }
        }
        self.hal.cs(false);
        if verify_crc32 && !check_trailer(resp, rhdr.payload_length as usize) {
            return None;
        }
        if rhdr.sequence_no != seq {
            return None;
        }
        Some(rhdr)
    }

    #[allow(clippy::too_many_arguments)]
    fn exchange_retry(&mut self, frame_type: u8, seq: u32, req_payload: &[u8], req_trailer: Option<[u8; 4]>, resp: &mut [u8], extra_trailer: u32, resp_timeout_ms: u32, verify_crc32: bool) -> Option<Header> {
        for attempt in 0..RETRY_COUNT {
            if let Some(h) = self.exchange_once(frame_type, seq, req_payload, req_trailer, resp, extra_trailer, resp_timeout_ms, verify_crc32) {
                return Some(h);
            }
            self.hal.delay_ms(20 * (attempt + 1));
        }
        self.hal.reset_spi_bus();
        None
    }

    fn simple(&mut self, ft_: u8, payload: &[u8], nack_out: &mut u8) -> bool {
        let seq = self.take_seq();
        let mut resp = [0u8; 9];
        let h = match self.exchange_retry(ft_, seq, payload, None, &mut resp, 4, READY_TIMEOUT_MS, true) {
            Some(h) => h,
            None => return false,
        };
        match h.frame_type {
            ft::ACK => true,
            ft::NACK => {
                *nack_out = resp[4];
                false
            }
            _ => false,
        }
    }

    pub fn status_request(&mut self, single_attempt: bool) -> Option<Status> {
        let mut resp = [0u8; STATUS_LEN + 4];
        let seq = self.take_seq();
        let h = if single_attempt {
            self.exchange_once(ft::STATUS_REQUEST, seq, &[], None, &mut resp, 4, READY_TIMEOUT_MS, true)
        } else {
            self.exchange_retry(ft::STATUS_REQUEST, seq, &[], None, &mut resp, 4, READY_TIMEOUT_MS, true)
        }?;
        let n = h.payload_length as usize;
        if !(h.frame_type == ft::DATA && n >= STATUS_LEGACY_LEN && n <= STATUS_LEN) {
            return None;
        }
        let mut out = Status::zeroed();
        out.0[..n].copy_from_slice(&resp[..n]);
        Some(out)
    }

    pub fn list_request(&mut self, entry_index: u32, root: bool) -> Option<ListEntry> {
        let mut resp = [0u8; LIST_LEN + 4];
        let seq = self.take_seq();
        let t = if root { ft::ROOT_LIST_REQUEST } else { ft::LIST_REQUEST };
        let h = self.exchange_retry(t, seq, &entry_index.to_le_bytes(), None, &mut resp, 4, READY_TIMEOUT_MS, true)?;
        if !(h.frame_type == ft::DATA && h.payload_length as usize == LIST_LEN) {
            return None;
        }
        let mut e = ListEntry::zeroed();
        e.0.copy_from_slice(&resp[..LIST_LEN]);
        Some(e)
    }

    pub fn upload_begin(&mut self, filename: &[u8], total_length: u32, nack_out: &mut u8) -> bool {
        let mut req = [0u8; 4 + MAX_FILENAME];
        req[..4].copy_from_slice(&total_length.to_le_bytes());
        req[4..].copy_from_slice(&name_field(filename));
        self.simple(ft::UPLOAD_BEGIN, &req, nack_out)
    }

    pub fn upload_chunk(&mut self, chunk_index: u32, data: &[u8], nack_out: &mut u8) -> bool {
        let crc = crc32_padded(data);
        let mut resp = [0u8; 9];
        let h = match self.exchange_retry(ft::UPLOAD_CHUNK, chunk_index, data, Some(crc.to_le_bytes()), &mut resp, 4, READY_TIMEOUT_MS, true) {
            Some(h) => h,
            None => return false,
        };
        match h.frame_type {
            ft::ACK => true,
            ft::NACK => {
                *nack_out = resp[4];
                false
            }
            _ => false,
        }
    }

    pub fn upload_end(&mut self, whole_file_crc32: u32, nack_out: &mut u8) -> bool {
        self.simple(ft::UPLOAD_END, &whole_file_crc32.to_le_bytes(), nack_out)
    }

    pub fn upload_abort(&mut self) {
        let seq = self.take_seq();
        let mut resp = [0u8; 8];
        self.exchange_retry(ft::UPLOAD_ABORT, seq, &[], None, &mut resp, 4, READY_TIMEOUT_MS, true);
    }

    pub fn download_begin(&mut self, filename: &[u8], nack_out: &mut u8, root: bool) -> Option<u32> {
        let req = name_field(filename);
        let mut resp = [0u8; 9];
        let seq = self.take_seq();
        let t = if root { ft::ROOT_DOWNLOAD_BEGIN } else { ft::DOWNLOAD_BEGIN };
        let h = self.exchange_retry(t, seq, &req, None, &mut resp, 4, READY_TIMEOUT_MS, true)?;
        match h.frame_type {
            ft::DATA => Some(u32::from_le_bytes(resp[..4].try_into().unwrap())),
            ft::NACK => {
                *nack_out = resp[4];
                None
            }
            _ => None,
        }
    }

    /// `data_out` braucht Platz fuer CHUNK_SIZE Byte. Rueckgabe: gueltige Bytes.
    pub fn download_chunk(&mut self, chunk_index: u32, data_out: &mut [u8], nack_out: &mut u8) -> Option<u32> {
        let seq = self.take_seq();
        let mut buf = core::mem::take(&mut self.chunk_buf);
        let r = self.download_chunk_inner(chunk_index, seq, &mut buf, data_out, nack_out);
        self.chunk_buf = buf;
        r
    }

    fn download_chunk_inner(&mut self, chunk_index: u32, seq: u32, buf: &mut [u8], data_out: &mut [u8], nack_out: &mut u8) -> Option<u32> {
        let h = self.exchange_retry(ft::DOWNLOAD_CHUNK_REQUEST, seq, &chunk_index.to_le_bytes(), None, &mut buf[..], 4, DOWNLOAD_CHUNK_RESPONSE_TIMEOUT_MS, false)?;
        if h.frame_type == ft::NACK {
            *nack_out = buf[4];
            return None;
        }
        if h.frame_type != ft::DATA {
            return None;
        }
        let ci = u32::from_le_bytes(buf[0..4].try_into().unwrap());
        let valid = u32::from_le_bytes(buf[4..8].try_into().unwrap());
        if valid as usize > CHUNK_SIZE {
            return None;
        }
        if ci != chunk_index || h.payload_length != 8 + valid {
            return None;
        }
        let data = &buf[8..8 + valid as usize];
        let trailer = u32::from_le_bytes(buf[8 + valid as usize..8 + valid as usize + 4].try_into().unwrap());
        if crc32_padded(data) != trailer {
            return None;
        }
        data_out[..valid as usize].copy_from_slice(data);
        Some(valid)
    }

    pub fn download_end(&mut self) {
        let seq = self.take_seq();
        let mut resp = [0u8; 8];
        self.exchange_retry(ft::DOWNLOAD_END, seq, &[], None, &mut resp, 4, READY_TIMEOUT_MS, true);
    }

    pub fn delete_file(&mut self, filename: &[u8], nack_out: &mut u8, root: bool) -> bool {
        let req = name_field(filename);
        self.simple(if root { ft::ROOT_DELETE_REQUEST } else { ft::DELETE_REQUEST }, &req, nack_out)
    }

    pub fn format_sd_card(&mut self, nack_out: &mut u8) -> bool {
        let seq = self.take_seq();
        let mut resp = [0u8; 9];
        let h = match self.exchange_once(ft::FORMAT_REQUEST, seq, &FORMAT_TOKEN.to_le_bytes(), None, &mut resp, 4, FORMAT_RESPONSE_TIMEOUT_MS, true) {
            Some(h) => h,
            None => return false,
        };
        match h.frame_type {
            ft::ACK => true,
            ft::NACK => {
                *nack_out = resp[4];
                false
            }
            _ => false,
        }
    }

    fn ack_only(&mut self, t: u8) -> bool {
        let seq = self.take_seq();
        let mut resp = [0u8; 8];
        match self.exchange_retry(t, seq, &[], None, &mut resp, 4, READY_TIMEOUT_MS, true) {
            Some(h) => h.frame_type == ft::ACK,
            None => false,
        }
    }
    pub fn stop_logging(&mut self) -> bool { self.ack_only(ft::STOP_LOGGING_REQUEST) }
    pub fn start_logging(&mut self) -> bool { self.ack_only(ft::START_LOGGING_REQUEST) }

    /// `None`: Verbindungsfehler. `Some((payload, supported))`.
    pub fn microphone_request(&mut self) -> Option<(Microphone, bool)> {
        let mut resp = [0u8; MIC_LEN + 4];
        let seq = self.take_seq();
        let h = self.exchange_retry(ft::MICROPHONE_REQUEST, seq, &[], None, &mut resp, 4, READY_TIMEOUT_MS, true)?;
        if h.frame_type == ft::NACK {
            return Some((Microphone::zeroed(), false));
        }
        if !(h.frame_type == ft::DATA && h.payload_length as usize == MIC_LEN) {
            return None;
        }
        let mut m = Microphone::zeroed();
        m.0.copy_from_slice(&resp[..MIC_LEN]);
        Some((m, true))
    }

    /// CAN-Bruecke. Rueckgabe `None`: Verbindungsfehler; `Some((resp, supported))`.
    pub fn can_exchange(&mut self, to_send: &[CanFrame], captured_out: &mut [CanFrame]) -> Option<(CanResponse, bool)> {
        if to_send.len() > CAN_MAX_SEND {
            return None;
        }
        let mut req = core::mem::take(&mut self.can_req);
        let mut rbuf = core::mem::take(&mut self.can_resp);
        let r = self.can_inner(to_send, captured_out, &mut req, &mut rbuf);
        self.can_req = req;
        self.can_resp = rbuf;
        r
    }

    fn can_inner(&mut self, to_send: &[CanFrame], captured_out: &mut [CanFrame], req: &mut [u8], rbuf: &mut [u8]) -> Option<(CanResponse, bool)> {
        let n = to_send.len();
        req[0..2].copy_from_slice(&(n as u16).to_le_bytes());
        req[2] = 0;
        req[3] = 0;
        for (i, f) in to_send.iter().enumerate() {
            req[4 + i * CAN_FRAME_LEN..4 + (i + 1) * CAN_FRAME_LEN].copy_from_slice(&f.to_bytes());
        }
        let req_len = 4 + n * CAN_FRAME_LEN;
        let crc = crc32_update(crc32_init(), &req[..req_len]);
        let seq = self.take_seq();
        let mut attempt = 0;
        let h = loop {
            let h = self.exchange_retry(ft::CAN_EXCHANGE, seq, &req[..req_len], Some(crc.to_le_bytes()), &mut rbuf[..], 4, READY_TIMEOUT_MS, true)?;
            if h.frame_type != ft::NACK {
                break h;
            }
            let reason = rbuf[4];
            if reason == nack::NOT_IMPLEMENTED {
                return Some((CanResponse::default(), false));
            }
            if reason != nack::PAYLOAD_CRC || attempt + 1 >= RETRY_COUNT {
                return None;
            }
            attempt += 1;
        };
        if h.frame_type != ft::DATA || (h.payload_length as usize) < CAN_RESP_LEN {
            return None;
        }
        let resp = CanResponse::from_bytes(&rbuf[..CAN_RESP_LEN]);
        if resp.frame_count as usize > CAN_MAX_CAPTURED || h.payload_length as usize != CAN_RESP_LEN + resp.frame_count as usize * CAN_FRAME_LEN {
            return None;
        }
        for i in 0..resp.frame_count as usize {
            captured_out[i] = CanFrame::from_bytes(&rbuf[CAN_RESP_LEN + i * CAN_FRAME_LEN..CAN_RESP_LEN + (i + 1) * CAN_FRAME_LEN]);
        }
        Some((resp, true))
    }
}

fn check_trailer(buf: &[u8], payload_len: usize) -> bool {
    let crc = crc32_padded(&buf[..payload_len]);
    let t = u32::from_le_bytes(buf[payload_len..payload_len + 4].try_into().unwrap());
    crc == t
}
