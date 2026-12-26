//! Rahmenformat (`wlan_link_protocol.{h,cpp}`). Alle Felder little endian, ohne Fuellbytes.

pub const CHUNK_SIZE: usize = 4096;
pub const MAX_FILENAME: usize = 48;
pub const HEADER_LEN: usize = 16;
/// `rx_payload_buffer`: Daten eines UPLOAD_CHUNK plus CRC32
pub const MAX_PAYLOAD: usize = CHUNK_SIZE + 4;
/// `tx_frame_buffer`: Kopf + 8 Byte Chunk-Kopf + Daten + CRC32
pub const TX_LEN: usize = HEADER_LEN + 8 + MAX_PAYLOAD;
pub const FORMAT_TOKEN: u32 = 0x4C61_7246;
pub const MIC_BANDS: usize = 21;
pub const STATUS_LEN: usize = 63;
pub const LIST_LEN: usize = 60;
pub const MIC_LEN: usize = 112;
pub const CAN_MAX_SEND: usize = 80;
pub const CAN_MAX_CAPTURED: usize = 128;
pub const CAN_FRAME_LEN: usize = 20;
pub const CAN_REQ_HEADER_LEN: usize = 4;
pub const CAN_RESP_HEADER_LEN: usize = 12;

/// `wlan_link_frame_type_t`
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

/// `wlan_link_nack_reason_t` (HEADER_CRC und VERSION_REJECTED werden nie gesendet)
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
    pub const BUS_BUSY: u8 = 0x08;
    pub const INVALID: u8 = 0x10;
    pub const NO_MEMORY: u8 = 0x20;
}
pub const CAN_FLAG_TX: u8 = 0x01;

/// CRC16/CCITT-FALSE, nur ueber den Kopf
pub fn crc16_ccitt(data: &[u8]) -> u16 {
    let mut crc = 0xffffu16;
    for &b in data {
        crc ^= (b as u16) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 { (crc << 1) ^ 0x1021 } else { crc << 1 };
        }
    }
    crc
}

pub const fn crc32_init() -> u32 { 0xffff_ffff }

/// wie die STM32-CRC-Einheit, wortweise (little endian); ein Rest unter 4 Byte zaehlt nicht
pub fn crc32_update(mut crc: u32, data: &[u8]) -> u32 {
    for w in data.chunks_exact(4) {
        crc ^= u32::from_le_bytes([w[0], w[1], w[2], w[3]]);
        for _ in 0..32 {
            crc = if crc & 0x8000_0000 != 0 { (crc << 1) ^ 0x04C1_1DB7 } else { crc << 1 };
        }
    }
    crc
}

/// wie `crc32_update`, der Rest wird mit Nullen zum Wort aufgefuellt
pub fn crc32_padded_from(crc: u32, data: &[u8]) -> u32 {
    let mut crc = crc32_update(crc, data);
    let rest = data.chunks_exact(4).remainder();
    if !rest.is_empty() {
        let mut p = [0u8; 4];
        p[..rest.len()].copy_from_slice(rest);
        crc = crc32_update(crc, &p);
    }
    crc
}
pub fn crc32_padded(data: &[u8]) -> u32 { crc32_padded_from(crc32_init(), data) }

pub(crate) fn le32(b: &[u8]) -> u32 { u32::from_le_bytes([b[0], b[1], b[2], b[3]]) }

/// `fill_header`: 16 Byte Kopf
pub fn header(frame_type: u8, sequence_no: u32, payload_length: u32) -> [u8; HEADER_LEN] {
    let mut h = [0u8; HEADER_LEN];
    h[0] = frame_type;
    h[4..8].copy_from_slice(&sequence_no.to_le_bytes());
    h[8..12].copy_from_slice(&payload_length.to_le_bytes());
    let crc = crc16_ccitt(&h[..12]);
    h[12..14].copy_from_slice(&crc.to_le_bytes());
    h
}

/// `transmit_staged_frame`: die Nutzlast steht schon ab Byte 16; Kopf davor, CRC32 dahinter. Ergebnis: Rahmenlaenge.
pub fn seal_frame(buf: &mut [u8], frame_type: u8, sequence_no: u32, payload_len: usize) -> usize {
    buf[..HEADER_LEN].copy_from_slice(&header(frame_type, sequence_no, payload_len as u32));
    let end = HEADER_LEN + payload_len;
    let crc = crc32_padded(&buf[HEADER_LEN..end]);
    buf[end..end + 4].copy_from_slice(&crc.to_le_bytes());
    end + 4
}

/// `wlan_link_request_length_ok`: Anfragen mit fester Laenge
pub fn request_length_ok(frame_type: u8, payload_length: u32) -> bool {
    let want = match frame_type {
        ft::UPLOAD_BEGIN => 4 + MAX_FILENAME,
        ft::DELETE_REQUEST | ft::ROOT_DELETE_REQUEST | ft::DOWNLOAD_BEGIN | ft::ROOT_DOWNLOAD_BEGIN => MAX_FILENAME,
        ft::UPLOAD_END | ft::LIST_REQUEST | ft::ROOT_LIST_REQUEST | ft::DOWNLOAD_CHUNK_REQUEST | ft::FORMAT_REQUEST => 4,
        _ => return true,
    };
    payload_length == want as u32
}

/// `wlan_link_rx_length`: zu empfangende Byte nach einem Kopf, None wenn sie nicht in den Puffer passen
pub fn rx_length(payload_length: u32, trailer_bytes: u32, buffer_size: u32) -> Option<u32> {
    if trailer_bytes > buffer_size || payload_length > buffer_size - trailer_bytes {
        None
    } else {
        Some(payload_length + trailer_bytes)
    }
}
