//! `tests/wlan_link`, `tests/wlan_rx_length` und weitere Faelle.

use super::*;

const IMAGE: &str = "larus_test.bin";
const LRSX: &[u8] = b"logger/a.lrsx";
fn image() -> Vec<u8> { pattern(1000, 7) }

fn begin_upload(r: &mut Rig) {
    assert_eq!(r.req(ft::UPLOAD_BEGIN, &upload_begin_payload(1000, IMAGE)).frame_type(), ft::ACK);
    assert_eq!(r.chunk(0, &image()).frame_type(), ft::ACK);
}
fn end_upload(r: &mut Rig) -> Response { r.req(ft::UPLOAD_END, &word(crc32_padded(&image()))) }
fn with_log(data: Vec<u8>) -> Rig {
    let mut r = Rig::new();
    r.card.files.insert(LRSX.to_vec(), data);
    r
}
/// Statusseite und Mikrofon, einmal je Sekunde
fn polling(r: &mut Rig, until: u32) {
    let mut t = 2000;
    while t < until {
        r.at(t, ft::STATUS_REQUEST, t, &[]).unwrap();
        r.at(t + 500, ft::MICROPHONE_REQUEST, t + 1, &[]).unwrap();
        t += 1000;
    }
}

// ---- tests/wlan_link --------------------------------------------------------

#[test]
fn upload() {
    let mut r = Rig::new();
    begin_upload(&mut r);
    assert_eq!(end_upload(&mut r).frame_type(), ft::ACK);
    assert_eq!((r.reboots, r.sys.reboot_prepared), (1, 1));
    assert_eq!(r.card.files[IMAGE.as_bytes()], image());
    assert_eq!(r.h.upload_name(), IMAGE.as_bytes());
    assert!(!r.card.locked);
    assert!(r.at(r.now + 100, ft::STATUS_REQUEST, 1, &[]).is_none(), "nach dem Update still");
}

#[test]
fn takeoff_during_upload() {
    let mut r = Rig::new();
    begin_upload(&mut r);
    r.sys.flags.airborne = true;
    assert_eq!(end_upload(&mut r).reason(), nack::LOGGING_ACTIVE);
    assert_eq!(r.reboots, 0);
    assert!(!r.card.locked, "Logger bekommt die Karte");
    assert!(!r.card.files.contains_key(IMAGE.as_bytes()));
}

#[test]
fn upload_sync_error() {
    let mut r = Rig::new();
    begin_upload(&mut r);
    r.card.sync_fails = true;
    assert_eq!(end_upload(&mut r).frame_type(), ft::NACK);
    assert_eq!(r.reboots, 0);
    assert!(!r.card.locked);
}

#[test]
fn download() {
    let data = pattern(6000, 11);
    let mut r = with_log(data.clone());
    assert_eq!(r.req(ft::DOWNLOAD_BEGIN, &name_field("a.lrsx")).payload(), 6000u32.to_le_bytes());
    let mut got = Vec::new();
    for i in 0..2 {
        let a = r.req(ft::DOWNLOAD_CHUNK_REQUEST, &word(i));
        assert_eq!(le32(&a.payload()[..4]), i);
        got.extend_from_slice(&a.payload()[8..]);
        let n = a.bytes.len();
        assert_eq!(le32(&a.bytes[n - 4..]), crc32_padded(&a.payload()[8..]));
    }
    assert_eq!(r.req(ft::DOWNLOAD_END, &[]).frame_type(), ft::ACK);
    assert_eq!(got, data);
    assert!(!r.card.locked);
}

#[test]
fn empty_file_download() {
    let mut r = Rig::new();
    r.card.files.insert(b"logger/empty.lrsx".to_vec(), Vec::new());
    assert_eq!(r.req(ft::DOWNLOAD_BEGIN, &name_field("empty.lrsx")).frame_type(), ft::DATA);
    let t = r.now;
    assert_eq!(r.req(ft::DOWNLOAD_CHUNK_REQUEST, &word(0)).reason(), nack::INTERNAL_ERROR);
    assert!(r.now - t >= 2000);
    assert_eq!(r.req(ft::DOWNLOAD_END, &[]).frame_type(), ft::ACK);
    assert_eq!(r.req(ft::STATUS_REQUEST, &[]).frame_type(), ft::DATA);
    assert!(!r.card.locked);
}

#[test]
fn download_begin_repeated() {
    let mut r = with_log(image());
    r.req(ft::DOWNLOAD_BEGIN, &name_field("a.lrsx"));
    assert_eq!(r.req(ft::DOWNLOAD_BEGIN, &name_field("a.lrsx")).frame_type(), ft::DATA);
    assert_eq!(&r.req(ft::DOWNLOAD_CHUNK_REQUEST, &word(0)).payload()[8..], &image()[..]);
    r.req(ft::DOWNLOAD_END, &[]);
    assert!(!r.card.locked);
}

#[test]
fn abandoned_upload_with_polling() {
    let mut r = Rig::new();
    begin_upload(&mut r);
    polling(&mut r, 30_000);
    assert!(r.card.locked);
    polling(&mut r, 40_000);
    assert!(!r.card.locked, "verwaiste Uebertragung gibt die Karte frei");
    assert!(!r.card.files.contains_key(IMAGE.as_bytes()));
}

#[test]
fn abandoned_download_with_polling() {
    let mut r = with_log(image());
    r.req(ft::DOWNLOAD_BEGIN, &name_field("a.lrsx"));
    polling(&mut r, 40_000);
    assert!(!r.card.locked);
    assert_eq!(r.req(ft::DOWNLOAD_CHUNK_REQUEST, &word(0)).reason(), nack::OUT_OF_SEQUENCE);
}

#[test]
fn broken_header() {
    let mut r = Rig::new();
    let mut h = header(ft::STATUS_REQUEST, 1, 0);
    h[12] ^= 0x55;
    assert!(r.raw(&h, &[]).is_none(), "keine Antwort auf einen kaputten Kopf");
    assert_eq!(r.req(ft::STATUS_REQUEST, &[]).frame_type(), ft::DATA);
}

#[test]
fn delete_logger_directory() {
    let mut r = Rig::new();
    assert_eq!(r.req(ft::ROOT_DELETE_REQUEST, &name_field("logger")).frame_type(), ft::NACK);
    assert!(r.card.dirs.contains(&b"logger"[..]));
}

#[test]
fn format_in_flight() {
    let mut r = Rig::new();
    begin_upload(&mut r);
    r.sys.flags.airborne = true;
    assert_eq!(r.req(ft::FORMAT_REQUEST, &word(FORMAT_TOKEN)).reason(), nack::LOGGING_ACTIVE);
}

#[test]
fn delete_in_flight() {
    let mut r = with_log(image());
    r.req(ft::DOWNLOAD_BEGIN, &name_field("a.lrsx"));
    r.sys.flags.airborne = true;
    assert_eq!(r.req(ft::DELETE_REQUEST, &name_field("a.lrsx")).reason(), nack::LOGGING_ACTIVE);
    assert!(r.card.files.contains_key(LRSX));
}

#[test]
fn format_paused_stuck_airborne() {
    let mut r = Rig::new();
    r.sys.flags.logging_paused_by_user = true;
    r.sys.flags.airborne = true;
    begin_upload(&mut r);
    assert_eq!(r.req(ft::FORMAT_REQUEST, &word(FORMAT_TOKEN)).frame_type(), ft::ACK);
    assert!(!r.card.locked && r.sys.flags.logger_directory_created);
}

// ---- tests/wlan_rx_length ---------------------------------------------------

#[test]
fn rx_length_cases() {
    let buf = MAX_PAYLOAD as u32;
    let chunk = CHUNK_SIZE as u32;
    for (len, trailer, want) in [(0, 0, Some(0)), (0, 4, Some(4)), (chunk, 4, Some(buf)), (buf, 0, Some(buf)), (chunk + 1, 4, None),
        (buf + 1, 0, None), (0xffff_fffc, 4, None), (0xffff_fffd, 4, None), (0xffff_ffff, 4, None), (0xffff_ffff, 0, None),
        (0, buf + 1, None)] {
        assert_eq!(rx_length(len, trailer, buf), want, "{len:#x} + {trailer}");
    }
    for (t, size) in [(ft::UPLOAD_BEGIN, 52), (ft::UPLOAD_END, 4), (ft::DELETE_REQUEST, 48), (ft::ROOT_DELETE_REQUEST, 48),
        (ft::DOWNLOAD_BEGIN, 48), (ft::ROOT_DOWNLOAD_BEGIN, 48), (ft::LIST_REQUEST, 4), (ft::ROOT_LIST_REQUEST, 4),
        (ft::DOWNLOAD_CHUNK_REQUEST, 4), (ft::FORMAT_REQUEST, 4)] {
        assert!(request_length_ok(t, size));
        for bad in [0, size - 1, size + 1] { assert!(!request_length_ok(t, bad), "{t:#x} {bad}"); }
    }
    assert!(request_length_ok(ft::STATUS_REQUEST, 0));
}

// ---- Grundlagen -------------------------------------------------------------

#[test]
fn crc_vectors() {
    assert_eq!(crc16_ccitt(b"123456789"), 0x29B1);
    // STM32-Einheit: ein Wort 0 -> 0xC704DD7B
    assert_eq!(crc32_update(crc32_init(), &[0; 4]), 0xC704_DD7B);
    assert_eq!(crc32_padded(&[1, 2, 3, 4, 5]), crc32_padded(&[1, 2, 3, 4, 5, 0, 0, 0]));
}

// ---- weitere Faelle ---------------------------------------------------------

#[test]
fn corrupted_crc() {
    let mut r = Rig::new();
    r.req(ft::UPLOAD_BEGIN, &upload_begin_payload(1000, IMAGE));
    let (h, mut p) = request(ft::UPLOAD_CHUNK, 0, &image());
    p[17] ^= 1;
    assert_eq!(r.raw(&h, &p).unwrap().reason(), nack::PAYLOAD_CRC);
    assert_eq!(r.card.files[IMAGE.as_bytes()].len(), 0);
    assert_eq!(r.chunk(0, &image()).frame_type(), ft::ACK);
    assert_eq!(r.req(ft::UPLOAD_END, &word(crc32_padded(&image()) ^ 1)).reason(), nack::PAYLOAD_CRC);
    assert!(!r.card.locked && r.card.files.is_empty());
    let (h, mut p) = request(ft::CAN_EXCHANGE, 5, &[0; 4]);
    p[4] ^= 1;
    assert_eq!(r.raw(&h, &p).unwrap().reason(), nack::PAYLOAD_CRC);
    assert!(!r.h.can.active());
}

#[test]
fn wrong_length() {
    let mut r = with_log(image());
    for t in [ft::UPLOAD_BEGIN, ft::UPLOAD_END, ft::LIST_REQUEST, ft::DOWNLOAD_BEGIN, ft::DELETE_REQUEST, ft::FORMAT_REQUEST] {
        assert_eq!(r.req(t, &[]).reason(), nack::BAD_REQUEST);
    }
    assert!(r.card.files.contains_key(LRSX));
    assert_eq!(r.req(ft::CAN_EXCHANGE, &[0; 3]).reason(), nack::BAD_REQUEST);
    assert_eq!(r.req(ft::CAN_EXCHANGE, &[1, 0, 0, 0]).reason(), nack::BAD_REQUEST);
    assert!(r.h.on_header(&header(ft::STATUS_REQUEST, 1, MAX_PAYLOAD as u32 + 1)).is_none());
    assert!(r.h.on_header(&header(ft::UPLOAD_CHUNK, 1, CHUNK_SIZE as u32 + 1)).is_none());
    assert_eq!(r.req(0x42, &[]).reason(), nack::NOT_IMPLEMENTED);
}

#[test]
fn repeated_and_out_of_order_chunks() {
    let data = pattern(2 * CHUNK_SIZE + 100, 13);
    let mut r = Rig::new();
    assert_eq!(r.chunk(0, &data[..8]).reason(), nack::OUT_OF_SEQUENCE);
    r.req(ft::UPLOAD_BEGIN, &upload_begin_payload(data.len() as u32, IMAGE));
    for i in [2usize, 0, 0, 1, 2] {
        assert_eq!(r.chunk(i as u32, &data[i * CHUNK_SIZE..data.len().min((i + 1) * CHUNK_SIZE)]).frame_type(), ft::ACK);
    }
    assert_eq!(r.req(ft::UPLOAD_END, &word(crc32_padded(&data))).frame_type(), ft::ACK);
    assert_eq!(r.card.files[IMAGE.as_bytes()], data);

    let mut r = with_log(data.clone());
    r.req(ft::DOWNLOAD_BEGIN, &name_field("a.lrsx"));
    assert_eq!(r.req(ft::DOWNLOAD_CHUNK_REQUEST, &word(1)).reason(), nack::OUT_OF_SEQUENCE);
    let a = r.req(ft::DOWNLOAD_CHUNK_REQUEST, &word(0));
    r.req(ft::STATUS_REQUEST, &[]);
    assert_eq!(r.req(ft::DOWNLOAD_CHUNK_REQUEST, &word(0)).payload(), a.payload());
    r.req(ft::DOWNLOAD_CHUNK_REQUEST, &word(1));
    assert_eq!(r.req(ft::DOWNLOAD_CHUNK_REQUEST, &word(0)).reason(), nack::OUT_OF_SEQUENCE);
    assert_eq!(&r.req(ft::DOWNLOAD_CHUNK_REQUEST, &word(2)).payload()[8..], &data[2 * CHUNK_SIZE..]);
    assert_eq!(r.req(ft::DOWNLOAD_CHUNK_REQUEST, &word(3)).reason(), nack::INTERNAL_ERROR);
}

#[test]
fn abort_in_the_middle() {
    let mut r = Rig::new();
    begin_upload(&mut r);
    assert_eq!(r.req(ft::UPLOAD_ABORT, &[]).frame_type(), ft::ACK);
    assert!(!r.card.locked && r.card.files.is_empty());
    assert_eq!(r.chunk(1, &image()).reason(), nack::OUT_OF_SEQUENCE);
    assert_eq!(end_upload(&mut r).reason(), nack::OUT_OF_SEQUENCE);
}

#[test]
fn forbidden_names() {
    let mut r = Rig::new();
    r.card.files.insert(b"config.ini".to_vec(), vec![1]);
    for name in ["", "..", "../config.ini", "a/../../config.ini", "/config.ini", "\\config.ini", "0:config.ini", "a..b"] {
        for t in [ft::DELETE_REQUEST, ft::DOWNLOAD_BEGIN, ft::ROOT_DELETE_REQUEST, ft::ROOT_DOWNLOAD_BEGIN] {
            assert_eq!(r.req(t, &name_field(name)).reason(), nack::BAD_FILENAME, "{name}");
        }
    }
    for name in ["logger/x", "a\\b"] {
        assert_eq!(r.req(ft::ROOT_DELETE_REQUEST, &name_field(name)).reason(), nack::BAD_FILENAME);
    }
    assert_eq!(r.req(ft::DELETE_REQUEST, &[b'a'; 48]).reason(), nack::BAD_FILENAME);
    for name in ["x.bin", "abcd.hex", "logger/abcd.bin", "..\\abcd.bin", "0:ab.bin"] {
        assert_eq!(r.req(ft::UPLOAD_BEGIN, &upload_begin_payload(1, name)).reason(), nack::BAD_FILENAME, "{name}");
    }
    assert_eq!(r.card.files.len(), 1);
    assert!(!r.card.locked);
}

#[test]
fn full_card() {
    let mut r = Rig::new();
    r.card.open_denied = true;
    assert_eq!(r.req(ft::UPLOAD_BEGIN, &upload_begin_payload(1000, IMAGE)).reason(), nack::SD_CARD_FULL);
    assert!(!r.card.locked);
    r.card.open_denied = false;
    r.card.cap = 500;
    r.req(ft::UPLOAD_BEGIN, &upload_begin_payload(1000, IMAGE));
    assert_eq!(r.chunk(0, &image()).reason(), nack::SD_CARD_FULL);
    r.sys.flags.logging_stopped_sd_full = true;
    r.req(ft::UPLOAD_ABORT, &[]);
    r.card.files.insert(LRSX.to_vec(), vec![0]);
    r.card.no_room = true;
    r.req(ft::DELETE_REQUEST, &name_field("a.lrsx"));
    assert!(r.sys.flags.logging_stopped_sd_full);
    r.card.files.insert(LRSX.to_vec(), vec![0]);
    r.card.no_room = false;
    r.req(ft::DELETE_REQUEST, &name_field("a.lrsx"));
    assert!(!r.sys.flags.logging_stopped_sd_full);
}

#[test]
fn file_vanishes_during_transfer() {
    let data = pattern(4 * CHUNK_SIZE, 3);
    let mut r = with_log(data.clone());
    r.req(ft::DOWNLOAD_BEGIN, &name_field("a.lrsx"));
    r.req(ft::DOWNLOAD_CHUNK_REQUEST, &word(0));
    r.idle_until(r.now + 100);
    r.card.files.clear();
    assert_eq!(r.req(ft::DOWNLOAD_CHUNK_REQUEST, &word(1)).frame_type(), ft::DATA, "schon vorausgelesen");
    assert_eq!(r.req(ft::DOWNLOAD_CHUNK_REQUEST, &word(2)).frame_type(), ft::DATA, "auch Chunk 2");
    assert_eq!(r.req(ft::DOWNLOAD_CHUNK_REQUEST, &word(3)).reason(), nack::INTERNAL_ERROR);
    r.card.files.insert(LRSX.to_vec(), data.clone());
    assert_eq!(&r.req(ft::DOWNLOAD_CHUNK_REQUEST, &word(3)).payload()[8..], &data[3 * CHUNK_SIZE..]);

    let mut r = Rig::new();
    begin_upload(&mut r);
    r.card.files.clear();
    assert_eq!(r.chunk(1, &image()).reason(), nack::INTERNAL_ERROR);
    assert_eq!(end_upload(&mut r).reason(), nack::PAYLOAD_CRC);
    assert!(!r.card.locked);
}

#[test]
fn link_silence_and_restart() {
    let mut r = Rig::new();
    begin_upload(&mut r);
    r.idle_until(r.now + 29_000);
    assert!(r.card.locked);
    r.idle_until(r.now + 4000);
    assert!(!r.card.locked && r.card.files.is_empty());
    assert_eq!(r.chunk(1, &image()).reason(), nack::OUT_OF_SEQUENCE);
    begin_upload(&mut r);
    assert_eq!(end_upload(&mut r).frame_type(), ft::ACK);
}

#[test]
fn crash_pending_releases_card_and_goes_quiet() {
    let mut r = Rig::new();
    begin_upload(&mut r);
    r.sys.flags.crash_pending = true;
    r.poll();
    assert!(!r.card.locked && r.card.files.is_empty());
    assert!(r.at(r.now + 100, ft::STATUS_REQUEST, 1, &[]).is_none());
}

#[test]
fn can_retry_is_not_sent_twice() {
    let mut r = Rig::new();
    let mut p = vec![1, 0, 0, 0];
    let mut f = [0u8; 20];
    f[4] = 0x23;
    f[8] = 8;
    p.extend(f);
    let first = r.at(100, ft::CAN_EXCHANGE, 9, &p).unwrap();
    // ein ACK dazwischen ueberschreibt den Sendepuffer: die Wiederholung wird wie neu ausgefuehrt
    r.req(ft::DOWNLOAD_END, &[]);
    let again = r.at(5000, ft::CAN_EXCHANGE, 9, &p).unwrap();
    assert_eq!(r.bus.sent.len(), 2, "ACK dazwischen: Zwischenspeicher verworfen wie im Original");
    // ein NACK laesst die gemerkte Antwort stehen, auch ueber die Leerlaufzeit hinaus
    let cached = r.at(6000, ft::CAN_EXCHANGE, 9, &p).unwrap();
    r.req(0x42, &[]);
    assert_eq!(r.at(12_000, ft::CAN_EXCHANGE, 9, &p).unwrap().bytes, cached.bytes);
    assert_eq!(r.bus.sent.len(), 2);
    assert_eq!(first.payload(), again.payload());
}

#[test]
fn list_in_steps() {
    let mut r = Rig::new();
    for i in 0..60 {
        r.card.files.insert(format!("logger/{i:03}.txt").into_bytes(), vec![]);
    }
    for i in 0..3 {
        r.card.files.insert(format!("logger/z{i}.LRSX").into_bytes(), vec![0; i]);
    }
    for (index, name) in [(0, "z0.LRSX"), (1, "z1.LRSX"), (2, "z2.LRSX"), (1, "z1.LRSX")] {
        let a = r.req(ft::LIST_REQUEST, &word(index));
        assert_eq!((a.payload()[0], &a.payload()[12..19]), (1, name.as_bytes()));
        assert!(!r.card.locked);
    }
    assert_eq!(r.req(ft::LIST_REQUEST, &word(3)).payload()[0], 0);
    r.card.busy = true;
    assert_eq!(r.req(ft::LIST_REQUEST, &word(0)).reason(), nack::SD_CARD_BUSY);
}
