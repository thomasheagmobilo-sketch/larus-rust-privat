//! Anfragen bearbeiten (`wlan_link_handler.cpp`).

use crate::bridge::{CanBridge, CanBus};
use crate::protocol::*;

const SESSION_IDLE_TIMEOUT_MS: u32 = 30_000;
const SLOT_TIMEOUT_MS: u32 = 2000;
const READ_RETRY_MS: u32 = 50;
/// Verzeichniseintraege je Schritt
const DIR_STEP: u32 = 16;
/// Vorauslesen: zwei Chunks plus der zuletzt gesendete (fuer die Wiederholung)
const SLOTS: usize = 3;
/// "logger/" + 48 + 1
const PATH_LEN: usize = 8 + MAX_FILENAME + 1;

/// die FatFs-Ergebnisse, die der Handler unterscheidet
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum FsError {
    /// `FR_NO_FILE`
    NoFile,
    /// `FR_DENIED`
    Denied,
    Other,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Mode {
    /// `FA_READ`
    Read,
    /// `FA_CREATE_ALWAYS | FA_WRITE | FA_READ`
    Create,
}

pub struct DirEntry {
    pub name: [u8; 256],
    pub name_len: usize,
    pub size: u32,
    /// FatFs `fdate` / `ftime`
    pub date: u16,
    pub time: u16,
    pub is_dir: bool,
}

/// Die SD-Karte (FatFs). Pfade sind Bytes ohne abschliessende Null, relativ zur Wurzel. Der Handler hat hoechstens
/// eine Datei und ein Verzeichnis offen.
pub trait Card {
    /// `sd_card_mounted` (gehoert dem Logger)
    fn mounted(&mut self) -> bool;
    /// `fatfs_lock` (C++: bis 500 ms warten). Haelt der Logger die Karte, false. Waehrend einer Uebertragung
    /// behaelt der Handler die Sperre ueber viele Aufrufe; der Logger muss dann warten.
    fn lock(&mut self) -> bool;
    fn unlock(&mut self);
    fn open(&mut self, path: &[u8], mode: Mode) -> Result<(), FsError>;
    fn close(&mut self);
    fn size(&mut self) -> u32;
    fn seek(&mut self, offset: u32) -> Result<(), FsError>;
    fn read(&mut self, out: &mut [u8]) -> Result<usize, FsError>;
    /// wie FatFs: eine volle Karte liefert Ok mit weniger Byte
    fn write(&mut self, data: &[u8]) -> Result<usize, FsError>;
    fn sync(&mut self) -> Result<(), FsError>;
    /// Some(true): Verzeichnis
    fn stat(&mut self, path: &[u8]) -> Result<bool, FsError>;
    fn unlink(&mut self, path: &[u8]) -> Result<(), FsError>;
    /// Wurzel oder `logger`
    fn open_dir(&mut self, root: bool) -> bool;
    /// false: Ende oder Fehler
    fn read_dir(&mut self, entry: &mut DirEntry) -> bool;
    fn close_dir(&mut self);
    /// (frei, gesamt) in Byte (`f_getfree`)
    fn free_space(&mut self) -> Option<(u64, u64)>;
    /// `f_mount(0)`; aendert `mounted()` nicht
    fn unmount(&mut self);
    /// `f_mkfs`; blockiert
    fn format(&mut self) -> bool;
    /// `f_mount(&SDFatFS, "", 1)`; bei Erfolg ist `mounted()` true
    fn mount(&mut self) -> bool;
    /// `f_mkdir("logger")`
    fn make_logger_dir(&mut self) -> bool;
    /// `sd_card_has_room_for_logging`
    fn has_room_for_logging(&mut self) -> bool;
}

/// globale Flags der Firmware
#[derive(Clone, Copy, Default, PartialEq, Eq, Debug)]
pub struct Flags {
    /// `is_airborne()`
    pub airborne: bool,
    pub logging_active: bool,
    pub logging_paused_by_user: bool,
    pub logging_force_start: bool,
    pub logging_stopped_sd_full: bool,
    pub logger_directory_created: bool,
    /// `crashfile != 0`
    pub crash_pending: bool,
}

#[derive(Clone, Copy)]
pub struct StatusInfo<'a> {
    /// `GIT_TAG_DEC`
    pub sw_version: u32,
    /// `GIT_TAG_INFO`, hoechstens 31 Byte werden gesendet
    pub git_tag: &'a [u8],
    /// Jahr (zweistellig), Monat, Tag, Stunde, Minute, Sekunde aus `coordinates`
    pub gnss: [u8; 6],
}

#[derive(Clone, Copy, Default)]
pub struct MicRecord {
    pub record_count: u32,
    pub enl: u32,
    pub status: u32,
    pub enl_band_dbfs: f32,
    pub broadband_dbfs: f32,
    pub peak_dbfs: f32,
    pub band_dbfs: [f32; MIC_BANDS],
}

#[derive(Clone, Copy, Default)]
pub struct Microphone {
    /// `microphone_get_state()`
    pub state: u8,
    /// `microphone_get_latest()`
    pub latest: Option<MicRecord>,
}

pub trait System {
    fn flags(&mut self) -> &mut Flags;
    fn status_info(&mut self) -> StatusInfo<'_>;
    fn microphone(&mut self) -> Microphone;
    /// vor dem Neustart fuer ein Update, die Karte ist noch eingehaengt und gesperrt:
    /// `write_reboot_report("firmware update via WLAN")` und `firmware_update_retry_marker = 0`
    fn prepare_firmware_reboot(&mut self);
}

pub struct Env<'a> {
    pub card: &'a mut dyn Card,
    pub sys: &'a mut dyn System,
    pub can: &'a mut dyn CanBus,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Outcome {
    /// nichts zu senden
    Idle,
    /// [`Handler::response`] senden
    Reply,
    /// [`Handler::poll`] so lange aufrufen, bis etwas anderes kommt
    Pending,
    /// [`Handler::response`] (ACK) senden, 100 ms warten, dann Neustart ueber den Watchdog; das Image liegt als
    /// [`Handler::upload_name`] in der Wurzel. Der Handler ist danach still.
    FirmwareStaged,
}

/// Dateinamenpruefungen
pub mod names {
    /// `bounded_strlen`
    pub fn len(s: &[u8]) -> usize { s.iter().position(|&c| c == 0).unwrap_or(s.len()) }

    /// `filename_is_valid_bin_image`: "????*.bin", ohne `/ \ :`
    pub fn is_valid_bin_image(field: &[u8]) -> bool {
        let n = len(field);
        if n < 8 || n >= field.len() { return false; }
        field[n - 4..n].eq_ignore_ascii_case(b".bin") && !field[..n].iter().any(|&c| c == b'/' || c == b'\\' || c == b':')
    }
    /// `filename_is_safe_relative`
    pub fn is_safe_relative(field: &[u8]) -> bool {
        let n = len(field);
        if n == 0 || n >= field.len() { return false; }
        let s = &field[..n];
        s[0] != b'/' && s[0] != b'\\' && !s.contains(&b':') && !s.windows(2).any(|w| w == b"..")
    }
    /// `filename_is_plain`: zusaetzlich ohne Unterverzeichnis
    pub fn is_plain(field: &[u8]) -> bool {
        is_safe_relative(field) && !field[..len(field)].iter().any(|&c| c == b'/' || c == b'\\')
    }
    /// `filename_has_lrsx_extension`
    pub fn has_lrsx_extension(name: &[u8]) -> bool {
        let n = len(name);
        n >= 6 && name[n - 5..n].eq_ignore_ascii_case(b".lrsx")
    }
    /// `make_file_path`; Ergebnis: Laenge in `path`
    pub fn make_path(path: &mut [u8], field: &[u8], root: bool) -> usize {
        let prefix: &[u8] = if root { b"" } else { b"logger/" };
        path[..prefix.len()].copy_from_slice(prefix);
        let n = len(field).min(path.len() - 1 - prefix.len());
        path[prefix.len()..prefix.len() + n].copy_from_slice(&field[..n]);
        prefix.len() + n
    }
}

#[derive(Clone, Copy)]
struct Slot {
    index: u32,
    filled: bool,
    len: usize,
    crc: u32,
    data: [u8; CHUNK_SIZE],
}
const EMPTY_SLOT: Slot = Slot { index: 0, filled: false, len: 0, crc: 0, data: [0; CHUNK_SIZE] };

#[derive(Clone, Copy)]
enum Pending {
    None,
    Chunk { index: u32, since: u32 },
    Verify { expected: u32, crc: u32, readable: bool },
    List { index: u32, skip: u32, root: bool },
    Can { crc: u32 },
}

/// Zustand der Verbindung (rund 21 KB: als `static` anlegen, DMA-faehiger RAM, nicht CCM)
pub struct Handler {
    /// CAN-Bruecke; [`CanBridge::capture`] fuer jeden Frame aufrufen
    pub can: CanBridge,
    // Antworten
    tx: [u8; TX_LEN],
    nack_buf: [u8; HEADER_LEN + 5 + 4],
    reply_is_nack: bool,
    reply_len: usize,
    // Anfrage in Arbeit
    header: Option<(u8, u32, u32)>,
    pending: Pending,
    dead: bool,
    locked: bool,
    last_session_frame: u32,
    // Hochladen
    uploading: bool,
    upload_name: [u8; MAX_FILENAME + 1],
    // Herunterladen
    downloading: bool,
    file_size: u32,
    expected_next: u32,
    next_prefetch: u32,
    retry_at: Option<u32>,
    delivered: bool,
    slots: [Slot; SLOTS],
    // Verzeichnis-Merker
    dir_open: bool,
    dir_root: bool,
    dir_next: u32,
    // CAN_EXCHANGE-Antwort in tx fuer eine Wiederholung: (Sequenz, CRC32, Rahmenlaenge)
    can_cache: Option<(u32, u32, usize)>,
}

impl Handler {
    pub const fn new() -> Self {
        Handler {
            can: CanBridge::new(), tx: [0; TX_LEN], nack_buf: [0; HEADER_LEN + 9], reply_is_nack: false, reply_len: 0,
            header: None, pending: Pending::None, dead: false, locked: false, last_session_frame: 0,
            uploading: false, upload_name: [0; MAX_FILENAME + 1], downloading: false, file_size: 0, expected_next: 0,
            next_prefetch: 0, retry_at: None, delivered: false, slots: [EMPTY_SLOT; SLOTS], dir_open: false,
            dir_root: false, dir_next: 0, can_cache: None,
        }
    }

    /// der Rahmen, der bei [`Outcome::Reply`] bzw. [`Outcome::FirmwareStaged`] zu senden ist
    pub fn response(&self) -> &[u8] {
        if self.reply_is_nack { &self.nack_buf[..self.reply_len] } else { &self.tx[..self.reply_len] }
    }

    /// eine Uebertragung haelt die Karte
    pub fn session_active(&self) -> bool { self.uploading || self.downloading }

    pub fn upload_name(&self) -> &[u8] { &self.upload_name[..names::len(&self.upload_name)] }

    /// 16 empfangene Kopfbytes. Some(n): jetzt n Byte empfangen und an [`Handler::on_payload`] geben (auch n = 0).
    /// None: nicht antworten, neuen Kopf erwarten (CRC falsch, zu lang, oder noch beschaeftigt).
    pub fn on_header(&mut self, h: &[u8; HEADER_LEN]) -> Option<usize> {
        self.header = None;
        if self.dead || !matches!(self.pending, Pending::None) { return None; }
        if crc16_ccitt(&h[..12]) != u16::from_le_bytes([h[12], h[13]]) { return None; }
        let frame_type = h[0];
        let trailer = if frame_type == ft::UPLOAD_CHUNK || frame_type == ft::CAN_EXCHANGE { 4 } else { 0 };
        let length = le32(&h[8..12]);
        let n = rx_length(length, trailer, MAX_PAYLOAD as u32)?;
        self.header = Some((frame_type, le32(&h[4..8]), length));
        Some(n as usize)
    }

    /// Nutzlast samt CRC32-Anhang, genau so lang wie von [`Handler::on_header`] verlangt
    pub fn on_payload(&mut self, env: &mut Env, payload: &[u8], now: u32) -> Outcome {
        let Some((frame_type, seq, length)) = self.header.take() else { return Outcome::Idle };
        let trailer = if frame_type == ft::UPLOAD_CHUNK || frame_type == ft::CAN_EXCHANGE { 4 } else { 0 };
        if payload.len() != length as usize + trailer { return Outcome::Idle; }
        if matches!(frame_type, ft::UPLOAD_BEGIN | ft::UPLOAD_CHUNK | ft::DOWNLOAD_BEGIN | ft::ROOT_DOWNLOAD_BEGIN
            | ft::DOWNLOAD_CHUNK_REQUEST) {
            self.last_session_frame = now;
        }
        if !request_length_ok(frame_type, length) { return self.nack(seq, nack::BAD_REQUEST); }
        self.header = Some((frame_type, seq, length));
        self.dispatch(env, frame_type, seq, payload, now)
    }

    fn seq(&self) -> u32 { self.header.map_or(0, |h| h.1) }

    /// Regelmaessig aufrufen (auch ohne Anfrage): ein Arbeitsschritt, Vorauslesen und die Zeitueberwachungen.
    pub fn poll(&mut self, env: &mut Env, now: u32) -> Outcome {
        if self.dead { return Outcome::Idle; }
        if matches!(self.pending, Pending::None) {
            // Absturzbericht steht an: Karte freigeben und stillhalten bis zum Neustart
            if env.sys.flags().crash_pending {
                self.discard_upload(env.card);
                self.end_download(env.card);
                self.dead = true;
                return Outcome::Idle;
            }
            self.can.check_idle(now);
            // gemessen ab dem letzten Rahmen der Uebertragung: Statusabfragen halten sie nicht am Leben
            if self.session_active() && now.wrapping_sub(self.last_session_frame) > SESSION_IDLE_TIMEOUT_MS {
                self.discard_upload(env.card);
                self.end_download(env.card);
            }
        }
        self.prefetch_step(env.card, now);
        match self.pending {
            Pending::None => Outcome::Idle,
            Pending::Chunk { index, since } => self.chunk_step(index, since, now),
            Pending::Verify { expected, crc, readable } => self.verify_step(env, expected, crc, readable),
            Pending::List { index, skip, root } => self.list_step(env.card, index, skip, root),
            Pending::Can { crc } => {
                let end = TX_LEN - 4;
                match self.can.step(env.can, now, &mut self.tx[HEADER_LEN..end]) {
                    None => Outcome::Pending,
                    Some(n) => {
                        let seq = self.seq();
                        let out = self.send_staged(ft::DATA, seq, n);
                        self.can_cache = Some((seq, crc, self.reply_len));
                        out
                    }
                }
            }
        }
    }

    // ---- Antworten ----------------------------------------------------------

    fn send_staged(&mut self, frame_type: u8, seq: u32, len: usize) -> Outcome {
        self.can_cache = None; // tx wird ueberschrieben
        self.reply_len = seal_frame(&mut self.tx, frame_type, seq, len);
        self.reply_is_nack = false;
        self.pending = Pending::None;
        Outcome::Reply
    }
    fn send(&mut self, frame_type: u8, seq: u32, payload: &[u8]) -> Outcome {
        self.tx[HEADER_LEN..HEADER_LEN + payload.len()].copy_from_slice(payload);
        self.send_staged(frame_type, seq, payload.len())
    }
    fn ack(&mut self, seq: u32) -> Outcome { self.send(ft::ACK, seq, &seq.to_le_bytes()) }
    /// eigener Puffer: ein NACK laesst die gemerkte CAN-Antwort stehen
    fn nack(&mut self, seq: u32, reason: u8) -> Outcome {
        self.nack_buf[HEADER_LEN..HEADER_LEN + 4].copy_from_slice(&seq.to_le_bytes());
        self.nack_buf[HEADER_LEN + 4] = reason;
        self.reply_len = seal_frame(&mut self.nack_buf, ft::NACK, seq, 5);
        self.reply_is_nack = true;
        self.pending = Pending::None;
        Outcome::Reply
    }

    // ---- Sperre -------------------------------------------------------------

    /// `lock_mounted_card`. Die Sperre ist nicht rekursiv: waehrend einer Uebertragung bekommt auch der Handler
    /// selbst sie nicht noch einmal (-> SD_CARD_BUSY).
    fn lock_mounted(&mut self, card: &mut dyn Card) -> bool {
        if self.locked || !card.lock() { return false; }
        if !card.mounted() {
            card.unlock();
            return false;
        }
        self.locked = true;
        true
    }
    fn unlock(&mut self, card: &mut dyn Card) {
        card.unlock();
        self.locked = false;
    }

    // ---- Verteiler ----------------------------------------------------------

    fn dispatch(&mut self, env: &mut Env, frame_type: u8, seq: u32, payload: &[u8], now: u32) -> Outcome {
        match frame_type {
            ft::UPLOAD_BEGIN => self.upload_begin(env, seq, payload),
            ft::UPLOAD_CHUNK => self.upload_chunk(env.card, seq, payload),
            ft::UPLOAD_END => self.upload_end(env.card, seq, le32(payload)),
            ft::UPLOAD_ABORT => {
                self.discard_upload(env.card);
                self.ack(seq)
            }
            ft::STATUS_REQUEST => self.status(env, seq),
            ft::DELETE_REQUEST => self.delete(env, seq, payload, false),
            ft::ROOT_DELETE_REQUEST => self.delete(env, seq, payload, true),
            ft::FORMAT_REQUEST => self.format(env, seq, le32(payload)),
            // bewusst ohne Sperren: muss gerade dann gehen, wenn das Logging haengt
            ft::STOP_LOGGING_REQUEST => {
                env.sys.flags().logging_paused_by_user = true;
                self.ack(seq)
            }
            ft::START_LOGGING_REQUEST => {
                env.sys.flags().logging_paused_by_user = false;
                env.sys.flags().logging_force_start = true;
                self.ack(seq)
            }
            ft::MICROPHONE_REQUEST => self.microphone(env.sys, seq),
            ft::LIST_REQUEST => self.list_request(env.card, seq, le32(payload), false),
            ft::ROOT_LIST_REQUEST => self.list_request(env.card, seq, le32(payload), true),
            ft::DOWNLOAD_BEGIN => self.download_begin(env, seq, payload, false),
            ft::ROOT_DOWNLOAD_BEGIN => self.download_begin(env, seq, payload, true),
            ft::DOWNLOAD_CHUNK_REQUEST => self.chunk_request(seq, le32(payload), now),
            ft::DOWNLOAD_END => {
                self.end_download(env.card);
                self.ack(seq)
            }
            ft::CAN_EXCHANGE => self.can_exchange(seq, payload, now),
            _ => self.nack(seq, nack::NOT_IMPLEMENTED),
        }
    }

    // ---- Hochladen ----------------------------------------------------------

    /// halb empfangene Datei schliessen und loeschen
    fn discard_upload(&mut self, card: &mut dyn Card) {
        if self.uploading {
            card.close();
            let n = names::len(&self.upload_name);
            let _ = card.unlink(&self.upload_name[..n]);
            self.unlock(card);
        }
        self.uploading = false;
    }

    fn upload_begin(&mut self, env: &mut Env, seq: u32, payload: &[u8]) -> Outcome {
        if env.sys.flags().logging_active { return self.nack(seq, nack::LOGGING_ACTIVE); }
        if !env.card.mounted() { return self.nack(seq, nack::NO_SD_CARD); }
        let field = &payload[4..4 + MAX_FILENAME];
        if !names::is_valid_bin_image(field) { return self.nack(seq, nack::BAD_FILENAME); }
        self.discard_upload(env.card);
        self.end_download(env.card);
        if !self.lock_mounted(env.card) { return self.nack(seq, nack::SD_CARD_BUSY); }
        self.upload_name[..MAX_FILENAME].copy_from_slice(field);
        self.upload_name[MAX_FILENAME] = 0;
        let n = names::len(&self.upload_name);
        if let Err(e) = env.card.open(&self.upload_name[..n], Mode::Create) {
            self.unlock(env.card);
            // FR_DENIED: kein Platz fuer einen Verzeichniseintrag
            return self.nack(seq, if e == FsError::Denied { nack::SD_CARD_FULL } else { nack::INTERNAL_ERROR });
        }
        self.uploading = true;
        self.ack(seq)
    }

    fn upload_chunk(&mut self, card: &mut dyn Card, seq: u32, payload: &[u8]) -> Outcome {
        if !self.uploading { return self.nack(seq, nack::OUT_OF_SEQUENCE); }
        let (data, trailer) = payload.split_at(payload.len() - 4);
        if crc32_padded(data) != le32(trailer) { return self.nack(seq, nack::PAYLOAD_CRC); }
        // Position aus der Sequenznummer (32 Bit wie FSIZE_t ohne exFAT): eine Wiederholung schadet nicht
        if card.seek(seq.wrapping_mul(CHUNK_SIZE as u32)).is_err() { return self.nack(seq, nack::INTERNAL_ERROR); }
        match card.write(data) {
            Ok(n) if n == data.len() => self.ack(seq),
            Ok(_) => self.nack(seq, nack::SD_CARD_FULL),
            Err(_) => self.nack(seq, nack::INTERNAL_ERROR),
        }
    }

    fn upload_end(&mut self, card: &mut dyn Card, seq: u32, expected: u32) -> Outcome {
        if !self.uploading { return self.nack(seq, nack::OUT_OF_SEQUENCE); }
        // erst sync: Verzeichniseintrag und FAT werden hier geschrieben
        if card.sync().is_err() {
            let out = self.nack(seq, nack::INTERNAL_ERROR);
            self.discard_upload(card);
            return out;
        }
        let readable = card.seek(0).is_ok();
        self.pending = Pending::Verify { expected, crc: crc32_init(), readable };
        Outcome::Pending
    }

    /// die geschriebene Datei zuruecklesen, ein Chunk je Schritt
    fn verify_step(&mut self, env: &mut Env, expected: u32, mut crc: u32, readable: bool) -> Outcome {
        if readable {
            // waehrend eines Uploads sind die Download-Puffer frei
            if let Ok(n) = env.card.read(&mut self.slots[0].data) {
                if n > 0 {
                    crc = crc32_padded_from(crc, &self.slots[0].data[..n]);
                    if n == CHUNK_SIZE {
                        self.pending = Pending::Verify { expected, crc, readable };
                        return Outcome::Pending;
                    }
                }
            }
        }
        let seq = self.seq();
        if crc != expected {
            let out = self.nack(seq, nack::PAYLOAD_CRC);
            self.discard_upload(env.card);
            return out;
        }
        // Nochmals vor dem Neustart pruefen: logging_active bleibt false, solange diese Uebertragung die Karte haelt
        let f = env.sys.flags();
        if f.logging_active || f.airborne {
            let out = self.nack(seq, nack::LOGGING_ACTIVE);
            self.discard_upload(env.card);
            return out;
        }
        env.card.close();
        env.sys.prepare_firmware_reboot();
        env.card.unmount();
        self.uploading = false;
        self.unlock(env.card);
        self.ack(seq);
        self.dead = true;
        Outcome::FirmwareStaged
    }

    // ---- Verzeichnis --------------------------------------------------------

    fn close_dir(&mut self, card: &mut dyn Card) {
        if self.dir_open {
            card.close_dir();
            self.dir_open = false;
        }
    }

    fn list_request(&mut self, card: &mut dyn Card, seq: u32, index: u32, root: bool) -> Outcome {
        if !card.mounted() { return self.nack(seq, nack::NO_SD_CARD); }
        if !self.lock_mounted(card) { return self.nack(seq, nack::SD_CARD_BUSY); }
        let resuming = self.dir_open && self.dir_root == root && index == self.dir_next;
        if !resuming {
            self.close_dir(card);
            self.dir_open = card.open_dir(root);
            self.dir_root = root;
        }
        let skip = if resuming { 0 } else { index };
        self.list_step(card, index, skip, root)
    }

    fn list_step(&mut self, card: &mut dyn Card, index: u32, mut skip: u32, root: bool) -> Outcome {
        let mut response = [0u8; LIST_LEN];
        let mut e = DirEntry { name: [0; 256], name_len: 0, size: 0, date: 0, time: 0, is_dir: false };
        let mut steps = 0;
        while self.dir_open {
            if steps == DIR_STEP {
                self.pending = Pending::List { index, skip, root };
                return Outcome::Pending;
            }
            steps += 1;
            if !card.read_dir(&mut e) {
                self.close_dir(card);
                break;
            }
            if e.is_dir { continue; }
            let name = &e.name[..e.name_len];
            let n = names::len(name);
            // in der Wurzel: laengere Namen passen weder ins Format noch zum Herunterladen/Loeschen
            if root { if n >= MAX_FILENAME { continue; } } else if !names::has_lrsx_extension(name) { continue; }
            if skip > 0 {
                skip -= 1;
                continue;
            }
            response[0] = 1;
            response[4..8].copy_from_slice(&e.size.to_le_bytes());
            response[8..10].copy_from_slice(&e.date.to_le_bytes());
            response[10..12].copy_from_slice(&e.time.to_le_bytes());
            let n = n.min(MAX_FILENAME - 1);
            response[12..12 + n].copy_from_slice(&name[..n]);
            self.dir_next = index.wrapping_add(1);
            break;
        }
        self.unlock(card);
        let seq = self.seq();
        self.send(ft::DATA, seq, &response)
    }

    // ---- Herunterladen ------------------------------------------------------

    fn end_download(&mut self, card: &mut dyn Card) {
        if self.downloading {
            self.downloading = false;
            card.close();
            self.unlock(card);
        }
    }

    fn download_begin(&mut self, env: &mut Env, seq: u32, field: &[u8], root: bool) -> Outcome {
        if env.sys.flags().logging_active { return self.nack(seq, nack::LOGGING_ACTIVE); }
        if !env.card.mounted() { return self.nack(seq, nack::NO_SD_CARD); }
        let ok = if root { names::is_plain(field) } else { names::is_safe_relative(field) };
        if !ok { return self.nack(seq, nack::BAD_FILENAME); }
        self.end_download(env.card);
        self.discard_upload(env.card);
        if !self.lock_mounted(env.card) { return self.nack(seq, nack::SD_CARD_BUSY); }
        let mut path = [0u8; PATH_LEN];
        let n = names::make_path(&mut path, field, root);
        if let Err(e) = env.card.open(&path[..n], Mode::Read) {
            self.unlock(env.card);
            return self.nack(seq, if e == FsError::NoFile { nack::FILE_NOT_FOUND } else { nack::INTERNAL_ERROR });
        }
        self.file_size = env.card.size();
        self.expected_next = 0;
        self.next_prefetch = 0;
        self.retry_at = None;
        self.delivered = false;
        for s in &mut self.slots { s.filled = false; }
        self.downloading = true;
        let size = self.file_size.to_le_bytes();
        self.send(ft::DATA, seq, &size)
    }

    /// `download_prefetch_runnable`: hoechstens einen Chunk vorauslesen
    fn prefetch_step(&mut self, card: &mut dyn Card, now: u32) {
        if !self.downloading || self.next_prefetch >= self.expected_next.wrapping_add(2) { return; }
        if self.retry_at.is_some_and(|t| (now.wrapping_sub(t) as i32) < 0) { return; }
        let offset = self.next_prefetch.wrapping_mul(CHUNK_SIZE as u32);
        if offset >= self.file_size { return; }
        let s = &mut self.slots[self.next_prefetch as usize % SLOTS];
        s.filled = false;
        let read = match card.seek(offset) {
            Ok(()) => card.read(&mut s.data).unwrap_or(0),
            Err(_) => 0,
        };
        if read == 0 {
            self.retry_at = Some(now.wrapping_add(READ_RETRY_MS));
            return;
        }
        self.retry_at = None;
        s.index = self.next_prefetch;
        s.len = read;
        s.crc = crc32_padded(&s.data[..read]);
        s.filled = true;
        self.next_prefetch = self.next_prefetch.wrapping_add(1);
    }

    fn chunk_request(&mut self, seq: u32, requested: u32, now: u32) -> Outcome {
        if !self.downloading { return self.nack(seq, nack::OUT_OF_SEQUENCE); }
        // Wiederholung des zuletzt gesendeten Chunks, ohne neu zu lesen
        if self.delivered && requested == self.expected_next.wrapping_sub(1) {
            return self.chunk_response(seq, requested as usize % SLOTS);
        }
        // sonst nur der Reihe nach
        if requested != self.expected_next { return self.nack(seq, nack::OUT_OF_SEQUENCE); }
        self.pending = Pending::Chunk { index: requested, since: now };
        self.chunk_step(requested, now, now)
    }

    fn chunk_step(&mut self, index: u32, since: u32, now: u32) -> Outcome {
        let i = index as usize % SLOTS;
        let seq = self.seq();
        if self.downloading && self.slots[i].filled && self.slots[i].index == index {
            self.delivered = true;
            self.expected_next = index.wrapping_add(1);
            return self.chunk_response(seq, i);
        }
        if now.wrapping_sub(since) >= SLOT_TIMEOUT_MS { return self.nack(seq, nack::INTERNAL_ERROR); }
        Outcome::Pending
    }

    /// Die CRC32 am Ende deckt nur die Dateidaten ab, nicht die 8 Byte davor.
    fn chunk_response(&mut self, seq: u32, i: usize) -> Outcome {
        self.can_cache = None;
        let s = &self.slots[i];
        let data = HEADER_LEN + 8;
        self.tx[..HEADER_LEN].copy_from_slice(&header(ft::DATA, seq, 8 + s.len as u32));
        self.tx[16..20].copy_from_slice(&s.index.to_le_bytes());
        self.tx[20..24].copy_from_slice(&(s.len as u32).to_le_bytes());
        self.tx[data..data + s.len].copy_from_slice(&s.data[..s.len]);
        self.tx[data + s.len..data + s.len + 4].copy_from_slice(&s.crc.to_le_bytes());
        self.reply_len = data + s.len + 4;
        self.reply_is_nack = false;
        self.pending = Pending::None;
        Outcome::Reply
    }

    // ---- Status, Mikrofon ---------------------------------------------------

    fn status(&mut self, env: &mut Env, seq: u32) -> Outcome {
        let mut r = [0u8; STATUS_LEN];
        let present = env.card.mounted();
        let f = *env.sys.flags();
        r[0] = present as u8;
        r[17] = f.airborne as u8;
        r[18] = f.logging_active as u8;
        r[19] = f.logging_paused_by_user as u8;
        // beim Loggen haelt der Logger die Sperre: gar nicht erst versuchen
        if present && !f.logging_active && !self.session_active() && self.lock_mounted(env.card) {
            if let Some((free, total)) = env.card.free_space() {
                r[1..9].copy_from_slice(&free.to_le_bytes());
                r[9..17].copy_from_slice(&total.to_le_bytes());
            }
            self.unlock(env.card);
        }
        let info = env.sys.status_info();
        r[20..24].copy_from_slice(&info.sw_version.to_le_bytes());
        let n = names::len(info.git_tag).min(31);
        r[24..24 + n].copy_from_slice(&info.git_tag[..n]);
        r[56..62].copy_from_slice(&info.gnss);
        r[62] = f.logging_stopped_sd_full as u8;
        self.send(ft::DATA, seq, &r)
    }

    fn microphone(&mut self, sys: &mut dyn System, seq: u32) -> Outcome {
        let mut r = [0u8; MIC_LEN];
        let m = sys.microphone();
        r[1] = m.state;
        if let Some(rec) = m.latest {
            r[0] = 1;
            r[4..8].copy_from_slice(&rec.record_count.to_le_bytes());
            r[8..12].copy_from_slice(&rec.enl.to_le_bytes());
            r[12..16].copy_from_slice(&rec.status.to_le_bytes());
            let levels = [rec.enl_band_dbfs, rec.broadband_dbfs, rec.peak_dbfs];
            for (i, v) in levels.iter().chain(rec.band_dbfs.iter()).enumerate() {
                r[16 + 4 * i..20 + 4 * i].copy_from_slice(&v.to_le_bytes());
            }
        }
        self.send(ft::DATA, seq, &r)
    }

    // ---- Loeschen, Formatieren ----------------------------------------------

    /// Waehrend einer Uebertragung wartet der Logger auf die Karte, `logging_active` bleibt false. Ein vom Nutzer
    /// angehaltener Logger wartet nicht (`airborne` kann ohne GNSS auch am Boden haengen).
    fn logger_needs_card(&self, f: &Flags) -> bool {
        f.logging_active || (self.session_active() && f.airborne && !f.logging_paused_by_user)
    }

    fn delete(&mut self, env: &mut Env, seq: u32, field: &[u8], root: bool) -> Outcome {
        if self.logger_needs_card(env.sys.flags()) { return self.nack(seq, nack::LOGGING_ACTIVE); }
        if !env.card.mounted() { return self.nack(seq, nack::NO_SD_CARD); }
        let ok = if root { names::is_plain(field) } else { names::is_safe_relative(field) };
        if !ok { return self.nack(seq, nack::BAD_FILENAME); }
        if !self.lock_mounted(env.card) { return self.nack(seq, nack::SD_CARD_BUSY); }
        let mut path = [0u8; PATH_LEN];
        let n = names::make_path(&mut path, field, root);
        // f_unlink loescht auch leere Verzeichnisse - ohne "logger" gaebe es kein Logging mehr
        let result = match env.card.stat(&path[..n]) {
            Ok(true) => Err(FsError::Denied),
            Ok(false) => env.card.unlink(&path[..n]),
            Err(e) => Err(e),
        };
        self.close_dir(env.card);
        if result.is_ok() && env.card.has_room_for_logging() {
            env.sys.flags().logging_stopped_sd_full = false;
        }
        self.unlock(env.card);
        match result {
            Ok(()) => self.ack(seq),
            Err(FsError::NoFile) => self.nack(seq, nack::FILE_NOT_FOUND),
            Err(_) => self.nack(seq, nack::INTERNAL_ERROR),
        }
    }

    fn format(&mut self, env: &mut Env, seq: u32, token: u32) -> Outcome {
        if self.logger_needs_card(env.sys.flags()) { return self.nack(seq, nack::LOGGING_ACTIVE); }
        if !env.card.mounted() { return self.nack(seq, nack::NO_SD_CARD); }
        if token != FORMAT_TOKEN { return self.nack(seq, nack::BAD_FORMAT_TOKEN); }
        self.discard_upload(env.card);
        self.end_download(env.card);
        if !self.lock_mounted(env.card) { return self.nack(seq, nack::SD_CARD_BUSY); }
        self.close_dir(env.card);
        env.card.unmount();
        if !env.card.format() {
            env.card.mount();
            self.unlock(env.card);
            return self.nack(seq, nack::INTERNAL_ERROR);
        }
        if env.card.mount() {
            // ohne "logger" startet das Logging nie
            if env.card.make_logger_dir() { env.sys.flags().logger_directory_created = true; }
            env.sys.flags().logging_stopped_sd_full = false;
        }
        self.unlock(env.card);
        self.ack(seq)
    }

    // ---- CAN ----------------------------------------------------------------

    fn can_exchange(&mut self, seq: u32, payload: &[u8], now: u32) -> Outcome {
        let (request, trailer) = payload.split_at(payload.len() - 4);
        if request.len() & 3 != 0 { return self.nack(seq, nack::BAD_REQUEST); }
        let crc = le32(trailer);
        if crc32_update(crc32_init(), request) != crc { return self.nack(seq, nack::PAYLOAD_CRC); }
        // Wiederholung: gemerkte Antwort senden, sonst gingen die Frames zweimal auf den Bus
        if let Some((s, c, len)) = self.can_cache {
            if s == seq && c == crc {
                self.reply_len = len;
                self.reply_is_nack = false;
                return Outcome::Reply;
            }
        }
        if !self.can.start(request, now) { return self.nack(seq, nack::BAD_REQUEST); }
        self.pending = Pending::Can { crc };
        Outcome::Pending
    }
}

impl Default for Handler {
    fn default() -> Self { Self::new() }
}
