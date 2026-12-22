//! Web-Oberflaeche der Larus-Sensorbox (15 Routen), Rust-Portierung von `web_server.cpp`.
//! Unabhaengig vom HTTP-Server: der ESP-Kleber (esp-idf-svc) und der Pruefstand rufen dieselben
//! Funktionen ueber die Traits [`Out`] und [`Platform`]. HTML/JS sind byte-gleich uebernommen.
use wlan_proto::{nack, Hal, Link, CHUNK_SIZE, MAX_FILENAME, RETRY_COUNT};

pub mod multipart;

pub const PAGE_HTML: &str = include_str!("../html/page.html");
pub const AUDIO_HTML: &str = include_str!("../html/audio.html");
pub const DEBUG_HTML: &str = include_str!("../html/debug.html");

const DOWNLOAD_MAX_RESYNCS: u32 = 3;
const MAX_LISTED_FILES: u32 = 10000;
pub const WIFI_SSID_MAX_LEN: usize = 33;
pub const WIFI_PASSWORD_MAX_LEN: usize = 64;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Method { Get, Post }

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Route { Root, Status, Audio, Debug, Microphone, Files, FilesDownload, FilesDelete, Format, LoggingStop, LoggingStart, Update, UpdateEsp32, WifiConfig, WifiAlwaysOn }

impl Route {
    /// Die 15 Routen aus `setupWebServer()`.
    pub fn lookup(method: Method, path: &str) -> Option<Route> {
        use Method::*;
        Some(match (method, path) {
            (Get, "/") => Route::Root,
            (Get, "/status") => Route::Status,
            (Get, "/audio") => Route::Audio,
            (Get, "/debug") => Route::Debug,
            (Get, "/microphone") => Route::Microphone,
            (Get, "/files") => Route::Files,
            (Get, "/files/download") => Route::FilesDownload,
            (Post, "/files/delete") => Route::FilesDelete,
            (Post, "/format") => Route::Format,
            (Post, "/logging/stop") => Route::LoggingStop,
            (Post, "/logging/start") => Route::LoggingStart,
            (Post, "/update") => Route::Update,
            (Post, "/update_esp32") => Route::UpdateEsp32,
            (Post, "/wifi/config") => Route::WifiConfig,
            (Post, "/wifi/always_on") => Route::WifiAlwaysOn,
            _ => return None,
        })
    }
    pub fn has_upload(self) -> bool { matches!(self, Route::Update | Route::UpdateEsp32) }
}

/// Anfrage (Query- und Formular-Argumente zusammen, wie `server.arg()`).
#[derive(Default, Clone, Debug)]
pub struct Request {
    pub args: Vec<(Vec<u8>, Vec<u8>)>,
    pub host: Vec<u8>,
    /// `None` auch bei leerem Header (arduino-esp32 `hasHeader` ist bei leerem Wert false).
    pub origin: Option<Vec<u8>>,
}
impl Request {
    pub fn has_arg(&self, n: &str) -> bool { self.args.iter().any(|a| a.0 == n.as_bytes()) }
    pub fn arg(&self, n: &str) -> &[u8] { self.args.iter().find(|a| a.0 == n.as_bytes()).map(|a| &a.1[..]).unwrap_or(&[]) }
}

/// Antwortseite (HTTP-Server).
pub trait Out {
    fn send(&mut self, code: u16, ctype: &str, body: &[u8]);
    fn send_header(&mut self, k: &str, v: &[u8]);
    /// `None` = unbekannt (chunked)
    fn set_content_length(&mut self, n: Option<u64>);
    fn send_content(&mut self, body: &[u8]);
    fn client_write(&mut self, d: &[u8]) -> usize;
    fn client_connected(&mut self) -> bool;
    fn client_stop(&mut self);
}

/// Alles, was nicht SPI-Link oder HTTP ist.
pub trait Platform {
    /// `handleUartBridge()` - NMEA-Ports waehrend langer Anfragen bedienen.
    fn poll_bridges(&mut self);
    fn wifi_sta_mode(&self) -> bool;
    fn sta_configured(&self) -> bool;
    fn sta_ssid(&self) -> Vec<u8>;
    fn always_on(&self) -> bool;
    fn ip_string(&self, sta: bool) -> String;
    fn save_wifi_and_restart(&mut self, ssid: &[u8], password: &[u8]);
    fn save_always_on(&mut self, enabled: bool) -> bool;
    fn update_begin(&mut self) -> bool;
    fn update_write(&mut self, data: &[u8]) -> bool;
    fn update_end(&mut self) -> bool;
    fn update_abort(&mut self);
    fn update_error(&self) -> Vec<u8>;
    fn restart(&mut self);
    fn git_tag_info(&self) -> &str;
}

pub fn nack_reason_text(reason: u8) -> &'static str {
    match reason {
        nack::HEADER_CRC => "link error (header CRC)",
        nack::PAYLOAD_CRC => "link error (data CRC)",
        nack::OUT_OF_SEQUENCE => "out of sequence",
        nack::NO_SD_CARD => "no flash storage",
        nack::VERSION_REJECTED => "version rejected",
        nack::LOGGING_ACTIVE => "logging is active - stop logging first",
        nack::FILE_NOT_FOUND => "file not found",
        nack::BAD_FORMAT_TOKEN => "format not confirmed",
        nack::NOT_IMPLEMENTED => "not implemented",
        nack::INTERNAL_ERROR => "internal error on the sensor",
        nack::BAD_FILENAME => "invalid filename",
        nack::SD_CARD_BUSY => "flash storage busy, try again shortly",
        nack::SD_CARD_FULL => "flash storage full - delete old log files first",
        _ => "unknown error",
    }
}

fn json_escape(input: &[u8], out: &mut Vec<u8>) {
    for &c in input {
        if c == b'"' || c == b'\\' {
            out.push(b'\\');
        }
        if c >= 0x20 {
            out.push(c);
        }
    }
}

/// C-Zeichenkette: bis zum ersten NUL.
fn cstr(b: &[u8]) -> &[u8] {
    match b.iter().position(|&x| x == 0) { Some(i) => &b[..i], None => b }
}

/// `String(float, 1)` des Arduino-Kerns (`%.1f`).
pub fn fmt_f1(v: f32) -> String {
    if v.is_nan() { "nan".into() } else if v.is_infinite() { if v < 0.0 { "-inf".into() } else { "inf".into() } } else { format!("{:.1}", v) }
}

fn lower(b: &[u8]) -> Vec<u8> { b.iter().map(|c| c.to_ascii_lowercase()).collect() }

/// `IPAddress::fromString4` (arduino-esp32).
fn is_ipv4(x: &[u8]) -> bool {
    let (mut acc, mut dots) = (0u32, 0u32);
    for &c in x {
        if c.is_ascii_digit() {
            acc = acc * 10 + (c - b'0') as u32;
            if acc > 255 { return false; }
        } else if c == b'.' {
            if dots == 3 { return false; }
            dots += 1;
            acc = 0;
        } else {
            return false;
        }
    }
    dots == 3
}

pub fn is_own_host_name(host: &[u8]) -> bool {
    let mut host = host.to_vec();
    if let Some(c) = host.iter().rposition(|&x| x == b':') { host.truncate(c); }
    let mut host = lower(&host);
    if host.last() == Some(&b'.') { host.pop(); }
    let ends = |s: &str| host.ends_with(s.as_bytes());
    is_ipv4(&host) || !host.contains(&b'.') || ends(".local") || ends(".lan") || ends(".home") || ends(".home.arpa")
        || ends(".fritz.box") || ends(".speedport.ip") || ends(".localdomain") || ends(".internal")
}

pub fn is_cross_site(req: &Request) -> bool {
    if !is_own_host_name(&req.host) { return true; }
    let origin = match &req.origin { Some(o) => o, None => return false };
    match origin.windows(3).position(|w| w == b"://") {
        None => true,
        Some(i) => origin[i + 3..] != req.host[..],
    }
}

#[derive(Default)]
struct UploadState {
    fill: usize,
    index: u32,
    running_crc: u32,
    failed: bool,
    started: bool,
    session_open: bool,
    fail_reason: u8,
}
#[derive(Default)]
struct Esp32State { failed: bool, started: bool, error: Vec<u8> }

pub struct Web<H: Hal, P: Platform> {
    pub link: Link<H>,
    pub plat: P,
    up: UploadState,
    esp: Esp32State,
    up_buf: Vec<u8>,
    dl_buf: Vec<u8>,
}

fn flag(v: bool) -> &'static str { if v { "true" } else { "false" } }

impl<H: Hal, P: Platform> Web<H, P> {
    pub fn new(link: Link<H>, plat: P) -> Self {
        Web { link, plat, up: UploadState { fail_reason: 0, ..Default::default() }, esp: Esp32State::default(), up_buf: vec![0; CHUNK_SIZE], dl_buf: vec![0; CHUNK_SIZE] }
    }

    /// Hauptbehandler einer Route (bei Upload-Routen: nach dem Upload).
    pub fn handle<O: Out>(&mut self, route: Route, req: &Request, out: &mut O) {
        match route {
            Route::Root => out.send(200, "text/html", PAGE_HTML.as_bytes()),
            Route::Status => self.handle_status(out),
            Route::Audio => out.send(200, "text/html", AUDIO_HTML.as_bytes()),
            Route::Debug => out.send(200, "text/html", DEBUG_HTML.as_bytes()),
            Route::Microphone => self.handle_microphone(out),
            Route::Files => self.handle_files_list(req, out),
            Route::FilesDownload => self.handle_download(req, out),
            Route::FilesDelete => self.handle_delete(req, out),
            Route::Format => self.handle_format(req, out),
            Route::LoggingStop => {
                if reject_cross_site(req, out) { return; }
                if self.link.stop_logging() { out.send(200, "text/plain", b"stopped") } else { out.send(502, "text/plain", b"request failed") }
            }
            Route::LoggingStart => {
                if reject_cross_site(req, out) { return; }
                if self.link.start_logging() { out.send(200, "text/plain", b"started") } else { out.send(502, "text/plain", b"request failed") }
            }
            Route::Update => self.firmware_upload_complete(req, out),
            Route::UpdateEsp32 => self.esp32_update_complete(req, out),
            Route::WifiConfig => self.handle_wifi_config(req, out),
            Route::WifiAlwaysOn => self.handle_always_on(req, out),
        }
    }

    fn handle_microphone<O: Out>(&mut self, out: &mut O) {
        let r = self.link.microphone_request();
        let (ok, supported, mic) = match r { Some((m, s)) => (true, s, m), None => (false, false, wlan_proto::Microphone::zeroed()) };
        let mut j = format!("{{\"linkOk\":{}", flag(ok));
        j += &format!(",\"supported\":{}", flag(supported));
        j += &format!(",\"available\":{}", flag(mic.available()));
        const STATE: [&str; 4] = ["none", "detecting", "present", "absent"];
        let mut state = if mic.state() < 4 { STATE[mic.state() as usize] } else { "none" };
        if mic.state() == 0 && mic.available() { state = "present"; }
        j += &format!(",\"state\":\"{}\"", if supported { state } else { "none" });
        if ok && supported && mic.available() {
            j += &format!(",\"count\":{}", mic.record_count());
            j += &format!(",\"enl\":{}", mic.enl());
            j += &format!(",\"noSignal\":{}", flag(mic.status() & 1 != 0));
            j += &format!(",\"lostBlocks\":{}", mic.status() >> 16);
            j += &format!(",\"enlBand\":{}", fmt_f1(mic.enl_band_dbfs()));
            j += &format!(",\"broadband\":{}", fmt_f1(mic.broadband_dbfs()));
            j += &format!(",\"peak\":{}", fmt_f1(mic.peak_dbfs()));
            j += ",\"bands\":[";
            for i in 0..wlan_proto::MIC_BANDS {
                if i != 0 { j += ","; }
                j += &fmt_f1(mic.band_dbfs(i));
            }
            j += "]";
        }
        j += "}";
        out.send_header("Cache-Control", b"no-store");
        out.send(200, "application/json", j.as_bytes());
    }

    fn handle_status<O: Out>(&mut self, out: &mut O) {
        let st = self.link.status_request(false);
        let ok = st.is_some();
        let status = st.unwrap_or_else(wlan_proto::Status::zeroed);
        let tag = cstr(status.git_tag_info()).to_vec();
        let sta = self.plat.wifi_sta_mode();
        let mut j: Vec<u8> = Vec::new();
        let push = |j: &mut Vec<u8>, s: &str| j.extend_from_slice(s.as_bytes());
        push(&mut j, "{\"wifi\":{");
        push(&mut j, &format!("\"mode\":\"{}\"", if sta { "sta" } else { "ap" }));
        push(&mut j, &format!(",\"staConfigured\":{}", flag(self.plat.sta_configured())));
        push(&mut j, ",\"staSsid\":\"");
        json_escape(&self.plat.sta_ssid(), &mut j);
        push(&mut j, "\"");
        push(&mut j, &format!(",\"alwaysOn\":{}", flag(self.plat.always_on())));
        push(&mut j, &format!(",\"ip\":\"{}\"", self.plat.ip_string(sta)));
        let g = status.gnss();
        push(&mut j, &format!("}},\"gnss\":{{\"year\":{},\"month\":{},\"day\":{},\"hour\":{},\"minute\":{},\"second\":{}", g[0], g[1], g[2], g[3], g[4], g[5]));
        push(&mut j, "},\"versions\":{\"stm32\":\"");
        j.extend_from_slice(&tag);
        push(&mut j, &format!("\",\"esp32\":\"{}\"", self.plat.git_tag_info()));
        push(&mut j, &format!("}},\"status\":{{\"linkOk\":{}", flag(ok)));
        push(&mut j, &format!(",\"airborne\":{}", flag(status.airborne())));
        push(&mut j, &format!(",\"loggingActive\":{}", flag(if ok { status.logging_active() } else { true })));
        push(&mut j, &format!(",\"loggingPausedByUser\":{}", flag(status.logging_paused_by_user())));
        push(&mut j, &format!(",\"loggingStoppedSdFull\":{}", flag(status.logging_stopped_sd_full())));
        push(&mut j, &format!("}},\"memory\":{{\"present\":{}", flag(status.sd_card_present())));
        push(&mut j, &format!(",\"freeBytes\":{}", status.sd_free_bytes()));
        push(&mut j, &format!(",\"totalBytes\":{}}}}}", status.sd_total_bytes()));
        out.send(200, "application/json", &j);
    }

    fn handle_files_list<O: Out>(&mut self, req: &Request, out: &mut O) {
        let root = root_requested(req);
        let mut json: Vec<u8> = b"[".to_vec();
        let mut streaming = false;
        let mut first = true;
        let mut entry_count = 0u32;
        let mut incomplete = false;
        for index in 0..MAX_LISTED_FILES {
            let entry = match self.link.list_request(index, root) {
                Some(e) => e,
                None => {
                    if !streaming {
                        out.send(502, "text/plain", b"listing failed - no card, card busy, no link or STM32 firmware too old");
                        return;
                    }
                    incomplete = true;
                    break;
                }
            };
            if !entry.has_entry() { break; }
            entry_count += 1;
            self.plat.poll_bridges();
            let mut name = entry.filename().to_vec();
            name.push(0);
            let name = cstr(&name).to_vec();
            if !first { json.push(b','); }
            first = false;
            json.extend_from_slice(b"{\"name\":\"");
            json_escape(&name, &mut json);
            json.extend_from_slice(format!("\",\"size\":{},\"fatDate\":{},\"fatTime\":{}}}", entry.file_size(), entry.fat_date(), entry.fat_time()).as_bytes());
            if json.len() >= 1024 {
                if !streaming {
                    out.set_content_length(None);
                    out.send(200, "application/json", b"");
                    streaming = true;
                }
                out.send_content(&json);
                json.clear();
                if !out.client_connected() { break; }
            }
        }
        let truncated = entry_count >= MAX_LISTED_FILES;
        if truncated { json.extend_from_slice(b",{\"truncated\":true}"); }
        if incomplete { json.extend_from_slice(b",{\"incomplete\":true}"); }
        json.push(b']');
        if !streaming {
            out.send(200, "application/json", &json);
            return;
        }
        out.send_content(&json);
        out.send_content(b"");
    }

    fn resync_download_session<O: Out>(&mut self, filename: &[u8], expected_size: u32, resume_at: u32, root: bool, out: &mut O) -> bool {
        self.link.download_end();
        let mut nr = nack::INTERNAL_ERROR;
        let fresh = match self.link.download_begin(filename, &mut nr, root) { Some(s) => s, None => return false };
        if fresh != expected_size { return false; }
        for i in 0..resume_at {
            let mut ok = false;
            for _ in 0..RETRY_COUNT {
                nr = 0;
                ok = self.link.download_chunk(i, &mut self.dl_buf, &mut nr).is_some();
                if ok || nr != 0 { break; }
            }
            if !ok { return false; }
            self.plat.poll_bridges();
            if !out.client_connected() { return false; }
        }
        true
    }

    fn handle_download<O: Out>(&mut self, req: &Request, out: &mut O) {
        if !req.has_arg("name") { out.send(400, "text/plain", b"missing name"); return; }
        let name = req.arg("name").to_vec();
        if name.len() >= MAX_FILENAME { out.send(400, "text/plain", b"name too long"); return; }
        let root = root_requested(req);
        let mut nr = nack::INTERNAL_ERROR;
        let file_size = match self.link.download_begin(&name, &mut nr, root) {
            Some(s) => s,
            None => { out.send(502, "text/plain", nack_reason_text(nr).as_bytes()); return; }
        };
        let safe: Vec<u8> = name.iter().copied().filter(|&c| c != b'"' && c >= 0x20).collect();
        let mut hv = b"attachment; filename=\"".to_vec();
        hv.extend_from_slice(&safe);
        hv.push(b'"');
        out.send_header("Content-Disposition", &hv);
        out.set_content_length(Some(file_size as u64));
        out.send(200, "application/octet-stream", b"");
        let mut chunk_index = 0u32;
        let mut bytes_sent = 0u32;
        let mut failed = false;
        let mut resyncs = 0u32;
        while bytes_sent < file_size {
            let mut valid = 0u32;
            let mut ok = false;
            for _ in 0..RETRY_COUNT {
                nr = 0;
                match self.link.download_chunk(chunk_index, &mut self.dl_buf, &mut nr) {
                    Some(v) => { ok = true; valid = v; }
                    None => ok = false,
                }
                if ok || nr != 0 { break; }
            }
            if !ok && nr == nack::OUT_OF_SEQUENCE && resyncs < DOWNLOAD_MAX_RESYNCS {
                resyncs += 1;
                if self.resync_download_session(&name, file_size, chunk_index, root, out) { continue; }
            }
            if !ok { failed = true; break; }
            if valid == 0 { failed = true; break; }
            if out.client_write(&self.dl_buf[..valid as usize]) != valid as usize { failed = true; break; }
            bytes_sent += valid;
            chunk_index += 1;
            self.plat.poll_bridges();
            if !out.client_connected() { failed = true; break; }
        }
        self.link.download_end();
        if failed { out.client_stop(); }
    }

    fn handle_delete<O: Out>(&mut self, req: &Request, out: &mut O) {
        if reject_cross_site(req, out) { return; }
        if !req.has_arg("name") { out.send(400, "text/plain", b"missing name"); return; }
        let name = req.arg("name");
        if name.len() >= MAX_FILENAME { out.send(400, "text/plain", b"name too long"); return; }
        let mut nr = nack::INTERNAL_ERROR;
        if self.link.delete_file(name, &mut nr, root_requested(req)) { out.send(200, "text/plain", b"deleted") } else { out.send(502, "text/plain", nack_reason_text(nr).as_bytes()) }
    }

    fn handle_format<O: Out>(&mut self, req: &Request, out: &mut O) {
        if reject_cross_site(req, out) { return; }
        if !req.has_arg("confirm") || req.arg("confirm") != b"YES_FORMAT" { out.send(400, "text/plain", b"not confirmed"); return; }
        let mut nr = nack::INTERNAL_ERROR;
        if self.link.format_sd_card(&mut nr) { out.send(200, "text/plain", b"formatted") } else { out.send(502, "text/plain", nack_reason_text(nr).as_bytes()) }
    }

    fn abort_upload_session(&mut self) {
        if !self.up.session_open { return; }
        self.up.session_open = false;
        self.link.upload_abort();
    }

    // ---- STM32-Firmware-/Datei-Upload (/update) ----
    pub fn upload_start(&mut self, route: Route, filename: &[u8], req: &Request) {
        match route {
            Route::Update => {
                self.up.fill = 0;
                self.up.index = 0;
                self.up.running_crc = wlan_proto::crc32_init();
                self.up.failed = false;
                self.up.started = true;
                self.up.fail_reason = nack::INTERNAL_ERROR;
                if is_cross_site(req) {
                    self.up.failed = true;
                    self.up.session_open = false;
                    return;
                }
                let mut r = self.up.fail_reason;
                if !self.link.upload_begin(filename, 0, &mut r) { self.up.failed = true; }
                self.up.fail_reason = r;
                self.up.session_open = !self.up.failed;
            }
            Route::UpdateEsp32 => {
                self.esp.failed = false;
                self.esp.error.clear();
                self.esp.started = true;
                if is_cross_site(req) { self.esp.failed = true; return; }
                if let Some(s) = self.link.status_request(true) {
                    if s.airborne() {
                        self.esp.failed = true;
                        self.esp.error = b"refused: airborne".to_vec();
                        return;
                    }
                }
                if !self.plat.update_begin() {
                    self.esp.failed = true;
                    self.esp.error = self.plat.update_error();
                }
            }
            _ => {}
        }
    }

    pub fn upload_write(&mut self, route: Route, data: &[u8]) {
        match route {
            Route::Update => {
                if self.up.failed { return; }
                let mut offset = 0;
                while offset < data.len() {
                    let room = CHUNK_SIZE - self.up.fill;
                    let take = (data.len() - offset).min(room);
                    self.up_buf[self.up.fill..self.up.fill + take].copy_from_slice(&data[offset..offset + take]);
                    self.up.fill += take;
                    offset += take;
                    if self.up.fill == CHUNK_SIZE {
                        self.up.running_crc = wlan_proto::crc32_update(self.up.running_crc, &self.up_buf[..CHUNK_SIZE]);
                        let mut r = self.up.fail_reason;
                        let ok = self.link.upload_chunk(self.up.index, &self.up_buf[..CHUNK_SIZE], &mut r);
                        self.up.fail_reason = r;
                        if !ok {
                            self.up.failed = true;
                            self.abort_upload_session();
                            return;
                        }
                        self.up.index += 1;
                        self.up.fill = 0;
                        self.plat.poll_bridges();
                    }
                }
            }
            Route::UpdateEsp32 => {
                if self.esp.failed { return; }
                if !self.plat.update_write(data) {
                    self.esp.failed = true;
                    self.esp.error = self.plat.update_error();
                }
            }
            _ => {}
        }
    }

    pub fn upload_end(&mut self, route: Route, total_size: usize) {
        match route {
            Route::Update => {
                if self.up.failed { return; }
                if self.up.fill > 0 {
                    self.up.running_crc = wlan_proto::crc32_padded_from(self.up.running_crc, &self.up_buf[..self.up.fill]);
                    let mut r = self.up.fail_reason;
                    let ok = self.link.upload_chunk(self.up.index, &self.up_buf[..self.up.fill], &mut r);
                    self.up.fail_reason = r;
                    if !ok {
                        self.up.failed = true;
                        self.abort_upload_session();
                        return;
                    }
                }
                if total_size == 0 {
                    self.up.failed = true;
                    self.abort_upload_session();
                    return;
                }
                self.up.session_open = false;
                let mut r = self.up.fail_reason;
                if !self.link.upload_end(self.up.running_crc, &mut r) { self.up.failed = true; }
                self.up.fail_reason = r;
            }
            Route::UpdateEsp32 => {
                if self.esp.failed { return; }
                if !self.plat.update_end() {
                    self.esp.failed = true;
                    self.esp.error = self.plat.update_error();
                }
            }
            _ => {}
        }
    }

    pub fn upload_abort(&mut self, route: Route) {
        match route {
            Route::Update => {
                self.up.failed = true;
                self.abort_upload_session();
            }
            Route::UpdateEsp32 => {
                self.plat.update_abort();
                self.esp.failed = true;
                self.esp.error = b"upload aborted".to_vec();
            }
            _ => {}
        }
    }

    /// Der Abbruch ist dem Browser schon gemeldet: eine spaetere Anfrage ohne Datei bekommt "no file" statt des alten Ergebnisses.
    /// (Im Original schickt der Arduino-WebServer nach einem Abbruch gar keine Antwort und meldet das alte Ergebnis bei der naechsten.)
    pub fn upload_reported(&mut self, route: Route) {
        match route { Route::Update => self.up.started = false, Route::UpdateEsp32 => self.esp.started = false, _ => {} }
    }

    fn firmware_upload_complete<O: Out>(&mut self, req: &Request, out: &mut O) {
        let started = self.up.started;
        self.up.started = false;
        if reject_cross_site(req, out) { return; }
        if !started { out.send(400, "text/plain", b"no file"); return; }
        if self.up.failed { out.send(502, "text/plain", nack_reason_text(self.up.fail_reason).as_bytes()) } else { out.send(200, "text/plain", b"ok") }
    }

    fn esp32_update_complete<O: Out>(&mut self, req: &Request, out: &mut O) {
        let started = self.esp.started;
        self.esp.started = false;
        if reject_cross_site(req, out) { return; }
        if !started { out.send(400, "text/plain", b"no file"); return; }
        if self.esp.failed { let e = self.esp.error.clone(); out.send(502, "text/plain", &e); return; }
        out.send_header("Connection", b"close");
        out.send(200, "text/plain", b"ok");
        self.link.hal.delay_ms(500);
        self.plat.restart();
    }

    fn handle_wifi_config<O: Out>(&mut self, req: &Request, out: &mut O) {
        if reject_cross_site(req, out) { return; }
        if !req.has_arg("ssid") || !req.has_arg("password") { out.send(400, "text/plain", b"missing ssid or password"); return; }
        let ssid = req.arg("ssid");
        let password = req.arg("password");
        if ssid.len() >= WIFI_SSID_MAX_LEN { out.send(400, "text/plain", b"SSID too long"); return; }
        if !ssid.is_empty() && !password.is_empty() && password.len() < 8 { out.send(400, "text/plain", b"WiFi password needs at least 8 characters"); return; }
        if password.len() >= WIFI_PASSWORD_MAX_LEN { out.send(400, "text/plain", b"Password too long"); return; }
        out.send_header("Connection", b"close");
        out.send(200, "text/plain", b"ok");
        self.link.hal.delay_ms(500);
        self.plat.save_wifi_and_restart(ssid, password);
    }

    fn handle_always_on<O: Out>(&mut self, req: &Request, out: &mut O) {
        if reject_cross_site(req, out) { return; }
        let arg = req.arg("enabled");
        if arg != b"0" && arg != b"1" { out.send(400, "text/plain", b"enabled must be 0 or 1"); return; }
        if !self.plat.save_always_on(arg == b"1") { out.send(500, "text/plain", b"could not save setting"); return; }
        out.send(200, "text/plain", b"ok");
    }
}

fn root_requested(req: &Request) -> bool { req.has_arg("root") && req.arg("root") == b"1" }

fn reject_cross_site<O: Out>(req: &Request, out: &mut O) -> bool {
    if !is_cross_site(req) { return false; }
    out.send(403, "text/plain", b"cross-site request refused - open the box by its IP address or larus.local");
    true
}
