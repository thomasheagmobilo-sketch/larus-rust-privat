//! Nachgebaute Karte, Firmware und CAN-Treiber; dazu ein ESP32, der wie im C++-Test `tests/wlan_link` Anfragen schickt.

mod cases;
mod bridge_cases;
mod diff;
mod esp;

use crate::protocol::*;
use crate::*;
use std::collections::{BTreeMap, BTreeSet};

pub const GIT_TAG: &[u8] = b"v1.2.3-45-gabcdef0123456789abcdef";

#[derive(Default)]
pub struct FakeCard {
    pub files: BTreeMap<Vec<u8>, Vec<u8>>,
    pub dirs: BTreeSet<Vec<u8>>,
    pub mounted: bool,
    /// der Logger haelt die Karte
    pub busy: bool,
    pub locked: bool,
    pub sync_fails: bool,
    pub open_denied: bool,
    pub format_fails: bool,
    pub mount_fails: bool,
    pub no_room: bool,
    /// groesste Dateilaenge (volle Karte)
    pub cap: usize,
    open: Option<(Vec<u8>, usize)>,
    dir: Option<(Vec<u8>, Vec<u8>)>,
}

impl FakeCard {
    pub fn new() -> Self {
        let mut c = FakeCard { mounted: true, cap: 1 << 20, ..Default::default() };
        c.dirs.insert(b"logger".to_vec());
        c
    }
}

impl Card for FakeCard {
    fn mounted(&mut self) -> bool { self.mounted }
    fn lock(&mut self) -> bool {
        assert!(!self.locked, "Sperre doppelt genommen");
        if self.busy { return false; }
        self.locked = true;
        true
    }
    fn unlock(&mut self) {
        assert!(self.locked);
        self.locked = false;
    }
    fn open(&mut self, path: &[u8], mode: Mode) -> Result<(), FsError> {
        assert!(self.locked);
        if mode == Mode::Create {
            if self.open_denied { return Err(FsError::Denied); }
            self.files.insert(path.to_vec(), Vec::new());
        }
        if !self.files.contains_key(path) { return Err(FsError::NoFile); }
        self.open = Some((path.to_vec(), 0));
        Ok(())
    }
    fn close(&mut self) { self.open = None; }
    fn size(&mut self) -> u32 { self.files[&self.open.as_ref().unwrap().0].len() as u32 }
    fn seek(&mut self, offset: u32) -> Result<(), FsError> {
        self.open.as_mut().unwrap().1 = offset as usize;
        Ok(())
    }
    fn read(&mut self, out: &mut [u8]) -> Result<usize, FsError> {
        assert!(self.locked);
        let (name, pos) = self.open.as_mut().unwrap();
        let f = self.files.get(name).ok_or(FsError::Other)?;
        let n = f.len().saturating_sub(*pos).min(out.len());
        if n > 0 { out[..n].copy_from_slice(&f[*pos..*pos + n]); }
        *pos += n;
        Ok(n)
    }
    fn write(&mut self, data: &[u8]) -> Result<usize, FsError> {
        assert!(self.locked);
        let (name, pos) = self.open.as_mut().unwrap();
        let f = self.files.get_mut(name).ok_or(FsError::Other)?;
        let n = self.cap.saturating_sub(*pos).min(data.len());
        if n > 0 {
            if f.len() < *pos + n { f.resize(*pos + n, 0); }
            f[*pos..*pos + n].copy_from_slice(&data[..n]);
        }
        *pos += n;
        Ok(n)
    }
    fn sync(&mut self) -> Result<(), FsError> { if self.sync_fails { Err(FsError::Other) } else { Ok(()) } }
    fn stat(&mut self, path: &[u8]) -> Result<bool, FsError> {
        if self.dirs.contains(path) { Ok(true) } else if self.files.contains_key(path) { Ok(false) } else { Err(FsError::NoFile) }
    }
    fn unlink(&mut self, path: &[u8]) -> Result<(), FsError> {
        assert!(self.locked);
        if self.files.remove(path).is_some() || self.dirs.remove(path) { Ok(()) } else { Err(FsError::NoFile) }
    }
    fn open_dir(&mut self, root: bool) -> bool {
        if !root && !self.dirs.contains(&b"logger"[..]) { return false; }
        self.dir = Some((if root { Vec::new() } else { b"logger/".to_vec() }, Vec::new()));
        true
    }
    fn read_dir(&mut self, e: &mut DirEntry) -> bool {
        assert!(self.locked);
        let (prefix, last) = self.dir.as_mut().unwrap();
        let next = self.files.keys().chain(self.dirs.iter())
            .filter(|k| k.starts_with(prefix) && !k[prefix.len()..].contains(&b'/') && &k[prefix.len()..] > &last[..])
            .min();
        let Some(k) = next else { return false };
        let name = k[prefix.len()..].to_vec();
        e.name_len = name.len();
        e.name[..name.len()].copy_from_slice(&name);
        e.is_dir = self.dirs.contains(k);
        e.size = self.files.get(k).map_or(0, |f| f.len() as u32);
        e.date = 0x5000 + name.len() as u16;
        e.time = 0x6000 + name[0] as u16;
        *last = name;
        true
    }
    fn close_dir(&mut self) { self.dir = None; }
    fn free_space(&mut self) -> Option<(u64, u64)> { Some((1000 * 32768, 5000 * 32768)) }
    fn unmount(&mut self) {}
    fn format(&mut self) -> bool {
        if self.format_fails { return false; }
        self.files.clear();
        self.dirs.clear();
        true
    }
    fn mount(&mut self) -> bool {
        if self.mount_fails { return false; }
        self.mounted = true;
        true
    }
    fn make_logger_dir(&mut self) -> bool { self.dirs.insert(b"logger".to_vec()) }
    fn has_room_for_logging(&mut self) -> bool { !self.no_room }
}

#[derive(Default)]
pub struct FakeSystem {
    pub flags: Flags,
    pub mic: Microphone,
    pub reboot_prepared: u32,
}
impl System for FakeSystem {
    fn flags(&mut self) -> &mut Flags { &mut self.flags }
    fn status_info(&mut self) -> StatusInfo<'_> { StatusInfo { sw_version: 1, git_tag: GIT_TAG, gnss: [26, 12, 26, 13, 14, 15] } }
    fn microphone(&mut self) -> Microphone { self.mic }
    fn prepare_firmware_reboot(&mut self) { self.reboot_prepared += 1; }
}

#[derive(Default)]
pub struct FakeCan {
    pub sent: Vec<(u16, u8, [u8; 8])>,
    /// Abfragen, die nach einem Senden noch "belegt" melden; negativ: immer
    pub busy_polls: i32,
    pub busy_after_send: i32,
    pub locked: bool,
    pub pending_violations: u32,
}
impl CanBus for FakeCan {
    fn ready(&mut self) -> bool { !self.locked }
    fn send(&mut self, id: u16, dlc: u8, data: &[u8; 8]) -> bool {
        if self.busy_polls != 0 { self.pending_violations += 1; }
        self.sent.push((id, dlc, *data));
        self.busy_polls = self.busy_after_send;
        true
    }
    fn tx_mailboxes_empty(&mut self) -> bool {
        if self.busy_polls == 0 { return true; }
        if self.busy_polls > 0 { self.busy_polls -= 1; }
        false
    }
}

#[derive(Clone)]
pub struct Response {
    pub bytes: Vec<u8>,
}
impl Response {
    pub fn frame_type(&self) -> u8 { self.bytes[0] }
    pub fn payload(&self) -> &[u8] { &self.bytes[16..16 + le32(&self.bytes[8..12]) as usize] }
    pub fn reason(&self) -> u8 { if self.frame_type() == ft::NACK { self.payload()[4] } else { 0 } }
}

pub struct Rig {
    pub h: Box<Handler>,
    pub card: FakeCard,
    pub sys: FakeSystem,
    pub bus: FakeCan,
    pub now: u32,
    /// naechster Schleifendurchlauf von `wlan_link_handler_runnable` (Kopf-Zeitlimit 2 s)
    top: u32,
    pub reboots: u32,
    seq: u32,
}

impl Rig {
    pub fn new() -> Self {
        Rig { h: Box::new(Handler::new()), card: FakeCard::new(), sys: FakeSystem::default(), bus: FakeCan::default(), now: 0, top: 0, reboots: 0, seq: 100 }
    }
    pub fn poll(&mut self) -> Outcome {
        let mut env = Env { card: &mut self.card, sys: &mut self.sys, can: &mut self.bus };
        self.h.poll(&mut env, self.now)
    }
    /// die Schleifendurchlaeufe bis `at` wie in der C++-Task
    pub fn idle_until(&mut self, at: u32) {
        while self.top < at {
            self.now = self.top;
            for _ in 0..4 { assert_eq!(self.poll(), Outcome::Idle); }
            self.top += 2000;
        }
        self.now = self.now.max(at);
    }
    fn finish(&mut self, mut o: Outcome) -> Option<Response> {
        while o == Outcome::Pending {
            o = self.poll();
            if o == Outcome::Pending { self.now += 1; }
        }
        let r = match o {
            Outcome::Idle => None,
            _ => Some(Response { bytes: self.h.response().to_vec() }),
        };
        if o == Outcome::FirmwareStaged { self.reboots += 1; }
        self.top = self.now + 1;
        r
    }
    /// Kopf und Nutzlast (samt Anhang) wie empfangen
    pub fn raw(&mut self, header: &[u8; 16], payload: &[u8]) -> Option<Response> {
        let Some(n) = self.h.on_header(header) else {
            self.top = self.now + 1;
            return None;
        };
        assert_eq!(n, payload.len(), "Testfehler: Laenge");
        let mut env = Env { card: &mut self.card, sys: &mut self.sys, can: &mut self.bus };
        let o = self.h.on_payload(&mut env, payload, self.now);
        self.finish(o)
    }
    /// Anfrage zur Zeit `at`; UPLOAD_CHUNK und CAN_EXCHANGE bekommen ihre CRC32
    pub fn at(&mut self, at: u32, frame_type: u8, seq: u32, payload: &[u8]) -> Option<Response> {
        self.idle_until(at);
        let (h, full) = request(frame_type, seq, payload);
        self.raw(&h, &full)
    }
    /// 100 ms spaeter, fortlaufende Sequenz
    pub fn req(&mut self, frame_type: u8, payload: &[u8]) -> Response {
        self.seq += 1;
        let seq = self.seq;
        self.at(self.now + 100, frame_type, seq, payload).expect("keine Antwort")
    }
    pub fn chunk(&mut self, index: u32, data: &[u8]) -> Response { self.at(self.now + 100, ft::UPLOAD_CHUNK, index, data).unwrap() }
}

pub fn request(frame_type: u8, seq: u32, payload: &[u8]) -> ([u8; 16], Vec<u8>) {
    let h = header(frame_type, seq, payload.len() as u32);
    let mut p = payload.to_vec();
    if frame_type == ft::UPLOAD_CHUNK || frame_type == ft::CAN_EXCHANGE {
        p.extend_from_slice(&crc32_padded(payload).to_le_bytes());
    }
    (h, p)
}
pub fn word(v: u32) -> Vec<u8> { v.to_le_bytes().to_vec() }
pub fn name_field(name: &str) -> Vec<u8> {
    let mut f = vec![0u8; MAX_FILENAME];
    f[..name.len()].copy_from_slice(name.as_bytes());
    f
}
pub fn upload_begin_payload(len: u32, name: &str) -> Vec<u8> {
    let mut p = word(len);
    p.extend(name_field(name));
    p
}
pub fn pattern(n: usize, mul: usize) -> Vec<u8> { (0..n).map(|i| (i * mul) as u8).collect() }
