//! Vergleich mit dem Original (`ref/run.sh`): erzeugt Anfragefolgen und die Antworten der Rust-Seite;
//! `ref/driver.cpp` spielt dieselben Folgen durch die C++-Dateien. Ohne `LARUS_LINK_DIFF` wird nur erzeugt
//! und auf Panik/Sperren geprueft.
//!
//! Zeilen: `N name` neue Folge, `S flag wert`, `W pfad laenge muster`, `D pfad`, `C id muster flags` (Frame vom Bus),
//! `B modus` (CAN-Treiber 0 gut, 1 Postfaecher bleiben belegt, 2 gesperrt), `M state da muster`,
//! `F zeit kopf nutzlast`.

use super::*;
use std::fmt::Write;

fn hex(b: &[u8]) -> String {
    if b.is_empty() { return "-".into(); }
    b.iter().map(|x| format!("{x:02x}")).collect()
}

struct Run {
    rig: Rig,
    script: String,
    out: String,
    at: u32,
    done: bool,
    sent: usize,
    frames: u32,
    events: Vec<Box<dyn FnOnce(&mut Rig)>>,
}

impl Run {
    fn new() -> Self { Run { rig: Rig::new(), script: String::new(), out: String::new(), at: 1000, done: false, sent: 0, frames: 0, events: Vec::new() } }

    fn start(&mut self, name: &str) {
        if !self.script.is_empty() { self.end(); }
        writeln!(self.script, "N {name}").unwrap();
        writeln!(self.out, "N {name}").unwrap();
        self.rig = Rig::new();
        self.at = 1000;
        self.done = false;
        self.sent = 0;
    }
    /// Zustand am Ende vergleichen
    fn end(&mut self) {
        for f in self.events.drain(..) { f(&mut self.rig); }
        let c = &self.rig.card;
        for (k, v) in &c.files {
            writeln!(self.out, "file {} {} {:08x}", hex(k), v.len(), crc32_padded(v)).unwrap();
        }
        for d in &c.dirs { writeln!(self.out, "dir {}", hex(d)).unwrap(); }
        let f = self.rig.sys.flags;
        writeln!(self.out, "end locked {} paused {} force {} full {} made {}", c.locked as u8, f.logging_paused_by_user as u8,
            f.logging_force_start as u8, f.logging_stopped_sd_full as u8, f.logger_directory_created as u8).unwrap();
    }

    fn set(&mut self, flag: &'static str, v: u32) {
        if self.done { return; }
        writeln!(self.script, "S {flag} {v}").unwrap();
        self.apply(move |r| {
            let b = v != 0;
            match flag {
                "airborne" => r.sys.flags.airborne = b,
                "logging" => r.sys.flags.logging_active = b,
                "paused" => r.sys.flags.logging_paused_by_user = b,
                "full" => r.sys.flags.logging_stopped_sd_full = b,
                "mounted" => r.card.mounted = b,
                "busy" => r.card.busy = b,
                "syncfail" => r.card.sync_fails = b,
                "denied" => r.card.open_denied = b,
                "mkfsfail" => r.card.format_fails = b,
                "mountfail" => r.card.mount_fails = b,
                "noroom" => r.card.no_room = b,
                "cap" => r.card.cap = v as usize,
                _ => panic!("{flag}"),
            }
        });
    }
    // Ereignisse gelten erst unmittelbar vor der naechsten Anfrage (nach den Schleifendurchlaeufen bis dahin)
    fn apply(&mut self, f: impl FnOnce(&mut Rig) + 'static) { self.events.push(Box::new(f)); }
    fn apply_due(&mut self) {
        for f in self.events.drain(..) { f(&mut self.rig); }
    }
    fn file(&mut self, path: &str, len: usize, mul: usize) {
        if self.done { return; }
        writeln!(self.script, "W {path} {len} {mul}").unwrap();
        let path = path.to_string();
        self.apply(move |r| { r.card.files.insert(path.into(), pattern(len, mul)); });
    }
    fn remove(&mut self, path: &str) {
        if self.done { return; }
        writeln!(self.script, "D {path}").unwrap();
        let path = path.to_string();
        self.apply(move |r| { r.card.files.remove(path.as_bytes()); });
    }
    fn bus_frame(&mut self, id: u16, seed: u8, flags: u8) {
        if self.done { return; }
        writeln!(self.script, "C {id} {seed} {flags}").unwrap();
        self.apply(move |r| {
            let data = core::array::from_fn(|i| seed.wrapping_add(i as u8));
            r.h.can.capture(r.now, id, 8, &data, flags);
        });
    }
    fn bus_mode(&mut self, mode: u32) {
        if self.done { return; }
        writeln!(self.script, "B {mode}").unwrap();
        self.apply(move |r| {
            r.bus.busy_polls = if mode == 1 { -1 } else { 0 };
            r.bus.locked = mode == 2;
        });
    }
    fn mic(&mut self, state: u8, available: u32, seed: u32) {
        if self.done { return; }
        writeln!(self.script, "M {state} {available} {seed}").unwrap();
        self.apply(move |r| {
            let v = seed as f32 * 0.25 - 90.0;
            r.sys.mic = Microphone { state, latest: (available != 0).then(|| MicRecord {
                record_count: seed, enl: seed % 1000, status: seed << 16, enl_band_dbfs: v, broadband_dbfs: v + 1.0,
                peak_dbfs: v + 2.0, band_dbfs: core::array::from_fn(|i| v + 3.0 + i as f32),
            }) };
        });
    }

    fn raw(&mut self, gap: u32, header: &[u8; 16], payload: &[u8]) {
        if self.done { return; }
        self.at += gap;
        let at = self.at;
        self.rig.idle_until(at);
        self.apply_due();
        // Nutzlast nur, wenn der Kopf sie verlangt
        let n = self.rig.h.on_header(header);
        let payload = if n.is_some() { payload } else { &[] };
        writeln!(self.script, "F {at} {} {}", hex(header), hex(payload)).unwrap();
        let chunk = header[0] == ft::DOWNLOAD_CHUNK_REQUEST;
        let r = self.rig.raw(header, payload);
        self.frames += 1;
        writeln!(self.out, "{}", r.map_or("-".into(), |r| format!("R {}", hex(&r.bytes)))).unwrap();
        for (id, dlc, data) in &self.rig.bus.sent[self.sent..] {
            writeln!(self.out, "T {id} {dlc} {}", hex(data)).unwrap();
        }
        self.sent = self.rig.bus.sent.len();
        if self.rig.reboots > 0 {
            writeln!(self.out, "REBOOT").unwrap();
            self.done = true;
        }
        // Das Original haengt hier bis zu 2 s (Warten auf den Vorauslese-Task beim Beenden eines Downloads, bzw. auf einen
        // Chunk). Abstand halten, damit beide Seiten dieselbe Zeit haben.
        let slow = chunk || matches!(header[0], ft::DOWNLOAD_BEGIN | ft::ROOT_DOWNLOAD_BEGIN | ft::DOWNLOAD_END | ft::UPLOAD_BEGIN | ft::FORMAT_REQUEST);
        if slow { self.at += 5000; }
    }
    fn req(&mut self, gap: u32, t: u8, seq: u32, payload: &[u8]) {
        let (h, p) = request(t, seq, payload);
        self.raw(gap, &h, &p);
    }
}

use crate::{MicRecord, Microphone};

struct Rng(u64);
impl Rng {
    fn next(&mut self, n: u32) -> u32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 % n as u64) as u32
    }
    fn pick<'a>(&mut self, v: &[&'a str]) -> &'a str { v[self.next(v.len() as u32) as usize] }
}

const NAMES: &[&str] = &["a.lrsx", "b.LRSX", "c.lrsx", "missing.lrsx", "img_1.bin", "IMG_2.BIN", "config.ini", "logger", "../x",
    "/a.lrsx", "sub/d.lrsx", "0:a", "", "a..b", "x.bin", "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa.lrsx"];

fn can_payload(rng: &mut Rng) -> Vec<u8> {
    let n = [0, 1, 3, 75, 80, 81][rng.next(6) as usize];
    let mut p = vec![n as u8, 0, 0, 0];
    for i in 0..n {
        let mut f = [0u8; 20];
        let id = if rng.next(20) == 0 { 0x800 } else { rng.next(0x800) };
        f[4..8].copy_from_slice(&id.to_le_bytes());
        f[8] = if rng.next(40) == 0 { 9 } else { rng.next(9) as u8 };
        f[12] = i as u8;
        p.extend(f);
    }
    if rng.next(10) == 0 { p[0] = p[0].wrapping_add(1); }
    p
}

fn random_sequence(r: &mut Run, seed: u64) {
    let rng = &mut Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
    r.start(&format!("random{seed}"));
    r.file("logger/a.lrsx", 10_000, 3);
    r.file("logger/b.LRSX", CHUNK_SIZE, 5);
    r.file("logger/c.lrsx", 0, 1);
    r.file("config.ini", 17, 9);
    r.file("logger/sub_note.txt", 3, 1);
    let image = pattern(2 * CHUNK_SIZE + 500, 7);
    let (mut upload_chunk, mut download_chunk, mut last_can) = (0u32, 0u32, Vec::new());
    let mut seq = rng.next(1000);
    for _ in 0..80 {
        let gap = match rng.next(12) { 0 => 3000 + rng.next(20_000), 1 => 33_000 + rng.next(5000), 2 => 1000 + rng.next(900), _ => 10 + rng.next(500) };
        seq += 1;
        match rng.next(30) {
            0 => r.req(gap, ft::STATUS_REQUEST, seq, &[]),
            1 => {
                let t = if rng.next(2) == 0 { ft::LIST_REQUEST } else { ft::ROOT_LIST_REQUEST };
                let start = rng.next(3);
                for i in start..start + rng.next(5) { r.req(20, t, seq + i, &word(i)); }
            }
            2 | 3 => {
                let t = if rng.next(3) == 0 { ft::ROOT_DOWNLOAD_BEGIN } else { ft::DOWNLOAD_BEGIN };
                let n = if rng.next(2) == 0 { "a.lrsx" } else { rng.pick(NAMES) };
                r.req(gap, t, seq, &name_field(n));
                download_chunk = 0;
            }
            4..=7 => {
                let i = match rng.next(8) { 0 => download_chunk.saturating_sub(1), 1 => rng.next(5), _ => download_chunk };
                r.req(gap, ft::DOWNLOAD_CHUNK_REQUEST, seq, &word(i));
                if i == download_chunk { download_chunk += 1; }
            }
            8 => r.req(gap, ft::DOWNLOAD_END, seq, &[]),
            9 => {
                let n = if rng.next(3) != 0 { "img_1.bin" } else { rng.pick(NAMES) };
                r.req(gap, ft::UPLOAD_BEGIN, seq, &upload_begin_payload(image.len() as u32, n));
                upload_chunk = 0;
            }
            10..=12 => {
                let i = match rng.next(8) { 0 => upload_chunk.saturating_sub(1), 1 => rng.next(5), 2 => 0x10_0000, _ => upload_chunk.min(2) };
                let data = &image[(i.min(2) as usize) * CHUNK_SIZE..image.len().min((i.min(2) as usize + 1) * CHUNK_SIZE)];
                let data = if rng.next(10) == 0 { &data[..rng.next(data.len() as u32) as usize] } else { data };
                let (h, mut p) = request(ft::UPLOAD_CHUNK, i, data);
                if rng.next(10) == 0 { let k = rng.next(p.len() as u32) as usize; p[k] ^= 1; }
                r.raw(gap, &h, &p);
                upload_chunk += 1;
            }
            13 => {
                let crc = if rng.next(3) == 0 { rng.next(u32::MAX) } else { crc32_padded(&image) };
                r.req(gap, ft::UPLOAD_END, seq, &word(crc));
            }
            14 => r.req(gap, ft::UPLOAD_ABORT, seq, &[]),
            15 => {
                let t = if rng.next(2) == 0 { ft::DELETE_REQUEST } else { ft::ROOT_DELETE_REQUEST };
                r.req(gap, t, seq, &name_field(rng.pick(NAMES)));
            }
            16 => if rng.next(3) == 0 {
                let token = if rng.next(4) == 0 { 1 } else { FORMAT_TOKEN };
                r.req(gap, ft::FORMAT_REQUEST, seq, &word(token));
            },
            17 => r.req(gap, if rng.next(2) == 0 { ft::STOP_LOGGING_REQUEST } else { ft::START_LOGGING_REQUEST }, seq, &[]),
            18 => {
                r.mic(rng.next(4) as u8, rng.next(2), rng.next(5000));
                r.req(gap, ft::MICROPHONE_REQUEST, seq, &[]);
            }
            19..=21 => {
                if !last_can.is_empty() && rng.next(4) == 0 {
                    let (s, p): (u32, Vec<u8>) = last_can.clone().pop().unwrap();
                    r.req(gap, ft::CAN_EXCHANGE, s, &p);
                } else {
                    let p = can_payload(rng);
                    r.req(gap, ft::CAN_EXCHANGE, seq, &p);
                    last_can = vec![(seq, p)];
                }
            }
            22 => for _ in 0..[1, 5, 140][rng.next(3) as usize] { r.bus_frame(rng.next(0x800) as u16, rng.next(256) as u8, rng.next(2) as u8); },
            23 => r.bus_mode(rng.next(3)),
            24 => {
                let flag = rng.pick(&["airborne", "logging", "paused", "mounted", "busy", "syncfail", "denied", "mkfsfail", "mountfail", "noroom", "full"]);
                let v = if flag == "mounted" { (rng.next(3) != 0) as u32 } else { (rng.next(3) == 0) as u32 };
                r.set(flag, v);
            }
            25 => r.set("cap", [100, 5000, 1 << 20][rng.next(3) as usize]),
            26 => if rng.next(2) == 0 { r.remove("logger/a.lrsx") } else { r.file("logger/a.lrsx", rng.next(9000) as usize, 11) },
            27 => {
                // beliebiger Rahmentyp und beliebige Laenge, auch kaputter Kopf
                let len = [0, 1, 4, 5, 48, 52, 4100, 4101][rng.next(8) as usize];
                let t = rng.next(0x20) as u8;
                if t != ft::UPLOAD_CHUNK && t != ft::CAN_EXCHANGE && t != ft::FORMAT_REQUEST {
                    let p: Vec<u8> = (0..len).map(|i| if i < 4 { 0 } else { b'a' }).collect();
                    let (mut h, p) = request(t, seq, &p);
                    if rng.next(5) == 0 { h[rng.next(14) as usize] ^= 4; }
                    r.raw(gap, &h, &p);
                }
            }
            _ => for f in ["airborne", "logging", "busy", "syncfail", "denied", "mkfsfail", "mountfail"] { r.set(f, 0); },
        }
    }
}

/// gezielte Uploads: verschiedene Groessen, Reihenfolge, Wiederholungen, beschaedigte Pakete, Zwischenfaelle
fn upload_sequence(r: &mut Run, seed: u64) {
    let rng = &mut Rng(seed.wrapping_mul(0xD134_2543_DE82_EF95) | 1);
    r.start(&format!("upload{seed}"));
    let sizes = [1, 3, 4, 4095, 4096, 4097, 8192, 12_289, 20_000 + rng.next(9000) as usize];
    let image = pattern(sizes[rng.next(9) as usize], 1 + rng.next(200) as usize);
    let name = rng.pick(&["larus_x.bin", "IMG_2.BIN", "a b c d.bin"]);
    // Rest einer aelteren, laengeren Datei darf nicht stehen bleiben
    if rng.next(3) == 0 { r.file("larus_x.bin", 40_000, 3); }
    r.req(100, ft::UPLOAD_BEGIN, 1, &upload_begin_payload(image.len() as u32, name));
    let n = image.len().div_ceil(CHUNK_SIZE);
    let mut order: Vec<usize> = (0..n).collect();
    if rng.next(3) == 0 { for i in (1..n).rev() { order.swap(i, rng.next(i as u32 + 1) as usize); } }
    let incident = rng.next(10);
    let at = rng.next(n as u32) as usize;
    for (k, &i) in order.iter().enumerate() {
        let data = &image[i * CHUNK_SIZE..image.len().min((i + 1) * CHUNK_SIZE)];
        let (h, p) = request(ft::UPLOAD_CHUNK, i as u32, data);
        if rng.next(4) == 0 {
            let mut bad = p.clone();
            let b = rng.next(bad.len() as u32) as usize;
            bad[b] ^= 1 << rng.next(8);
            r.raw(5, &h, &bad);
        }
        if k == at {
            match incident {
                0 => continue, // Paket fehlt
                1 => r.set("cap", 5000),
                2 => r.set("airborne", 1),
                3 => r.req(31_000, ft::STATUS_REQUEST, 50, &[]),
                _ => {}
            }
        }
        r.raw(5 + rng.next(300), &h, &p);
        if rng.next(4) == 0 { r.raw(5, &h, &p); }
    }
    if incident == 4 { r.set("syncfail", 1); }
    let crc = crc32_padded(&image) ^ (incident == 5) as u32;
    r.req(100, ft::UPLOAD_END, 60, &word(crc));
    r.req(100, ft::ROOT_LIST_REQUEST, 61, &word(0));
}

/// von Hand: die Ecken, die Zufall selten trifft
fn hand_made(r: &mut Run) {
    r.start("upload_download");
    let image = pattern(CHUNK_SIZE + 3, 7);
    r.req(100, ft::UPLOAD_BEGIN, 1, &upload_begin_payload(image.len() as u32, "larus_x.bin"));
    r.req(100, ft::UPLOAD_CHUNK, 1, &image[CHUNK_SIZE..]);
    r.req(100, ft::UPLOAD_CHUNK, 0, &image[..CHUNK_SIZE]);
    r.req(100, ft::LIST_REQUEST, 2, &word(0));
    r.req(100, ft::STATUS_REQUEST, 3, &[]);
    r.req(100, ft::DELETE_REQUEST, 4, &name_field("a.lrsx"));
    r.req(100, ft::UPLOAD_END, 5, &word(crc32_padded(&image)));

    r.start("seek_wraps");
    r.req(100, ft::UPLOAD_BEGIN, 1, &upload_begin_payload(8, "larus_x.bin"));
    r.req(100, ft::UPLOAD_CHUNK, 0x10_0000, &[1; 8]);
    r.req(100, ft::UPLOAD_END, 2, &word(crc32_padded(&[1; 8])));

    r.start("long_names");
    let long = "n".repeat(60) + ".lrsx";
    r.file(&format!("logger/{long}"), 5, 1);
    r.file(&format!("{}", "r".repeat(48)), 5, 1);
    r.file("zz.txt", 5, 1);
    for (i, t) in [ft::LIST_REQUEST, ft::ROOT_LIST_REQUEST].iter().enumerate() {
        for k in 0..3 { r.req(50, *t, (10 * i as u32) + k, &word(k)); }
    }

    r.start("can_cache");
    let mut p = vec![1, 0, 0, 0];
    p.extend([0u8; 20]);
    r.req(100, ft::CAN_EXCHANGE, 7, &p);
    r.bus_frame(0x123, 4, 0);
    r.req(100, ft::CAN_EXCHANGE, 7, &p);
    r.req(100, 0x42, 8, &[]);
    r.req(9000, ft::CAN_EXCHANGE, 7, &p);
    r.req(100, ft::STATUS_REQUEST, 9, &[]);
    r.req(100, ft::CAN_EXCHANGE, 7, &p);

    r.start("crash_of_the_card");
    r.file("logger/a.lrsx", 3 * CHUNK_SIZE, 3);
    r.req(100, ft::DOWNLOAD_BEGIN, 1, &name_field("a.lrsx"));
    r.req(100, ft::DOWNLOAD_CHUNK_REQUEST, 2, &word(0));
    r.remove("logger/a.lrsx");
    r.req(100, ft::DOWNLOAD_CHUNK_REQUEST, 3, &word(1));
    r.req(100, ft::DOWNLOAD_CHUNK_REQUEST, 4, &word(2));
    r.file("logger/a.lrsx", 3 * CHUNK_SIZE, 3);
    r.req(100, ft::DOWNLOAD_CHUNK_REQUEST, 5, &word(2));
    r.req(31_000, ft::DOWNLOAD_CHUNK_REQUEST, 6, &word(3));
}

#[test]
fn differential_emit() {
    let mut r = Run::new();
    hand_made(&mut r);
    for seed in 1..=600 { random_sequence(&mut r, seed); }
    for seed in 1..=300 { upload_sequence(&mut r, seed); }
    r.end();
    if let Ok(dir) = std::env::var("LARUS_LINK_DIFF") {
        std::fs::write(format!("{dir}/script.txt"), &r.script).unwrap();
        std::fs::write(format!("{dir}/rust.txt"), &r.out).unwrap();
        println!("Folgen 905, Anfragen {}, Antworten NACK/DATA/ACK in rust.txt", r.frames);
    }
}
