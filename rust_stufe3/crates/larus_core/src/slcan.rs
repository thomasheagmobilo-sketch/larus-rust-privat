//! SLCAN-TCP-Bruecke (Port 3333), Portierung von `can_bridge.cpp`.
use wlan_proto::{can_status, CanFrame, CanResponse, Hal, Link, CAN_MAX_CAPTURED, CAN_MAX_SEND};

pub const TCP_PORT: u16 = 3333;
pub const MAX_CLIENTS: usize = 2;
pub const POLL_INTERVAL_MS: u32 = 10;
pub const LINK_RETRY_MS: u32 = 1000;
pub const SEND_QUEUE: usize = 160;
pub const LINE_MAX: usize = 32;
pub const MAX_LINE_OUT: usize = 31;
pub const OUT_BUFFER: usize = 16384;
pub const REPLY_RESERVE: usize = 512;
pub const STALL_TIMEOUT_MS: u32 = 5000;
const OK: &[u8] = b"\r";
const ERR: &[u8] = b"\x07";

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum SendErr { Again, Pipe, Reset, NotConn, Other }

/// TCP-Seite: ein Handle je angenommener Verbindung.
pub trait CanNet {
    fn server_has_client(&mut self) -> bool;
    fn accept(&mut self) -> Option<usize>;
    fn connected(&mut self, h: usize) -> bool;
    fn stop(&mut self, h: usize);
    fn available(&mut self, h: usize) -> usize;
    fn read(&mut self, h: usize) -> u8;
    /// Nicht blockierendes `send`: Anzahl angenommener Bytes oder Fehler.
    fn send(&mut self, h: usize, data: &[u8]) -> Result<usize, SendErr>;
    /// `recv(MSG_PEEK)` == 0: Gegenseite hat geschlossen.
    fn peer_closed(&mut self, h: usize) -> bool;
    fn log(&mut self, _msg: &str) {}
}

struct Client {
    h: Option<usize>,
    line: [u8; LINE_MAX],
    line_len: usize,
    overlong: bool,
    open: bool,
    listen_only: bool,
    timestamps: bool,
    out: Vec<u8>,
    last_progress_ms: u32,
}
impl Client {
    fn new() -> Client { Client { h: None, line: [0; LINE_MAX], line_len: 0, overlong: false, open: false, listen_only: false, timestamps: false, out: Vec::new(), last_progress_ms: 0 } }
    fn connected<N: CanNet>(&self, n: &mut N) -> bool { match self.h { Some(h) => n.connected(h), None => false } }
    fn fd_valid(&self) -> bool { self.h.is_some() }
    fn stop<N: CanNet>(&mut self, n: &mut N) { if let Some(h) = self.h.take() { n.stop(h); } }
    fn available<N: CanNet>(&self, n: &mut N) -> usize { match self.h { Some(h) => n.available(h), None => 0 } }
}

pub struct CanBridge {
    clients: [Client; MAX_CLIENTS],
    send_queue: Vec<CanFrame>,
    head: usize,
    count: usize,
    exchange_send: Vec<CanFrame>,
    captured: Vec<CanFrame>,
    last_exchange_ms: u32,
    link_retry_at_ms: u32,
    send_hold_until_ms: u32,
    link_backoff: bool,
    send_hold: bool,
    more_pending: bool,
}

fn hex_digit(c: u8) -> Option<u32> { match c { b'0'..=b'9' => Some((c - b'0') as u32), b'A'..=b'F' => Some((c - b'A') as u32 + 10), b'a'..=b'f' => Some((c - b'a') as u32 + 10), _ => None } }
fn parse_hex(t: &[u8], digits: usize) -> Option<u32> { let mut v = 0u32; for i in 0..digits { v = (v << 4) | hex_digit(*t.get(i)?)?; } Some(v) }

pub fn parse_standard_frame(line: &[u8]) -> Option<CanFrame> {
    let length = line.len();
    if length < 5 { return None; }
    let id = parse_hex(&line[1..], 3)?;
    let dlc = parse_hex(&line[4..], 1)?;
    if id > 0x7FF || dlc > 8 || length != 5 + 2 * dlc as usize { return None; }
    let mut f = CanFrame { id, dlc: dlc as u8, ..Default::default() };
    for i in 0..dlc as usize { f.data[i] = parse_hex(&line[5 + 2 * i..], 2)? as u8; }
    Some(f)
}

fn hex_char(v: u32) -> u8 { b"0123456789ABCDEF"[(v & 0xF) as usize] }

pub fn format_frame(frame: &CanFrame, timestamp: bool, out: &mut [u8; MAX_LINE_OUT + 1]) -> usize {
    let mut n = 0;
    let dlc = if frame.dlc <= 8 { frame.dlc as u32 } else { 8 };
    if frame.id > 0x7FF {
        out[n] = b'T'; n += 1;
        for shift in (0..=28).rev().step_by(4) { out[n] = hex_char(frame.id >> shift); n += 1; }
    } else {
        out[n] = b't'; n += 1;
        for shift in (0..=8).rev().step_by(4) { out[n] = hex_char(frame.id >> shift); n += 1; }
    }
    out[n] = hex_char(dlc); n += 1;
    for i in 0..dlc as usize { out[n] = hex_char((frame.data[i] >> 4) as u32); n += 1; out[n] = hex_char(frame.data[i] as u32); n += 1; }
    if timestamp {
        let ms = frame.timestamp_ms % 60000;
        for shift in (0..=12).rev().step_by(4) { out[n] = hex_char(ms >> shift); n += 1; }
    }
    out[n] = b'\r'; n += 1;
    n
}

impl CanBridge {
    pub fn new() -> CanBridge {
        CanBridge {
            clients: [Client::new(), Client::new()],
            send_queue: vec![CanFrame::default(); SEND_QUEUE],
            head: 0, count: 0,
            exchange_send: vec![CanFrame::default(); CAN_MAX_SEND],
            captured: vec![CanFrame::default(); CAN_MAX_CAPTURED],
            last_exchange_ms: 0, link_retry_at_ms: 0, send_hold_until_ms: 0,
            link_backoff: false, send_hold: false, more_pending: false,
        }
    }

    /// `setupCanBridge()`: Ausgabepuffer anlegen (Heap).
    pub fn setup(&mut self) {
        for c in self.clients.iter_mut() { c.out = Vec::with_capacity(OUT_BUFFER); }
    }

    fn drop_client<N: CanNet>(c: &mut Client, n: &mut N, _reason: &str) { c.stop(n); }

    fn queue_out<N: CanNet>(c: &mut Client, n: &mut N, now: u32, data: &[u8], is_reply: bool) {
        let limit = if is_reply { OUT_BUFFER } else { OUT_BUFFER - REPLY_RESERVE };
        if c.out.len() + data.len() > limit {
            if is_reply { Self::drop_client(c, n, "output buffer full"); }
            return;
        }
        if c.out.is_empty() { c.last_progress_ms = now; }
        c.out.extend_from_slice(data);
    }

    fn flush_out<N: CanNet>(c: &mut Client, n: &mut N, now: u32) {
        let h = match c.h { Some(h) => h, None => return };
        if c.out.is_empty() { return; }
        match n.send(h, &c.out) {
            Ok(sent) if sent > 0 => { c.out.drain(..sent); c.last_progress_ms = now; }
            Ok(_) => { if now.wrapping_sub(c.last_progress_ms) >= STALL_TIMEOUT_MS { Self::drop_client(c, n, "not reading for 5 s"); } }
            Err(SendErr::Pipe) | Err(SendErr::Reset) | Err(SendErr::NotConn) => c.stop(n),
            Err(SendErr::Again) => { if now.wrapping_sub(c.last_progress_ms) >= STALL_TIMEOUT_MS { Self::drop_client(c, n, "not reading for 5 s"); } }
            Err(SendErr::Other) => Self::drop_client(c, n, "send error"),
        }
    }

    fn reply<N: CanNet>(c: &mut Client, n: &mut N, now: u32, text: &[u8]) { Self::queue_out(c, n, now, text, true); }

    fn handle_transmit<N: CanNet>(&mut self, i: usize, n: &mut N, now: u32, line: &[u8]) {
        let frame = parse_standard_frame(line);
        let c = &mut self.clients[i];
        if !c.open || c.listen_only || self.count >= SEND_QUEUE || frame.is_none() { Self::reply(c, n, now, ERR); return; }
        self.send_queue[(self.head + self.count) % SEND_QUEUE] = frame.unwrap();
        self.count += 1;
        Self::reply(c, n, now, b"z\r");
    }

    fn handle_command<N: CanNet>(&mut self, i: usize, n: &mut N, now: u32, line: &[u8]) {
        let length = line.len();
        if length == 0 { Self::reply(&mut self.clients[i], n, now, OK); return; }
        match line[0] {
            b'S' => { let r = if length == 2 && line[1] == b'8' { OK } else { ERR }; Self::reply(&mut self.clients[i], n, now, r); }
            b'O' | b'L' => { let c = &mut self.clients[i]; c.open = true; c.listen_only = line[0] == b'L'; Self::reply(c, n, now, OK); }
            b'C' => { let c = &mut self.clients[i]; c.open = false; Self::reply(c, n, now, OK); }
            b'Z' => { let c = &mut self.clients[i]; c.timestamps = length == 2 && line[1] == b'1'; Self::reply(c, n, now, OK); }
            b'M' | b'm' => Self::reply(&mut self.clients[i], n, now, OK),
            b'V' => Self::reply(&mut self.clients[i], n, now, b"V0101\r"),
            b'N' => Self::reply(&mut self.clients[i], n, now, b"NLRUS\r"),
            b'F' => Self::reply(&mut self.clients[i], n, now, b"F00\r"),
            b't' => self.handle_transmit(i, n, now, line),
            _ => Self::reply(&mut self.clients[i], n, now, ERR),
        }
    }

    fn read_commands<N: CanNet>(&mut self, i: usize, n: &mut N, now: u32) {
        let mut budget = 4096u32;
        while budget != 0 && self.count < SEND_QUEUE && self.clients[i].available(n) > 0 {
            budget -= 1;
            let h = self.clients[i].h.unwrap();
            let c = n.read(h);
            if c == b'\n' { continue; }
            if c != b'\r' {
                let cl = &mut self.clients[i];
                if cl.line_len < LINE_MAX { cl.line[cl.line_len] = c; cl.line_len += 1; } else { cl.overlong = true; }
                continue;
            }
            if self.clients[i].overlong {
                Self::reply(&mut self.clients[i], n, now, ERR);
            } else {
                let len = self.clients[i].line_len;
                let line = self.clients[i].line;
                self.handle_command(i, n, now, &line[..len]);
            }
            self.clients[i].line_len = 0;
            self.clients[i].overlong = false;
        }
    }

    fn accept_clients<N: CanNet>(&mut self, n: &mut N) {
        if !n.server_has_client() { return; }
        for c in self.clients.iter_mut() {
            if c.out.capacity() != 0 && !c.connected(n) {
                c.stop(n);
                c.h = n.accept();
                c.line_len = 0; c.overlong = false; c.open = false; c.listen_only = false; c.timestamps = false;
                c.out.clear();
                return;
            }
        }
        // kein freier Platz: annehmen und sofort schliessen
        if let Some(h) = n.accept() { n.stop(h); }
    }

    fn deliver_frames<N: CanNet>(&mut self, n: &mut N, now: u32, count: usize) {
        if count == 0 { return; }
        for i in 0..MAX_CLIENTS {
            if !self.clients[i].connected(n) || !self.clients[i].open { continue; }
            for k in 0..count {
                let mut rec = [0u8; MAX_LINE_OUT + 1];
                let len = format_frame(&self.captured[k], self.clients[i].timestamps, &mut rec);
                Self::queue_out(&mut self.clients[i], n, now, &rec[..len], false);
            }
            Self::flush_out(&mut self.clients[i], n, now);
        }
    }

    fn exchange_with_stm32<H: Hal, N: CanNet>(&mut self, link: &mut Link<H>, n: &mut N) {
        let mut to_send = self.count.min(CAN_MAX_SEND);
        let now = link.hal.millis();
        if self.send_hold && (now.wrapping_sub(self.send_hold_until_ms) as i32) >= 0 { self.send_hold = false; }
        if self.send_hold { to_send = 0; }
        for i in 0..to_send { self.exchange_send[i] = self.send_queue[(self.head + i) % SEND_QUEUE]; }
        self.head = (self.head + to_send) % SEND_QUEUE;
        self.count -= to_send;
        self.last_exchange_ms = link.hal.millis();
        let r = link.can_exchange(&self.exchange_send[..to_send], &mut self.captured);
        let (response, supported) = match r { Some((resp, s)) => (resp, s), None => (CanResponse::default(), false) };
        if r.is_none() || !supported {
            self.more_pending = false;
            self.link_backoff = true;
            self.link_retry_at_ms = link.hal.millis().wrapping_add(LINK_RETRY_MS);
            return;
        }
        self.more_pending = response.status & can_status::MORE_PENDING != 0;
        if response.status & can_status::RATE_LIMITED != 0 && response.rejected as usize <= to_send {
            self.head = (self.head + SEND_QUEUE - response.rejected as usize) % SEND_QUEUE;
            self.count += response.rejected as usize;
            self.send_hold_until_ms = link.hal.millis().wrapping_add(POLL_INTERVAL_MS);
            self.send_hold = true;
        }
        let now = link.hal.millis();
        self.deliver_frames(n, now, response.frame_count as usize);
    }

    /// `handleCanBridge()`: aus der Hauptschleife aufrufen.
    pub fn handle<H: Hal, N: CanNet>(&mut self, link: &mut Link<H>, n: &mut N) {
        self.accept_clients(n);
        let mut any_client = false;
        for i in 0..MAX_CLIENTS {
            let now = link.hal.millis();
            if self.clients[i].connected(n) {
                self.read_commands(i, n, now);
                Self::flush_out(&mut self.clients[i], n, now);
                let peer = match self.clients[i].h { Some(h) => n.peer_closed(h), None => false };
                if peer && self.clients[i].out.is_empty() && self.clients[i].available(n) == 0 { self.clients[i].stop(n); }
                if self.clients[i].connected(n) { any_client = true; }
            } else if self.clients[i].fd_valid() {
                self.clients[i].stop(n);
            }
        }
        if !any_client {
            self.more_pending = false;
            if self.count == 0 { return; }
        }
        let now = link.hal.millis();
        if self.link_backoff {
            if (now.wrapping_sub(self.link_retry_at_ms) as i32) < 0 { self.count = 0; return; }
            self.link_backoff = false;
        }
        let send_due = self.count > 0 && (!self.send_hold || (now.wrapping_sub(self.send_hold_until_ms) as i32) >= 0);
        if self.more_pending || send_due || now.wrapping_sub(self.last_exchange_ms) >= POLL_INTERVAL_MS {
            self.exchange_with_stm32(link, n);
        }
    }
}
