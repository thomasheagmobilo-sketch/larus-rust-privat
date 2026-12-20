//! Nachspieler: fuettert Rust-Code mit den vom C++-Original aufgezeichneten Umgebungsdaten
//! (READY-Pegel, SPI-Antworten) und prueft, dass jede Hardware-Aktion identisch ist.
use std::collections::VecDeque;
use wlan_proto::Hal;

pub fn hex(b: &[u8]) -> String {
    if b.is_empty() {
        return "-".into();
    }
    let mut s = String::with_capacity(b.len() * 2);
    for x in b {
        s.push_str(&format!("{:02x}", x));
    }
    s
}
pub fn unhex(s: &str) -> Vec<u8> {
    if s == "-" {
        return vec![];
    }
    (0..s.len() / 2).map(|i| u8::from_str_radix(&s[2 * i..2 * i + 2], 16).unwrap()).collect()
}

#[derive(Debug, Clone)]
pub enum Ev {
    Ready(bool, u64),
    Cs(bool, u64),
    Spi { len: usize, tx: String, has_rx: bool, rx: String, t: u64 },
    Rand(u32),
    Rst(u64),
    K(String),
}

pub fn parse_event(line: &str) -> Option<Ev> {
    let f: Vec<&str> = line.split(' ').collect();
    match f[0] {
        "R" => Some(Ev::Ready(f[1] == "1", f[2].parse().unwrap())),
        "C" => Some(Ev::Cs(f[1] == "1", f[2].parse().unwrap())),
        "S" => Some(Ev::Spi { len: f[1].parse().unwrap(), tx: f[2].into(), has_rx: f[3] == "r", rx: f[4].into(), t: f[5].parse().unwrap() }),
        "RAND" => Some(Ev::Rand(f[1].parse().unwrap())),
        "RST" => Some(Ev::Rst(f[1].parse().unwrap())),
        "K" => Some(Ev::K(line[2..].to_string())),
        _ => None,
    }
}

pub struct Replay {
    pub events: VecDeque<Ev>,
    pub run: Option<(bool, u64)>,
    pub clock_us: u64,
    pub mismatch: Option<String>,
    pub n_events: u64,
}

impl Replay {
    pub fn new() -> Self {
        Replay { events: VecDeque::new(), run: None, clock_us: 0, mismatch: None, n_events: 0 }
    }
    pub fn fail(&mut self, m: String) {
        if self.mismatch.is_none() {
            self.mismatch = Some(m);
        }
    }
    fn next_non_ready(&mut self, what: &str) -> Option<Ev> {
        if let Some((_, n)) = self.run {
            if n > 0 {
                self.fail(format!("{}: C++ las READY noch {}x, Rust nicht", what, n));
                self.run = None;
            }
        }
        self.run = None;
        match self.events.pop_front() {
            Some(e) => {
                self.n_events += 1;
                Some(e)
            }
            None => {
                self.fail(format!("{}: keine Ereignisse mehr (Rust tut mehr als C++)", what));
                None
            }
        }
    }
    /// Netzereignis (`K ...`) holen; `prefix` muss am Zeilenanfang stehen.
    pub fn pop_k(&mut self, prefix: &str) -> Option<String> {
        match self.next_non_ready("K") {
            Some(Ev::K(l)) if l.starts_with(prefix) => Some(l),
            other => { self.fail(format!("Netz: Rust `{}` gegen C++ {:?}", prefix, other)); None }
        }
    }
    pub fn finish_call(&mut self) {
        if let Some((_, n)) = self.run {
            if n > 0 {
                self.fail(format!("Aufrufende: C++ las READY noch {}x", n));
            }
        }
        self.run = None;
        if let Some(e) = self.events.front() {
            let m = format!("Aufrufende: C++ hatte noch Ereignis {:?}", e);
            self.fail(m);
        }
        self.events.clear();
    }
}

impl Hal for Replay {
    fn ready(&mut self) -> bool {
        if self.run.map(|r| r.1 == 0).unwrap_or(true) {
            match self.events.pop_front() {
                Some(Ev::Ready(v, n)) => {
                    self.n_events += 1;
                    self.run = Some((v, n));
                }
                other => {
                    self.fail(format!("ready(): erwartet R-Ereignis, C++ hatte {:?}", other));
                    return false;
                }
            }
        }
        let r = self.run.as_mut().unwrap();
        r.1 -= 1;
        r.0
    }
    fn cs(&mut self, asserted: bool) {
        match self.next_non_ready("cs") {
            Some(Ev::Cs(v, t)) => {
                if v != asserted || t != self.clock_us {
                    self.fail(format!("cs: Rust {} @{} gegen C++ {} @{}", asserted, self.clock_us, v, t));
                }
            }
            other => self.fail(format!("cs: C++ hatte {:?}", other)),
        }
    }
    fn spi(&mut self, tx: Option<&[u8]>, rx: Option<&mut [u8]>, len: usize) -> bool {
        let ev = self.next_non_ready("spi");
        let t0 = self.clock_us;
        self.clock_us += (len / 2 + 5) as u64;
        match ev {
            Some(Ev::Spi { len: l, tx: txh, has_rx, rx: rxh, t }) => {
                let mytx = tx.map(|t| hex(&t[..len])).unwrap_or_else(|| "-".into());
                if l != len || txh != mytx || has_rx != rx.is_some() || t != t0 {
                    self.fail(format!("spi: Rust len={} tx={} rx={} @{} gegen C++ len={} tx={} rx={} @{}", len, &mytx[..mytx.len().min(40)], rx.is_some(), t0, l, &txh[..txh.len().min(40)], has_rx, t));
                    return false;
                }
                if rxh == "ERR" {
                    return false;
                }
                if let Some(r) = rx {
                    let b = unhex(&rxh);
                    if b.len() != len {
                        self.fail("spi: rx-Laenge".into());
                        return false;
                    }
                    r[..len].copy_from_slice(&b);
                }
                true
            }
            other => {
                self.fail(format!("spi: C++ hatte {:?}", other));
                false
            }
        }
    }
    fn delay_us(&mut self, us: u32) {
        self.clock_us += us as u64;
    }
    fn delay_ms(&mut self, ms: u32) {
        self.clock_us += ms as u64 * 1000;
    }
    fn yield_now(&mut self) {
        self.clock_us += 1;
    }
    fn millis(&mut self) -> u32 {
        (self.clock_us / 1000) as u32
    }
    fn reset_spi_bus(&mut self) {
        match self.next_non_ready("rst") {
            Some(Ev::Rst(t)) if t == self.clock_us => {}
            other => self.fail(format!("reset_spi_bus: C++ hatte {:?} @{}", other, self.clock_us)),
        }
    }
    fn random(&mut self) -> u32 {
        match self.next_non_ready("rand") {
            Some(Ev::Rand(v)) => v,
            other => {
                self.fail(format!("random: C++ hatte {:?}", other));
                0
            }
        }
    }
}
