//! CAN-Bruecke (`CAN_bridge.cpp`): empfangene und selbst gesendete Frames sammeln, Frames eines WLAN-Clients
//! der Reihe nach senden. Die Zeit `now` ist in ms (C++: Tick mit 1 kHz).

use crate::protocol::*;

/// Sendeseite des CAN-Treibers
pub trait CanBus {
    /// `CAN_driver.ready()`: false, solange der Treiber nach einem Busfehler gesperrt ist
    fn ready(&mut self) -> bool;
    /// `CAN_driver.send(p, 0)`, ohne zu warten. Darf nicht von einem anderen Sender unterbrochen werden
    /// (C++: `vTaskSuspendAll`) und darf den Frame nicht an [`CanBridge::capture`] zurueckgeben.
    fn send(&mut self, id: u16, dlc: u8, data: &[u8; 8]) -> bool;
    /// alle drei Sendepostfaecher leer
    fn tx_mailboxes_empty(&mut self) -> bool;
}

const IDLE_TIMEOUT_MS: u32 = 2000;
const SEND_BURST: u32 = 128;
const SEND_RATE_PER_S: u32 = 2000;
const TX_IDLE_TIMEOUT_MS: u32 = 10;

pub struct CanBridge {
    active: bool,
    ring: [[u8; CAN_FRAME_LEN]; CAN_MAX_CAPTURED],
    head: usize,
    count: usize,
    dropped: u32,
    last_exchange: u32,
    tokens: u32,
    tokens_tick: u32,
    // laufender Austausch
    tx: [u8; CAN_MAX_SEND * CAN_FRAME_LEN],
    tx_count: usize,
    tx_next: usize,
    status: u8,
    sent: u16,
    rejected: u16,
    /// Beginn des Wartens auf freie Postfaecher und letzter Versuch
    wait_since: Option<(u32, u32)>,
}

impl CanBridge {
    pub const fn new() -> Self {
        CanBridge {
            active: false, ring: [[0; CAN_FRAME_LEN]; CAN_MAX_CAPTURED], head: 0, count: 0, dropped: 0,
            last_exchange: 0, tokens: 0, tokens_tick: 0, tx: [0; CAN_MAX_SEND * CAN_FRAME_LEN],
            tx_count: 0, tx_next: 0, status: 0, sent: 0, rejected: 0, wait_since: None,
        }
    }

    pub fn active(&self) -> bool { self.active }

    /// `can_bridge_tap` + `can_bridge_capture`: fuer jeden empfangenen und jeden selbst gesendeten Frame
    /// (`flags` = [`CAN_FLAG_TX`]). Ohne WLAN-Client nur eine Abfrage.
    pub fn capture(&mut self, now: u32, id: u16, dlc: u8, data: &[u8; 8], flags: u8) {
        if !self.active { return; }
        if self.count == CAN_MAX_CAPTURED {
            self.dropped = self.dropped.wrapping_add(1);
            return;
        }
        let f = &mut self.ring[(self.head + self.count) % CAN_MAX_CAPTURED];
        f[0..4].copy_from_slice(&now.to_le_bytes());
        f[4..8].copy_from_slice(&(id as u32).to_le_bytes());
        f[8] = dlc;
        f[9] = flags;
        f[10] = 0;
        f[11] = 0;
        f[12..20].copy_from_slice(data);
        self.count += 1;
    }

    /// Rahmen, die schon vor `capture` verloren gingen
    pub fn lost(&mut self, n: u32) { if self.active { self.dropped = self.dropped.wrapping_add(n); } }

    /// Erster Teil von `can_bridge_exchange`: Anfrage (ohne CRC32) pruefen und uebernehmen.
    /// false: Anfrage fehlerhaft, nichts geschieht.
    pub fn start(&mut self, request: &[u8], now: u32) -> bool {
        if request.len() < CAN_REQ_HEADER_LEN { return false; }
        let n = u16::from_le_bytes([request[0], request[1]]) as usize;
        if n > CAN_MAX_SEND || request.len() != CAN_REQ_HEADER_LEN + n * CAN_FRAME_LEN { return false; }
        if !self.active {
            self.head = 0;
            self.count = 0;
            self.dropped = 0;
            self.tokens = SEND_BURST;
            self.tokens_tick = now;
            self.active = true;
        }
        self.last_exchange = now;
        self.refill(now);
        self.tx[..n * CAN_FRAME_LEN].copy_from_slice(&request[CAN_REQ_HEADER_LEN..]);
        self.tx_count = n;
        self.tx_next = 0;
        self.status = 0;
        self.sent = 0;
        self.rejected = 0;
        self.wait_since = None;
        true
    }

    fn refill(&mut self, now: u32) {
        let refill = now.wrapping_sub(self.tokens_tick).min(1000) * SEND_RATE_PER_S / 1000;
        if refill == 0 { return; }
        self.tokens_tick = now;
        self.tokens = (self.tokens + refill).min(SEND_BURST);
    }

    /// Ein Schritt: hoechstens einen Frame senden. None: nochmals aufrufen. Some(n): die Antwort steht in
    /// `response[..n]`. `response` braucht mindestens 12 Byte.
    pub fn step<B: CanBus + ?Sized>(&mut self, bus: &mut B, now: u32, response: &mut [u8]) -> Option<usize> {
        if self.tx_next < self.tx_count {
            let mut f = [0u8; CAN_FRAME_LEN];
            f.copy_from_slice(&self.tx[self.tx_next * CAN_FRAME_LEN..][..CAN_FRAME_LEN]);
            let status = self.send_one(bus, now, &f)?;
            if status == 0 {
                self.sent += 1;
                self.tx_next += 1;
            } else {
                // ab dem ersten Fehler keinen weiteren senden: eine Luecke waere schlimmer als eine kuerzere Folge
                self.status |= status;
                self.rejected += (self.tx_count - self.tx_next) as u16;
                self.tx_next = self.tx_count;
            }
            if self.tx_next < self.tx_count { return None; }
        }

        let max = ((response.len() - CAN_RESP_HEADER_LEN) / CAN_FRAME_LEN).min(CAN_MAX_CAPTURED);
        let mut n = 0;
        while n < max && self.count > 0 {
            response[CAN_RESP_HEADER_LEN + n * CAN_FRAME_LEN..][..CAN_FRAME_LEN].copy_from_slice(&self.ring[self.head]);
            self.head = (self.head + 1) % CAN_MAX_CAPTURED;
            self.count -= 1;
            n += 1;
        }
        if self.count > 0 { self.status |= can_status::MORE_PENDING; }
        response[0..2].copy_from_slice(&(n as u16).to_le_bytes());
        response[2] = self.status;
        response[3] = 0;
        response[4..8].copy_from_slice(&self.dropped.to_le_bytes());
        response[8..10].copy_from_slice(&self.sent.to_le_bytes());
        response[10..12].copy_from_slice(&self.rejected.to_le_bytes());
        Some(CAN_RESP_HEADER_LEN + n * CAN_FRAME_LEN)
    }

    /// `send_frame_in_order`; None: die Postfaecher sind noch belegt
    fn send_one<B: CanBus + ?Sized>(&mut self, bus: &mut B, now: u32, f: &[u8; CAN_FRAME_LEN]) -> Option<u8> {
        let id = le32(&f[4..8]);
        let dlc = f[8];
        if id > 0x7FF || dlc > 8 { return Some(can_status::INVALID); }
        if self.tokens == 0 { return Some(can_status::RATE_LIMITED); }
        if !bus.tx_mailboxes_empty() {
            // Lag der letzte Versuch laenger zurueck (Kartenzugriff, Messzyklus), hat niemand die Postfaecher beobachtet: neu warten.
            // Das Original prueft jede Millisekunde (CAN_bridge.cpp:81).
            let since = match self.wait_since { Some((since, last)) if now.wrapping_sub(last) <= 2 => since, _ => now };
            if now.wrapping_sub(since) >= TX_IDLE_TIMEOUT_MS { return Some(can_status::BUS_BUSY); }
            self.wait_since = Some((since, now));
            return None;
        }
        self.wait_since = None;
        let mut data = [0u8; 8];
        data.copy_from_slice(&f[12..20]);
        if !(bus.ready() && bus.send(id as u16, dlc, &data)) { return Some(can_status::BUS_BUSY); }
        self.tokens -= 1;
        Some(0)
    }

    /// `can_bridge_check_idle`: nach 2 s ohne Anfrage das Sammeln beenden. true, wenn dieser Aufruf es beendet hat.
    pub fn check_idle(&mut self, now: u32) -> bool {
        if !self.active || now.wrapping_sub(self.last_exchange) < IDLE_TIMEOUT_MS { return false; }
        self.active = false;
        true
    }
}

impl Default for CanBridge {
    fn default() -> Self { Self::new() }
}
