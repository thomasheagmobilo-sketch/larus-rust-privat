//! NMEA/UART <-> TCP-Bruecke (Ports 8880-8882) und Bluetooth-SPP-Weg, Portierung von `uart_bridge.cpp`.
use crate::slcan::SendErr;

pub const NUM_COM: usize = 3;
pub const MAX_CLIENTS: usize = 4;
pub const BUFFER_SIZE: usize = 1024;
pub const TCP_PORTS: [u16; NUM_COM] = [8882, 8881, 8880];
pub const UART_BAUD: [u32; NUM_COM] = [115200, 38400, 38400];
pub const UART_RX_PINS: [i32; NUM_COM] = [21, 16, 15];
pub const UART_TX_PINS: [i32; NUM_COM] = [1, 17, 4];
pub const UART_RX_BUFFER_SIZE: usize = 4096;
pub const CLIENT_EVICT_MS: u32 = 2000;
pub const CLIENT_STALL_MS: u32 = 5000;
pub const UART_COLLECT_MS: u32 = 40;
pub const UART_NO_LINE_MS: u32 = 200;
pub const BT_START_RETRY_MS: u32 = 30000;
pub const BT_TX_RINGBUF_SIZE: usize = 4096;

pub trait NmeaIo {
    fn uart_available(&mut self, num: usize) -> usize;
    fn uart_read(&mut self, num: usize) -> u8;
    fn uart_write(&mut self, num: usize, data: &[u8]);
    fn uart_room(&mut self, num: usize) -> usize;
    fn server_has_client(&mut self, num: usize) -> bool;
    fn accept(&mut self, num: usize) -> Option<usize>;
    fn connected(&mut self, h: usize) -> bool;
    fn stop(&mut self, h: usize);
    fn available(&mut self, h: usize) -> usize;
    fn read(&mut self, h: usize) -> u8;
    fn send(&mut self, h: usize, data: &[u8]) -> Result<usize, SendErr>;
    fn set_timeout(&mut self, h: usize, ms: u32);
    /// SO_KEEPALIVE, TCP_KEEPIDLE=10, TCP_KEEPINTVL=5, TCP_KEEPCNT=3.
    fn keep_alive(&mut self, h: usize);
    fn bt_begin(&mut self, name: &str) -> bool;
    fn bt_end(&mut self);
    fn bt_has_client(&mut self) -> bool;
    fn bt_available(&mut self) -> usize;
    fn bt_read(&mut self) -> u8;
    /// In den Sende-Ringpuffer (nicht blockierend).
    /// Blockierendes/asynchrones Schreiben an den Bluetooth-Client (macht `bt_tx_step`).
    fn bt_write(&mut self, data: &[u8]);
    /// Socket-Handle freigeben, ohne `stop()` (wie das Ueberschreiben eines `WiFiClient`).
    fn release(&mut self, h: usize);
}

pub struct NmeaBridge {
    client: [[Option<usize>; MAX_CLIENTS]; NUM_COM],
    progress_ms: [[u32; MAX_CLIENTS]; NUM_COM],
    blocked: [[bool; MAX_CLIENTS]; NUM_COM],
    cut: [[bool; MAX_CLIENTS]; NUM_COM],
    mid_line: [[bool; MAX_CLIENTS]; NUM_COM],
    port_mid_line: [bool; NUM_COM],
    uart_first_ms: [u32; NUM_COM],
    /// auf dem Heap: `NmeaBridge` wird beim Start mehrmals verschoben, 4 KB je Verschiebung waeren zu viel Stack
    uart_to_net: Vec<[u8; BUFFER_SIZE]>,
    uart_to_net_len: [usize; NUM_COM],
    net_to_uart: Vec<u8>,
    first_slot: [usize; NUM_COM],
    bt_requested: bool,
    bt_running: bool,
    bt_last_start_ms: u32,
    bt_name: String,
    bt_ring: std::collections::VecDeque<u8>,
}

impl NmeaBridge {
    pub fn new() -> Self {
        NmeaBridge {
            client: [[None; MAX_CLIENTS]; NUM_COM], progress_ms: [[0; MAX_CLIENTS]; NUM_COM], blocked: [[false; MAX_CLIENTS]; NUM_COM],
            cut: [[false; MAX_CLIENTS]; NUM_COM], mid_line: [[false; MAX_CLIENTS]; NUM_COM], port_mid_line: [false; NUM_COM],
            uart_first_ms: [0; NUM_COM], uart_to_net: vec![[0; BUFFER_SIZE]; NUM_COM], uart_to_net_len: [0; NUM_COM],
            net_to_uart: vec![0; BUFFER_SIZE], first_slot: [0; NUM_COM], bt_requested: false, bt_running: false, bt_last_start_ms: 0, bt_name: String::new(), bt_ring: std::collections::VecDeque::new(),
        }
    }

    /// `operator bool` des WiFiClient = `connected()`.
    fn slot_up<I: NmeaIo>(&self, io: &mut I, num: usize, slot: usize) -> bool { match self.client[num][slot] { Some(h) => io.connected(h), None => false } }

    fn stop_slot<I: NmeaIo>(&mut self, io: &mut I, num: usize, slot: usize) { if let Some(h) = self.client[num][slot].take() { io.stop(h); } }

    pub fn bluetooth_active(&self) -> bool { self.bt_requested }

    fn try_start_bluetooth<I: NmeaIo>(&mut self, io: &mut I, now: u32) {
        self.bt_last_start_ms = now;
        self.bt_running = io.bt_begin(&self.bt_name);
        if !self.bt_running { io.bt_end(); }
    }

    pub fn start_bluetooth_bridge<I: NmeaIo>(&mut self, io: &mut I, now: u32, device_name: &str) {
        for num in 0..NUM_COM { for slot in 0..MAX_CLIENTS { if self.slot_up(io, num, slot) { self.stop_slot(io, num, slot); } } }
        self.bt_name = device_name.chars().take(32).collect();
        self.bt_requested = true;
        self.bt_ring.clear();
        self.try_start_bluetooth(io, now);
    }

    /// Der `btTxTask` des Originals: bis zu `budget` Bloecke aus dem Ring zum Bluetooth-Client schreiben.
    /// (Auf dem ESP laeuft das in der Hauptschleife; `esp_spp_write` blockiert nicht.)
    pub fn bt_tx_step<I: NmeaIo>(&mut self, io: &mut I, budget: usize) {
        for _ in 0..budget {
            if self.bt_ring.is_empty() { break; }
            let n = self.bt_ring.len().min(BUFFER_SIZE);
            let data: Vec<u8> = self.bt_ring.drain(..n).collect();
            if self.bt_running && io.bt_has_client() { io.bt_write(&data); }
        }
    }

    fn handle_bluetooth_bridge<I: NmeaIo>(&mut self, io: &mut I, now: u32) {
        if !self.bt_running && now.wrapping_sub(self.bt_last_start_ms) >= BT_START_RETRY_MS { self.try_start_bluetooth(io, now); }
        if self.bt_running && io.bt_has_client() {
            let mut n = 0;
            while io.bt_available() > 0 && n < BUFFER_SIZE - 1 { self.net_to_uart[n] = io.bt_read(); n += 1; }
            io.uart_write(1, &self.net_to_uart[..n]);
            io.uart_write(2, &self.net_to_uart[..n]);
        }
        for num in 0..NUM_COM {
            if io.uart_available(num) == 0 { continue; }
            self.uart_to_net_len[num] = 0;
            while io.uart_available(num) > 0 && self.uart_to_net_len[num] < BUFFER_SIZE - 1 {
                self.uart_to_net[num][self.uart_to_net_len[num]] = io.uart_read(num);
                self.uart_to_net_len[num] += 1;
            }
            let len = self.uart_to_net_len[num];
            let data = self.uart_to_net[num];
            io.uart_write(1, &data[..len]);
            // xRingbufferSend(..., 0): passt der Block nicht mehr hinein, wird er verworfen
            if self.bt_running && io.bt_has_client() && self.bt_ring.len() + len <= BT_TX_RINGBUF_SIZE { self.bt_ring.extend(data[..len].iter().copied()); }
        }
    }

    fn send_to_client<I: NmeaIo>(&mut self, io: &mut I, now: u32, num: usize, slot: usize, data: &[u8]) {
        let h = match self.client[num][slot] { Some(h) => h, None => return };
        let mut data = data;
        let mut sent: i64 = 0;
        let mut err: Option<SendErr> = None;
        if self.cut[num][slot] {
            if self.mid_line[num][slot] {
                match io.send(h, b"\r\n") { Ok(n) => { sent = n as i64; err = None; } Err(e) => { sent = -1; err = Some(e); } }
                if sent == 2 { self.mid_line[num][slot] = false; }
            }
            if !self.mid_line[num][slot] {
                self.cut[num][slot] = false;
                let line_end = data.iter().position(|&c| c == b'\n');
                if self.port_mid_line[num] {
                    if let Some(p) = line_end {
                        data = &data[p + 1..];
                        sent = 2;
                    }
                }
            }
        }
        if !self.cut[num][slot] && !data.is_empty() {
            match io.send(h, data) { Ok(n) => { sent = n as i64; err = None; } Err(e) => { sent = -1; err = Some(e); } }
            if sent > 0 { self.mid_line[num][slot] = data[sent as usize - 1] != b'\n'; }
            if sent < 0 || (sent as usize) < data.len() { self.cut[num][slot] = true; }
        }
        self.blocked[num][slot] = sent <= 0;
        if sent > 0 {
            self.progress_ms[num][slot] = now;
        } else if (sent < 0 && err != Some(SendErr::Again)) || now.wrapping_sub(self.progress_ms[num][slot]) > CLIENT_STALL_MS {
            self.stop_slot(io, num, slot);
        }
    }

    /// `handleUartBridge()`.
    pub fn handle<I: NmeaIo>(&mut self, io: &mut I, now: u32) {
        if self.bt_requested { self.handle_bluetooth_bridge(io, now); return; }
        for num in 0..NUM_COM {
            for slot in 0..MAX_CLIENTS {
                if let Some(h) = self.client[num][slot] { if !io.connected(h) { self.stop_slot(io, num, slot); } }
            }
        }
        for num in 0..NUM_COM {
            if !io.server_has_client(num) { continue; }
            let mut used = 0;
            for slot in 0..MAX_CLIENTS {
                if !self.slot_up(io, num, slot) || !self.slot_up(io, num, slot) { used = slot; break; }
                if (self.blocked[num][slot] && !self.blocked[num][used])
                    || (self.blocked[num][slot] == self.blocked[num][used]
                        && now.wrapping_sub(self.progress_ms[num][slot]) > now.wrapping_sub(self.progress_ms[num][used])) {
                    used = slot;
                }
            }
            let reject = self.slot_up(io, num, used) && self.slot_up(io, num, used)
                && (!self.blocked[num][used] || now.wrapping_sub(self.progress_ms[num][used]) < CLIENT_EVICT_MS);
            if reject {
                if let Some(h) = io.accept(num) { io.stop(h); }
            } else {
                if self.slot_up(io, num, used) { self.stop_slot(io, num, used); } else if let Some(h) = self.client[num][used].take() { io.release(h); }
                self.client[num][used] = io.accept(num);
                if let Some(h) = self.client[num][used] { io.set_timeout(h, 400); }
                self.progress_ms[num][used] = now;
                self.blocked[num][used] = false;
                self.cut[num][used] = false;
                self.mid_line[num][used] = false;
                if let Some(h) = self.client[num][used] { io.keep_alive(h); }
            }
        }
        for num in 0..NUM_COM {
            self.first_slot[num] = (self.first_slot[num] + 1) % MAX_CLIENTS;
            for turn in 0..MAX_CLIENTS {
                let slot = (self.first_slot[num] + turn) % MAX_CLIENTS;
                if self.slot_up(io, num, slot) {
                    let mut n = 0usize;
                    let room = io.uart_room(num);
                    if room < 82 { continue; }
                    let h = self.client[num][slot].unwrap();
                    while io.available(h) > 0 && n < BUFFER_SIZE - 1 && n < room { self.net_to_uart[n] = io.read(h); n += 1; }
                    io.uart_write(num, &self.net_to_uart[..n]);
                }
            }
            let had = self.uart_to_net_len[num];
            while io.uart_available(num) > 0 && self.uart_to_net_len[num] < BUFFER_SIZE - 1 {
                let b = io.uart_read(num);
                self.uart_to_net[num][self.uart_to_net_len[num]] = b;
                self.uart_to_net_len[num] += 1;
            }
            if self.uart_to_net_len[num] > had {
                if had == 0 { self.uart_first_ms[num] = now; }
                let d = self.uart_to_net[num];
                io.uart_write(1, &d[had..self.uart_to_net_len[num]]);
            }
            let mut length = self.uart_to_net_len[num];
            let full = length >= BUFFER_SIZE - 1;
            if length == 0 || (!full && now.wrapping_sub(self.uart_first_ms[num]) < UART_COLLECT_MS) { continue; }
            while length > 0 && self.uart_to_net[num][length - 1] != b'\n' { length -= 1; }
            if length == 0 {
                if !full && now.wrapping_sub(self.uart_first_ms[num]) < UART_NO_LINE_MS { continue; }
                length = self.uart_to_net_len[num];
            }
            let data = self.uart_to_net[num];
            for slot in 0..MAX_CLIENTS {
                if self.slot_up(io, num, slot) { self.send_to_client(io, now, num, slot, &data[..length]); }
            }
            self.port_mid_line[num] = self.uart_to_net[num][length - 1] != b'\n';
            let total = self.uart_to_net_len[num];
            self.uart_to_net[num].copy_within(length..total, 0);
            self.uart_to_net_len[num] -= length;
            self.uart_first_ms[num] = now;
        }
    }
}
