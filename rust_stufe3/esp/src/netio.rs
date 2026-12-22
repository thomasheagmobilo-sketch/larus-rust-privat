//! TCP (std::net, nicht blockierend), UART-Treiber, Bluetooth-SPP und OTA fuer die Bruecken.
use std::collections::VecDeque;
use std::io::{Read, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::{Arc, Mutex};
use esp_idf_svc::bt::spp::{EspSpp, Mode, Role, Security, SppConfig, SppEvent};
use esp_idf_svc::bt::{BtClassic, BtDriver};
use esp_idf_svc::hal::delay::NON_BLOCK;
use esp_idf_svc::hal::uart::UartDriver;
use esp_idf_svc::nvs::EspDefaultNvsPartition;
use larus_core::nmea::NmeaIo;
use larus_core::slcan::{CanNet, SendErr};

/// Gemeinsame Socket-Ablage; Handle = Index.
#[derive(Default)]
pub struct Slab { items: Vec<Option<TcpStream>> }
impl Slab {
    pub fn add(&mut self, s: TcpStream) -> usize {
        let _ = s.set_nonblocking(true);
        let _ = s.set_nodelay(true);
        if let Some(i) = self.items.iter().position(|x| x.is_none()) { self.items[i] = Some(s); i } else { self.items.push(Some(s)); self.items.len() - 1 }
    }
    pub fn get(&mut self, h: usize) -> Option<&mut TcpStream> { self.items.get_mut(h).and_then(|x| x.as_mut()) }
    pub fn stop(&mut self, h: usize) { if let Some(s) = self.items.get_mut(h).and_then(|x| x.take()) { let _ = s.shutdown(std::net::Shutdown::Both); } }
}

fn peek_closed(s: &TcpStream) -> bool {
    let mut b = [0u8; 1];
    match s.peek(&mut b) { Ok(0) => true, Ok(_) => false, Err(e) => e.kind() != std::io::ErrorKind::WouldBlock }
}
fn do_send(s: &mut TcpStream, data: &[u8]) -> Result<usize, SendErr> {
    match s.write(data) { Ok(n) => Ok(n), Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => Err(SendErr::Again), Err(_) => Err(SendErr::Other) }
}
fn pending(s: &TcpStream) -> usize { let mut b = [0u8; 1024]; match s.peek(&mut b) { Ok(n) => n, Err(_) => 0 } }
fn read1(s: &mut TcpStream) -> u8 { let mut b = [0u8; 1]; let _ = s.read(&mut b); b[0] }

pub struct CanSock { listener: TcpListener, slab: Slab }
impl CanSock {
    pub fn new() -> anyhow::Result<Self> {
        let l = TcpListener::bind(("0.0.0.0", 3333))?; l.set_nonblocking(true)?;
        Ok(CanSock { listener: l, slab: Slab::default() })
    }
}
impl CanNet for CanSock {
    fn server_has_client(&mut self) -> bool { true } // accept() liefert None, wenn keiner wartet
    fn accept(&mut self) -> Option<usize> { match self.listener.accept() { Ok((s, _)) => Some(self.slab.add(s)), Err(_) => None } }
    fn connected(&mut self, h: usize) -> bool { self.slab.get(h).map(|s| !peek_closed(s)).unwrap_or(false) }
    fn stop(&mut self, h: usize) { self.slab.stop(h) }
    fn available(&mut self, h: usize) -> usize { self.slab.get(h).map(|s| pending(s)).unwrap_or(0) }
    fn read(&mut self, h: usize) -> u8 { self.slab.get(h).map(read1).unwrap_or(0) }
    fn send(&mut self, h: usize, data: &[u8]) -> Result<usize, SendErr> { match self.slab.get(h) { Some(s) => do_send(s, data), None => Err(SendErr::Other) } }
    fn peer_closed(&mut self, h: usize) -> bool { self.slab.get(h).map(|s| peek_closed(s)).unwrap_or(true) }
}

type BtRx = Arc<Mutex<(VecDeque<u8>, bool)>>;

struct BtState { rx: VecDeque<u8>, handle: Option<u32>, cong: bool }

pub struct NmeaEsp {
    listeners: Vec<TcpListener>,
    slab: Slab,
    uarts: Vec<UartDriver<'static>>,
    bt_state: Arc<Mutex<BtState>>,
    bt: Option<EspSpp<'static, BtClassic, Box<BtDriver<'static, BtClassic>>>>,
    nvs: EspDefaultNvsPartition,
    waiting: Vec<Option<TcpStream>>,
}

impl NmeaEsp {
    pub fn new(uarts: Vec<UartDriver<'static>>, nvs: EspDefaultNvsPartition) -> anyhow::Result<Self> {
        let mut listeners = Vec::new();
        for p in larus_core::nmea::TCP_PORTS {
            let l = TcpListener::bind(("0.0.0.0", p))?; l.set_nonblocking(true)?; listeners.push(l);
        }
        Ok(NmeaEsp { listeners, slab: Slab::default(), uarts, bt_state: Arc::new(Mutex::new(BtState { rx: VecDeque::new(), handle: None, cong: false })), bt: None, nvs, waiting: vec![None, None, None] })
    }
}

/// GAP-Rueckmeldungen wie BluetoothSerial ohne eigene Handler: Zahlenvergleich annehmen, alte PIN-Anfragen sofort ablehnen
unsafe extern "C" fn gap_cb(event: esp_idf_svc::sys::esp_bt_gap_cb_event_t, param: *mut esp_idf_svc::sys::esp_bt_gap_cb_param_t) {
    use esp_idf_svc::sys::*;
    #[allow(non_upper_case_globals)]
    match event {
        esp_bt_gap_cb_event_t_ESP_BT_GAP_CFM_REQ_EVT => { esp_bt_gap_ssp_confirm_reply((*param).cfm_req.bda.as_mut_ptr(), true); }
        esp_bt_gap_cb_event_t_ESP_BT_GAP_PIN_REQ_EVT => { let mut pin = [0u8; 16]; esp_bt_gap_pin_reply((*param).pin_req.bda.as_mut_ptr(), false, 0, pin.as_mut_ptr()); }
        _ => {}
    }
}
/// Name setzen, sichtbar und verbindbar schalten: ohne das findet kein Telefon das Geraet
fn bt_visible(name: &str) -> bool {
    use esp_idf_svc::sys::*;
    let Ok(name) = std::ffi::CString::new(name) else { return false };
    unsafe {
        esp_bt_gap_register_callback(Some(gap_cb)) == ESP_OK as esp_err_t
            && esp_bt_dev_set_device_name(name.as_ptr()) == ESP_OK as esp_err_t
            && esp_bt_gap_set_scan_mode(esp_bt_connection_mode_t_ESP_BT_CONNECTABLE, esp_bt_discovery_mode_t_ESP_BT_GENERAL_DISCOVERABLE) == ESP_OK as esp_err_t
    }
}

impl NmeaIo for NmeaEsp {
    fn uart_available(&mut self, num: usize) -> usize { self.uarts[num].remaining_read().unwrap_or(0) }
    fn uart_read(&mut self, num: usize) -> u8 { let mut b = [0u8; 1]; let _ = self.uarts[num].read(&mut b, NON_BLOCK); b[0] }
    fn uart_write(&mut self, num: usize, data: &[u8]) { if !data.is_empty() { let _ = self.uarts[num].write(data); } }
    fn uart_room(&mut self, num: usize) -> usize {
        // `availableForWrite()` = freier Platz im TX-Ringpuffer des UART-Treibers
        let mut sz: usize = 0;
        unsafe { esp_idf_svc::sys::uart_get_tx_buffer_free_size(num as u32, &mut sz); }
        sz
    }
    fn server_has_client(&mut self, num: usize) -> bool {
        if self.waiting[num].is_some() { return true; }
        match self.listeners[num].accept() { Ok((s, _)) => { self.waiting[num] = Some(s); true } Err(_) => false }
    }
    fn accept(&mut self, num: usize) -> Option<usize> { self.waiting[num].take().map(|s| self.slab.add(s)) }
    fn connected(&mut self, h: usize) -> bool { self.slab.get(h).map(|s| !peek_closed(s)).unwrap_or(false) }
    fn stop(&mut self, h: usize) { self.slab.stop(h) }
    fn available(&mut self, h: usize) -> usize { self.slab.get(h).map(|s| pending(s)).unwrap_or(0) }
    fn read(&mut self, h: usize) -> u8 { self.slab.get(h).map(read1).unwrap_or(0) }
    fn send(&mut self, h: usize, data: &[u8]) -> Result<usize, SendErr> { match self.slab.get(h) { Some(s) => do_send(s, data), None => Err(SendErr::Other) } }
    fn set_timeout(&mut self, _h: usize, _ms: u32) {}
    fn keep_alive(&mut self, h: usize) {
        use std::os::fd::AsRawFd;
        use esp_idf_svc::sys::*;
        if let Some(s) = self.slab.get(h) {
            let fd = s.as_raw_fd();
            let opt = |lvl: u32, name: u32, v: i32| unsafe { lwip_setsockopt(fd, lvl as i32, name as i32, &v as *const _ as *const _, 4); };
            opt(SOL_SOCKET, SO_KEEPALIVE, 1);
            opt(IPPROTO_TCP, TCP_KEEPIDLE, 10);
            opt(IPPROTO_TCP, TCP_KEEPINTVL, 5);
            opt(IPPROTO_TCP, TCP_KEEPCNT, 3);
        }
    }
    fn bt_begin(&mut self, name: &str) -> bool {
        if self.bt.is_some() { return true; }
        // Das Modem wird je Versuch neu entliehen (wie SerialBT.begin() nach end()); es laeuft nur ein Stack zugleich.
        let modem = unsafe { esp_idf_svc::hal::modem::BluetoothModem::steal() };
        let drv = match BtDriver::<BtClassic>::new(modem, Some(self.nvs.clone())) { Ok(d) => Box::new(d), Err(_) => return false };
        let spp = match EspSpp::new(drv, &SppConfig { mode: Mode::Cb, ..Default::default() }) { Ok(s) => s, Err(_) => return false };
        let st = self.bt_state.clone();
        let ok = spp.subscribe(move |ev| {
            let mut g = st.lock().unwrap();
            match ev {
                SppEvent::ServerOpen { handle, .. } => { g.handle = Some(handle); g.cong = false; }
                SppEvent::Close { .. } => { g.handle = None; }
                SppEvent::DataInd { length, data, .. } => { let s = unsafe { std::slice::from_raw_parts(data, length as usize) }; g.rx.extend(s.iter().copied()); }
                SppEvent::Cong { cong, .. } => g.cong = cong,
                _ => {}
            }
        }).is_ok() && bt_visible(name) && spp.start_server(Security::Authenticate, Role::Slave, 0, "ESP32SPP").is_ok();
        // Fehlschlag: Stack sofort freigeben, sonst meldet der naechste Versuch faelschlich Erfolg (C++: SerialBT.end())
        if ok { self.bt = Some(spp); }
        ok
    }
    fn bt_end(&mut self) { self.bt = None; self.bt_state.lock().unwrap().handle = None; }
    fn bt_has_client(&mut self) -> bool { self.bt_state.lock().unwrap().handle.is_some() }
    fn bt_available(&mut self) -> usize { self.bt_state.lock().unwrap().rx.len() }
    fn bt_read(&mut self) -> u8 { self.bt_state.lock().unwrap().rx.pop_front().unwrap_or(0) }
    fn bt_write(&mut self, data: &[u8]) {
        let (h, cong) = { let g = self.bt_state.lock().unwrap(); (g.handle, g.cong) };
        if let (Some(h), Some(spp), false) = (h, self.bt.as_ref(), cong) {
            for c in data.chunks(512) { let mut v = c.to_vec(); let _ = spp.write(h, &mut v); }
        }
    }
    fn release(&mut self, h: usize) { self.slab.stop(h) }
}
