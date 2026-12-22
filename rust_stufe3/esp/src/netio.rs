//! TCP (std::net, nicht blockierend) und UART-Treiber fuer die Bruecken; Bluetooth: spp.rs.
use std::io::{Read, Write};
use std::net::{TcpListener, TcpStream};
use esp_idf_svc::hal::delay::NON_BLOCK;
use esp_idf_svc::hal::uart::UartDriver;
use esp_idf_svc::nvs::EspDefaultNvsPartition;
use larus_core::nmea::NmeaIo;
use larus_core::slcan::{CanNet, SendErr};
use crate::spp;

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

pub struct NmeaEsp {
    listeners: Vec<TcpListener>,
    slab: Slab,
    uarts: Vec<UartDriver<'static>>,
    bt_on: bool,
    nvs: EspDefaultNvsPartition,
    waiting: Vec<Option<TcpStream>>,
}

impl NmeaEsp {
    pub fn new(uarts: Vec<UartDriver<'static>>, nvs: EspDefaultNvsPartition) -> anyhow::Result<Self> {
        let mut listeners = Vec::new();
        for p in larus_core::nmea::TCP_PORTS {
            let l = TcpListener::bind(("0.0.0.0", p))?; l.set_nonblocking(true)?; listeners.push(l);
        }
        Ok(NmeaEsp { listeners, slab: Slab::default(), uarts, bt_on: false, nvs, waiting: vec![None, None, None] })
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
        if !self.bt_on { self.bt_on = spp::begin(name, self.nvs.clone()); }
        self.bt_on
    }
    fn bt_end(&mut self) { if self.bt_on { spp::end(); self.bt_on = false; } }
    /// wird in jedem Durchlauf der Bruecke gefragt; schickt dabei auch Aufgestautes weiter
    fn bt_has_client(&mut self) -> bool { spp::pump(); spp::has_client() }
    fn bt_available(&mut self) -> usize { spp::available() }
    fn bt_read(&mut self) -> u8 { spp::read() }
    fn bt_write(&mut self, data: &[u8]) { spp::write(data) }
    fn release(&mut self, h: usize) { self.slab.stop(h) }
}
