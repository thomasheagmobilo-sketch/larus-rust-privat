use host_tests::*;
use larus_core::nmea::*;
use larus_core::slcan::SendErr;
use std::io::BufRead;

struct Io { hal: *mut Replay }
impl Io {
    fn r(&mut self) -> &mut Replay { unsafe { &mut *self.hal } }
    fn num(l: &str, i: usize) -> i64 { l.split(' ').nth(i).and_then(|x| x.parse().ok()).unwrap_or(-1) }
    fn k(&mut self, p: &str, idx: usize) -> i64 { self.r().pop_k(p).map(|l| Io::num(&l, idx)).unwrap_or(-1) }
}
impl NmeaIo for Io {
    fn uart_available(&mut self, n: usize) -> usize { self.k(&format!("uavail {} ", n), 2).max(0) as usize }
    fn uart_read(&mut self, n: usize) -> u8 { self.k(&format!("uread {} ", n), 2) as u8 }
    fn uart_write(&mut self, n: usize, d: &[u8]) { let p = format!("uwrite {} {} {}", n, d.len(), hex(d)); let _ = self.r().pop_k(&p); }
    fn uart_room(&mut self, n: usize) -> usize { self.k(&format!("uroom {} ", n), 2).max(0) as usize }
    fn server_has_client(&mut self, n: usize) -> bool { self.k(&format!("hasClient {} ", TCP_PORTS[n]), 2) == 1 }
    fn accept(&mut self, n: usize) -> Option<usize> { let id = self.k(&format!("accept {} ", TCP_PORTS[n]), 2); if id >= 0 { Some(id as usize) } else { None } }
    fn connected(&mut self, h: usize) -> bool { self.k(&format!("connected {} ", h), 2) == 1 }
    fn stop(&mut self, h: usize) { let p = format!("stop {}", h); let _ = self.r().pop_k(&p); }
    fn available(&mut self, h: usize) -> usize { self.k(&format!("available {} ", h), 2).max(0) as usize }
    fn read(&mut self, h: usize) -> u8 { self.k(&format!("read {} ", h), 2) as u8 }
    fn send(&mut self, h: usize, data: &[u8]) -> Result<usize, SendErr> {
        let p = format!("send {} {} {} ", h, data.len(), hex(data));
        let l = match self.r().pop_k(&p) { Some(l) => l, None => return Err(SendErr::Other) };
        let r = Io::num(&l, 4);
        let e = l.split(' ').nth(5).unwrap_or("0");
        if r >= 0 { Ok(r as usize) } else { Err(match e { "EAGAIN" => SendErr::Again, "EPIPE" => SendErr::Pipe, "ECONNRESET" => SendErr::Reset, "ENOTCONN" => SendErr::NotConn, _ => SendErr::Other }) }
    }
    fn set_timeout(&mut self, _h: usize, _ms: u32) {}
    fn keep_alive(&mut self, h: usize) { for _ in 0..4 { let _ = self.r().pop_k(&format!("sso {} ", h)); } }
    fn release(&mut self, _h: usize) {}
    fn bt_begin(&mut self, name: &str) -> bool { let p = format!("btbegin {} ", name); self.r().pop_k(&p).map(|l| l.ends_with(" 1")).unwrap_or(false) }
    fn bt_end(&mut self) { let _ = self.r().pop_k("btend"); }
    fn bt_has_client(&mut self) -> bool { self.k("bthas ", 1) == 1 }
    fn bt_available(&mut self) -> usize { self.k("btavail ", 1).max(0) as usize }
    fn bt_read(&mut self) -> u8 { self.k("btread ", 1) as u8 }
    fn bt_write(&mut self, d: &[u8]) { let p = format!("btwrite {} {}", d.len(), hex(d)); let _ = self.r().pop_k(&p); }
}

fn main() {
    let path = std::env::args().nth(1).unwrap();
    let f = std::io::BufReader::new(std::fs::File::open(&path).unwrap());
    let mut rep = Replay::new();
    let mut io = Io { hal: &mut rep as *mut Replay };
    let mut bridge = NmeaBridge::new();
    let (mut calls, mut fails, mut events) = (0u64, 0u64, 0u64);
    let mut cur = String::new();
    let mut evs: Vec<Ev> = vec![];
    let mut in_call = false;
    for line in f.lines() {
        let line = line.unwrap();
        if line.starts_with("SEED") || line == "END" { continue; }
        if line.starts_with("CALL ") { cur = line; evs.clear(); in_call = true; continue; }
        if !in_call { continue; }
        if !line.starts_with("RET") { if let Some(e) = parse_event(&line) { evs.push(e); } continue; }
        in_call = false;
        io.hal = &mut rep as *mut Replay;
        rep.events = evs.drain(..).collect();
        rep.run = None;
        rep.mismatch = None;
        let c: Vec<&str> = cur.split(' ').collect();
        match c[1] {
            "tick" => { let now = (c[2].parse::<u64>().unwrap() / 1000) as u32; bridge.handle(&mut io, now); }
            "btstart" => { let now = (c[2].parse::<u64>().unwrap() / 1000) as u32; bridge.start_bluetooth_bridge(&mut io, now, c[3]); }
            "btstep" => bridge.bt_tx_step(&mut io, c[2].parse().unwrap()),
            x => panic!("{}", x),
        }
        rep.finish_call();
        events += rep.n_events; rep.n_events = 0;
        calls += 1;
        if let Some(m) = rep.mismatch.take() { fails += 1; if fails <= 5 { eprintln!("ABWEICHUNG {} {}: {}", path, cur, m); } }
    }
    println!("{} Aufrufe {} Ereignisse {} Abweichungen", calls, events, fails);
    if calls == 0 || events == 0 { eprintln!("Spur ohne Aufrufe oder Ereignisse: nichts geprueft"); }
    std::process::exit((fails != 0 || calls == 0 || events == 0) as i32);
}
