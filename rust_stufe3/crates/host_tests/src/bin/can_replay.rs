use host_tests::*;
use larus_core::slcan::*;
use std::io::BufRead;
use wlan_proto::*;

struct Net { hal: *mut Replay }
impl Net {
    fn r(&mut self) -> &mut Replay { unsafe { &mut *self.hal } }
    fn num(l: &str, i: usize) -> i64 { l.split(' ').nth(i).and_then(|x| x.parse().ok()).unwrap_or(-1) }
}
impl CanNet for Net {
    fn server_has_client(&mut self) -> bool { self.r().pop_k("hasClient").map(|l| Net::num(&l, 1) == 1).unwrap_or(false) }
    fn accept(&mut self) -> Option<usize> { let id = self.r().pop_k("accept").map(|l| Net::num(&l, 1)).unwrap_or(-1); if id >= 0 { Some(id as usize) } else { None } }
    fn connected(&mut self, h: usize) -> bool { let p = format!("connected {} ", h); self.r().pop_k(&p).map(|l| Net::num(&l, 2) == 1).unwrap_or(false) }
    fn stop(&mut self, h: usize) { let p = format!("stop {}", h); let _ = self.r().pop_k(&p); }
    fn available(&mut self, h: usize) -> usize { let p = format!("available {} ", h); self.r().pop_k(&p).map(|l| Net::num(&l, 2).max(0) as usize).unwrap_or(0) }
    fn read(&mut self, h: usize) -> u8 { let p = format!("read {} ", h); self.r().pop_k(&p).map(|l| Net::num(&l, 2) as u8).unwrap_or(0) }
    fn send(&mut self, h: usize, data: &[u8]) -> Result<usize, SendErr> {
        let p = format!("send {} {} {} ", h, data.len(), hex(data));
        let l = match self.r().pop_k(&p) { Some(l) => l, None => return Err(SendErr::Other) };
        let r = Net::num(&l, 4);
        let e = l.split(' ').nth(5).unwrap_or("0");
        if r >= 0 { Ok(r as usize) } else { Err(match e { "EAGAIN" => SendErr::Again, "EPIPE" => SendErr::Pipe, "ECONNRESET" => SendErr::Reset, "ENOTCONN" => SendErr::NotConn, _ => SendErr::Other }) }
    }
    fn peer_closed(&mut self, h: usize) -> bool { let p = format!("peek {} ", h); self.r().pop_k(&p).map(|l| Net::num(&l, 2) == 0).unwrap_or(false) }
}

fn main() {
    let path = std::env::args().nth(1).unwrap();
    let f = std::io::BufReader::new(std::fs::File::open(&path).unwrap());
    let mut link = Link::new(Replay::new());
    let mut net = Net { hal: &mut link.hal as *mut Replay };
    let mut bridge = CanBridge::new();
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
        net.hal = &mut link.hal as *mut Replay;
        link.hal.events = evs.drain(..).collect();
        link.hal.run = None;
        link.hal.mismatch = None;
        let c: Vec<&str> = cur.split(' ').collect();
        match c[1] {
            "begin" => link.begin(),
            "setup" => bridge.setup(),
            "tick" => { link.hal.clock_us = c[2].parse().unwrap(); bridge.handle(&mut link, &mut net); }
            x => panic!("{}", x),
        }
        link.hal.finish_call();
        events += link.hal.n_events; link.hal.n_events = 0;
        calls += 1;
        if let Some(m) = link.hal.mismatch.take() { fails += 1; if fails <= 5 { eprintln!("ABWEICHUNG {} {}: {}", path, cur, m); } }
    }
    println!("{} Aufrufe {} Ereignisse {} Abweichungen", calls, events, fails);
    if calls == 0 || events == 0 { eprintln!("Spur ohne Aufrufe oder Ereignisse: nichts geprueft"); }
    std::process::exit((fails != 0 || calls == 0 || events == 0) as i32);
}
