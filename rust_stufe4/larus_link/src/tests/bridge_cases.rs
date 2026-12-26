//! `tests/can_bridge`. Zeit in Mikrosekunden wie im C++-Test; jede "belegt"-Abfrage kostet 50 us.

use super::FakeCan;
use crate::protocol::*;
use crate::CanBridge;

struct B {
    b: CanBridge,
    bus: FakeCan,
    us: u64,
}
struct R {
    len: usize,
    count: u16,
    status: u8,
    dropped: u32,
    sent: u16,
    rejected: u16,
    frames: Vec<[u8; 20]>,
}
impl B {
    fn new() -> Self { B { b: CanBridge::new(), bus: FakeCan::default(), us: 0 } }
    fn ms(&self) -> u32 { (self.us / 1000) as u32 }
    fn tap(&mut self, id: u16, first: u8, flags: u8) {
        let data = core::array::from_fn(|i| first.wrapping_add(i as u8));
        let now = self.ms();
        self.b.capture(now, id, 8, &data, flags);
    }
    fn raw(&mut self, request: &[u8], capacity: usize) -> Option<(usize, Vec<u8>)> {
        let now = self.ms();
        if !self.b.start(request, now) { return None; }
        let mut resp = vec![0u8; capacity];
        loop {
            let now = self.ms();
            let busy = self.bus.busy_polls != 0;
            match self.b.step(&mut self.bus, now, &mut resp) {
                Some(n) => return Some((n, resp)),
                None => if busy { self.us += 50 },
            }
        }
    }
    fn exchange_cap(&mut self, frames: &[[u8; 20]], capacity: usize) -> R {
        let mut request = vec![frames.len() as u8, 0, 0, 0];
        for f in frames { request.extend_from_slice(f); }
        let (len, r) = self.raw(&request, capacity).unwrap();
        let u16_at = |o: usize| u16::from_le_bytes([r[o], r[o + 1]]);
        let count = u16_at(0);
        assert_eq!(len, 12 + count as usize * 20);
        R { len, count, status: r[2], dropped: le32(&r[4..8]), sent: u16_at(8), rejected: u16_at(10),
            frames: r[12..len].chunks(20).map(|c| c.try_into().unwrap()).collect() }
    }
    fn exchange(&mut self, frames: &[[u8; 20]]) -> R { self.exchange_cap(frames, 12 + 128 * 20) }
}
fn frame(id: u32, dlc: u8, first: u8) -> [u8; 20] {
    let mut f = [0u8; 20];
    f[4..8].copy_from_slice(&id.to_le_bytes());
    f[8] = dlc;
    for i in 0..8 { f[12 + i] = first.wrapping_add(i as u8); }
    f
}
fn block(n: usize, id: u32) -> Vec<[u8; 20]> { (0..n).map(|i| frame(id, 8, i as u8)).collect() }

#[test]
fn capture() {
    let mut b = B::new();
    b.tap(0x100, 0, 0);
    let first = b.exchange(&[]);
    assert_eq!((first.len, first.count, b.b.active()), (12, 0, true));
    b.us += 3000;
    b.tap(0x120, 0x10, 0);
    b.us += 5000;
    b.tap(0x282, 0x20, CAN_FLAG_TX);
    let r = b.exchange(&[]);
    assert_eq!((r.count, r.status, r.dropped), (2, 0, 0));
    assert_eq!((le32(&r.frames[0][4..8]), r.frames[0][8], r.frames[0][9]), (0x120, 8, 0));
    assert_eq!((r.frames[0][12], r.frames[0][19]), (0x10, 0x17));
    assert_eq!((le32(&r.frames[1][4..8]), r.frames[1][9]), (0x282, CAN_FLAG_TX));
    assert_eq!(le32(&r.frames[1][..4]) - le32(&r.frames[0][..4]), 5);
}

#[test]
fn send_in_order() {
    let mut b = B::new();
    b.exchange(&[]);
    let mut frames = block(75, 0x7F3);
    frames[74][8] = 3;
    b.bus.busy_after_send = 3;
    let r = b.exchange(&frames);
    assert_eq!((r.sent, r.rejected, r.status, r.count), (75, 0, 0, 0));
    assert_eq!(b.bus.sent.len(), 75);
    assert_eq!(b.bus.pending_violations, 0);
    for (i, s) in b.bus.sent.iter().enumerate() { assert_eq!((s.0, s.2[0]), (0x7F3, i as u8)); }
    assert_eq!(b.bus.sent[74].1, 3);
}

/// statt "gibt spaetestens alle 2 ms ab": ein Schritt sendet hoechstens einen Frame
#[test]
fn one_frame_per_step() {
    let mut b = B::new();
    let mut request = vec![3u8, 0, 0, 0];
    for f in block(3, 1) { request.extend_from_slice(&f); }
    assert!(b.b.start(&request, 0));
    let mut resp = [0u8; 12];
    assert!(b.b.step(&mut b.bus, 0, &mut resp).is_none());
    assert_eq!(b.bus.sent.len(), 1);
}

#[test]
fn rate_limit() {
    let mut b = B::new();
    b.exchange(&[]);
    assert_eq!(b.exchange(&block(80, 0x7F3)).sent, 80);
    let r = b.exchange(&block(80, 0x7F3));
    assert_eq!((r.sent, r.rejected, r.status), (48, 32, can_status::RATE_LIMITED));
    b.us += 16_000;
    let r = b.exchange(&block(40, 0x7F3));
    assert_eq!((r.sent, r.rejected), (32, 8));
    assert_eq!(b.bus.sent.len(), 160);
}

#[test]
fn locked() {
    let mut b = B::new();
    b.exchange(&[]);
    b.bus.locked = true;
    let r = b.exchange(&block(3, 0x7F3));
    assert_eq!((r.sent, r.rejected, r.status), (0, 3, can_status::BUS_BUSY));
    assert!(b.bus.sent.is_empty());
}

#[test]
fn bus_busy() {
    let mut b = B::new();
    b.exchange(&[]);
    b.bus.busy_polls = -1;
    let start = b.us;
    let r = b.exchange(&block(10, 0x7F3));
    assert_eq!((r.sent, r.rejected, r.status), (0, 10, can_status::BUS_BUSY));
    assert!(b.bus.sent.is_empty());
    assert!((10_000..20_000).contains(&(b.us - start)));
}

#[test]
fn malformed() {
    let mut b = B::new();
    let mut request = [0u8; 44];
    request[0] = 3;
    assert!(b.raw(&request, 64).is_none());
    assert!(b.raw(&request[..2], 64).is_none());
    let mut many = vec![0u8; 4 + 81 * 20];
    many[0] = 81;
    assert!(b.raw(&many, 64).is_none());
    assert!(!b.b.active());
    let r = b.exchange(&[frame(0x800, 8, 0)]);
    assert_eq!((r.status, r.rejected), (can_status::INVALID, 1));
    assert!(b.bus.sent.is_empty());
}

#[test]
fn overflow() {
    let mut b = B::new();
    b.exchange(&[]);
    for i in 0..130 { b.tap(i, 0, 0); }
    let r = b.exchange_cap(&[], 12 + 10 * 20);
    assert_eq!((r.count, r.status, r.dropped), (10, can_status::MORE_PENDING, 2));
    let r = b.exchange(&[]);
    assert_eq!((r.count, r.status), (118, 0));
    assert_eq!(le32(&r.frames[117][4..8]), 127);
}

#[test]
fn idle_timeout() {
    let mut b = B::new();
    b.exchange(&[]);
    b.tap(0x120, 0, 0);
    b.us += 1_999_000;
    assert!(!b.b.check_idle(b.ms()));
    b.us += 1000;
    assert!(b.b.check_idle(b.ms()));
    assert!(!b.b.active());
    assert!(!b.b.check_idle(b.ms()));
    b.tap(0x121, 0, 0);
    let r = b.exchange(&[]);
    assert!(b.b.active());
    assert_eq!((r.count, r.dropped), (0, 0));
}

/// Eine lange Pause der Hauptschleife (Kartenzugriff) zaehlt nicht als belegter Bus: gewartet wird nur, solange auch geprueft wird
#[test]
fn gap_in_polling_is_not_bus_busy() {
    let mut b = B::new();
    let mut request = vec![1u8, 0, 0, 0];
    request.extend_from_slice(&block(1, 0x7F3)[0]);
    assert!(b.b.start(&request, 0));
    let mut resp = [0u8; 12];
    b.bus.busy_polls = -1;
    assert!(b.b.step(&mut b.bus, 0, &mut resp).is_none());
    assert!(b.b.step(&mut b.bus, 500, &mut resp).is_none(), "nach der Pause neu warten");
    b.bus.busy_polls = 0;
    assert!(b.b.step(&mut b.bus, 501, &mut resp).is_some(), "letzter Rahmen: Antwort im selben Schritt");
    assert_eq!((b.bus.sent.len(), resp[2], resp[8]), (1, 0, 1));
}

#[test]
fn frames_lost_before_capture_are_reported() {
    let mut b = B::new();
    b.b.lost(5);                       // ohne WLAN-Client zaehlt nichts
    b.exchange(&[]);
    b.b.lost(3);
    assert_eq!(b.exchange(&[]).dropped, 3);
}
