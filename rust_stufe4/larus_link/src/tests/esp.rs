//! Gegenprobe mit dem ESP32-Client in Rust (`rust_stufe3/crates/wlan_proto`), Quelltext direkt eingebunden.

#[allow(dead_code, unused_attributes, clippy::all)]
#[path = "../../../../rust_stufe3/crates/wlan_proto/src/lib.rs"]
mod wlan_proto;

use super::*;
use wlan_proto::{CanFrame, Hal, Link};

/// SPI: Kopf und Nutzlast an den Handler, danach wird dessen Antwort ausgelesen
struct Spi {
    rig: Rig,
    want: Option<(usize, [u8; 16])>,
    buf: Vec<u8>,
    out: Vec<u8>,
    pos: usize,
    ms: u32,
}
impl Hal for Spi {
    fn ready(&mut self) -> bool { true }
    fn cs(&mut self, _: bool) {}
    fn spi(&mut self, tx: Option<&[u8]>, rx: Option<&mut [u8]>, len: usize) -> bool {
        if let Some(rx) = rx {
            for b in rx[..len].iter_mut() {
                *b = self.out.get(self.pos).copied().unwrap_or(0);
                self.pos += 1;
            }
        } else if let Some(tx) = tx {
            self.buf.extend_from_slice(&tx[..len]);
            if self.want.is_none() && self.buf.len() == 16 {
                let h: [u8; 16] = self.buf[..].try_into().unwrap();
                self.buf.clear();
                self.want = self.rig.h.on_header(&h).map(|n| (n, h));
            }
            if let Some((n, h)) = self.want {
                if self.buf.len() == n {
                    self.rig.now += 10;
                    let r = self.rig.raw(&h, &std::mem::take(&mut self.buf));
                    self.out = r.map_or(Vec::new(), |r| r.bytes);
                    self.pos = 0;
                    self.want = None;
                }
            }
        }
        true
    }
    fn delay_us(&mut self, _: u32) {}
    fn delay_ms(&mut self, ms: u32) { self.ms += ms; }
    fn yield_now(&mut self) {}
    fn millis(&mut self) -> u32 { self.ms }
    fn reset_spi_bus(&mut self) {}
    fn random(&mut self) -> u32 { 0xFFFF_FFFE }
}

#[test]
fn esp32_client_against_handler() {
    let mut rig = Rig::new();
    let data = pattern(2 * CHUNK_SIZE + 77, 5);
    rig.card.files.insert(b"logger/a.lrsx".to_vec(), data.clone());
    let mut l = Link::new(Spi { rig, want: None, buf: Vec::new(), out: Vec::new(), pos: 0, ms: 0 });
    l.begin();
    let mut reason = 0;

    let s = l.status_request(false).unwrap();
    assert_eq!((s.sd_card_present(), s.sd_total_bytes(), s.current_sw_version()), (true, 5000 * 32768, 1));
    let e = l.list_request(0, false).unwrap();
    assert_eq!((e.has_entry(), e.file_size(), &e.filename()[..6]), (true, data.len() as u32, &b"a.lrsx"[..]));

    assert_eq!(l.download_begin(b"a.lrsx", &mut reason, false), Some(data.len() as u32));
    let mut got = Vec::new();
    let mut chunk = vec![0u8; CHUNK_SIZE];
    for i in 0..3 {
        let n = l.download_chunk(i, &mut chunk, &mut reason).unwrap();
        got.extend_from_slice(&chunk[..n as usize]);
    }
    l.download_end();
    assert_eq!(got, data);

    assert!(l.upload_begin(b"larus_new.bin", data.len() as u32, &mut reason));
    for (i, c) in data.chunks(CHUNK_SIZE).enumerate() {
        assert!(l.upload_chunk(i as u32, c, &mut reason));
    }
    l.upload_abort();
    assert!(l.delete_file(b"a.lrsx", &mut reason, false));
    assert!(!l.delete_file(b"a.lrsx", &mut reason, false));
    assert_eq!(reason, nack::FILE_NOT_FOUND);
    assert!(l.stop_logging() && l.start_logging());
    assert_eq!(l.microphone_request().unwrap().0.state(), 0);

    let mut captured = vec![CanFrame::default(); 128];
    let f = CanFrame { timestamp_ms: 0, id: 0x123, dlc: 4, flags: 0, data: [1, 2, 3, 4, 0, 0, 0, 0] };
    let (resp, supported) = l.can_exchange(&[f], &mut captured).unwrap();
    assert!(supported && resp.sent == 1 && resp.rejected == 0);
    assert_eq!(l.hal.rig.bus.sent, vec![(0x123, 4, f.data)]);

    assert!(l.format_sd_card(&mut reason));
    assert!(l.upload_begin(b"larus_new.bin", 8, &mut reason));
    assert!(l.upload_chunk(0, &data[..8], &mut reason));
    assert!(l.upload_end(wlan_proto::crc32_padded(&data[..8]), &mut reason));
    assert_eq!(l.hal.rig.reboots, 1);
}
