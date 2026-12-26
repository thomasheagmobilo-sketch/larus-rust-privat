//! Die sechs Szenarien aus tests/firmware_update/firmware_update_test.cpp des Originals, dazu Karten- und Lesefehler.
use crate::install::*;
use crate::*;
use std::collections::BTreeMap;

struct Box1 {
    card: BTreeMap<String, Vec<u8>>,
    staging: Vec<u8>,
    behind: Vec<u8>,
    marker: u32,
    running: u32,
    copy_works: bool,
    copies: u32,
    words_until_error: i64,
    find_error_after: Option<usize>,
    read_error_at: Option<usize>,
    listed: usize,
    file: Option<(Vec<u8>, usize)>,
}
fn text(n: &Name) -> String { String::from_utf8(n[..n.iter().position(|&b| b == 0).unwrap()].to_vec()).unwrap() }

impl Medium for Box1 {
    fn find(&mut self, first: bool, name: &mut Name) -> Result<bool, ()> {
        if first { self.listed = 0; }
        if self.find_error_after == Some(self.listed) { return Err(()); }
        let k: Vec<_> = self.card.keys().filter(|k| k.ends_with(".bin") && k.len() >= 8).cloned().collect();
        let Some(k) = k.get(self.listed) else { return Ok(false) };
        self.listed += 1;
        name.fill(0);
        name[..k.len()].copy_from_slice(k.as_bytes());
        Ok(true)
    }
    fn end_find(&mut self) {}
    fn open(&mut self, name: &Name) -> bool {
        assert!(self.file.is_none(), "Datei noch offen");
        self.file = self.card.get(&text(name)).map(|d| (d.clone(), 0));
        self.file.is_some()
    }
    fn size(&mut self) -> u32 { self.file.as_ref().unwrap().0.len() as u32 }
    fn read(&mut self, out: &mut [u8]) -> Option<usize> {
        let (d, p) = self.file.as_mut().unwrap();
        if self.read_error_at.is_some_and(|e| *p >= e) { return None; }
        let n = out.len().min(d.len() - *p);
        out[..n].copy_from_slice(&d[*p..*p + n]);
        *p += n;
        Some(n)
    }
    fn rewind(&mut self) -> bool { self.file.as_mut().unwrap().1 = 0; true }
    fn close(&mut self) { assert!(self.file.take().is_some(), "doppelt geschlossen"); }
    fn unlink(&mut self, name: &Name) -> bool { self.card.remove(&text(name)).is_some() }
    fn set_aside(&mut self, name: &Name) { let d = self.card.remove(&text(name)).unwrap(); self.card.insert(text(name) + ".bad", d); }
    fn program(&mut self, offset: u32, word: u32) -> bool {
        if self.words_until_error == 0 { return false; }
        self.words_until_error -= 1;
        let o = offset as usize;
        let cell = if o < STAGING_SIZE { &mut self.staging[o..o + 4] } else { &mut self.behind[o - STAGING_SIZE..][..4] };
        assert!(cell.iter().all(|&b| b == 0xff), "Wort nicht geloescht");
        cell.copy_from_slice(&word.to_le_bytes());
        true
    }
    fn staged(&mut self) -> &[u8] { &self.staging }
}

impl Box1 {
    fn new(running: u32) -> Self {
        Box1 { card: BTreeMap::new(), staging: vec![0xff; STAGING_SIZE], behind: vec![0x5a; 0x4_0000], marker: 0x55aa_55aa, running,
            copy_works: true, copies: 0, words_until_error: -1, find_error_after: None, read_error_at: None, listed: 0, file: None }
    }
    /// startet, bis die Firmware weiterlaeuft; Rueckgabe: Neustarts
    fn boot(&mut self) -> u32 {
        for resets in 0..20 {
            if pending_jump(&self.staging, &mut self.marker, self.running).is_some() {
                self.copies += 1;
                if self.copy_works { self.running = firmware_image_sw_version(&self.staging); }
                continue;
            }
            self.staging.fill(0xff);
            let (marker, running) = (self.marker, self.running);
            if !stage_update(self, &mut [0u8; 4096], marker, running) {
                assert!(self.file.is_none(), "Datei offen gelassen");
                return resets;
            }
            self.marker = 0x1234_4321;
        }
        panic!("Neustart-Schleife");
    }
    fn put(&mut self, name: &str, data: Vec<u8>) { self.card.insert(name.into(), data); }
}

fn image(patch: u8, app_len: usize) -> Vec<u8> {
    let p = PackParams { addr_storage: STAGING_ADDR, app_addr_start: 0x0800_0000, copy_addr_start: STAGING_ADDR + 0x1000,
        hw_version: parse_version("1.1.1.0").unwrap(), sw_version: u32::from_le_bytes([0, 0, 0, patch]), copy_func: STAGING_ADDR + 0x1001 };
    let app: Vec<u8> = (0..app_len).map(|i| (i * 7 + patch as usize) as u8).collect();
    let mut out = vec![0u8; STAGING_SIZE];
    let n = build_image(&p, &[0x5a; 0x400], &app, &mut out).unwrap();
    out.truncate(n);
    out
}

#[test]
fn normal() {
    let mut b = Box1::new(1);
    b.put("upd2.bin", image(2, 200_000));
    b.put("readme.bin", vec![1; 10]);
    assert_eq!(b.boot(), 2);
    assert_eq!((b.running, b.copies), (2, 1));
    assert_eq!(b.card.keys().collect::<Vec<_>>(), ["readme.bin"], "Image entfernt, fremde Datei bleibt");
}
#[test]
fn zweites_update_ohne_ausschalten() {
    let mut b = Box1::new(1);
    b.put("upd2.bin", image(2, 200_000));
    b.boot();
    b.put("upd3.bin", image(3, 210_000));
    b.put("upd1.bin", image(1, 20_000));
    b.boot();
    assert_eq!(b.running, 3);
    assert!(b.card.is_empty());
}
#[test]
fn kopierroutine_lehnt_ab() {
    let mut b = Box1::new(1);
    b.copy_works = false;
    b.put("upd2.bin", image(2, 200_000));
    assert!(b.boot() < 5);
    assert_eq!(b.copies, 1);
    assert!(b.card.contains_key("upd2.bin"));
    assert_eq!(b.boot(), 0);
    b.copy_works = true;
    b.marker = 0; // aus- und eingeschaltet
    b.boot();
    assert_eq!(b.running, 2);
}
#[test]
fn programmierfehler() {
    let mut b = Box1::new(1);
    b.words_until_error = 10_000;
    b.put("upd2.bin", image(2, 200_000));
    assert_eq!((b.boot(), b.copies), (0, 0));
    b.words_until_error = -1;
    b.boot();
    assert_eq!(b.running, 2);
}
#[test]
fn zu_gross() {
    let mut b = Box1::new(1);
    let mut f = image(2, 200_000);
    f.resize(400_000, 0);
    b.put("upd2.bin", f);
    assert_eq!(b.boot(), 0);
    assert!(b.card.contains_key("upd2.bin.bad"));
    assert!(b.behind.iter().all(|&x| x == 0x5a));
}
#[test]
fn abgeschnitten_oder_beschaedigt() {
    for kind in 0..3 {
        let mut b = Box1::new(1);
        let mut f = image(2, 200_000);
        match kind { 0 => f.truncate(100_000), 1 => f[150_000] ^= 1, _ => f.truncate(100_001) }
        b.put("upd2.bin", f);
        assert_eq!((b.boot(), b.running, b.copies), (0, 1, 0));
        assert!(b.card.contains_key("upd2.bin.bad"));
    }
}
/// gueltige CRC, aber Einsprung ausserhalb der Zwischenablage: nie springen
#[test]
fn einsprung_ausserhalb() {
    for a in [0u32, 0x0800_0001, STAGING_ADDR + 0x1000, STAGING_ADDR + 1, STAGING_ADDR + STAGING_SIZE as u32 + 1, u32::MAX] {
        let mut b = Box1::new(1);
        let mut f = image(2, 50_000);
        f[28..32].copy_from_slice(&a.to_le_bytes());
        let crc = stm32_crc_pack(&f[12..]);
        f[8..12].copy_from_slice(&crc.to_le_bytes());
        b.put("upd2.bin", f);
        assert_eq!((b.boot(), b.copies), (0, 0), "{a:08x}");
        assert!(b.card.contains_key("upd2.bin.bad"));
    }
}
#[test]
fn groessen_an_den_grenzen() {
    let kopf = 0x1000 + 0x400;
    for total in [16_384, 16_388, 20_480, 0x2_0000, STAGING_SIZE - 4, STAGING_SIZE] {
        let mut b = Box1::new(1);
        b.put("upd2.bin", image(2, total - kopf));
        assert_eq!((b.boot(), b.running), (2, 2), "{total}");
    }
    let mut b = Box1::new(1);
    b.put("upd2.bin", image(2, 16_380 - kopf));
    assert_eq!((b.boot(), b.running), (0, 1));
}
#[test]
fn lesefehler_loeschen_nichts() {
    let mut b = Box1::new(2);
    b.put("upd1.bin", image(1, 20_000));
    b.put("upd2.bin", image(2, 20_000));
    b.find_error_after = Some(1);
    assert_eq!((b.boot(), b.card.len()), (0, 2));
    b.find_error_after = None;
    b.read_error_at = Some(0);
    assert_eq!((b.boot(), b.card.len()), (0, 2));
    b.read_error_at = None;
    assert_eq!((b.boot(), b.card.len()), (0, 0));
    // Fehler mitten im Lesen: kein Neustart, Datei bleibt
    b.put("upd3.bin", image(3, 100_000));
    b.read_error_at = Some(40_960);
    assert_eq!((b.boot(), b.running), (0, 2));
    b.read_error_at = None;
    assert_eq!((b.boot(), b.running), (2, 3));
}
