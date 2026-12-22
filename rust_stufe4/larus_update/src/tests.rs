//! Pruefung ohne Fremddateien (der Vergleich mit pack.py braucht Dateien, die nicht im Repo liegen).
use super::*;

const COPY: usize = 0x400;

fn params(sw: u32) -> PackParams {
    PackParams { addr_storage: STAGING_ADDR, app_addr_start: 0x0800_0000, copy_addr_start: STAGING_ADDR + 0x1000,
        hw_version: parse_version("1.1.1.0").unwrap(), sw_version: sw, copy_func: 0x0806_1001 }
}
fn app(n: usize) -> Vec<u8> { (0..n).map(|i| (i * 31 + i / 251) as u8).collect() }
fn image(sw: &str, len: usize) -> Vec<u8> {
    let copy: Vec<u8> = (0..COPY).map(|i| !(i as u8)).collect();
    let mut out = vec![0u8; STAGING_SIZE];
    let n = build_image(&params(parse_version(sw).unwrap()), &copy, &app(len), &mut out).unwrap();
    out.truncate(n);
    out
}
/// `GIT_TAG_DEC` der C++-Firmware: erste Stelle im hoechsten Byte
fn running(a: u32, b: u32, c: u32, d: u32) -> u32 { a << 24 | b << 16 | c << 8 | d }

#[test]
fn crc_bekannter_wert() {
    // STM32-CRC-Einheit ueber das eine Wort 0x00000000 bzw. 0x12345678 (CRC-32/MPEG-2 ueber die Bytes 12 34 56 78)
    assert_eq!(stm32_crc_hw(&[0, 0, 0, 0]), 0xC704_DD7B);
    assert_eq!(stm32_crc_hw(&[0x78, 0x56, 0x34, 0x12]), 0xDF8A_8A2B);
    let d = app(4096);
    assert_eq!(stm32_crc_hw(&d), stm32_crc_pack(&d));
    // Rest: Hardware fuellt mit Nullen auf, pack.py laesst ihn weg
    assert_eq!(stm32_crc_hw(&d[..4093]), stm32_crc_pack(&[&d[..4093], &[0u8; 3][..]].concat()));
    assert_eq!(stm32_crc_pack(&d[..4095]), stm32_crc_pack(&d[..4092]));
}

#[test]
fn version() {
    assert_eq!(parse_version("0.8.2.155"), Some(0x9b02_0800));
    assert_eq!(parse_version("0.8.2.256"), None);
    assert_eq!(parse_version("1.2.3.4.5"), None);
    assert_eq!(parse_version("1..3"), None);
}

#[test]
fn kopf_hin_und_zurueck() {
    let img = image("0.8.2.155", 1000);
    let m = MetaData::from_bytes(&img).unwrap();
    assert_eq!(m.to_bytes()[..], img[..HEADER_LEN]);
    assert_eq!((m.magic, m.new_app, m.new_app_len, m.new_app_dest), (MAGIC, STAGING_ADDR + 0x1000 + COPY as u32, 1000, 0x0800_0000));
    assert!(img[HEADER_LEN..0x1000].iter().all(|&b| b == 0));
    assert!(MetaData::from_bytes(&img[..HEADER_LEN - 1]).is_none());
}

#[test]
fn jedes_gekippte_bit_faellt_auf() {
    let good = image("0.8.2.155", 2000);
    assert!(is_sensor_firmware_image(&good) && staged_image_crc_is_valid(&good));
    for i in (0..good.len()).step_by(7).chain(0..HEADER_LEN) {
        let mut b = good.clone();
        b[i] ^= 1 << (i % 8);
        assert!(!should_jump(&b, false, 0), "Byte {i} gekippt und trotzdem angenommen");
    }
    assert!(!staged_image_crc_is_valid(&good[..good.len() - 4]), "abgeschnitten");
}

#[test]
fn versionsvergleich() {
    let img = image("0.8.2.155", 1000);
    assert!(should_jump(&img, true, running(0, 8, 2, 154)));
    assert!(!should_jump(&img, true, running(0, 8, 2, 155)));
    assert!(!should_jump(&img, true, running(0, 9, 0, 0)));
    assert!(should_jump(&img, false, running(0, 9, 0, 0)));
}

#[test]
fn zu_gross_und_puffer() {
    let mut out = vec![0u8; STAGING_SIZE];
    let copy = [0u8; COPY];
    let max = STAGING_SIZE - 0x1000 - COPY;
    assert_eq!(build_image(&params(1), &copy, &app(max), &mut out), Ok(STAGING_SIZE));
    assert!(staged_image_crc_is_valid(&out));
    assert_eq!(build_image(&params(1), &copy, &app(max + 4), &mut out), Err(PackError::TooBig));
    assert_eq!(build_image(&params(1), &copy, &app(1000), &mut out[..100]), Err(PackError::OutBuf));
}

/// Flash 1 MB ab 0x08000000; nach `budget` Loesch-/Schreibvorgaengen "Strom weg"
struct Flash { mem: Vec<u8>, budget: usize }
impl CopyFlash for Flash {
    fn read_u8(&self, a: u32) -> u8 { self.mem[(a - 0x0800_0000) as usize] }
    fn read_u32(&self, a: u32) -> u32 { let i = (a - 0x0800_0000) as usize; u32::from_le_bytes(self.mem[i..i + 4].try_into().unwrap()) }
    fn erase_sector(&mut self, s: u32) -> bool {
        if self.budget == 0 { return false; }
        self.budget -= 1;
        let a: u32 = (0..s).map(sector_size).sum();
        self.mem[a as usize..(a + sector_size(s)) as usize].fill(0xFF);
        true
    }
    fn program_u8(&mut self, a: u32, v: u8) -> bool {
        if self.budget == 0 { return false; }
        self.budget -= 1;
        self.mem[(a - 0x0800_0000) as usize] &= v; // NOR-Flash: nur 1 -> 0
        true
    }
}

#[test]
fn kopieren_auch_nach_stromausfall() {
    let len = 70_000; // mehr als die vier 16-KB-Sektoren
    let img = image("0.8.2.155", len);
    let mut f = Flash { mem: vec![0x5A; 0x10_0000], budget: usize::MAX };
    let st = (STAGING_ADDR - 0x0800_0000) as usize;
    f.mem[st..st + img.len()].copy_from_slice(&img);
    for cut in [0, 1, 4, 5, 6, 40_000, 70_004] {
        f.budget = cut;
        assert_eq!(copy_image(&mut f), CopyResult::FlashError, "Schnitt {cut}");
        assert_eq!(f.mem[st..st + img.len()], img[..], "Zwischenablage muss unberuehrt bleiben");
    }
    f.budget = usize::MAX;
    assert_eq!(copy_image(&mut f), CopyResult::Done);
    assert_eq!(f.mem[..len], app(len)[..]);
    // beschaedigte Zwischenablage: nichts anfassen
    f.mem[st + 0x1000] ^= 1;
    let vorher = f.mem.clone();
    assert_eq!(copy_image(&mut f), CopyResult::NotValid);
    assert!(f.mem == vorher);
}
