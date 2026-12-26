//! Firmware-Update-Format der Larus-Sensorbox (Stufe 4, Punkt 2): Kopf, CRC, Image-Bau wie `scripts/pack.py`,
//! Pruefung wie die C++-Firmware (`is_sensor_firmware_image`, `staged_image_crc_is_valid`) und die Kopierlogik der
//! Kopierroutine (`copy_stm32f407_1m-806.elf`, nur nachgebaut: Ablauf aus dem Disassembler gelesen).
//! Abgeleitet vom Format/Code von Dr. Klaus Schaefer (GPL-3.0); diese Bearbeitung GPL-3.0-or-later, nur lokal.
//!
//! Zwischenablage `0x08060000` (3 Sektoren, 384 KB): `[0x0000..0x1000)` Kopf (44 Byte + Nullen), ab `0x1000` Kopierroutine,
//! direkt dahinter die neue Anwendung. CRC (STM32-Hardware-CRC, Polynom 0x04C11DB7, Start 0xFFFFFFFF, wortweise,
//! Wort = 4 Byte little endian) ueber Byte 12 bis zum Ende der Anwendung, abgelegt in Byte 8..12.
#![cfg_attr(not(test), no_std)]

pub const MAGIC: u64 = 0x1c80_73ab_2085_3579;
pub const STAGING_ADDR: u32 = 0x0806_0000;
pub const STAGING_SIZE: usize = 0x6_0000;
pub const HEADER_LEN: usize = 44;
/// Hardware-Version 1.1.1.0, als Bytefolge im Kopf (hw_version[0] = 0 ... in Byte 20..24)
pub const HW_VERSION_SENSOR: u32 = 0x0101_0100;

/// STM32-CRC wie `pack.py:stm32_crc`: Gruppen zu 4 Byte, jede Gruppe in umgekehrter Reihenfolge (= little-endian-Wort,
/// hoechstes Byte zuerst); ein unvollstaendiger Rest wird (wie im Python-Original) ignoriert.
pub fn stm32_crc_pack(data: &[u8]) -> u32 {
    let mut crc = 0xffff_ffffu32;
    for c in data.chunks_exact(4) {
        crc = crc_word(crc, u32::from_le_bytes([c[0], c[1], c[2], c[3]]));
    }
    crc
}

/// STM32-CRC-Einheit wie `wlan_link_crc32_hw_compute`: Rest wird mit Nullen zum Wort aufgefuellt.
pub fn stm32_crc_hw(data: &[u8]) -> u32 {
    let mut crc = 0xffff_ffffu32;
    let mut it = data.chunks_exact(4);
    for c in &mut it {
        crc = crc_word(crc, u32::from_le_bytes([c[0], c[1], c[2], c[3]]));
    }
    let r = it.remainder();
    if !r.is_empty() {
        let mut b = [0u8; 4];
        b[..r.len()].copy_from_slice(r);
        crc = crc_word(crc, u32::from_le_bytes(b));
    }
    crc
}

#[inline]
fn crc_word(mut crc: u32, w: u32) -> u32 {
    crc ^= w;
    for _ in 0..32 {
        crc = if crc & 0x8000_0000 == 0 { crc << 1 } else { (crc << 1) ^ 0x04c1_1db7 };
    }
    crc
}

/// `pack.py:get_version`: "a.b.c.d" -> a | b<<8 | c<<16 | d<<24; None bei Bestandteil > 255 oder Formfehler
pub fn parse_version(s: &str) -> Option<u32> {
    let mut v = 0u32;
    let mut shift = 0;
    for part in s.split('.') {
        let n: u32 = part.parse().ok()?;
        if n > 255 || shift > 24 { return None; }
        v |= n << shift;
        shift += 8;
    }
    Some(v)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MetaData {
    pub magic: u64,
    pub crc: u32,
    pub meta_version: u32,
    pub storage_addr: u32,
    pub hw_version: u32,
    pub sw_version: u32,
    pub copy_func: u32,
    pub new_app: u32,
    pub new_app_len: u32,
    pub new_app_dest: u32,
}

impl MetaData {
    pub fn to_bytes(&self) -> [u8; HEADER_LEN] {
        let mut b = [0u8; HEADER_LEN];
        b[0..8].copy_from_slice(&self.magic.to_le_bytes());
        let f = [self.crc, self.meta_version, self.storage_addr, self.hw_version, self.sw_version,
                 self.copy_func, self.new_app, self.new_app_len, self.new_app_dest];
        for (i, v) in f.iter().enumerate() { b[8 + 4 * i..12 + 4 * i].copy_from_slice(&v.to_le_bytes()); }
        b
    }
    pub fn from_bytes(b: &[u8]) -> Option<MetaData> {
        if b.len() < HEADER_LEN { return None; }
        let u = |i: usize| u32::from_le_bytes([b[i], b[i + 1], b[i + 2], b[i + 3]]);
        let mut m = [0u8; 8];
        m.copy_from_slice(&b[0..8]);
        Some(MetaData { magic: u64::from_le_bytes(m), crc: u(8), meta_version: u(12), storage_addr: u(16), hw_version: u(20),
            sw_version: u(24), copy_func: u(28), new_app: u(32), new_app_len: u(36), new_app_dest: u(40) })
    }
}

/// Parameter fuer den Image-Bau (entsprechen pack.toml)
#[derive(Debug, Clone, Copy)]
pub struct PackParams {
    pub addr_storage: u32,
    pub app_addr_start: u32,
    pub copy_addr_start: u32,
    pub hw_version: u32,
    pub sw_version: u32,
    pub copy_func: u32,
}

#[derive(Debug, PartialEq, Eq)]
pub enum PackError { TooBig, OutBuf, Align }

/// Baut das Image wie `Binary.write_file`: Kopf (44 Byte) + Nullen bis `copy_addr_start - addr_storage`, Kopierroutine,
/// Anwendung; CRC ueber Byte 12.. eingesetzt. `copy_bin`/`app_bin` muessen auf 4 Byte aufgefuellt sein (get_binary tut das).
/// Rueckgabe: Laenge in `out`.
pub fn build_image(p: &PackParams, copy_bin: &[u8], app_bin: &[u8], out: &mut [u8]) -> Result<usize, PackError> {
    let meta_fill = (p.copy_addr_start - p.addr_storage) as usize;
    let total = meta_fill + copy_bin.len() + app_bin.len();
    if total > STAGING_SIZE { return Err(PackError::TooBig); }
    if out.len() < total { return Err(PackError::OutBuf); }
    let meta = MetaData {
        magic: MAGIC, crc: 0x1234_5678, meta_version: 1, storage_addr: p.addr_storage,
        hw_version: p.hw_version, sw_version: p.sw_version, copy_func: p.copy_func,
        new_app: p.addr_storage + 0x1000 + copy_bin.len() as u32, new_app_len: app_bin.len() as u32, new_app_dest: p.app_addr_start,
    };
    for b in out[..total].iter_mut() { *b = 0; }
    out[..HEADER_LEN].copy_from_slice(&meta.to_bytes());
    out[meta_fill..meta_fill + copy_bin.len()].copy_from_slice(copy_bin);
    out[meta_fill + copy_bin.len()..total].copy_from_slice(app_bin);
    let crc = stm32_crc_pack(&out[12..total]);
    out[8..12].copy_from_slice(&crc.to_le_bytes());
    Ok(total)
}

// ---------------- Pruefungen der Firmware ----------------

/// Zusammensetzung wie in der C++-Firmware: hw-Version aus Byte 20..24 BIG endian (header[23] | header[22]<<8 | ...)
/// -- das ist die umgekehrte Reihenfolge des Kopfes (pack.py legt sie little endian ab).
pub fn is_sensor_firmware_image(header: &[u8]) -> bool {
    let hw = header[23] as u32 | (header[22] as u32) << 8 | (header[21] as u32) << 16 | (header[20] as u32) << 24;
    let mut magic = 0u64;
    for i in (0..8).rev() { magic = (magic << 8) | header[i] as u64; }
    hw == HW_VERSION_SENSOR && magic == MAGIC
}

pub fn firmware_image_sw_version(header: &[u8]) -> u32 {
    header[27] as u32 | (header[26] as u32) << 8 | (header[25] as u32) << 16 | (header[24] as u32) << 24
}

/// `staged_image_crc_is_valid`: `staged` = Abbild der Zwischenablage (mindestens bis new_app_end).
pub fn staged_image_crc_is_valid(staged: &[u8]) -> bool {
    let u = |i: usize| u32::from_le_bytes([staged[i], staged[i + 1], staged[i + 2], staged[i + 3]]);
    let meta_crc = u(8);
    let new_app = u(32);
    let new_app_len = u(36);
    let start = new_app.wrapping_sub(STAGING_ADDR);
    let end = start.wrapping_add(new_app_len);
    if start > 0x6_0000 || new_app_len > 0x6_0000 || end > 0x6_0000 || end <= 12 { return false; }
    if (end as usize) > staged.len() { return false; }
    stm32_crc_hw(&staged[12..end as usize]) == meta_crc
}

/// Vorpruefung vor dem Sprung (jump_to_pending_flash_update_if_any), ohne den Wiederholungsmerker.
/// `disallow_downgrade`: nur neuere Version ausfuehren (DISALLOW_DOWNGRADE), `running`: GIT_TAG_DEC.
pub fn should_jump(staged: &[u8], disallow_downgrade: bool, running: u32) -> bool {
    if !is_sensor_firmware_image(staged) { return false; }
    if disallow_downgrade && firmware_image_sw_version(staged) <= running { return false; }
    staged_image_crc_is_valid(staged)
}

// ---------------- Kopierroutine ----------------

/// Flash-Zugriffe der Kopierroutine (Adressen absolut)
pub trait CopyFlash {
    fn read_u8(&self, addr: u32) -> u8;
    fn read_u32(&self, addr: u32) -> u32;
    fn erase_sector(&mut self, sector: u32) -> bool;
    fn program_u8(&mut self, addr: u32, v: u8) -> bool;
}

#[derive(Debug, PartialEq, Eq)]
pub enum CopyResult { Done, NotValid, FlashError }

/// Sektorgroessen des STM32F407 (1 MB): 4 x 16 KB, 1 x 64 KB, dann 128 KB
pub fn sector_size(n: u32) -> u32 { if n < 4 { 0x4000 } else if n == 4 { 0x1_0000 } else { 0x2_0000 } }

/// Ablauf von `copy::copy_image` (Disassembler): Magic pruefen, CRC ueber Zwischenablage ab Byte 12 bis Ende der neuen
/// Anwendung pruefen, Sektoren ab 0x08000000 bis `new_app_len` loeschen, Byte fuer Byte nach 0x08000000.. programmieren.
/// Ziel ist fest 0x08000000 (`new_app_dest` im Kopf wird NICHT gelesen).
/// Danach reset (hier: Rueckgabe). `Err` der Flash-Operation: die Routine laeuft in `unwrap_failed` -> Reset.
pub fn copy_image<F: CopyFlash>(f: &mut F) -> CopyResult {
    let rd32 = |f: &F, a: u32| f.read_u32(a);
    let magic = rd32(f, STAGING_ADDR) as u64 | (rd32(f, STAGING_ADDR + 4) as u64) << 32;
    if magic != MAGIC { return CopyResult::NotValid; }
    let new_app = rd32(f, STAGING_ADDR + 32);
    let len = rd32(f, STAGING_ADDR + 36);
    let start = new_app.wrapping_sub(STAGING_ADDR);
    let end = start.wrapping_add(len);
    // das Original paniert (-> Reset) bei end < 12 oder end > 0x20000 Slice-Grenzen; hier als NotValid
    if end < 12 || start > end || len > 0x8_0000 { return CopyResult::NotValid; }
    // CRC wortweise ueber [12, end) der Zwischenablage (Hardware-CRC)
    let words = (end >> 2).saturating_sub(3);
    let mut crc = 0xffff_ffffu32;
    for i in 0..words { crc = crc_word(crc, rd32(f, STAGING_ADDR + 12 + 4 * i)); }
    if crc != rd32(f, STAGING_ADDR + 8) { return CopyResult::NotValid; }
    // Sektoren loeschen
    let mut cursor = 0u32;
    let mut sector = 0u32;
    while cursor < len {
        if !f.erase_sector(sector) { return CopyResult::FlashError; }
        cursor += sector_size(sector);
        sector += 1;
    }
    for i in 0..len {
        let b = f.read_u8(new_app + i);
        if !f.program_u8(0x0800_0000 + i, b) { return CopyResult::FlashError; }
    }
    CopyResult::Done
}

#[cfg(test)]
mod tests;

pub mod install;
pub mod sha256;
#[cfg(test)]
mod tests_install;
