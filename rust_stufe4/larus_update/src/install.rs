//! Ablauf eines Updates wie im Original: `read_software_update` (uSD_helpers.cpp) legt das neueste Image der Karte in die
//! Zwischenablage, der naechste Start springt in dessen Kopierroutine (`jump_to_pending_flash_update_if_any`, uSD_handler.cpp).
//! Karte und Flash liegen hinter [`Medium`], damit der ganze Ablauf auf dem PC laeuft (tests_install.rs).
use crate::{firmware_image_sw_version, is_sensor_firmware_image, staged_image_crc_is_valid, STAGING_ADDR, STAGING_SIZE};

/// `FIRMWARE_UPDATE_ALREADY_TRIED`, `FIRMWARE_UPDATE_JUST_STAGED`
pub const ALREADY_TRIED: u32 = 0x9876_6789;
/// kleinere Dateien sind kein Image (`bytes_read < MEM_BUFSIZE`)
const MIN_IMAGE: u32 = 16384;

/// Dateiname mit abschliessender Null (`_MAX_LFN` + 1)
pub type Name = [u8; 256];

pub trait Medium {
    /// naechste Datei "????*.bin" im Wurzelverzeichnis; Ok(false): keine mehr, Err: Verzeichnis nicht lesbar
    fn find(&mut self, first: bool, name: &mut Name) -> Result<bool, ()>;
    fn end_find(&mut self);
    fn open(&mut self, name: &Name) -> bool;
    fn size(&mut self) -> u32;
    /// weniger als `out.len()` nur am Dateiende
    fn read(&mut self, out: &mut [u8]) -> Option<usize>;
    fn rewind(&mut self) -> bool;
    fn close(&mut self);
    fn unlink(&mut self, name: &Name) -> bool;
    /// `set_image_aside`: in NAME.bad umbenennen
    fn set_aside(&mut self, name: &Name);
    /// ein Wort der geloeschten Zwischenablage programmieren
    fn program(&mut self, offset: u32, word: u32) -> bool;
    /// Zwischenablage lesen (frisch aus dem Flash, nicht aus dem Cache)
    fn staged(&mut self) -> &[u8];
}

/// Einsprung der Kopierroutine. Zusaetzlich zum Original: Thumb-Adresse innerhalb der Zwischenablage hinter dem Kopf.
fn entry(staged: &[u8]) -> Option<u32> {
    let a = u32::from_le_bytes([staged[28], staged[29], staged[30], staged[31]]);
    (a & 1 == 1 && a >= STAGING_ADDR + 0x1000 && a < STAGING_ADDR + STAGING_SIZE as u32).then_some(a)
}

/// `jump_to_pending_flash_update_if_any`: Some(Adresse) = jetzt springen; der Merker erlaubt einen Versuch je Einschalten.
pub fn pending_jump(staged: &[u8], marker: &mut u32, running: u32) -> Option<u32> {
    if !is_sensor_firmware_image(staged) { return None; }
    if firmware_image_sw_version(staged) <= running {
        *marker = 0; // dieses Update ist angekommen
        return None;
    }
    if !staged_image_crc_is_valid(staged) { return None; }
    let a = entry(staged)?;
    if *marker == ALREADY_TRIED { return None; }
    *marker = ALREADY_TRIED;
    Some(a)
}

/// Kopf einer Datei lesen. None: Kartenfehler; Some(None): kein Image dieses Sensors
fn image_version(m: &mut dyn Medium, name: &Name, buf: &mut [u8]) -> Option<Option<u32>> {
    if !m.open(name) { return None; }
    let got = m.read(&mut buf[..32]);
    m.close();
    Some((got? == 32 && is_sensor_firmware_image(buf)).then(|| firmware_image_sw_version(buf)))
}

/// `delete_installed_firmware_images_locked`: nach jedem Loeschen von vorn suchen
fn delete_installed(m: &mut dyn Medium, buf: &mut [u8], running: u32) {
    let mut name: Name = [0; 256];
    loop {
        let mut found = false;
        let mut next = m.find(true, &mut name);
        while next == Ok(true) {
            if let Some(Some(v)) = image_version(m, &name, buf) { if v <= running { found = true; break; } }
            next = m.find(false, &mut name);
        }
        m.end_find();
        if !found || !m.unlink(&name) { return; }
    }
}

/// `read_software_update`: true = ein neueres Image liegt geprueft in der Zwischenablage, jetzt neu starten.
/// Die Zwischenablage ist beim Aufruf geloescht. `buf`: Vielfaches von 4, mindestens 32 Byte.
pub fn stage_update(m: &mut dyn Medium, buf: &mut [u8], marker: u32, running: u32) -> bool {
    let mut name: Name = [0; 256];
    let mut best: Name = [0; 256];
    let mut highest = 0u32;
    let mut next = m.find(true, &mut name);
    let complete = loop {
        match next {
            Ok(true) => {}
            Ok(false) => break true,
            Err(()) => break false,
        }
        match image_version(m, &name, buf) {
            None => { m.end_find(); return false; }
            Some(Some(v)) if v > highest => { highest = v; best = name; }
            _ => {}
        }
        next = m.find(false, &mut name);
    };
    m.end_find();
    if highest <= running {
        // Das Update ist installiert. Nach einem Lesefehler koennte ein neueres Image uebersehen sein: alles behalten.
        if complete && highest != 0 { delete_installed(m, buf, running); }
        return false;
    }

    if !m.open(&best) { return false; }
    let size = m.size();
    // hinter der Zwischenablage liegen die Einstellungen
    if size > STAGING_SIZE as u32 { m.close(); m.set_aside(&best); return false; }
    // schon einmal versucht, und diese Firmware laeuft immer noch: nicht endlos neu starten
    if size < MIN_IMAGE || marker == ALREADY_TRIED || already_staged(m, buf) || !m.rewind() { m.close(); return false; }
    let written = program_file(m, buf);
    m.close();
    if !written { return false; }
    // abgeschnittene oder falsch gepackte Datei: ein Neustart wuerde sich endlos wiederholen
    let s = m.staged();
    if !staged_image_crc_is_valid(s) || entry(s).is_none() { m.set_aside(&best); return false; }
    true
}

/// ganze Datei vergleichen, nicht nur den Anfang
fn already_staged(m: &mut dyn Medium, buf: &mut [u8]) -> bool {
    let mut offset = 0;
    loop {
        let Some(n) = m.read(buf) else { return false };
        if m.staged().get(offset..offset + n) != Some(&buf[..n]) { return false; }
        offset += n;
        if n < buf.len() { return true; }
    }
}

fn program_file(m: &mut dyn Medium, buf: &mut [u8]) -> bool {
    let mut offset = 0;
    loop {
        let Some(n) = m.read(buf) else { return false };
        if offset + n > STAGING_SIZE { return false; }
        buf[n..].fill(0xff);
        for w in buf[..n.next_multiple_of(4)].chunks_exact(4) {
            if !m.program(offset as u32, u32::from_le_bytes([w[0], w[1], w[2], w[3]])) { return false; }
            offset += 4;
        }
        if n < buf.len() { return true; }
    }
}
