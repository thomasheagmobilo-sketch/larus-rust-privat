//! EEPROM-Emulation der Larus-Sensorbox im ALTEN Flash-Format (Stufe 4, Punkt 1).
//!
//! Portierung von `lib/Persistent_Data/persistent_data_file.h` (Klasse `EEPROM_file_system`) sowie
//! `Drivers/Custom/EEPROM_data_file_implementation.cpp` (`file_system_page_swap`, `recover_and_initialize_flash`).
//! Abgeleitet von Code von Dr. Klaus Schaefer (GPL-3.0); diese Bearbeitung GPL-3.0-or-later, nur lokal.
//!
//! Format (bytegenau wie C++): zwei Seiten zu 128 KB (0x080C0000 / 0x080E0000), je ein Anhaengelog aus Knoten.
//! Knoten = ein 32-Bit-Wort (little endian): Byte 0 = id, Byte 1 = size (Woerter inkl. Knoten), Byte 2/3 = data.
//! size == 1: 8-Bit-Direktwert (data = Wert | (gefaltete CRC << 8)); sonst data = CRC16 ueber die Nutzwoerter
//! (16-Bit-Haelften, nur niederwertiges Byte zaehlt) plus (id + size << 8). Es gewinnt der LETZTE Knoten je id.
//! Gelesen wird ueber das Merkmal `Flash` (Wortindex 0 = 0x080C0000), geschrieben nur ueber `Flash::program`
//! (Flash kann nur Bits loeschen: Ziel &= Wert) und `Flash::erase_page`.
#![no_std]

#[cfg(test)]
extern crate std;
#[cfg(test)]
mod tests;

mod legacy;
pub use legacy::{convert, ImportLegacy};

include!("crc16_table.rs");

/// Woerter je Seite (0x20000 Byte)
pub const PAGE_WORDS: usize = 0x8000;
pub const FLASH_WORDS: usize = 2 * PAGE_WORDS;
/// Wortindex des Seitenanfangs (Seite 0 = 0x080C0000, Seite 1 = 0x080E0000)
pub const PAGE_0: usize = 0;
pub const PAGE_1: usize = PAGE_WORDS;
/// `LOWEST_UNUSED_EEPROM_ID` aus persistent_data.h (Anzahl Registereintraege)
pub const LOWEST_UNUSED_EEPROM_ID: usize = 54;
const ERASED_WORD: u32 = 0xffff_ffff;
const ERASED_FLASH_BYTE: u32 = 0xff;
const NONE: u32 = u32::MAX;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FlashError;

/// Fehler beim Start (`recover_and_initialize_flash`)
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RecoverError {
    Flash,
    /// Daten im Format der allerersten Firmware vorhanden, der Aufrufer kann sie nicht uebernehmen: nichts geloescht
    LegacyData,
}
impl From<FlashError> for RecoverError { fn from(_: FlashError) -> Self { RecoverError::Flash } }

pub trait Flash {
    /// Wort lesen (Index ausserhalb 0..FLASH_WORDS liefert der Aufrufer nie)
    fn read(&self, word: usize) -> u32;
    /// Wort programmieren (nur Bits loeschen)
    fn program(&mut self, word: usize, value: u32) -> Result<(), FlashError>;
    /// ganze Seite (0 oder 1) loeschen
    fn erase_page(&mut self, page: usize) -> Result<(), FlashError>;
}

#[inline]
fn rd<F: Flash>(f: &F, w: usize) -> u32 {
    if w < FLASH_WORDS { f.read(w) } else { ERASED_WORD }
}

#[inline]
pub fn crc16(input: u16, crc: u16) -> u16 {
    let carry = ((crc >> 8) ^ input) as u8;
    (((crc as u32) << 8) ^ CRC_TABLE[carry as usize] as u32) as u16
}

#[inline] fn n_id(w: u32) -> u32 { w & 0xff }
#[inline] fn n_size(w: u32) -> u32 { (w >> 8) & 0xff }
#[inline] fn n_data(w: u32) -> u32 { w >> 16 }
#[inline] fn mk_node(id: u32, size: u32, data: u32) -> u32 { (id & 0xff) | ((size & 0xff) << 8) | ((data & 0xffff) << 16) }

/// CRC ueber `n_words` 32-Bit-Woerter ab Wort `first`, als 16-Bit-Haelften (CRC16_blockcheck)
fn crc_words<F: Flash>(f: &F, first: usize, n_words: usize) -> u16 {
    let mut crc = 0u16;
    for k in 0..n_words {
        let w = rd(f, first + k);
        crc = crc16(w as u16, crc);
        crc = crc16((w >> 16) as u16, crc);
    }
    crc
}

fn pack_short(id: u32, size: u32, datum: u8) -> u32 {
    let mut crc = crc16(datum as u16, 0) as u32;
    let info = id + (size << 8);
    crc = crc16(info as u16, crc as u16) as u32;
    crc = (crc ^ (crc >> 8)) & 0xff;
    mk_node(id, size, datum as u32 | (crc << 8))
}

fn short_node_is_consistent(w: u32) -> bool {
    let mut crc = crc16((n_data(w) & 0xff) as u16, 0) as u32;
    let info = n_id(w) + (n_size(w) << 8);
    crc = crc16(info as u16, crc as u16) as u32;
    #[cfg(not(feature = "mutant1"))]
    { crc = (crc ^ (crc >> 8)) & 0xff; }
    #[cfg(feature = "mutant1")]
    { crc = (crc ^ (crc >> 8)) & 0x7f; }
    (n_data(w) >> 8) == crc
}

fn long_node_is_consistent<F: Flash>(f: &F, node: usize) -> bool {
    let w = rd(f, node);
    let size = n_size(w) as usize;
    if size == 0 { return false; } // Original: Laenge size-1 laeuft weg (nie im Register)
    let mut crc = crc_words(f, node + 1, size - 1) as u32;
    let protected = n_id(w) + (n_size(w) << 8);
    crc = crc16(protected as u16, crc as u16) as u32;
    n_data(w) == crc
}

pub fn node_is_consistent<F: Flash>(f: &F, node: usize) -> bool {
    let w = rd(f, node);
    if n_size(w) == 1 { short_node_is_consistent(w) } else { long_node_is_consistent(f, node) }
}

/// Quelle der Nutzdaten fuer `store_words`
pub enum Src<'a> {
    Slice(&'a [u32]),
    /// Woerter direkt aus dem Flash (andere Seite) ab diesem Wortindex
    Flash(usize),
}

#[derive(Clone)]
pub struct EepromFs<const N: usize> {
    head: usize,
    free_space: usize,
    tail: usize,
    registry: [u32; N],
}

impl<const N: usize> EepromFs<N> {
    pub const fn new(begin: usize, behind_end: usize) -> Self {
        EepromFs { head: begin, free_space: begin, tail: behind_end, registry: [NONE; N] }
    }
    pub fn in_use(&self) -> bool { self.tail != 0 }
    pub fn get_remaining_space_words(&self) -> usize { self.tail.wrapping_sub(self.free_space) }
    pub fn head(&self) -> usize { self.head }
    pub fn get_size_bytes(&self) -> usize { (self.free_space - self.head) * 4 }

    pub fn set_memory_virgin(&mut self, begin: usize, behind_end: usize) {
        self.head = begin;
        self.tail = behind_end;
        self.free_space = begin;
        self.registry = [NONE; N];
    }

    fn setup_registry<F: Flash>(&mut self, f: &F) {
        let mut node = self.head;
        while node < self.tail {
            let w = rd(f, node);
            let sz = n_size(w);
            if sz == 0 || sz == ERASED_FLASH_BYTE { break; }
            let id = n_id(w) as usize;
            let nxt = node + sz as usize;
            if id >= N { node = nxt; continue; }
            // ein halb geschriebener Satz darf den aelteren gueltigen nicht verdecken
            if self.registry[id] != NONE {
                #[cfg(not(feature = "mutant2"))]
                let skip = nxt > self.tail || !node_is_consistent(f, node);
                #[cfg(feature = "mutant2")]
                let skip = nxt > self.tail;
                if skip { node = nxt; continue; }
            }
            self.registry[id] = node as u32;
            node = nxt;
        }
    }

    pub fn set_memory_to_existing_data<F: Flash>(&mut self, f: &F, begin: usize, behind_end: usize) -> bool {
        self.head = begin;
        self.tail = behind_end;
        self.registry = [NONE; N];
        self.setup_registry(f);
        self.free_space = self.find_current_free_space(f);
        self.is_consistent(f)
    }

    fn find_current_free_space<F: Flash>(&self, f: &F) -> usize {
        let mut work = self.head;
        while work < self.tail {
            let sz = n_size(rd(f, work));
            if sz == 0xff || sz == 0x00 { break; }
            work += sz as usize;
        }
        if work > self.tail { work = self.tail; }
        work
    }

    pub fn set_free_space<F: Flash>(&mut self, f: &F) { self.free_space = self.find_current_free_space(f); }

    fn find_data_node<F: Flash>(&self, f: &F, id: usize, data_size: usize) -> Option<usize> {
        let cand = self.registry[id];
        if cand == NONE { return None; }
        let cand = cand as usize;
        let w = rd(f, cand);
        if data_size + 1 != n_size(w) as usize { return None; }
        let mut crc = crc_words(f, cand + 1, data_size);
        crc = crc16((n_id(w) + (n_size(w) << 8)) as u16, crc);
        if n_data(w) == crc as u32 { Some(cand) } else { None }
    }

    /// Nach einem Programmierfehler: der angefangene Satz (Knoten `node`, `len` Woerter) belegt Flash, der nicht noch einmal
    /// beschrieben werden darf (nur Bits loeschen: das Ergebnis waere ein UND aus beiden Saetzen). Freien Platz deshalb so
    /// bestimmen, wie ihn der naechste Start findet; ist der Kopf unbrauchbar, gilt die Seite als voll (der Start verdichtet sie).
    fn skip_failed_record<F: Flash>(&mut self, f: &F, node: usize, len: usize) {
        let next = self.find_current_free_space(f);
        let blank = (next..(node + len).min(self.tail)).all(|w| rd(f, w) == ERASED_WORD);
        self.free_space = if blank && (next >= self.tail || rd(f, next) == ERASED_WORD) { next } else { self.tail };
    }

    /// store_data fuer Wortdaten (`n` >= 1). Ok(None): kein Platz mehr.
    /// Err: der Satz ist ungueltig, der bisherige Wert gilt weiter; der naechste Aufruf schreibt dahinter.
    pub fn store_words<F: Flash>(&mut self, f: &mut F, id: usize, n: usize, data: Src) -> Result<Option<usize>, FlashError> {
        let get = |f: &F, i: usize| -> u32 {
            match &data { Src::Slice(s) => s[i], Src::Flash(a) => rd(f, a + i) }
        };
        if let Some(node) = self.find_data_node(f, id, n) {
            if (0..n).all(|i| rd(f, node + 1 + i) == get(f, i)) { return Ok(Some(node)); }
        }
        let node = self.free_space;
        if node + n + 1 >= self.tail { return Ok(None); }
        let size = ((n + 1) as u8) as u32; // (int8_t)(data_size_words + 1)
        let mut crc = 0u16;
        for i in 0..n {
            let w = get(f, i);
            crc = crc16(w as u16, crc);
            crc = crc16((w >> 16) as u16, crc);
        }
        let d = crc16((id as u32 + (size << 8)) as u16, crc) as u32;
        let mut r = f.program(node, mk_node(id as u32, size, d));
        for i in 0..n {
            if r.is_err() { break; }
            let w = get(f, i);
            r = f.program(node + 1 + i, w);
        }
        if let Err(e) = r { self.skip_failed_record(f, node, n + 1); return Err(e); }
        self.registry[id] = node as u32;
        self.free_space += n + 1;
        Ok(Some(node))
    }

    pub fn store_slice<F: Flash>(&mut self, f: &mut F, id: usize, data: &[u32]) -> Result<bool, FlashError> {
        Ok(self.store_words(f, id, data.len(), Src::Slice(data))?.is_some())
    }

    pub fn retrieve_u8<F: Flash>(&self, f: &F, id: usize) -> Option<(usize, u8)> {
        let node = self.registry[id];
        if node == NONE { return None; }
        let w = rd(f, node as usize);
        if n_size(w) != 1 { return None; }
        if !short_node_is_consistent(w) { return None; }
        Some((node as usize, (n_data(w) & 0xff) as u8))
    }

    /// store_data fuer 8-Bit-Direktdaten
    pub fn store_u8<F: Flash>(&mut self, f: &mut F, id: usize, value: u8) -> Result<bool, FlashError> {
        if let Some((_, read)) = self.retrieve_u8(f, id) {
            if read == value { return Ok(true); }
        }
        let node = self.free_space;
        if node + 1 >= self.tail { return Ok(false); }
        if let Err(e) = f.program(node, pack_short(id as u32, 1, value)) { self.skip_failed_record(f, node, 1); return Err(e); }
        self.registry[id] = node as u32;
        self.free_space += 1;
        Ok(true)
    }

    pub fn retrieve_words<F: Flash>(&self, f: &F, id: usize, data_size: usize, target: &mut [u32]) -> bool {
        let cand = self.registry[id];
        if cand == NONE { return false; }
        let cand = cand as usize;
        let w = rd(f, cand);
        if data_size + 1 != n_size(w) as usize { return false; }
        let mut crc = crc_words(f, cand + 1, data_size);
        crc = crc16((n_id(w) + (n_size(w) << 8)) as u16, crc);
        if n_data(w) != crc as u32 { return false; }
        for i in 0..data_size { target[i] = rd(f, cand + 1 + i); }
        true
    }

    /// Knoten-Index des aktuellen Satzes (nur Test/Diagnose)
    pub fn node_of(&self, id: usize) -> Option<usize> {
        if self.registry[id] == NONE { None } else { Some(self.registry[id] as usize) }
    }

    pub fn is_consistent<F: Flash>(&self, f: &F) -> bool {
        for id in 0..N {
            if self.registry[id] != NONE {
                let n = self.registry[id] as usize;
                if n + n_size(rd(f, n)) as usize > self.tail || !node_is_consistent(f, n) { return false; }
            }
        }
        for p in self.free_space..self.tail {
            if rd(f, p) != ERASED_WORD { return false; }
        }
        true
    }

    pub fn count_valid_entries<F: Flash>(&self, f: &F) -> usize {
        let mut count = 0;
        for id in 1..N {
            if self.registry[id] != NONE {
                let n = self.registry[id] as usize;
                if n + n_size(rd(f, n)) as usize <= self.tail && node_is_consistent(f, n) { count += 1; }
            }
        }
        count
    }

    /// Beide Seiten belegt (Stromausfall im Seitentausch): die Seite mit mehr gueltigen Werten bleibt,
    /// bei Gleichstand die mit mehr freiem Platz (die verdichtete Kopie). Rueckgabe: die zu loeschende Seite (0/1).
    pub fn page_to_discard<F: Flash>(f: &F, words: usize) -> usize {
        let mut valid = [0usize; 2];
        let mut free_words = [0usize; 2];
        for i in 0..2 {
            let begin = if i == 1 { PAGE_1 } else { PAGE_0 };
            let mut page = EepromFs::<N>::new(0, 0);
            page.set_memory_to_existing_data(f, begin, begin + words);
            valid[i] = page.count_valid_entries(f);
            free_words[i] = page.get_remaining_space_words();
        }
        if valid[0] != valid[1] { return if valid[0] < valid[1] { 0 } else { 1 }; }
        #[cfg(not(feature = "mutant3"))]
        let lower = free_words[0] < free_words[1];
        #[cfg(feature = "mutant3")]
        let lower = free_words[0] <= free_words[1];
        if lower { 0 } else { 1 }
    }

    /// import_all_data: kopiert alle gueltigen Saetze von `source` (andere Seite) in diese Seite
    pub fn import_all_data<F: Flash>(&mut self, f: &mut F, source: &EepromFs<N>) -> Result<(), FlashError> {
        for id in 1..LOWEST_UNUSED_EEPROM_ID {
            if source.registry[id] == NONE { continue; }
            let cur = source.registry[id] as usize;
            let w = rd(f, cur);
            match n_size(w) {
                0 | 0xff => continue,
                1 => {
                    if !short_node_is_consistent(w) { continue; }
                    self.store_u8(f, n_id(w) as usize, (n_data(w) & 0xff) as u8)?;
                }
                s => {
                    let s = s as usize;
                    if cur + s > source.tail || !long_node_is_consistent(f, cur) { continue; }
                    self.store_words(f, n_id(w) as usize, s - 1, Src::Flash(cur + 1))?;
                }
            }
        }
        Ok(())
    }
}

/// `erase_sector` aus dem Firmware-Treiber: bereits geloeschte Seite wird nicht noch einmal geloescht.
pub fn erase_sector<F: Flash>(f: &mut F, sector: usize) -> Result<(), FlashError> {
    let base = if sector == 0 { PAGE_0 } else { PAGE_1 };
    if (0..PAGE_WORDS).all(|i| f.read(base + i) == ERASED_WORD) { return Ok(()); }
    f.erase_page(sector)
}

/// `file_system_page_swap`: die aktive Seite wird verdichtet auf die andere kopiert.
pub fn file_system_page_swap<F: Flash, const N: usize>(fs: &mut EepromFs<N>, f: &mut F) -> Result<bool, FlashError> {
    if fs.head == PAGE_1 {
        erase_sector(f, 0)?;
        let mut new_file = EepromFs::<N>::new(PAGE_0, PAGE_0 + PAGE_WORDS);
        new_file.import_all_data(f, fs)?;
        erase_sector(f, 1)?;
        Ok(fs.set_memory_to_existing_data(f, PAGE_0, PAGE_0 + PAGE_WORDS))
    } else {
        erase_sector(f, 1)?;
        let mut new_file = EepromFs::<N>::new(PAGE_1, PAGE_1 + PAGE_WORDS);
        new_file.import_all_data(f, fs)?;
        erase_sector(f, 0)?;
        Ok(fs.set_memory_to_existing_data(f, PAGE_1, PAGE_1 + PAGE_WORDS))
    }
}

/// Aufrufe des (hier nicht nachgebauten) Alt-Import-Pfades der allerersten Firmware.
/// `from_page_word`: Wortindex, ab dem die alten Daten stehen; `words`: Laenge.
pub trait LegacyImport<F: Flash, const N: usize> {
    /// false: der Aufrufer kann das alte Format nicht lesen; dann wird nichts geloescht, was solche Daten enthaelt
    fn can_import(&self) -> bool { true }
    /// Err: Schreibfehler; der Aufrufer laesst die alten Daten dann stehen (C++: ASSERT in FLASH_write, vor dem Loeschen)
    fn import(&mut self, fs: &mut EepromFs<N>, f: &mut F, from_word: usize, words: usize) -> Result<(), RecoverError>;
}
/// Nur fuer den Vergleich mit dem C++-Pruefstand: zaehlt den Aufruf und uebernimmt nichts (wie der dortige Stub). Die alten Daten
/// sind danach geloescht, deshalb nicht in der Firmware verwenden: dort gilt `ImportLegacy`.
pub struct NoLegacy(pub u32);
impl<F: Flash, const N: usize> LegacyImport<F, N> for NoLegacy {
    fn import(&mut self, _fs: &mut EepromFs<N>, _f: &mut F, _from: usize, _words: usize) -> Result<(), RecoverError> { self.0 += 1; Ok(()) }
}

/// Aufrufer ohne Parametertabelle: alte Daten unangetastet lassen (`RecoverError::LegacyData`).
pub struct RefuseLegacy;
impl<F: Flash, const N: usize> LegacyImport<F, N> for RefuseLegacy {
    fn can_import(&self) -> bool { false }
    fn import(&mut self, _fs: &mut EepromFs<N>, _f: &mut F, _from: usize, _words: usize) -> Result<(), RecoverError> { Ok(()) }
}

/// Enthaelt der Bereich hinter dem Statuswort Saetze? (Nur Nullen oder geloescht: leerer Speicher, etwa im Simulator.)
fn has_legacy_records<F: Flash>(f: &F, from: usize, words: usize) -> bool {
    (from + 1..from + words).any(|w| { let v = rd(f, w); v != 0 && v != ERASED_WORD })
}
/// Ohne Alt-Import: Seiten im alten Format erkennen, bevor etwas geloescht wird. Leere Seiten mit Statuswort 0 werden geloescht,
/// damit danach nur noch Zustaende des neuen Formats vorkommen.
fn refuse_legacy<F: Flash>(f: &mut F) -> Result<(), RecoverError> {
    // altes Layout im hinteren Teil von Seite 1 (0x080F8000), der Seitenanfang ist dann leer
    let tail = rd(f, 0xE000) & 0xffff == 0 && rd(f, PAGE_1) == ERASED_WORD && rd(f, PAGE_1 + 1) == ERASED_WORD;
    let first = [rd(f, PAGE_0) & 0xffff == 0, rd(f, PAGE_1) & 0xffff == 0];
    if (tail && has_legacy_records(f, 0xE000, 0x2000)) || (first[0] && has_legacy_records(f, PAGE_0, PAGE_WORDS))
        || (first[1] && has_legacy_records(f, PAGE_1, PAGE_WORDS)) { return Err(RecoverError::LegacyData); }
    if first[0] { erase_sector(f, 0)?; }
    if first[1] || tail { erase_sector(f, 1)?; }
    Ok(())
}

/// `recover_and_initialize_flash`: Start-Wiederherstellung in allen Zustaenden.
pub fn recover_and_initialize_flash<F: Flash, const N: usize, L: LegacyImport<F, N>>(
    fs: &mut EepromFs<N>, f: &mut F, legacy: &mut L,
) -> Result<(), RecoverError> {
    if !legacy.can_import() { refuse_legacy(f)?; }
    let lo16 = |f: &F, w: usize| rd(f, w) & 0xffff;
    // Stromausfall im Seitentausch: beide Seiten belegt (kein Alt-Layout)
    if rd(f, PAGE_0) != ERASED_WORD && rd(f, PAGE_1) != ERASED_WORD && lo16(f, PAGE_0) != 0 && lo16(f, PAGE_1) != 0 {
        let victim = EepromFs::<N>::page_to_discard(f, PAGE_WORDS);
        erase_sector(f, victim)?;
    }

    // altes Flash-Layout: Wort 0x080F8000 -> Wortindex 0xE000 (Seite 0 + 0x38000 Byte)
    if lo16(f, 0xE000) == 0 && rd(f, PAGE_1) == ERASED_WORD && rd(f, PAGE_1 + 1) == ERASED_WORD {
        erase_sector(f, 0)?;
        fs.set_memory_virgin(PAGE_0, PAGE_0 + PAGE_WORDS);
        legacy.import(fs, f, 0xE000, 0x2000)?;
        erase_sector(f, 1)?;
        return Ok(());
    } else if lo16(f, PAGE_0) == 0 {
        erase_sector(f, 1)?;
        fs.set_memory_virgin(PAGE_1, PAGE_1 + PAGE_WORDS);
        legacy.import(fs, f, PAGE_0, PAGE_WORDS)?;
        erase_sector(f, 0)?;
        return Ok(());
    } else if lo16(f, PAGE_1) == 0 {
        erase_sector(f, 0)?;
        fs.set_memory_virgin(PAGE_0, PAGE_0 + PAGE_WORDS);
        legacy.import(fs, f, PAGE_1, PAGE_WORDS)?;
        erase_sector(f, 1)?;
        return Ok(());
    } else if rd(f, PAGE_1) != ERASED_WORD {
        // Dateisystem auf Seite 1
        let success = fs.set_memory_to_existing_data(f, PAGE_1, PAGE_1 + PAGE_WORDS);
        if success {
            if fs.get_remaining_space_words() < (PAGE_WORDS - (PAGE_WORDS >> 2)) {
                file_system_page_swap(fs, f)?;
            }
            return Ok(());
        }
        // Seitentausch mit Kopie aller sauberen Saetze
        erase_sector(f, 0)?;
        let mut copy = EepromFs::<N>::new(PAGE_0, PAGE_0 + PAGE_WORDS);
        copy.import_all_data(f, fs)?;
        let _ = fs.set_memory_to_existing_data(f, PAGE_0, PAGE_0 + PAGE_WORDS); // muss jetzt stimmen
        erase_sector(f, 1)?;
    } else if rd(f, PAGE_0) != ERASED_WORD {
        // Dateisystem auf Seite 0
        let success = fs.set_memory_to_existing_data(f, PAGE_0, PAGE_0 + PAGE_WORDS);
        if success {
            if fs.get_remaining_space_words() < (PAGE_WORDS - (PAGE_WORDS >> 2)) {
                file_system_page_swap(fs, f)?;
            }
            return Ok(());
        }
        erase_sector(f, 1)?;
        let mut copy = EepromFs::<N>::new(PAGE_1, PAGE_1 + PAGE_WORDS);
        copy.import_all_data(f, fs)?;
        let _ = fs.set_memory_to_existing_data(f, PAGE_1, PAGE_1 + PAGE_WORDS);
        erase_sector(f, 0)?;
    } else {
        // jungfraeulicher Start
        erase_sector(f, 0)?;
        erase_sector(f, 1)?;
        fs.set_memory_virgin(PAGE_0, PAGE_0 + PAGE_WORDS);
    }
    Ok(())
}
