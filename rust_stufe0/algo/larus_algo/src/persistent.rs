//! Portierung von `Persistent_Data`: CRC16 (Tabelle aus CRC16_table.cpp), flexible_log_file (Satzformat mit CRC),
//! und das EEPROM-Dateisystem `EEPROM_file_system` (persistent_data_file.h) ueber ein Wortabbild (`&mut [u32]`) statt Zeigern.
//! Abgeleitet von Code von Dr. Klaus Schaefer (GPL-3.0); diese Bearbeitung GPL-3.0-or-later, nur lokal.
//! Reines Ganzzahl-Verhalten; Formate (Knoten, CRC, Satzkopf) bytegenau wie im C++.

include!("crc16_table.rs");

/// CRC16( input, crc ): nur das niederwertige Byte von `input` wird benutzt (Original: uint8_t-Cast)
#[inline]
pub fn crc16(input: u16, crc: u16) -> u16 {
    let carry = ((crc >> 8) ^ input) as u8;
    ((crc as u32) << 8 ^ CRC_TABLE[carry as usize] as u32) as u16
}
pub fn crc16_blockcheck_bytes(input: &[u8]) -> u16 {
    let mut crc = 0u16;
    for &b in input { crc = crc16(b as u16, crc); }
    crc
}
pub fn crc16_blockcheck(input: &[u16]) -> u16 {
    let mut crc = 0u16;
    for &h in input { crc = crc16(h, crc); }
    crc
}

// ---------------- flexible_log_file ----------------
pub const CRC_SEED: u16 = 0xfff1;

/// Entspricht `flexible_log_file_t::append_record`: liefert die geschriebenen 32-Bit-Woerter (Kopf + Daten).
pub fn append_record(rtype: u32, data: &[u32], out: &mut alloc::vec::Vec<u32>) {
    let data_size_words = data.len() as u32;
    if rtype > 254 || data_size_words > 254 {
        let mut block_identifier: u32 = 0x0000ffff;
        let long_identifier: u32 = rtype;
        let long_size: u32 = data_size_words + 3;
        let mut crc = crc16(long_identifier as u16, CRC_SEED) as u32;
        crc = crc16((long_identifier >> 16) as u16, crc as u16) as u32;
        crc = crc16(long_size as u16, crc as u16) as u32;
        crc = crc16((long_size >> 16) as u16, crc as u16) as u32;
        block_identifier |= crc << 16;
        out.push(block_identifier);
        out.push(long_identifier);
        out.push(long_size);
        out.extend_from_slice(data);
    } else {
        let mut block_identifier: u32 = rtype;
        let size = data_size_words + 1;
        block_identifier |= size << 8;
        let crc = crc16(block_identifier as u16, CRC_SEED) as u32;
        block_identifier |= crc << 16;
        out.push(block_identifier);
        out.extend_from_slice(data);
    }
}

pub fn verify_record_get_size(block_identifier: u32) -> u32 {
    let rtype = block_identifier & 0xff;
    let size = (block_identifier & 0xff00) >> 8;
    let info = ((size << 8) | rtype) as u16;
    if rtype == 255 && size == 255 { return 255; }
    let crc_computed = crc16(info, CRC_SEED) as u32;
    if crc_computed != block_identifier >> 16 { 0 } else { size.wrapping_sub(1) }
}

pub fn verify_extended_record_get_size(record: u32, extended_id: u32, extended_size: u32) -> u32 {
    let mut crc = crc16(extended_id as u16, CRC_SEED);
    crc = crc16((extended_id >> 16) as u16, crc);
    crc = crc16(extended_size as u16, crc);
    crc = crc16((extended_size >> 16) as u16, crc);
    if (record & 0xffff) != 0xffff || crc as u32 != record >> 16 { 0 } else { extended_size.wrapping_sub(3) }
}

// ---------------- EEPROM_file_system ----------------
pub const ERASED_FLASH_BYTE: u32 = 0xff;
const ERASED_WORD: u32 = 0xffff_ffff;

// Knoten = 1 Wort (little endian): id = Byte 0, size = Byte 1, data = Bytes 2-3
#[inline] fn n_id(w: u32) -> u32 { w & 0xff }
#[inline] fn n_size(w: u32) -> u32 { (w >> 8) & 0xff }
#[inline] fn n_data(w: u32) -> u32 { w >> 16 }
#[inline] fn mk_node(id: u32, size: u32, data: u32) -> u32 { (id & 0xff) | ((size & 0xff) << 8) | ((data & 0xffff) << 16) }

/// Lesezugriff mit "Speicher dahinter ist gelöscht"-Annahme (das C++ liest bei kaputten Knoten ueber das Ende hinaus)
#[inline] fn rd(img: &[u32], i: usize) -> u32 { img.get(i).copied().unwrap_or(ERASED_WORD) }

#[derive(Clone, Debug)]
pub struct EepromFs<const SIZE: usize> {
    head: usize,
    free_space: usize,
    tail: usize,
    registry: [Option<usize>; SIZE],
}

impl<const SIZE: usize> EepromFs<SIZE> {
    pub fn new(begin: usize, behind_end: usize) -> Self {
        EepromFs { head: begin, free_space: begin, tail: behind_end, registry: [None; SIZE] }
    }
    pub fn get_remaining_space_words(&self) -> usize { self.tail.wrapping_sub(self.free_space) }
    pub fn head(&self) -> usize { self.head }
    pub fn get_size_bytes(&self) -> usize { (self.free_space - self.head) * 4 }

    pub fn initialize_memory_area(&mut self, img: &mut [u32], begin: usize, behind_end: usize) {
        self.head = begin;
        self.tail = behind_end;
        self.free_space = self.head;
        for i in self.head..self.tail { img[i] = ERASED_WORD; }
    }
    pub fn set_memory_virgin(&mut self, begin: usize, behind_end: usize) {
        self.head = begin;
        self.tail = behind_end;
        self.free_space = self.head;
        self.registry = [None; SIZE];
    }

    fn next(img: &[u32], node: usize) -> usize { node + n_size(rd(img, node)) as usize }

    pub fn setup_registry(&mut self, img: &[u32]) {
        let mut node = self.head;
        while node < self.tail {
            let w = rd(img, node);
            let sz = n_size(w);
            if sz == 0 || sz == ERASED_FLASH_BYTE { break; }
            let id = n_id(w) as usize;
            let nxt = node + sz as usize;
            if id >= SIZE { node = nxt; continue; }
            if self.registry[id].is_some() && (nxt > self.tail || (!cfg!(feature = "mutant12") && !self.node_is_consistent(img, node))) { node = nxt; continue; }
            self.registry[id] = Some(node);
            node = nxt;
        }
    }

    pub fn set_memory_to_existing_data(&mut self, img: &[u32], begin: usize, behind_end: usize) -> bool {
        self.head = begin;
        self.tail = behind_end;
        self.registry = [None; SIZE];
        self.setup_registry(img);
        self.free_space = self.find_current_free_space(img);
        self.is_consistent(img)
    }

    fn find_current_free_space(&self, img: &[u32]) -> usize {
        let mut work = self.head;
        while work < self.tail {
            let sz = n_size(rd(img, work));
            if sz == 0xff || sz == 0x00 { break; }
            work += sz as usize;
        }
        if work > self.tail { work = self.tail; }
        work
    }

    fn halves(img: &[u32], first_word: usize, n_halves: usize) -> alloc::vec::Vec<u16> {
        let mut v = alloc::vec::Vec::with_capacity(n_halves);
        for k in 0..n_halves {
            let w = rd(img, first_word + k / 2);
            v.push(if k % 2 == 0 { w as u16 } else { (w >> 16) as u16 });
        }
        v
    }

    /// find_data_node
    pub fn find_data_node(&self, img: &[u32], id: usize, data_size: usize) -> Option<usize> {
        let size_including_node = data_size + 1;
        let cand = self.registry[id]?;
        let w = rd(img, cand);
        if size_including_node != n_size(w) as usize { return None; }
        let mut crc = crc16_blockcheck(&Self::halves(img, cand + 1, data_size * 2));
        let protected = (n_id(w) + (n_size(w) << 8)) as u16;
        crc = crc16(protected, crc);
        if n_data(w) == crc as u32 { Some(cand) } else { None }
    }

    /// store_data fuer Wortdaten (data_size_words >= 1)
    pub fn store_data_words(&mut self, img: &mut [u32], id: usize, data: &[u32]) -> Option<usize> {
        let n = data.len();
        if let Some(node) = self.find_data_node(img, id, n) {
            if (0..n).all(|i| rd(img, node + 1 + i) == data[i]) { return Some(node); }
        }
        let node = self.free_space;
        if node + n + 1 >= self.tail { return None; }
        let size = ((n + 1) as u8) as u32; // (int8_t)(data_size_words + 1)
        let mut halves = alloc::vec::Vec::with_capacity(n * 2);
        for &w in data { halves.push(w as u16); halves.push((w >> 16) as u16); }
        let crc = crc16_blockcheck(&halves);
        let protected = (id as u32 + (size << 8)) as u16;
        let d = crc16(protected, crc) as u32;
        img[node] = mk_node(id as u32, size, d);
        for i in 0..n { img[node + 1 + i] = data[i]; }
        self.registry[id] = Some(node);
        self.free_space += n + 1;
        Some(node)
    }

    /// store_data fuer 8-Bit-Direktdaten
    pub fn store_data_u8(&mut self, img: &mut [u32], id: usize, value: u8) -> Option<usize> {
        if let Some((node, read)) = self.retrieve_u8(img, id) {
            if read == value { return Some(node); }
        }
        let node = self.free_space;
        if node + 1 >= self.tail { return None; }
        let w = Self::pack(id as u32, 1, value);
        img[node] = w;
        self.registry[id] = Some(node);
        self.free_space += 1;
        Some(node)
    }

    fn pack(id: u32, size: u32, datum: u8) -> u32 {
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
        crc = (crc ^ (crc >> 8)) & if cfg!(feature = "mutant11") { 0x7f } else { 0xff };
        (n_data(w) >> 8) == crc
    }

    fn long_node_is_consistent(img: &[u32], node: usize) -> bool {
        let w = rd(img, node);
        let nh = (n_size(w) as usize).wrapping_sub(1).wrapping_mul(2);
        // work->size == 0 gaebe im Original eine riesige Laenge; Knoten mit size 0 werden nie so geprueft
        let nh = nh.min(2 * 256);
        let mut crc = crc16_blockcheck(&Self::halves(img, node + 1, nh)) as u32;
        let protected = n_id(w) + (n_size(w) << 8);
        crc = crc16(protected as u16, crc as u16) as u32;
        n_data(w) == crc
    }

    pub fn node_is_consistent(&self, img: &[u32], node: usize) -> bool {
        let w = rd(img, node);
        if n_size(w) == 1 { Self::short_node_is_consistent(w) } else { Self::long_node_is_consistent(img, node) }
    }

    pub fn retrieve_words(&self, img: &[u32], id: usize, data_size: usize, target: &mut [u32]) -> bool {
        let Some(cand) = self.registry[id] else { return false };
        let w = rd(img, cand);
        if data_size + 1 != n_size(w) as usize { return false; }
        let mut crc = crc16_blockcheck(&Self::halves(img, cand + 1, data_size * 2));
        let protected = (n_id(w) + (n_size(w) << 8)) as u16;
        crc = crc16(protected, crc);
        if n_data(w) != crc as u32 { return false; }
        for i in 0..data_size { target[i] = rd(img, cand + 1 + i); }
        true
    }

    pub fn retrieve_u8(&self, img: &[u32], id: usize) -> Option<(usize, u8)> {
        let node = self.registry[id]?;
        let w = rd(img, node);
        if n_size(w) != 1 { return None; }
        if !Self::short_node_is_consistent(w) { return None; }
        Some((node, (n_data(w) & 0xff) as u8))
    }

    pub fn is_consistent(&self, img: &[u32]) -> bool {
        for id in 0..SIZE {
            if let Some(n) = self.registry[id] {
                if Self::next(img, n) > self.tail || !self.node_is_consistent(img, n) { return false; }
            }
        }
        for p in self.free_space..self.tail {
            if rd(img, p) != ERASED_WORD { return false; }
        }
        true
    }

    pub fn count_valid_entries(&self, img: &[u32]) -> usize {
        let mut count = 0;
        for id in 1..SIZE {
            if let Some(n) = self.registry[id] {
                if Self::next(img, n) <= self.tail && self.node_is_consistent(img, n) { count += 1; }
            }
        }
        count
    }

    /// page_to_discard(page_0, page_1, words) mit beiden Seiten als Teile desselben Abbilds
    pub fn page_to_discard(img: &[u32], page0: usize, page1: usize, words: usize) -> usize {
        let mut valid = [0usize; 2];
        let mut free_words = [0usize; 2];
        for i in 0..2 {
            let begin = if i == 1 { page1 } else { page0 };
            let mut page = EepromFs::<SIZE>::new(0, 0);
            page.set_memory_to_existing_data(img, begin, begin + words);
            valid[i] = page.count_valid_entries(img);
            free_words[i] = page.get_remaining_space_words();
        }
        if valid[0] != valid[1] { return if valid[0] < valid[1] { 0 } else { 1 }; }
        if (if cfg!(feature = "mutant13") { free_words[0] <= free_words[1] } else { free_words[0] < free_words[1] }) { 0 } else { 1 }
    }

    /// import_all_data: `source` und `target_img` sind getrennte Abbilder; ids < `lowest_unused`
    pub fn import_all_data(&mut self, target_img: &mut [u32], source: &EepromFs<SIZE>, source_img: &[u32], lowest_unused: usize) {
        for id in 1..lowest_unused {
            let Some(cur) = source.registry[id] else { continue };
            let w = rd(source_img, cur);
            match n_size(w) {
                0 | 0xff => continue,
                1 => {
                    if !Self::short_node_is_consistent(w) { continue; }
                    self.store_data_u8(target_img, n_id(w) as usize, (n_data(w) & 0xff) as u8);
                }
                s => {
                    if cur + s as usize > source.tail || !Self::long_node_is_consistent(source_img, cur) { continue; }
                    let data: alloc::vec::Vec<u32> = (0..(s as usize - 1)).map(|i| rd(source_img, cur + 1 + i)).collect();
                    self.store_data_words(target_img, n_id(w) as usize, &data);
                }
            }
        }
    }

    pub fn set_free_space(&mut self, img: &[u32]) { self.free_space = self.find_current_free_space(img); }
}
