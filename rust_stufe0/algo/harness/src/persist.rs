//! Prueft Persistent_Data (CRC16, flexible_log_file, EEPROM_file_system) gegen die C++-Originale (nur Ganzzahlen, Host).
use super::Rng;
use larus_algo::persistent::*;

extern "C" {
    fn p_crc16(i: u16, c: u16) -> u16;
    fn p_crc_bytes(p: *const u8, n: u32) -> u16;
    fn p_crc_halves(p: *const u16, n: u32) -> u16;
    fn p_append(t: u32, d: *mut u32, n: u32, out: *mut u32) -> u32;
    fn p_verify(b: u32) -> u32;
    fn p_verify_ext(r: u32, i: u32, s: u32) -> u32;
    fn p_eeprom(ops: *const u32, n: u32, res: *mut u32, img0: *mut u32, img3: *mut u32) -> u32;
}

fn xs(s: &mut u32) -> u32 { *s ^= *s << 13; *s ^= *s >> 17; *s ^= *s << 5; *s }

fn rust_eeprom(ops: &[u32]) -> (Vec<u32>, Vec<u32>, Vec<u32>) {
    let mut img0 = vec![0xffff_ffffu32; 128];
    let mut img3 = vec![0xffff_ffffu32; 64];
    let mut res: Vec<u32> = vec![];
    type Fs = EepromFs<32>;
    let mut fsx = [Fs::new(0, 0), Fs::new(64, 128)];
    fsx[0].initialize_memory_area(&mut img0, 0, 64);
    fsx[1].initialize_memory_area(&mut img0, 64, 128);
    for k in 0..ops.len() / 4 {
        let (op, a, b, c) = (ops[4 * k], ops[4 * k + 1], ops[4 * k + 2], ops[4 * k + 3]);
        let sel = (a & 1) as usize;
        let base = if sel == 1 { 64usize } else { 0 };
        match op {
            0 => { let id = (1 + b % 31) as usize; let r = fsx[sel].store_data_u8(&mut img0, id, (c & 0xff) as u8); res.push(r.is_some() as u32); }
            1 => {
                let id = (1 + b % 31) as usize; let n = (1 + (c >> 24) % 6) as usize; let mut s = c | 1;
                let d: Vec<u32> = (0..n).map(|_| xs(&mut s)).collect();
                let r = fsx[sel].store_data_words(&mut img0, id, &d);
                res.push(r.is_some() as u32);
                res.push(match r { Some(nd) => (nd - base) as u32, None => 0xffff_ffff });
            }
            2 => { let id = (1 + b % 31) as usize; match fsx[sel].retrieve_u8(&img0, id) { Some((_, v)) => { res.push(1); res.push(v as u32); } None => { res.push(0); res.push(0); } } }
            3 => {
                let id = (1 + b % 31) as usize; let n = (1 + (c >> 24) % 6) as usize; let mut t = [0u32; 8];
                let ok = fsx[sel].retrieve_words(&img0, id, n, &mut t);
                res.push(ok as u32); for i in 0..n { res.push(t[i]); }
            }
            4 => { let i = ((a >> 1) % 128) as usize; img0[i] ^= b; }
            5 => { fsx[sel] = Fs::new(0, 0); let r = fsx[sel].set_memory_to_existing_data(&img0, base, base + 64); res.push(r as u32); }
            6 => {
                res.push(fsx[sel].is_consistent(&img0) as u32);
                res.push(fsx[sel].count_valid_entries(&img0) as u32);
                res.push(fsx[sel].get_remaining_space_words() as u32);
                res.push(fsx[sel].get_size_bytes() as u32);
            }
            7 => {
                let tmp: Vec<u32> = img0[base..base + 64].to_vec();
                let mut s = Fs::new(0, 0); s.set_memory_to_existing_data(&tmp, 0, 64);
                let mut t = Fs::new(0, 0); t.initialize_memory_area(&mut img3, 0, 64);
                t.import_all_data(&mut img3, &s, &tmp, 32);
                res.push(t.get_size_bytes() as u32); res.push(t.is_consistent(&img3) as u32);
            }
            8 => res.push(Fs::page_to_discard(&img0, 0, 64, 64) as u32),
            9 => fsx[sel].initialize_memory_area(&mut img0, base, base + 64),
            _ => {}
        }
    }
    (res, img0, img3)
}

pub fn run(rng: &mut Rng) -> (u64, u64) {
    let mut acc = Acc { n: 0, bad: 0, first: None };
    // --- CRC16 ---
    for _ in 0..200000 {
        let (i, c) = (rng.next() as u16, rng.next() as u16);
        let r = unsafe { p_crc16(i, c) };
        acc.rec(crc16(i, c) == r, || format!("crc16 in={i:#x} crc={c:#x}"));
    }
    for _ in 0..5000 {
        let len = (rng.next() % 200) as usize;
        let bytes: Vec<u8> = (0..len).map(|_| rng.next() as u8).collect();
        let halves: Vec<u16> = (0..len).map(|_| rng.next() as u16).collect();
        let r1 = unsafe { p_crc_bytes(bytes.as_ptr(), len as u32) };
        let r2 = unsafe { p_crc_halves(halves.as_ptr(), len as u32) };
        acc.rec(crc16_blockcheck_bytes(&bytes) == r1, || format!("crc_bytes len={len}"));
        acc.rec(crc16_blockcheck(&halves) == r2, || format!("crc_halves len={len}"));
    }
    // --- flexible_log_file ---
    for _ in 0..20000 {
        let t = match rng.next() % 4 { 0 => (rng.next() % 256) as u32, 1 => 255, 2 => 254, _ => [1, 10, 11, 12, 13, 14, 15, 20, 21, 30, 31, 32, 35, 40, 41, 42, 43][(rng.next() % 17) as usize] };
        // Typen > 255 gibt es im C++ nicht (Aufzaehlungstyp, Wertebereich 0..255)
        let n = match rng.next() % 5 { 0 => 0, 1 => 254, 2 => 255, 3 => 256, _ => (rng.next() % 40) as usize };
        let mut data: Vec<u32> = (0..n.max(1)).map(|_| rng.next() as u32).collect();
        let mut out = vec![0u32; n + 8];
        let w = unsafe { p_append(t, data.as_mut_ptr(), n as u32, out.as_mut_ptr()) } as usize;
        let mut mine = vec![];
        append_record(t, &data[..n], &mut mine);
        acc.rec(mine.len() == w && mine[..] == out[..w], || format!("append_record type={t} n={n}"));
        // Verifikation: gueltiger Kopf, verfaelschter Kopf
        let head = mine[0];
        for h in [head, head ^ (1 << (rng.next() % 32)), rng.next() as u32] {
            let (a, b) = (verify_record_get_size(h), unsafe { p_verify(h) });
            acc.rec(a == b, || format!("verify {h:#x}: rust {a} c++ {b}"));
        }
        if mine.len() >= 3 {
            for (r, i, s) in [(mine[0], mine[1], mine[2]), (mine[0] ^ 0x10000, mine[1], mine[2]), (rng.next() as u32, rng.next() as u32, rng.next() as u32)] {
                let (a, b) = (verify_extended_record_get_size(r, i, s), unsafe { p_verify_ext(r, i, s) });
                acc.rec(a == b, || format!("verify_ext {r:#x} {i:#x} {s:#x}: rust {a} c++ {b}"));
            }
        }
    }
    // --- EEPROM_file_system ---
    for sc in 0..6000 {
        let nops = 10 + (rng.next() % 90) as usize;
        let mut ops: Vec<u32> = vec![];
        let id_pool = 1 + (rng.next() % 6) as u32;
        for _ in 0..nops {
            let r = rng.next() % 100;
            let op = match r { 0..=29 => 0, 30..=54 => 1, 55..=64 => 2, 65..=74 => 3, 75..=79 => 4, 80..=85 => 5, 86..=89 => 6, 90..=93 => 7, 94..=96 => 8, _ => 9 };
            let sel = (rng.next() & 1) as u32;
            let mut a = sel | (((rng.next() % 128) as u32) << 1);
            let b = match op { 4 => { let m = rng.next() as u32; match rng.next() % 3 { 0 => 1 << (rng.next() % 32), 1 => m, _ => 0xffff_ffff } }, _ => (rng.next() as u32 % id_pool) };
            let c = rng.next() as u32;
            if op == 4 && rng.next() % 2 == 0 { a = sel | (((rng.next() % 64) as u32 + 64 * sel as u64 as u32) % 128) << 1; }
            ops.extend([op as u32, a, b, c]);
            if op == 9 {
                // initialize_memory_area laesst die registry stehen (Zeiger auf geloeschte Knoten): danach immer neu einhaengen
                ops.extend([5u32, sel, 0, 0]);
            }
            if op == 4 {
                // Nach einer Verfaelschung muss neu eingehaengt werden (wie nach Stromausfall + Neustart):
                // ein bereits registrierter Knoten mit size 0 wuerde im Original (unsigned (0-1)*2) ueber den Speicher hinauslesen.
                ops.extend([5u32, 0, 0, 0, 5, 1, 0, 0]);
            }
        }
        let (rres, rimg0, rimg3) = rust_eeprom(&ops);
        let mut res = vec![0u32; 4000];
        let mut img0 = vec![0xffff_ffffu32; 128 + 300];
        let mut img3 = vec![0xffff_ffffu32; 64 + 300];
        let nr = unsafe { p_eeprom(ops.as_ptr(), (ops.len() / 4) as u32, res.as_mut_ptr(), img0.as_mut_ptr(), img3.as_mut_ptr()) } as usize;
        let ok = rres.len() == nr && rres[..] == res[..nr] && rimg0[..] == img0[..128] && rimg3[..] == img3[..64];
        acc.rec(ok, || {
            let idx = (0..rres.len().min(nr)).find(|&i| rres[i] != res[i]);
            format!("eeprom sc={sc} nres rust={} c++={} erste abw. res-index {:?} img0gleich={} img3gleich={} ops={:?}", rres.len(), nr, idx, rimg0[..] == img0[..128], rimg3[..] == img3[..64], &ops[..ops.len().min(60)])
        });
    }
    if let Some(f) = &acc.first { println!("    erstes Beispiel: {}", &f[..f.len().min(600)]); }
    (acc.n, acc.bad)
}
struct Acc { n: u64, bad: u64, first: Option<String> }
impl Acc {
    fn rec(&mut self, ok: bool, f: impl FnOnce() -> String) {
        self.n += 1;
        if !ok { self.bad += 1; if self.first.is_none() { self.first = Some(f()); } }
    }
}
