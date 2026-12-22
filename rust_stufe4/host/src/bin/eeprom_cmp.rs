//! Differenzpruefstand EEPROM-Emulation: fuehrt dasselbe Befehlsskript aus wie die C++-Referenz (ref/eeprom_ref.cpp)
//! und gibt Zeile fuer Zeile dasselbe Format aus. `gen KIND SEED` erzeugt Skripte, `run` fuehrt sie aus.
use larus_eeprom::*;
use std::io::{BufRead, Write};

const N: usize = LOWEST_UNUSED_EEPROM_ID;

struct Sim {
    mem: Vec<u32>,
    ops: i64,
    cut_at: i64,
    style: u32,
    rng: u32,
}
impl Sim {
    fn rnd(&mut self) -> u32 { let mut x = self.rng; x ^= x << 13; x ^= x >> 17; x ^= x << 5; self.rng = x; x }
}
impl Flash for Sim {
    fn read(&self, w: usize) -> u32 { self.mem[w] }
    fn program(&mut self, w: usize, v: u32) -> Result<(), FlashError> {
        let o = self.ops; self.ops += 1;
        if o == self.cut_at { return Err(FlashError); }
        self.mem[w] &= v;
        Ok(())
    }
    fn erase_page(&mut self, page: usize) -> Result<(), FlashError> {
        let base = if page == 1 { PAGE_1 } else { PAGE_0 };
        let o = self.ops; self.ops += 1;
        if o == self.cut_at {
            if self.style == 1 { for i in 0..PAGE_WORDS / 2 { self.mem[base + i] = 0xffff_ffff; } }
            else if self.style == 2 {
                for i in 0..PAGE_WORDS { if self.mem[base + i] != 0xffff_ffff { let r = self.rnd(); self.mem[base + i] |= r; } }
            }
            return Err(FlashError);
        }
        for i in 0..PAGE_WORDS { self.mem[base + i] = 0xffff_ffff; }
        Ok(())
    }
}

fn hash(m: &[u32]) -> u64 {
    let mut h: u64 = 1469598103934665603;
    for w in m { for b in w.to_le_bytes() { h ^= b as u64; h = h.wrapping_mul(1099511628211); } }
    h
}

fn run() {
    let mut sim = Sim { mem: vec![0xffff_ffff; FLASH_WORDS], ops: 0, cut_at: -1, style: 0, rng: 1 };
    let mut saved = [vec![0u32; FLASH_WORDS], vec![0u32; FLASH_WORDS]];
    let mut fs = EepromFs::<N>::new(0, 0);
    let mut leg = NoLegacy(0);
    let out = std::io::stdout();
    let mut out = std::io::BufWriter::new(out.lock());
    let stdin = std::io::stdin();
    for line in stdin.lock().lines() {
        let line = line.unwrap();
        let mut it = line.split_whitespace();
        let Some(c) = it.next() else { continue };
        let args: Vec<u64> = it.map(|t| if let Some(h) = t.strip_prefix("0x") { u64::from_str_radix(h, 16).unwrap() } else { t.parse().unwrap() }).collect();
        let arg = |i: usize| args.get(i).copied().unwrap_or(0);
        let status = |out: &mut dyn Write, tag: &str, ret: i32, fs: &EepromFs<N>, sim: &Sim, leg: &NoLegacy| {
            let (head, rem) = if fs.in_use() { (fs.head() as i64, fs.get_remaining_space_words() as i64) } else { (-1, -1) };
            writeln!(out, "{} ret={} rem={} head={} leg={} hash={:016x}", tag, ret, rem, head, leg.0, hash(&sim.mem)).unwrap();
        };
        // Ergebnis der Operation; Err = Stromausfall
        let vorher = fs.clone();
        let res: Result<(), RecoverError> = (|| {
            match c {
                "V" => {
                    for w in sim.mem.iter_mut() { *w = 0xffff_ffff; }
                    fs = EepromFs::<N>::new(0, 0);
                    let b = if arg(0) != 0 { PAGE_1 } else { PAGE_0 };
                    fs.set_memory_virgin(b, b + PAGE_WORDS);
                    status(&mut out, "V", 0, &fs, &sim, &leg);
                }
                "I" => {
                    let b = if arg(0) != 0 { PAGE_1 } else { PAGE_0 };
                    let r = fs.set_memory_to_existing_data(&sim, b, b + PAGE_WORDS);
                    status(&mut out, "I", r as i32, &fs, &sim, &leg);
                }
                "S" => {
                    let id = arg(0) as usize; let n = arg(1) as usize;
                    let v: Vec<u32> = (0..n).map(|i| arg(2 + i) as u32).collect();
                    let r = fs.store_slice(&mut sim, id, &v)?;
                    status(&mut out, "S", r as i32, &fs, &sim, &leg);
                }
                "B" => {
                    let r = fs.store_u8(&mut sim, arg(0) as usize, arg(1) as u8)?;
                    status(&mut out, "B", r as i32, &fs, &sim, &leg);
                }
                "P" => {
                    let r = file_system_page_swap(&mut fs, &mut sim)?;
                    status(&mut out, "P", r as i32, &fs, &sim, &leg);
                }
                "R" => {
                    fs = EepromFs::<N>::new(0, 0);
                    recover_and_initialize_flash(&mut fs, &mut sim, &mut leg)?;
                    status(&mut out, "R", 0, &fs, &sim, &leg);
                }
                "C" => { sim.ops = 0; sim.cut_at = arg(0) as i64; sim.style = arg(1) as u32; sim.rng = arg(2) as u32; status(&mut out, "C", 0, &fs, &sim, &leg); }
                "X" => { sim.cut_at = -1; status(&mut out, "X", 0, &fs, &sim, &leg); }
                "W" => { sim.mem[arg(0) as usize] = arg(1) as u32; status(&mut out, "W", 0, &fs, &sim, &leg); }
                "E" => { let b = if arg(0) != 0 { PAGE_1 } else { PAGE_0 }; for i in 0..PAGE_WORDS { sim.mem[b + i] = 0xffff_ffff; } status(&mut out, "E", 0, &fs, &sim, &leg); }
                "K" => { saved[arg(0) as usize].copy_from_slice(&sim.mem); status(&mut out, "K", 0, &fs, &sim, &leg); }
                "L" => { sim.mem.copy_from_slice(&saved[arg(0) as usize]); status(&mut out, "L", 0, &fs, &sim, &leg); }
                "Q" => {
                    let id = arg(0) as usize; let n = arg(1) as usize;
                    let mut v = vec![0u32; n + 1];
                    let r = fs.retrieve_words(&sim, id, n, &mut v);
                    write!(out, "Q id={} ret={}", id, r as i32).unwrap();
                    if r { for i in 0..n { write!(out, " {:08x}", v[i]).unwrap(); } }
                    writeln!(out).unwrap();
                }
                "Y" => {
                    let id = arg(0) as usize;
                    let r = fs.retrieve_u8(&sim, id);
                    writeln!(out, "Y id={} ret={} v={}", id, r.is_some() as i32, r.map(|x| x.1).unwrap_or(0)).unwrap();
                }
                "A" => {
                    write!(out, "A").unwrap();
                    if fs.in_use() { for id in 1..N { if let Some(n) = fs.node_of(id) { write!(out, " {}:{}", id, n).unwrap(); } } }
                    writeln!(out).unwrap();
                }
                "Z" => {
                    if fs.in_use() { writeln!(out, "Z consistent={} count={}", fs.is_consistent(&sim) as i32, fs.count_valid_entries(&sim)).unwrap(); }
                    else { writeln!(out, "Z consistent=-1 count=0").unwrap(); }
                }
                _ => panic!("unknown {}", c),
            }
            Ok(())
        })();
        // Stromausfall mitten im Speichern: das RAM-Abbild spielt keine Rolle mehr, die C++-Referenz meldet den Stand davor
        if res.is_err() && (c == "S" || c == "B") { fs = vorher; }
        if res.is_err() { sim.cut_at = -1; status(&mut out, "CUT", 0, &fs, &sim, &leg); }
    }
}

// ---------------- Skript-Erzeuger ----------------
struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 { self.0 ^= self.0 << 13; self.0 ^= self.0 >> 7; self.0 ^= self.0 << 17; self.0 }
    fn below(&mut self, n: u64) -> u64 { self.next() % n }
}

fn make_value(id: u32, gen: u32) -> Vec<u32> {
    if id % 3 == 0 { vec![(id + gen) & 0xff] } else {
        let len = if id % 3 == 1 { 1 } else { 5 };
        (0..len).map(|i| 0x4000_0000 + id * 0x1000 + gen * 0x10 + i).collect()
    }
}
fn store_line(id: u32, v: &[u32]) -> String {
    if v.len() == 1 && v[0] < 0x100 && id % 3 == 0 { format!("B {} {}", id, v[0]) }
    else { let mut s = format!("S {} {}", id, v.len()); for w in v { s += &format!(" {}", w); } s }
}

fn gen_swapcut(recovery: bool, gens: u32) {
    // wie tests/eeprom_power_cut: gefuellt, Seitentausch an jeder Stelle unterbrochen, Neustart, ggf. zweiter Ausfall im Neustart
    for page in 0..2u32 {
        println!("V {}", page);
        for gen in 0..gens { let mut id = 1; while (id as usize) < N { let v = make_value(id, gen); println!("{}", store_line(id, &v)); id += 2; } }
        println!("K 0\nI {}\nP\nR\nA\nZ", page);
        // Anzahl Operationen eines Tauschs ist im Skript nicht bekannt: feste Obergrenze, Rest wirkungslos
        for style in 0..3 {
            for first in 0..140u32 {
                println!("L 0\nI {}\nC {} {} {}\nP\nX", page, first, style, 7 + first);
                if !recovery { println!("R\nA\nZ"); continue; }
                println!("K 1");
                for second in (0..30u32).chain((30..160u32).step_by(6)) {
                    println!("L 1\nC {} {} {}\nR\nX\nR\nA\nZ", second, style, 99 + second);
                }
            }
        }
    }
}

fn gen_random(seed: u64, steps: u32, big: bool) {
    let mut r = Rng(seed.wrapping_mul(0x9E3779B97F4A7C15) | 1);
    println!("V {}", r.below(2));
    let vals = [1u32, 0xffff_ffff, 0, 0x1234_5678, 0xdead_beef];
    for _ in 0..steps {
        let k = r.below(100);
        let id = 1 + r.below((N - 1) as u64) as u32;
        let cut = r.below(100) < 8;
        if cut {
            let lim = if r.below(4) == 0 { 400 } else { 8 }; let n = r.below(lim);
            println!("C {} {} {}", n, r.below(3), 1 + r.below(1000));
        }
        match k {
            0..=44 => {
                let n = if big && r.below(6) == 0 { 1 + r.below(254) } else { 1 + r.below(6) } as usize;
                let mut s = format!("S {} {}", id, n);
                for _ in 0..n { s += &format!(" {}", vals[r.below(5) as usize] ^ (r.below(3) as u32)); }
                println!("{}", s);
            }
            45..=64 => println!("B {} {}", id, r.below(5)),
            65..=69 => println!("P"),
            70..=74 => println!("R"),
            75..=79 => { println!("I {}", r.below(2)); }
            80..=84 => {
                // Fehlerinjektion: Wort im belegten Bereich veraendern (Bitflip) oder Muell schreiben
                let page = r.below(2) as usize * PAGE_WORDS;
                let idx = page + r.below(if big { 6000 } else { 300 }) as usize;
                let v = match r.below(3) { 0 => r.next() as u32, 1 => 0, _ => 0xffff_fffe };
                println!("W {} {}\nR", idx, v);
            }
            85 => println!("E {}\nR", r.below(2)),
            86..=92 => { println!("Q {} {}", id, 1 + r.below(6)); println!("Y {}", id); }
            _ => println!("Z"),
        }
        if cut { println!("X\nR"); }
        if r.below(6) == 0 { println!("A"); }
    }
    println!("A\nZ");
}

fn main() {
    let a: Vec<String> = std::env::args().collect();
    match a.get(1).map(|s| s.as_str()) {
        Some("run") => run(),
        Some("gen") => match a[2].as_str() {
            "swap" => gen_swapcut(false, 4),
            "recovery" => gen_swapcut(true, 4),
            "tie" => gen_swapcut(false, 1),
            "random" => gen_random(a[3].parse().unwrap(), a[4].parse().unwrap(), a.get(5).map(|s| s == "big").unwrap_or(false)),
            _ => panic!(),
        },
        _ => eprintln!("eeprom_cmp run|gen swap|recovery|random SEED STEPS [big]"),
    }
}
