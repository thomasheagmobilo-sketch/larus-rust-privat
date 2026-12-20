//! Host-Pruefstand Update-Format: `pack` (Image bauen wie pack.py), `verify` (wie C++-Firmware), `mutate`, `copytest`.
use larus_update::*;
use std::fs;

fn rd16(b: &[u8], o: usize) -> u16 { u16::from_le_bytes([b[o], b[o + 1]]) }
fn rd32(b: &[u8], o: usize) -> u32 { u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]) }

struct Elf { data: Vec<u8> }
impl Elf {
    fn load(p: &str) -> Elf { Elf { data: fs::read(p).unwrap() } }
    /// Wie pack.py ReadApp.get_binary: PT_LOAD-Segmente mit paddr in [start, end); binary_len aus dem LETZTEN Segment.
    fn get_binary(&self, start: u32, end: u32) -> Vec<u8> {
        let d = &self.data;
        let phoff = rd32(d, 28) as usize; let phentsize = rd16(d, 42) as usize; let phnum = rd16(d, 44) as usize;
        let mut segs: Vec<(u32, &[u8])> = vec![];
        let mut last_adr = 0u32;
        for i in 0..phnum {
            let o = phoff + i * phentsize;
            let ptype = rd32(d, o);
            if ptype != 1 { continue; } // pyelftools iter_segments liefert alle; Daten leer fuer Nicht-LOAD hier irrelevant
            let off = rd32(d, o + 4) as usize; let paddr = rd32(d, o + 12); let filesz = rd32(d, o + 16) as usize;
            if paddr >= start && paddr < end {
                segs.push((paddr - start, &d[off..off + filesz]));
                last_adr = paddr + filesz as u32;
            }
        }
        let len = (last_adr - start) as usize;
        let mut bin = vec![0u8; len];
        for (ofs, data) in segs { bin[ofs as usize..ofs as usize + data.len()].copy_from_slice(data); }
        while bin.len() % 4 != 0 { bin.push(0); }
        bin
    }
    fn symbol(&self, name: &str) -> Option<u32> {
        let d = &self.data;
        let shoff = rd32(d, 32) as usize; let shentsize = rd16(d, 46) as usize; let shnum = rd16(d, 48) as usize;
        for i in 0..shnum {
            let o = shoff + i * shentsize;
            if rd32(d, o + 4) != 2 { continue; } // SHT_SYMTAB
            let off = rd32(d, o + 16) as usize; let size = rd32(d, o + 20) as usize; let link = rd32(d, o + 24) as usize;
            let so = shoff + link * shentsize; let stroff = rd32(d, so + 16) as usize;
            for k in 0..size / 16 {
                let e = off + k * 16;
                let n = rd32(d, e) as usize;
                let s = &d[stroff + n..];
                let end = s.iter().position(|&c| c == 0).unwrap();
                if &s[..end] == name.as_bytes() { return Some(rd32(d, e + 4)); }
            }
        }
        None
    }
}

fn pack(app_elf: &str, copy_elf: &str, sw: &str) -> (Vec<u8>, Vec<u8>, Vec<u8>) {
    let app = Elf::load(app_elf).get_binary(0x0800_0000, 0x0805_ffff);
    let ce = Elf::load(copy_elf);
    let copy = ce.get_binary(0x0806_1000, 0x0806_1fff);
    let p = PackParams { addr_storage: 0x0806_0000, app_addr_start: 0x0800_0000, copy_addr_start: 0x0806_1000,
        hw_version: parse_version("1.1.1.0").unwrap(), sw_version: parse_version(sw).unwrap(), copy_func: ce.symbol("main").unwrap() };
    let mut out = vec![0u8; STAGING_SIZE];
    let n = build_image(&p, &copy, &app, &mut out).unwrap();
    out.truncate(n);
    (out, app, copy)
}

fn verify_line(name: &str, file: &[u8]) -> String {
    let mut staged = vec![0xffu8; STAGING_SIZE];
    let n = file.len().min(STAGING_SIZE);
    staged[..n].copy_from_slice(&file[..n]);
    let hdr = is_sensor_firmware_image(&staged);
    let sw = firmware_image_sw_version(&staged);
    let crc = staged_image_crc_is_valid(&staged);
    let j0 = hdr && sw > 0 && crc;
    let jf = hdr && sw > 0xffff_ffff && crc;
    format!("{} n={} hdr={} sw={:08x} crc={} jump0={} jumpF={}", name, n, hdr as i32, sw, crc as i32, j0 as i32, jf as i32)
}

struct SimFlash { mem: Vec<u8>, ops: u64, cut: u64 }
impl SimFlash {
    fn sector_range(n: u32) -> (usize, usize) {
        let mut s = 0usize;
        for i in 0..n { s += sector_size(i) as usize; }
        (s, s + sector_size(n) as usize)
    }
}
impl CopyFlash for SimFlash {
    fn read_u8(&self, a: u32) -> u8 { self.mem[(a - 0x0800_0000) as usize] }
    fn read_u32(&self, a: u32) -> u32 { let o = (a - 0x0800_0000) as usize; u32::from_le_bytes([self.mem[o], self.mem[o+1], self.mem[o+2], self.mem[o+3]]) }
    fn erase_sector(&mut self, sec: u32) -> bool {
        self.ops += 1; if self.ops > self.cut { return false; }
        let (a, b) = SimFlash::sector_range(sec);
        for x in &mut self.mem[a..b] { *x = 0xff; }
        true
    }
    fn program_u8(&mut self, a: u32, v: u8) -> bool {
        self.ops += 1; if self.ops > self.cut { return false; }
        self.mem[(a - 0x0800_0000) as usize] &= v; true
    }
}

fn main() {
    let a: Vec<String> = std::env::args().collect();
    match a.get(1).map(|s| s.as_str()) {
        Some("pack") => { let (img, _, _) = pack(&a[2], &a[3], &a[4]); fs::write(&a[5], img).unwrap(); }
        Some("verify") => for f in &a[2..] {
            let name = f.rsplit('/').next().unwrap();
            println!("{}", verify_line(name, &fs::read(f).unwrap()));
        },
        Some("mutate") => {
            let img = fs::read(&a[2]).unwrap();
            let dir = &a[3]; fs::create_dir_all(dir).unwrap();
            let mut n = 0;
            let mut put = |name: String, d: Vec<u8>| { fs::write(format!("{}/{}", dir, name), d).unwrap(); n += 1; };
            put("m_orig.bin".into(), img.clone());
            for i in 0..HEADER_LEN { for bit in [0u8, 3, 7] { let mut m = img.clone(); m[i] ^= 1 << bit; put(format!("m_hdr{:02}_{}.bin", i, bit), m); } }
            let mut s: u64 = 12345;
            let mut rnd = || { s ^= s << 13; s ^= s >> 7; s ^= s << 17; s };
            for k in 0..300 { let mut m = img.clone(); let i = 44 + (rnd() as usize) % (m.len() - 44); m[i] ^= 1 << (rnd() % 8); put(format!("m_body{:03}.bin", k), m); }
            for (k, cut) in [0usize, 11, 12, 43, 44, 0x1000, 0x1001, img.len() - 4, img.len() - 1, img.len() / 2].iter().enumerate() { put(format!("m_trunc{}.bin", k), img[..*cut].to_vec()); }
            // unplausible new_app / new_app_len (CRC wird danach neu gesetzt, damit nur die Grenzpruefung entscheidet)
            for (k, (na, len)) in [(0u32, 0u32), (0x0806_0000, 0), (0x0806_0000, 8), (0x0806_1000, 0x6_0000), (0x0806_1000, 0x5_f000),
                (0x0806_1000, 0x5_f004), (0x0806_1000, 0x5_f008), (0xffff_ffff, 4), (0x0805_0000, 4), (0x0806_0000, 0xffff_ffff), (0x0806_0001, 0x100), (0x0806_0000, 12), (0x0806_0000, 16)].iter().enumerate() {
                let mut m = img.clone();
                m[32..36].copy_from_slice(&na.to_le_bytes()); m[36..40].copy_from_slice(&len.to_le_bytes());
                put(format!("m_bounds{:02}_a.bin", k), m.clone());
                let start = na.wrapping_sub(0x0806_0000); let end = start.wrapping_add(*len);
                if end > 12 && (end as usize) <= m.len() { let c = stm32_crc_hw(&m[12..end as usize]); m[8..12].copy_from_slice(&c.to_le_bytes()); put(format!("m_bounds{:02}_b.bin", k), m); }
            }
            eprintln!("{} Mutationen", n);
        }
        Some("copytest") => {
            // a[2]=Image a[3]=App-Binaerdatei (aus pack)
            let img = fs::read(&a[2]).unwrap(); let app = fs::read(&a[3]).unwrap();
            let mk = |cut: u64| {
                let mut mem = vec![0xffu8; 0x10_0000];
                for (i, b) in mem[..0x6_0000].iter_mut().enumerate() { *b = (i as u8).wrapping_mul(31) & 0x5a; } // alte "Anwendung"
                mem[0x6_0000..0x6_0000 + img.len()].copy_from_slice(&img);
                SimFlash { mem, ops: 0, cut }
            };
            let mut f = mk(u64::MAX);
            let r = copy_image(&mut f);
            let ops = f.ops;
            let ok = r == CopyResult::Done && f.mem[..app.len()] == app[..] && f.mem[0x6_0000..0x6_0000 + img.len()] == img[..];
            println!("vollstaendig: {:?} Operationen={} Anwendung gleich={}", r, ops, ok as i32);
            // Stromausfall nach jeder k-ten Operation: Zwischenablage bleibt unversehrt, Wiederholung stellt die Anwendung her
            let mut bad = 0; let mut tested = 0;
            let mut cuts: Vec<u64> = (0..40).collect();
            let mut k = 40u64; while k < ops { cuts.push(k); k += 997; }
            cuts.push(ops - 1);
            for cut in cuts {
                let mut f = mk(cut);
                let r1 = copy_image(&mut f);
                let staged_ok = f.mem[0x6_0000..0x6_0000 + img.len()] == img[..];
                f.cut = u64::MAX;
                let r2 = copy_image(&mut f);
                let fin = r2 == CopyResult::Done && f.mem[..app.len()] == app[..];
                tested += 1;
                if !(staged_ok && fin && (r1 == CopyResult::FlashError || r1 == CopyResult::Done)) { bad += 1; println!("FEHLER cut={} r1={:?} staged_ok={} fin={}", cut, r1, staged_ok, fin); }
            }
            println!("Abbrueche: {} getestet, {} Fehler", tested, bad);
        }
        Some("appbin") => { let (_, app, _) = pack(&a[2], &a[3], "0.0.0.0"); fs::write(&a[4], app).unwrap(); }
        _ => eprintln!("pack|verify|mutate|copytest|appbin"),
    }
}
