//! Host: prueft eine .lrsx-Datei Satz fuer Satz (CRC wie flexible_log_file_t::verify_record_get_size) und zaehlt die Satzarten
use larus_algo::persistent::{verify_extended_record_get_size, verify_record_get_size};
fn main() {
    let b = std::fs::read(std::env::args().nth(1).unwrap()).unwrap();
    let w: Vec<u32> = b.chunks(4).filter(|c| c.len() == 4).map(|c| u32::from_le_bytes([c[0], c[1], c[2], c[3]])).collect();
    let (mut i, mut n, mut bad) = (0usize, 0u32, 0u32);
    let mut cnt = std::collections::BTreeMap::new();
    while i < w.len() {
        // Fuellwort an einer Satzgrenze: nur in Ordnung, wenn dahinter gar nichts mehr steht. Sonst fehlen Daten mitten in der Datei.
        if w[i] == 0xffff_ffff || w[i] == 0 { if w[i..].iter().any(|&x| x != w[i]) { bad += 1; } break; }
        let rec = w[i];
        let (ty, sz) = if rec & 0xffff == 0xffff {
            if i + 2 >= w.len() { bad += 1; break; }
            let s = verify_extended_record_get_size(rec, w[i + 1], w[i + 2]);
            if s == 0 { bad += 1; break; }
            (w[i + 1], s + 2)
        } else {
            let s = verify_record_get_size(rec);
            if s == 0 && (rec >> 8) & 0xff != 1 { bad += 1; break; }
            (rec & 0xff, s)
        };
        *cnt.entry(ty).or_insert(0u32) += 1; n += 1;
        i += 1 + sz as usize;
        if i > w.len() { bad += 1; break; }
    }
    if b.len() % 4 != 0 { bad += 1; }
    println!("Saetze {} fehlerhaft {} Woerter gelesen {} von {}", n, bad, i, w.len());
    for (t, c) in cnt { println!("  Typ {:3}: {}", t, c); }
}
