//! Vergleicht pow_out.bin (Geraet, newlib powf) mit larus_algo::newlib_pow::powf
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let b = std::fs::read(&a[1]).unwrap();
    let mut bad = 0usize; let mut n = 0usize; let mut maxulp = 0i64;
    for (k, c) in b.chunks_exact(4).enumerate() {
        let dev = u32::from_le_bytes([c[0], c[1], c[2], c[3]]);
        let p = 1000.0f32 + (k as f32) * 0.125f32;
        let x = p / 101325.0f32;
        let r = larus_algo::newlib_pow::powf(x, 0.1902632f32).to_bits();
        n += 1;
        if r != dev { bad += 1; maxulp = maxulp.max((r as i64 - dev as i64).abs()); if bad <= 8 { println!("p={} dev={:#010x} rust={:#010x}", p, dev, r); } }
    }
    println!("powf: {} Eingaben, {} Abweichungen, max {} ULP", n, bad, maxulp);
}
