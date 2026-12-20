//! Breitentest powf: 2.000.000 Eingaben (Zufall, Spezialwerte, negative Basis, Ueberlauf, Subnormale)
//! gegen die Newlib-powf im QEMU (device/dev_pow2.elf, pow2_out.bin). Generator wie device/pow2_gen.h.
struct G(u32);
impl G {
    fn rnd(&mut self) -> u32 { self.0 ^= self.0 << 13; self.0 ^= self.0 >> 17; self.0 ^= self.0 << 5; self.0 }
    fn u01(&mut self) -> f32 { (self.rnd() >> 8) as f32 / 16777216.0 }
}
fn fb(b: u32) -> f32 { f32::from_bits(b) }
const SPEC: [u32; 28] = [0x00000000,0x80000000,0x3f800000,0xbf800000,0x7f800000,0xff800000,0x7fc00000,0x00000001,0x007fffff,0x00800000,0x7f7fffff,0x40000000,0x3f000000,0x40400000,0xc0000000,0x3f000001,0x3effffff,0x4b800000,0x4b000000,0x4b800001,0xcb000000,0x4d000000,0x4d000001,0xcd000001,0x3f7ffff4,0x3f800007,0x3f7ffff3,0x3f800008];
fn main() {
    let a: Vec<String> = std::env::args().collect();
    let b = std::fs::read(&a[1]).unwrap();
    let mut g = G(0x12345678);
    let (mut bad, mut nanonly, mut maxulp) = (0usize, 0usize, 0i64);
    let mut per = [0usize; 8];
    for (i, c) in b.chunks_exact(4).enumerate() {
        let dev = u32::from_le_bytes([c[0], c[1], c[2], c[3]]);
        let (x, y): (f32, f32);
        match i % 8 {
            0 => { x = 1e-3 + g.u01() * 1e3; y = (g.u01() - 0.5) * 20.0; }
            1 => { x = fb(g.rnd()); y = fb(g.rnd()); }
            2 => { x = (1000.0 + g.u01() * 120000.0) / 101325.0; y = if g.rnd() & 1 != 0 { 0.1902632 } else { g.u01() * 0.5 }; }
            3 => { x = -(0.01 + g.u01() * 50.0); y = ((g.rnd() % 19) as i32 - 9) as f32; }
            4 => { x = 1.0 + (g.u01() - 0.5) * 4e-6; y = if g.rnd() & 1 != 0 { 1e9 * (1.0 + g.u01()) } else { -1e9 * (1.0 + g.u01()) }; }
            5 => { x = fb(g.rnd() & 0x007fffff); y = (g.u01() - 0.5) * 8.0; }
            6 => { x = fb(g.rnd() & 0x7fffffff); y = fb(g.rnd()); }
            _ => { x = fb(SPEC[(g.rnd() % 28) as usize]); y = fb(SPEC[(g.rnd() % 28) as usize]); }
        }
        let r = larus_algo::newlib_pow::powf(x, y).to_bits();
        if r != dev {
            if f32::from_bits(r).is_nan() && f32::from_bits(dev).is_nan() { nanonly += 1; continue; }
            bad += 1; per[i % 8] += 1;
            maxulp = maxulp.max((r as i64 - dev as i64).abs());
            if bad <= 10 { println!("i={} x={:#010x} y={:#010x} dev={:#010x} rust={:#010x}", i, x.to_bits(), y.to_bits(), dev, r); }
        }
    }
    println!("powf breit: {} Eingaben, {} Abweichungen (+{} NaN-Nutzlast), max {} ULP, je Klasse {:?}", b.len() / 4, bad, nanonly, maxulp, per);
}
