//! Filter-Pruefstand: 13 Module, Eintraege zu 64 Floats [id,p0,p1,p2,60 Werte] -> 128 Floats.
use super::{Bench, Rng};
use larus_algo::filters::*;
use std::io::Write;
use std::vec as alloc_vec;

pub const NAMES: [&str; 31] = ["pt2", "HP_LP_fusion", "RingBuffer", "boxcar_averager", "delay_line", "differentiator", "integrator",
    "slope_limiter", "accumulating_averager", "trigger", "mean_and_variance_finder", "RMS_rectifier", "linear_least_square_fit",
    "ascii.to_ascii_n_decimals", "ascii.my_ftoa", "ascii.my_itoa", "ascii.format_integer", "ascii.utox", "ascii.my_atof", "ascii.format_2_digits", "ascii.itoa",
    "nmea.PLARD", "nmea.PLARB", "nmea.PLARA", "nmea.PLARW", "nmea.PLARV", "nmea.PLARS", "nmea.angle_format", "nmea.RMC", "nmea.GGA", "nmea.checksum"];
const NS: usize = 60;
fn ui(f: f32) -> u32 { if f >= 0.0 && f < 1000.0 { f as u32 } else { 0 } }

pub fn run(rec: &[f32; 64]) -> [f32; 128] {
    let id = rec[0] as i32;
    let (p0, p1, p2) = (rec[1], rec[2], rec[3]);
    let x = &rec[4..];
    let mut out = [0.0f32; 128];
    match id {
        0 => {
            let mut p = Pt2::new(p0);
            let ts = ui(p1) as usize % NS;
            let ss = (ts + 17) % NS;
            for i in 0..NS {
                if i == ts { p.tune(p2); }
                if i == ss { p.settle(x[i]); }
                out[i] = p.respond(x[i]);
            }
            out[60] = p.get_output();
            out[61] = p.get_last_input();
        }
        1 => {
            let mut h = HpLpFusion::new(p0);
            let rs = ui(p1) as usize % 30;
            for i in 0..30 {
                if i == rs { h.reset(); }
                h.respond(x[2 * i], x[2 * i + 1]);
                out[i] = h.get_value();
            }
        }
        2 => {
            let mut r = RingBuffer::<7>::new(p0);
            for i in 0..20 {
                let op = ui(x[3 * i]) % 5;
                let a = ui(x[3 * i + 1]) % 7;
                let v = x[3 * i + 2];
                match op {
                    0 => { r.push_value(v); out[i] = r.get_value_at(0); }
                    1 => out[i] = r.get_value_at(a),
                    2 => out[i] = r.get_previous_at(a),
                    3 => { r.set_all_values(v); out[i] = r.get_value_at(3); }
                    _ => out[i] = r.get_value_at(a),
                }
            }
        }
        3 => { let mut b = BoxcarAverager::<8>::new(); for i in 0..NS { out[i] = b.respond(x[i]); } }
        4 => {
            let mut d = DelayLine::<8>::new();
            let ls = ui(p0) as usize % NS;
            d.initialize(p2);
            for i in 0..NS {
                if i == ls { d.set_used_length(ui(p1)); }
                out[i] = d.respond(x[i]);
            }
        }
        5 => {
            let mut d = Differentiator::new(p0, p1, p2);
            for i in 0..NS { if i == 37 { d.initialize(x[i]); } out[i] = d.respond(x[i]); }
            out[60] = d.get_value();
        }
        6 => {
            let mut g = Integrator::new(p0, p1, p2);
            for i in 0..NS { out[i] = g.response(x[i]); }
            out[60] = g.get_value();
        }
        7 => {
            let mut s = SlopeLimiter::new();
            let st = ui(p0) as usize % 30;
            for i in 0..30 { if i == st { s.set(p1); } out[i] = s.respond(x[2 * i], x[2 * i + 1]); }
        }
        8 => {
            let mut a = AccumulatingAverager::new();
            let rs = ui(p0) as usize % NS;
            for i in 0..NS { if i == rs { a.reset(p1, ui(p2)); } a.update(x[i]); out[i] = a.get_average(); }
        }
        9 => {
            let mut t = Trigger::new(p0);
            let is = ui(p1) as usize % NS;
            for i in 0..NS { if i == is { t.initialize(p2, i & 1 == 0); } out[i] = if t.process(x[i]) { 1.0 } else { 0.0 }; }
        }
        10 => {
            let mut m = MeanAndVarianceFinder::new();
            let rs = ui(p0) as usize % 30;
            for i in 0..30 { if i == rs { m.reset(); } m.feed(x[i]); out[2 * i] = m.get_mean(); out[2 * i + 1] = m.get_variance(); }
        }
        11 => { let mut r = RmsRectifier::new(p0); for i in 0..NS { r.feed(x[i]); out[i] = r.get_output(); } }
        12 => {
            let mut f = LinearLeastSquareFit::new();
            let fs = ui(p0) as usize % 15;
            let rs = ui(p1) as usize % 15;
            for i in 0..15 {
                if i == fs { f.forget_older_data(); }
                if i == rs { f.reset(); }
                f.add_value(x[2 * i], x[2 * i + 1]);
                match f.evaluate() {
                    Some((a, b, va, vb)) => { out[5 * i] = 1.0; out[5 * i + 1] = a; out[5 * i + 2] = b; out[5 * i + 3] = va; out[5 * i + 4] = vb; }
                    None => { out[5 * i] = 0.0; }
                }
            }
            out[75] = f.get_count() as f32;
            out[76] = f.get_mean_x();
            out[77] = f.get_mean_y();
        }
        13..=20 => {
            let bits = p0.to_bits();
            let mut s: alloc_vec::Vec<u8> = alloc_vec::Vec::new();
            match id {
                13 => larus_algo::ascii::to_ascii_n_decimals(p0, ui(p1) % 12, &mut s),
                14 => larus_algo::ascii::my_ftoa(&mut s, p0),
                15 => { let v = bits as i32; larus_algo::ascii::my_itoa(&mut s, if v == i32::MIN { 0 } else { v }) }
                16 => larus_algo::ascii::format_integer(&mut s, bits as i32),
                17 => larus_algo::ascii::utox(&mut s, bits, (ui(p1) % 9) as u8),
                18 => {
                    let mut n = 0;
                    while n < 60 && x[n] != 0.0 { n += 1; }
                    let b: alloc_vec::Vec<u8> = x[..n].iter().map(|&c| c as i32 as u8).collect();
                    out[0] = larus_algo::ascii::my_atof(&b);
                }
                19 => larus_algo::ascii::format_2_digits(&mut s, bits),
                _ => s = larus_algo::ascii::itoa(bits as i32, (ui(p1) % 40) as i32),
            }
            for (i, &c) in s.iter().take(127).enumerate() { out[i] = c as f32; }
        }
        21..=30 => {
            use larus_algo::nmea::*;
            let mut s: alloc_vec::Vec<u8> = alloc_vec::Vec::new();
            match id {
                21 => format_plard(p0, b'A' + (ui(p1) % 26) as u8, &mut s),
                22 => format_plarb(p0, &mut s),
                23 => format_plara(p0, p2, x[1], &mut s, x[0] > 0.5),
                24 => format_plarw(p0, p2, b'A' + (ui(p1) % 5) as u8, &mut s),
                25 => format_plarv(p0, p2, x[2], x[0], x[1], &mut s),
                26 => format_plars(p0, ui(p1) % 5, &mut s),
                27 => angle_format(p0 as f64 + p2 as f64 * 1e-7, b'N', b'S', &mut s, ui(p1) & 1 != 0),
                28 | 29 => {
                    let c = GnssCoordinates {
                        latitude: x[0] as f64 + x[11] as f64 * 1e-7,
                        longitude: x[1] as f64 + x[12] as f64 * 1e-7,
                        gnss_msl_altitude: x[2],
                        year: ui(x[3]) as u8, month: ui(x[4]) as u8, day: ui(x[5]) as u8, hour: ui(x[6]) as u8, minute: ui(x[7]) as u8, second: ui(x[8]) as u8,
                        sats_number: ui(x[9]) as u8, sat_fix_type: ui(x[10]) as u8,
                        nano: x[13].to_bits() as i32, geo_sep_dm: x[14].to_bits() as i32 as i16,
                    };
                    if id == 28 { format_rmc(&c, x[15], x[16], &mut s) } else { format_gga(&c, &mut s) }
                }
                _ => {
                    let mut n = 0;
                    while n < 60 && x[n] != 0.0 { n += 1; }
                    let b: alloc_vec::Vec<u8> = x[..n].iter().map(|&c| c as i32 as u8).collect();
                    out[0] = if nmea_checksum(&b) { 1.0 } else { 0.0 };
                }
            }
            for (i, &c) in s.iter().take(127).enumerate() { out[i] = c as f32; }
        }
        _ => {}
    }
    out
}

fn sample(rng: &mut Rng, kind: u64) -> f32 {
    match kind {
        0 => rng.f(),
        1 => rng.range(-10.0, 10.0),
        2 => rng.range(0.0, 1.0),
        _ => {
            const SP: [f32; 12] = [0.0, -0.0, 1.0, -1.0, 1e-40, 1e30, -1e30, 3.4e38, f32::INFINITY, f32::NEG_INFINITY, f32::NAN, 0.5];
            SP[(rng.next() % 12) as usize]
        }
    }
}

pub fn gen(rng: &mut Rng) -> Vec<[f32; 64]> {
    let mut v = vec![];
    for id in 0..31u32 {
        for n in 0..2200u32 {
            let mut r = [0.0f32; 64];
            r[0] = id as f32;
            // Eingangsart: meist harmlos, 10 % mit Sonderwerten, ein Teil mit Mischgroessen
            let kind = match n % 10 { 0 => 3, 1..=3 => 0, 4..=6 => 1, _ => 2 };
            for i in 4..64 {
                let k = if kind == 3 && rng.next() % 6 != 0 { 1 } else { kind };
                r[i] = sample(rng, k);
            }
            // Parameter je Modul
            let step = (rng.next() % 60) as f32;
            match id {
                0 => { r[1] = match n % 7 { 0 => rng.range(0.0, 0.6), 1 => 0.0001, 2 => 0.49, 3 => f32::NAN, 4 => rng.range(0.0, 0.0002), _ => rng.range(0.001, 0.48) };
                       r[2] = step; r[3] = match n % 5 { 0 => rng.range(0.0, 0.6), 1 => r[1], _ => rng.range(0.001, 0.48) }; }
                1 => { r[1] = rng.range(0.0, 1.0); r[2] = step; }
                2 => { r[1] = rng.range(-2.0, 2.0); for i in 0..20 { r[4 + 3 * i] = (rng.next() % 5) as f32; r[5 + 3 * i] = (rng.next() % 7) as f32; } }
                3 => {}
                4 => { r[1] = (rng.next() % 12) as f32; r[2] = (rng.next() % 12) as f32; r[3] = rng.f(); r[1] = step; r[2] = (rng.next() % 12) as f32; }
                5 => { r[1] = rng.range(0.1, 10.0); r[2] = rng.range(0.001, 1.0); r[3] = rng.f(); if n % 13 == 0 { r[2] = 0.0; } }
                6 => { r[1] = rng.range(0.1, 100.0); r[2] = rng.range(0.001, 1.0); r[3] = rng.f(); if n % 17 == 0 { r[1] = 0.0; } }
                7 => { r[1] = (rng.next() % 30) as f32; r[2] = rng.f(); for i in 0..30 { r[5 + 2 * i] = rng.range(0.0, 3.0); } }
                8 => { r[1] = step; r[2] = rng.f(); r[3] = (rng.next() % 50) as f32; }
                9 => { r[1] = rng.range(0.0, 3.0); r[2] = step; r[3] = rng.f(); }
                10 => { r[1] = (rng.next() % 30) as f32; }
                11 => { r[1] = rng.range(0.0, 1.0); }
                12 => { r[1] = (rng.next() % 15) as f32; r[2] = (rng.next() % 15) as f32; if n % 3 == 0 { r[2] = 99.0; r[1] = 99.0; } }
                _ => {}
            }
            if id >= 13 {
                // Zahlen: viele Arten (Grenzfaelle, Zufallsbitmuster, kleine ganze Zahlen)
                let v: f32 = match n % 9 {
                    0 => f32::from_bits(rng.next() as u32),
                    1 => rng.range(-1000.0, 1000.0),
                    2 => rng.f(),
                    3 => [0.0, -0.0, 0.5, -0.5, 0.995, 9.995, 99.9999, 1e-7, 1e-8, 123456.789, 2147483647.0, 2147483648.0, -2147483648.0, 4294967296.0, f32::NAN, f32::INFINITY, f32::NEG_INFINITY, 1e38, 1e-38, 1e-45][(rng.next() % 20) as usize],
                    4 => f32::from_bits(((rng.next() % 2000) as i32 - 1000) as u32),
                    5 => rng.range(0.0, 100.0),
                    6 => (rng.next() % 100000) as f32 / 1000.0,
                    7 => f32::from_bits((rng.next() as u32) & 0x3fff_ffff),
                    _ => rng.range(-2.0, 2.0),
                };
                r[1] = v;
                r[2] = (rng.next() % 12) as f32;
                if id == 18 {
                    // Textzeile fuer my_atof aus Bausteinen (Vorzeichen, Ziffern, Punkt, Exponent, Muell)
                    let mut t = String::new();
                    if rng.next() % 3 == 0 { t.push(['+', '-'][(rng.next() % 2) as usize]); }
                    for _ in 0..(rng.next() % 9) { t.push((b'0' + (rng.next() % 10) as u8) as char); }
                    if rng.next() % 2 == 0 { t.push('.'); for _ in 0..(rng.next() % 12) { t.push((b'0' + (rng.next() % 10) as u8) as char); } }
                    if rng.next() % 3 == 0 {
                        t.push(['e', 'E'][(rng.next() % 2) as usize]);
                        if rng.next() % 2 == 0 { t.push(['+', '-'][(rng.next() % 2) as usize]); }
                        for _ in 0..(rng.next() % 4) { t.push((b'0' + (rng.next() % 10) as u8) as char); }
                    }
                    if rng.next() % 8 == 0 { t.push_str(["x", " ", ",", "*5A", "e", "."][(rng.next() % 6) as usize]); }
                    for i in 4..64 { r[i] = 0.0; }
                    for (i, ch) in t.bytes().take(59).enumerate() { r[4 + i] = ch as f32; }
                }
            }
            if id >= 21 {
                r[3] = sample(rng, if n % 4 == 0 { 3 } else { 1 });
                for i in 4..64 { r[i] = match n % 5 { 0 => sample(rng, 3), _ => rng.range(-5.0, 5.0) }; }
                if id == 24 || id == 25 || id == 23 { for i in 4..7 { r[i] = rng.range(-200.0, 200.0); } }
                if id == 23 { r[4] = (rng.next() & 1) as f32; r[5] = rng.range(-7.0, 7.0); }
                if id == 28 || id == 29 {
                    r[4] = rng.range(-90.0, 90.0); r[5] = rng.range(-190.0, 190.0); r[6] = rng.range(-500.0, 9000.0);
                    for k in 7..16 { r[k] = (rng.next() % 130) as f32; }
                    r[15] = (rng.next() % 4) as f32; // fix type
                    r[8 + 7] = r[15];
                    r[15] = rng.range(-1e-3, 1e-3) ; r[16] = rng.range(-1e-3, 1e-3);
                    r[17] = f32::from_bits(((rng.next() as i64 % 1_100_000_000) - 100_000_000) as i32 as u32);
                    r[18] = f32::from_bits(((rng.next() as i64 % 1000) - 500) as i32 as u32);
                    r[19] = rng.range(0.0, 80.0); r[20] = rng.range(-7.0, 7.0);
                    // x[10] = fix type
                    r[14] = (rng.next() % 4) as f32;
                }
                if id == 30 {
                    let body = ["$PLARB,3.14", "$GPRMC,123519.00,A,4807.03800,N", "$PLARS,L,MC,1.5", "$X", "$PLARV,1.00,-0.50,1200,150,1.00"][(rng.next() % 5) as usize];
                    let mut cs = 0u8; for b in body.bytes().skip(1) { cs ^= b; }
                    let mut line = format!("{}*{:02X}", body, cs);
                    match rng.next() % 6 { 0 => { let l = line.len(); line.replace_range(l - 1..l, "0"); } 1 => line.push('\r'), 2 => line = line.replacen('$', "#", 1), 3 => line = line.to_lowercase(), _ => {} }
                    for i in 4..64 { r[i] = 0.0; }
                    for (i, ch) in line.bytes().take(59).enumerate() { r[4 + i] = ch as f32; }
                }
            }
            if id == 4 { r[1] = step; r[2] = (rng.next() % 12) as f32; }
            v.push(r);
        }
    }
    v
}

pub fn write_inputs(dir: &str, v: &[[f32; 64]]) {
    let mut buf = vec![];
    for r in v { for x in r { buf.extend(x.to_le_bytes()); } }
    std::fs::File::create(format!("{dir}/filt_in.bin")).unwrap().write_all(&buf).unwrap();
}

fn rd(path: &str) -> Vec<f32> {
    let b = std::fs::read(path).unwrap();
    b.chunks_exact(4).map(|c| f32::from_le_bytes([c[0], c[1], c[2], c[3]])).collect()
}

pub fn cmp_with(b: &mut Bench, recs: &[[f32; 64]], reference: impl Fn(usize, &[f32; 64]) -> [f32; 128]) -> usize {
    for (i, r) in recs.iter().enumerate() {
        let rust = run(r);
        let cpp = reference(i, r);
        let name: &'static str = Box::leak(format!("filt.{}", NAMES[r[0] as usize]).into_boxed_str());
        b.cmp(name, &format!("rec={:?}", r), &rust, &cpp);
    }
    recs.len()
}

pub fn cmp_device(dir: &str, b: &mut Bench) -> usize {
    let inp = rd(&format!("{dir}/filt_in.bin"));
    let out = rd(&format!("{dir}/filt_out.bin"));
    let n = inp.len() / 64;
    assert_eq!(out.len(), n * 128, "filt_out.bin unvollstaendig");
    let recs: Vec<[f32; 64]> = (0..n).map(|i| { let mut r = [0.0; 64]; r.copy_from_slice(&inp[64 * i..64 * i + 64]); r }).collect();
    cmp_with(b, &recs, |i, _| { let mut o = [0.0; 128]; o.copy_from_slice(&out[128 * i..128 * i + 128]); o })
}
