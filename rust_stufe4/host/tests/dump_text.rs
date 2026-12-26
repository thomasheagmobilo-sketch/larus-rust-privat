//! Differenztest dump_text.rs gegen die C++-Originale: ref/dump_ref.txt stammt aus ref/build_dump.sh (dieselben Eingaben).
extern crate alloc;
#[allow(dead_code)]
#[path = "../../dump_text.rs"]
mod dump_text;
#[allow(dead_code)]
#[path = "../../ini_parse.rs"]
mod ini;

use dump_text::*;

const UID: [u32; 3] = [0x0035_0042, 0x3137_510d, 0x3839_3336];
const FW: &str = "fw4-0.9.0";

struct Words<'a>(std::str::SplitWhitespace<'a>);
impl<'a> Words<'a> {
    fn w(&mut self) -> &'a str { self.0.next().expect("Zeile zu kurz") }
    fn f(&mut self) -> f32 { self.w().parse().unwrap() }
    fn u(&mut self) -> u32 { self.w().parse().unwrap() }
    fn x(&mut self) -> u32 { u32::from_str_radix(self.w(), 16).unwrap() }
    fn v(&mut self) -> [f32; 3] { [self.f(), self.f(), self.f()] }
    fn block<const L: usize>(&mut self, tag: &str) -> Option<[f32; L]> {
        let t = self.w();
        if t == "-" { return None; }
        assert_eq!(t, tag);
        Some(core::array::from_fn(|_| f32::from_bits(self.x())))
    }
}
fn params(mut value: impl FnMut() -> Option<f32>) -> Vec<EepromParam> {
    ini::PARAMS.iter().map(|p| EepromParam { name: p.name, angle: p.angle, date: p.id == ini::HORIZON, value: value() }).collect()
}

/// wie hw::unique_id der Firmware
fn unique_id(w: [u32; 3]) -> [u32; 4] { [w[0] ^ w[1] ^ w[2], w[0], w[1], w[2]] }

#[test]
fn texte_wie_das_original() {
    let want = include_bytes!("../../ref/dump_ref.txt");
    let mut got: Vec<u8> = Vec::new();
    let mut dump = SensorDump::new();
    let mut number = 0;
    for line in include_str!("../../ref/dump_faelle.txt").lines() {
        let mut t = Words(line.split_whitespace());
        match t.0.next() {
            Some("D") => {
                let n = t.u();
                let (p, jitter, volt, yaw, induction) = (t.f(), t.f(), t.f(), t.f(), t.v());
                for i in 0..n { dump.decimate(p + jitter * ((i % 5) as i32 - 2) as f32, volt, yaw, induction); }
            }
            Some("F") => {
                let (acc, gyro, mag, pitot_pressure, temperature) = (t.v(), t.v(), t.v(), t.f(), t.f());
                let r = Reading {
                    id: unique_id(UID)[0], firmware: FW, acc, gyro, mag, pitot_pressure, temperature,
                    sats: t.u() as u8, speed_acc: t.f(), hour: t.u() as u8, minute: t.u() as u8, second: t.u() as u8,
                    sat_fix_type: t.u() as u8, rel_pos_ned: t.v(), rel_pos_heading: t.f(), nav_induction: t.v(), magnetic_disturbance: t.f(),
                };
                number += 1;
                got.extend_from_slice(format!("== F{number}\n").as_bytes());
                let mut s = Vec::new();
                dump.format(&r, &mut s);
                got.extend_from_slice(&s);
            }
            Some("E") => {
                let seed = t.u() as u8;
                let option_bytes = t.x() as u16;
                let p = params(|| { let w = t.w(); (w != "-").then(|| f32::from_bits(u32::from_str_radix(w, 16).unwrap())) });
                let e = EepromContents {
                    path: b"eeprom/261226_101112", firmware_digest: core::array::from_fn(|i| (i as u8).wrapping_mul(7).wrapping_add(seed)),
                    firmware: FW, uid: unique_id(UID), params: &p, option_bytes,
                    mag: t.block("M"), ext_mag: t.block("X"), acc: t.block("A"),
                };
                number += 1;
                got.extend_from_slice(format!("== E{number}\n").as_bytes());
                let mut s = Vec::new();
                eeprom_text(&e, &mut s);
                got.extend_from_slice(&s);
            }
            _ => {}
        }
    }
    // zeilenweise, damit eine Abweichung lesbar gemeldet wird; Git darf CR LF nicht umsetzen (ref/.gitattributes)
    let lines = |b: &[u8]| b.split(|&c| c == b'\n').map(|l| String::from_utf8_lossy(l).into_owned()).collect::<Vec<_>>();
    for (i, (a, b)) in lines(&got).iter().zip(lines(want).iter()).enumerate() { assert_eq!(a, b, "Zeile {}", i + 1); }
    assert_eq!(got.len(), want.len());
    println!("{number} Bloecke, {} Byte gleich", got.len());
}

/// laengstmoegliche Texte: jede Zahl mit groesster Stellenzahl (NaN, unendlich, riesig)
#[test]
fn laengen_bleiben_in_den_puffern() {
    let mut longest = 0;
    for v in [-1e38f32, f32::NEG_INFINITY, f32::INFINITY, f32::NAN, -2147483520.0, -f32::MIN_POSITIVE, f32::MAX] {
        let mut dump = SensorDump::new();
        for _ in 0..200 { dump.decimate(v, v, v, [v; 3]); }
        let r = Reading {
            id: u32::MAX, firmware: "0123456789012345678901234567890", acc: [v; 3], gyro: [v; 3], mag: [v; 3], pitot_pressure: v,
            temperature: v, sats: 255, speed_acc: v, hour: 255, minute: 255, second: 255, sat_fix_type: 3, rel_pos_ned: [v; 3],
            rel_pos_heading: v, nav_induction: [v; 3], magnetic_disturbance: v,
        };
        let mut s = Vec::new();
        dump.format(&r, &mut s);
        longest = longest.max(s.len());
    }
    // Schranke unabhaengig von den Werten: 27 Zahlen mit hoechstens 14 Zeichen statt der oben gemessenen
    let bound = longest.max(350 + 31 + 27 * 14);
    println!("Sensortext: laengster Fall {longest} Byte, Schranke {bound}");
    assert!(bound < SENSOR_TEXT_MAX && bound < 1024);

    let mut longest = 0;
    for v in [-1.2345678e-38f32, -3.4028235e38, -f32::INFINITY, f32::from_bits(0xffff_ffff), -1.0000001e-7, -9.9999999e37] {
        let p = params(|| Some(v));
        let e = EepromContents {
            path: b"eeprom/261226_101112", firmware_digest: [0xff; 32], firmware: "0123456789012345678901234567890", uid: [u32::MAX; 4],
            params: &p, mag: Some([v; 12]), ext_mag: Some([v; 12]), acc: Some([v; 6]), option_bytes: 0xffff,
        };
        let mut s = Vec::new();
        eeprom_text(&e, &mut s);
        longest = longest.max(s.len());
    }
    println!("EEPROM-Auszug: laengster Fall {longest} Byte");
    assert!(longest < EEPROM_TEXT_MAX);
}
