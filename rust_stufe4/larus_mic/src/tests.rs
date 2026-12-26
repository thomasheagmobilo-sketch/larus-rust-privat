//! Vergleich gegen das Original (ref_records.txt aus ref/vergleich_mic.sh), dazu Kanalwahl und Erkennung.
extern crate std;
use super::*;
use std::boxed::Box;
use std::vec::Vec;

const REF: &str = include_str!("ref_records.txt");

/// gleich wie in ref/mic_ref.cpp, rein ganzzahlig
struct Gen { phase: u32, rng: u32 }
impl Gen {
    fn sine(&mut self, step: u32, amp: i32) -> i32 {
        let x = self.phase as i32 as i64;
        self.phase = self.phase.wrapping_add(step);
        let y = ((x * (0x8000_0000i64 - x.abs())) >> 29).min(i32::MAX as i64);
        ((((y * amp as i64) >> 16) as u32) & 0xffff_ff00) as i32
    }
    fn noise(&mut self, shift: i32) -> i32 {
        self.rng ^= self.rng << 13;
        self.rng ^= self.rng >> 17;
        self.rng ^= self.rng << 5;
        (((self.rng as i32 >> shift) as u32) & 0xffff_ff00) as i32
    }
    fn input(&mut self, art: i32, p: i32, amp: i32, i: u32) -> i32 {
        let step = (((p as u64) << 32) / 8000) as u32;
        match art {
            0 => p,
            1 => self.sine(step, amp),
            2 => if (i / (p as u32 / 2)) & 1 != 0 { i32::MIN } else { i32::MAX },
            3 => self.noise(p),
            4 => { let v = self.sine(step, amp); if (7000..12000).contains(&i) { 0x0012_3400 } else { v } }
            _ => { let a = self.sine(step.wrapping_add(i.wrapping_mul(100_000)), amp); a.wrapping_add(self.noise(12)) }
        }
    }
}

fn analysis() -> Box<Analysis> {
    let mut a = Box::new(Analysis::ZERO);
    a.setup(ENL_CENTER_FREQUENCY_HZ, ENL_DEFAULT_GAIN);
    a
}

#[test]
fn coefficients_like_original() {
    let want: Vec<u32> = REF.lines().next().unwrap().split(' ').skip(1).map(|h| u32::from_str_radix(h, 16).unwrap()).collect();
    let mut got = Vec::new();
    analysis().coefficients(&mut |v| got.push(v.to_bits()));
    assert_eq!(got.len(), want.len());
    let diff: Vec<(usize, i64)> = got.iter().zip(&want).enumerate().filter(|(_, (a, b))| a != b)
        .map(|(i, (a, b))| (i, *a as i64 - *b as i64)).collect();
    std::println!("Koeffizienten: {} verglichen, {} anders (Index, ULP): {:?}", want.len(), diff.len(), diff);
    assert!(diff.is_empty());
}

#[test]
fn records_like_original() {
    let mut lines = REF.lines().skip(1).peekable();
    let (mut cases, mut records) = (0, 0);
    let mut bad: Vec<(usize, usize, usize, u32, u32)> = Vec::new();
    // Worte, in denen die PC-libm (glibc) anders rundet als die libm der Firmware, und groesster Abstand
    let (mut glibc, mut glibc_ulp, mut glibc_db) = (0, 0, 0.0f32);
    while let Some(head) = lines.next() {
        let v: Vec<i64> = head.split(' ').skip(1).map(|s| s.parse().unwrap()).collect();
        let (art, p, amp, n, restart) = (v[0] as i32, v[1] as i32, v[2] as i32, v[3] as u32, v[4] as u32);
        let mut a = analysis();
        let mut g = Gen { phase: 0, rng: 2463534242 };
        for i in 0..n {
            if restart != 0 && i == restart { a.reset(); }
            let Some(r) = a.update(g.input(art, p, amp, i)) else { continue };
            let want = lines.next().filter(|l| l.starts_with('R')).expect("Original hat hier keinen Datensatz");
            // log10f-Argumente des Originals: mit der libm der Firmware gerechnet muss jedes Wort bitgleich sein
            let args: Vec<f32> = lines.next().unwrap().split(' ').skip(1).map(|h| f32::from_bits(u32::from_str_radix(h, 16).unwrap())).collect();
            assert_eq!(args.len(), RECORD_WORDS - 3);
            for (k, (w, h)) in r.words().iter().zip(want.split(' ').skip(1)).enumerate() {
                let h = u32::from_str_radix(h, 16).unwrap();
                let expect = if k < 3 { h } else { ((if k == 5 { 20.0 } else { 10.0 }) * libm::log10f(args[k - 3])).to_bits() };
                if *w != expect { bad.push((cases, records, k, *w, expect)); }
                if expect != h {
                    glibc += 1;
                    glibc_ulp = glibc_ulp.max((expect as i64 - h as i64).abs());
                    glibc_db = glibc_db.max((f32::from_bits(expect) - f32::from_bits(h)).abs());
                }
            }
            records += 1;
        }
        assert!(!lines.peek().is_some_and(|l| l.starts_with('R')), "Fall {cases}: Original hat mehr Datensaetze");
        cases += 1;
    }
    std::println!("Faelle {cases}, Datensaetze {records}, abweichende Worte {}", bad.len());
    std::println!("nur log10f (glibc gegen libm): {glibc} Worte, hoechstens {glibc_ulp} ULP = {glibc_db} dB");
    for b in bad.iter().take(20) { std::println!("  Fall {} Satz {} Wort {}: {:08x} statt {:08x}", b.0, b.1, b.2, b.3, b.4); }
    assert!(cases == 23 && records > 90);
    assert!(bad.is_empty());
}

#[test]
fn channel_with_signal_is_taken() {
    let mut block = [0u16; BLOCK_FRAMES * HALFWORDS_PER_FRAME];
    let mut out = [0i32; BLOCK_FRAMES];
    // rechter Platz: obere Haelfte zuerst
    block[2] = 0x8001;
    block[3] = 0x0200;
    select_block(&block, &mut out);
    assert_eq!(out[0], 0x8001_0200u32 as i32);
    // beide belegt: links
    block[4] = 0x0001;
    select_block(&block, &mut out);
    assert_eq!((out[0], out[1]), (0, 0x0001_0000));
}

#[test]
fn absent_after_eight_records_without_signal() {
    let mut d = Detector::new(State::Detecting);
    let mut r = Record { status: STATUS_NO_SIGNAL, ..Record::ZERO };
    for _ in 0..7 { assert_eq!(d.judge(&mut r, 0), Verdict::Skip); }
    assert_eq!(d.judge(&mut r, 0), Verdict::Stop);
    assert_eq!(d.state, State::Absent);
    assert_eq!(d.judge(&mut r, 0), Verdict::Skip);
}

#[test]
fn present_keeps_logging_failures_and_lost_blocks() {
    let mut d = Detector::new(State::Detecting);
    let mut silent = Record { status: STATUS_NO_SIGNAL, ..Record::ZERO };
    assert_eq!(d.judge(&mut silent, 0), Verdict::Skip);
    let mut good = Record::ZERO;
    assert_eq!(d.judge(&mut good, 3), Verdict::Publish);
    assert_eq!((d.state, good.status), (State::Present, 3 << 16));
    for _ in 0..20 {
        let mut silent = Record { status: STATUS_NO_SIGNAL, ..Record::ZERO };
        assert_eq!(d.judge(&mut silent, 100_000), Verdict::Publish);
        assert_eq!(silent.status, 0xFFFF_0001);
    }
}
