//! Portierung von `Output_Formatter/ascii_support.cpp` (Zahlen -> Text fuer NMEA, Logs, Parameter).
//! Abgeleitet von Code von Dr. Klaus Schaefer (GPL-3.0); diese Bearbeitung GPL-3.0-or-later, nur lokal.
//! Zeichenpuffer = `Vec<u8>` (statt `char*&`), Rechenreihenfolge wie im C++ (FMA-Verhalten wie in cmsis.rs).
use crate::cmsis::fm;
use alloc::vec::Vec;

const ASCII_TABLE: &[u8; 71] = b"zyxwvutsrqponmlkjihgfedcba9876543210123456789abcdefghijklmnopqrstuvwxyz";
const HEXDIGITS: &[u8; 16] = b"0123456789abcdef";
const POWER_OF_TEN: [u32; 10] = [1, 10, 100, 1000, 10000, 100000, 1000000, 10000000, 100000000, 1000000000];

pub fn format_integer(s: &mut Vec<u8>, value: i32) {
    let mut magnitude = value as u32;
    if value < 0 {
        s.push(b'-');
        magnitude = 0u32.wrapping_sub(magnitude);
    }
    let mut digits = [0u8; 10];
    let mut count = 0;
    loop {
        digits[count] = b'0' + (magnitude % 10) as u8;
        count += 1;
        magnitude /= 10;
        if magnitude == 0 { break; }
    }
    while count > 0 {
        count -= 1;
        s.push(digits[count]);
    }
}

pub fn format_2_digits(target: &mut Vec<u8>, data: u32) {
    let data = data % 100;
    target.push((data / 10) as u8 + b'0');
    target.push((data % 10) as u8 + b'0');
}

pub fn to_ascii_n_decimals(number: f32, decimals: u32, s: &mut Vec<u8>) {
    if decimals < 1 || decimals > 9 { return; }
    let scale = POWER_OF_TEN[decimals as usize];
    let negative = number < 0.0;
    let magnitude = if negative { -number } else { number };
    let (mut whole, mut fraction): (u32, u32);
    if magnitude != magnitude {
        whole = 0;
        fraction = 0;
    } else if magnitude >= 2147483648.0f32 {
        whole = 2147483647;
        fraction = 0;
    } else {
        whole = magnitude as u32;
        // (magnitude - (float)whole) * (float)scale + 0.5f  -- am Geraet ein vfma
        fraction = fm(magnitude - whole as f32, scale as f32, 0.5f32) as u32;
        if fraction >= scale {
            fraction -= scale;
            whole += 1;
        }
    }
    if negative && (whole != 0 || fraction != 0) { s.push(b'-'); }
    format_integer(s, whole as i32);
    s.push(b'.');
    let mut digit = scale / 10;
    while digit > 0 {
        s.push(b'0' + (fraction / digit) as u8);
        fraction %= digit;
        digit /= 10;
    }
}

pub fn itoa(value: i32, base: i32) -> Vec<u8> {
    let mut out = Vec::new();
    if base < 2 || base > 36 { return out; }
    let mut value = value;
    let mut tmp_value;
    loop {
        tmp_value = value;
        value /= base;
        let idx = 35 + (tmp_value as i64 - value as i64 * base as i64) as i32;
        out.push(ASCII_TABLE[idx as usize]);
        if value == 0 { break; }
    }
    if tmp_value < 0 { out.push(b'-'); }
    out.reverse();
    out
}

pub fn utox(result: &mut Vec<u8>, mut value: u32, nibbles: u8) {
    for _ in 0..nibbles {
        // C++: (value >> 4*(nibbles-1)) & 0x0f ; value <<= 4
        result.push(HEXDIGITS[((value >> (4 * (nibbles as u32 - 1))) & 0x0f) as usize]);
        value <<= 4;
    }
}

pub fn lutox(result: &mut Vec<u8>, value: u64) {
    utox(result, (value >> 32) as u32, 8);
    utox(result, (value & 0xffff_ffff) as u32, 8);
}

/// my_itoa (rekursiv wie im Original; INT_MIN gaebe im Original eine Endlosrekursion und wird hier nicht behandelt)
pub fn my_itoa(target: &mut Vec<u8>, value: i32) {
    if value < 0 {
        target.push(b'-');
        return my_itoa(target, value.wrapping_neg());
    }
    if value < 10 {
        target.push(value as u8 + b'0');
    } else {
        my_itoa(target, value / 10);
        my_itoa(target, value % 10);
    }
}

pub fn my_ftoa(target: &mut Vec<u8>, mut value: f32) {
    if !value.is_finite() {
        let text: &[u8] = if value.is_nan() { b"nan" } else if value > 0.0 { b"inf" } else { b"-inf" };
        target.extend_from_slice(text);
        return;
    }
    if value < 0.0 {
        target.push(b'-');
        value = -value;
    }
    if value < 0.0000001f32 {
        target.extend_from_slice(b"0.0");
        return;
    }
    let mut exponent: i32 = 0;
    while value >= 10.0 {
        value /= 10.0;
        exponent += 1;
    }
    while value < 1.0 {
        value *= 10.0;
        exponent -= 1;
    }
    let mut digit = value as u8;
    value -= digit as f32;
    target.push(digit + b'0');
    target.push(b'.');
    for _ in 0..(if cfg!(feature = "mutant15") { 6 } else { 7 }) {
        value *= 10.0;
        digit = value as u8;
        value -= digit as f32;
        target.push(digit + b'0');
    }
    target.push(b'e');
    my_itoa(target, exponent);
}

fn is_digit(c: u8) -> bool { c.is_ascii_digit() }

/// my_atof: `s` bis zum ersten NUL bzw. Ende
pub fn my_atof(s: &[u8]) -> f32 {
    let at = |i: usize| -> u8 { if i < s.len() { s[i] } else { 0 } };
    let mut i = 0;
    let mut sign: i32 = 1;
    if at(i) == b'+' || at(i) == b'-' {
        if at(i) == b'-' { sign = -1; }
        i += 1;
    }
    let mut v: f64 = 0.0;
    while is_digit(at(i)) {
        v = v * 10.0 + (at(i) - b'0') as f64;
        i += 1;
    }
    if at(i) == b'.' {
        let mut p: f64 = 0.1;
        i += 1;
        while is_digit(at(i)) {
            v += (at(i) - b'0') as f64 * p;
            p *= 0.1;
            i += 1;
        }
    }
    if at(i) == b'e' || at(i) == b'E' {
        i += 1;
        let mut es: i32 = 1;
        if at(i) == b'+' || at(i) == b'-' {
            if at(i) == b'-' { es = -1; }
            i += 1;
        }
        let mut e: i32 = 0;
        while is_digit(at(i)) {
            if e < 100 { e = e * 10 + (at(i) - b'0') as i32; }
            i += 1;
        }
        let mut scale: f64 = 1.0;
        e *= es;
        while e > 0 { scale *= 10.0; e -= 1; }
        while e < 0 { scale *= 0.1; e += 1; }
        if v != 0.0 { v *= scale; }
    }
    if v > f32::MAX as f64 { return sign as f32 * f32::INFINITY; }
    if v < f32::MIN_POSITIVE as f64 { return 0.0; }
    sign as f32 * (v as f32)
}
