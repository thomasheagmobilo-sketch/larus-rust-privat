//! Faelle aus `tests/gnss_new_data`, `tests/gnss_stall`, `tests/second_gnss` und gestoerte Rahmen.
use crate::config::*;
use crate::driver::*;
use crate::parse::*;
use crate::*;

const PVT: (u8, usize) = (0x07, 92);
const REL: (u8, usize) = (0x3c, 64);
const DAH: (u8, usize) = (0x45, 60);

#[derive(Clone, Copy, PartialEq)]
enum E { Ok, Preamble, Checksum }

fn seal(f: &mut [u8]) {
    let n = f.len();
    let (mut a, mut b) = (0u8, 0u8);
    for &x in &f[2..n - 2] { a = a.wrapping_add(x); b = b.wrapping_add(a); }
    f[n - 2] = a;
    f[n - 1] = b;
}
fn frame((id, len): (u8, usize), payload: &[u8], error: E) -> Vec<u8> {
    let mut f = vec![0xb5, 0x62, 0x01, id, len as u8, 0];
    f.extend_from_slice(payload);
    f.resize(len + 8, 0);
    seal(&mut f);
    if error == E::Checksum { f[len + 7] = f[len + 7].wrapping_add(1); }
    if error == E::Preamble { f[3] = 0x99; }
    f
}
fn set(p: &mut [u8], o: usize, v: i32) { p[o..o + 4].copy_from_slice(&v.to_le_bytes()); }
fn pvt_payload(fix_flags: u8) -> Vec<u8> {
    let mut p = vec![0u8; 92];
    p[4..6].copy_from_slice(&2026u16.to_le_bytes());
    p[6] = 12; p[7] = 9; p[20] = 3; p[21] = fix_flags;
    set(&mut p, 48, 30000);
    p
}
fn pvt(e: E) -> Vec<u8> { frame(PVT, &pvt_payload(1), e) }
fn rel(flags: u32, heading: i32) -> Vec<u8> {
    let mut p = vec![0u8; 64];
    set(&mut p, 8, 100); set(&mut p, 12, -200); set(&mut p, 24, heading); set(&mut p, 60, flags as i32);
    p[32] = 5; p[33] = 0xfb;
    frame(REL, &p, E::Ok)
}
fn dah(flags: u32, heading: i32) -> Vec<u8> {
    let mut p = vec![0u8; 60];
    set(&mut p, 8, 1000); set(&mut p, 24, heading); set(&mut p, 56, flags as i32);
    frame(DAH, &p, E::Ok)
}
fn cat(a: Vec<u8>, b: Vec<u8>) -> Vec<u8> { [a, b].concat() }
fn f32_at(c: &Coordinates, o: usize) -> f32 { f32::from_le_bytes(c[o..o + 4].try_into().unwrap()) }

fn decode(c: &mut Coordinates, r: Receiver, b: &[u8]) -> Decoded {
    match r { Receiver::M9n | Receiver::F9pF9h => update(c, b), _ => update_combined(c, b, r) }
}
fn check(r: Receiver, b: &[u8], expect_new: bool) {
    let mut c = [0u8; 72];
    let d = decode(&mut c, r, b);
    let decoded = c[36] == 26;
    let new = pvt_data_updated(d.result, r, b);
    assert_eq!((new, decoded), (expect_new, expect_new), "{r:?} {:?}", d.result);
}
const COMBINED: [(Receiver, (u8, usize)); 2] = [(Receiver::F9pF9p, REL), (Receiver::X20d, DAH)];

// ---- tests/gnss_new_data ----
#[test]
fn single_receiver() {
    check(Receiver::M9n, &pvt(E::Ok), true);
    check(Receiver::M9n, &pvt(E::Preamble), false);
    check(Receiver::M9n, &pvt(E::Checksum), false);
    check(Receiver::F9pF9h, &pvt(E::Ok), true);
}

#[test]
fn stale_heading() {
    for (r, id) in COMBINED {
        let b = cat(pvt(E::Ok), frame(id, &[], E::Preamble));
        let mut c = [0u8; 72];
        c[43] = SAT_FIX | SAT_HEADING;
        update_combined(&mut c, &b, r);
        assert_eq!(c[43] & SAT_HEADING, 0);
    }
}

#[test]
fn pvt_first() {
    for (r, id) in COMBINED {
        for e in [E::Ok, E::Preamble, E::Checksum] { check(r, &cat(pvt(E::Ok), frame(id, &[], e)), true); }
        check(r, &cat(pvt(E::Checksum), frame(id, &[], E::Ok)), false);
        check(r, &cat(pvt(E::Preamble), frame(id, &[], E::Ok)), false);
    }
}

#[test]
fn heading_first() {
    for (r, id) in COMBINED {
        check(r, &cat(frame(id, &[], E::Ok), pvt(E::Ok)), true);
        check(r, &cat(frame(id, &[], E::Checksum), pvt(E::Ok)), false);
        check(r, &cat(frame(id, &[], E::Ok), pvt(E::Preamble)), false);
        check(r, &cat(frame(id, &[], E::Ok), pvt(E::Checksum)), false);
    }
}

#[test]
fn dead_gnss() {
    let mut c = [0xAAu8; 72];
    let b = frame(PVT, &pvt_payload(0), E::Ok);
    let d = update(&mut c, &b);
    assert_eq!(d.result, GnssResult::NoFix);
    assert!(pvt_data_updated(d.result, Receiver::M9n, &b));
    assert!(c[16..36].iter().all(|&x| x == 0));
    assert_eq!(c[43], 0);
}

// ---- gestoerte Rahmen und Grenzwerte ----
#[test]
fn every_flipped_bit_is_rejected() {
    for (good, f) in [(pvt(E::Ok), update as fn(&mut Coordinates, &[u8]) -> Decoded), (rel(0x137, 1), update_delta_f9x), (dah(0x40, 1), update_delta_x20d)] {
        for i in 0..good.len() * 8 {
            let mut b = good.clone();
            b[i / 8] ^= 1 << (i % 8);
            assert!(f(&mut [0; 72], &b).result.is_error(), "Bit {i}");
        }
    }
}

#[test]
fn shifted_frame() {
    let good = pvt(E::Ok);
    for shift in 1..good.len() {
        let mut b = good.clone();
        b.rotate_left(shift);
        assert_eq!(update(&mut [0; 72], &b).result, GnssResult::Error1);
    }
}

#[test]
fn wrong_class_id_length() {
    let mut c = [0u8; 72];
    let d = update(&mut c, &rel(0x137, 0));
    assert_eq!((d.result, d.log_event), (GnssResult::Error1, Some(8 | 0x013c << 8)));
    assert_eq!(update_delta_f9x(&mut c, &pvt(E::Ok)).result, GnssResult::Error5);
    assert_eq!(update_delta_x20d(&mut c, &rel(0x137, 0)).result, GnssResult::Error3);
    // richtige Pruefsumme, falsches Laengenfeld (Low- und High-Byte)
    for (o, v) in [(4, 91), (5, 1)] {
        let mut b = pvt(E::Ok);
        b[o] = v;
        seal(&mut b);
        c[43] = 0xff;
        assert_eq!(update(&mut c, &b).result, GnssResult::Error2);
        assert_eq!(c[43], 0);
    }
    let mut b = rel(0x137, 0);
    b[4] = 40;
    seal(&mut b);
    assert_eq!(update_delta_f9x(&mut c, &b).result, GnssResult::Error6);
}

#[test]
fn f9x_heading_validity() {
    for (flags, ok) in [(0x137u32, true), (0x337, true), (0xffff_ff37, true), (0x037, false), (0x136, false), (0x135, false),
                        (0x133, false), (0x12f, false), (0x127, false), (0x117, false), (0x107, false), (0x177, false), (0, false)] {
        let mut c = [0u8; 72];
        c[43] = SAT_FIX | SAT_HEADING;
        c[64..68].copy_from_slice(&1.0f32.to_le_bytes());
        let d = update_delta_f9x(&mut c, &rel(flags, 9_000_000));
        assert_eq!(d.result == GnssResult::HaveFix, ok, "{flags:x}");
        assert_eq!(c[43], if ok { 3 } else { 1 });
        assert!((f32_at(&c, 64) - if ok { core::f32::consts::FRAC_PI_2 } else { 0.0 }).abs() < 1e-6);
        // die Basislinie wird auch ohne gueltiges Heading uebernommen
        assert!((f32_at(&c, 52) - 1.0005).abs() < 1e-6 && (f32_at(&c, 56) + 2.0005).abs() < 1e-6);
    }
}

#[test]
fn x20d_heading_validity() {
    for (flags, ok) in [(0x40u32, true), (0xffff_ffff, true), (0x05, false), (0xffff_ffbf, false)] {
        let mut c = [0u8; 72];
        c[43] = SAT_HEADING;
        assert_eq!(update_delta_x20d(&mut c, &dah(flags, 18_000_000)).result, GnssResult::HaveFix);
        assert_eq!(c[43] != 0, ok);
        assert!((f32_at(&c, 64) - if ok { core::f32::consts::PI } else { 0.0 }).abs() < 1e-6);
        assert!((f32_at(&c, 52) - 1.0).abs() < 1e-6);
    }
    // nach Pruefsummenfehler bleibt der Winkel stehen, nur das Bit faellt (wie C++)
    let mut c = [0u8; 72];
    update_delta_x20d(&mut c, &dah(0x40, 18_000_000));
    let mut b = dah(0x40, 0);
    b[67] ^= 1;
    update_delta_x20d(&mut c, &b);
    assert!(c[43] == 0 && f32_at(&c, 64) > 3.0);
}

#[test]
fn extreme_values() {
    let mut p = vec![0xffu8; 92];
    set(&mut p, 24, i32::MIN); set(&mut p, 28, i32::MAX); set(&mut p, 32, 400_000); set(&mut p, 36, 0);
    p[20] = 3;
    let mut c = [0u8; 72];
    let d = update(&mut c, &frame(PVT, &p, E::Ok));
    assert_eq!(d.result, GnssResult::HaveFix);
    assert_eq!(f64::from_le_bytes(c[0..8].try_into().unwrap()), i32::MAX as f64 * 1e-7);
    assert_eq!(c[36], (65535 % 100) as u8);
    assert_eq!(c[43], SAT_FIX | 0xC0);
    // 4000 dm passen; 40000 dm laufen wie auf dem Ziel ueber
    assert_eq!(i16::from_le_bytes([c[48], c[49]]), 4000);
    set(&mut p, 32, 4_000_000);
    update(&mut c, &frame(PVT, &p, E::Ok));
    assert_eq!(i16::from_le_bytes([c[48], c[49]]), 40000u16 as i16);
}

#[test]
fn fma_is_correctly_rounded() {
    // exakt in Festkomma (2^-64); `f32::mul_add` taugt unter Windows/MinGW nicht als Vergleich
    let fix = |x: f32| (x as f64 * 18446744073709551616.0) as i128;
    let mut x = 0x1234_5678_9abc_def0u64;
    let mut next = || { x ^= x << 13; x ^= x >> 7; x ^= x << 17; x };
    for i in 0..2_000_000 {
        let v = next();
        let n = if i % 2 == 0 { v as i32 } else { (v % 200_001) as i32 - 100_000 };
        let (a, b, c) = (0.01f32, n as f32, 0.0001f32 * ((v >> 40) as i8 as f32));
        // 0.01f = m * 2^-30, ganzzahliges b: Produkt exakt
        let exact = (a as f64 * 1073741824.0) as i128 * (b as i128) * (1i128 << 34) + fix(c);
        let r = fma32(a, b, c);
        let d = (fix(r) - exact).abs();
        for other in [f32::from_bits(r.to_bits().wrapping_add(1)), f32::from_bits(r.to_bits().wrapping_sub(1))] {
            if !other.is_finite() { continue; }
            let e = (fix(other) - exact).abs();
            assert!(d < e || (d == e && r.to_bits() & 1 == 0), "{n} {c} {r}");
        }
    }
}

#[test]
fn configuration_value() {
    use Receiver::*;
    for (v, r) in [(0.0, M9n), (1.0, M9n), (1.4, M9n), (1.5, F9pF9p), (2.0, F9pF9p), (3.0, F9pF9h), (4.0, X20d), (4.1, M9n), (-1.0, M9n), (f32::NAN, M9n), (1e30, M9n)] {
        assert_eq!(Receiver::from_config(v), r, "{v}");
    }
    assert_eq!([M9n, F9pF9p, F9pF9h, X20d].map(|r| primary(r).frame_len), [100, 172, 100, 168]);
}

// ---- Treiber USART3 ----
#[test]
fn primary_sequence_and_timeouts() {
    let mut d = PrimaryDriver::new(Receiver::M9n);
    let mut c = [0u8; 72];
    let b = pvt(E::Ok);
    let mut h = |e, t| d.handle(e, t, &b, &mut c).to_vec();
    assert_eq!(h(Event::Start, 0), [Action::SetBaud(115200), Action::Arm(100)]);
    assert_eq!(h(Event::Tick, 249), []);
    assert_eq!(h(Event::Tick, 250), [Action::Abort, Action::Log(0x106), Action::Arm(100)]);
    assert_eq!(h(Event::Half, 300), []);
    assert_eq!(h(Event::Tick, 324), []);
    assert_eq!(h(Event::Tick, 325), [Action::Abort, Action::Log(0x206), Action::Arm(100)]);
    h(Event::Half, 400);
    let a = h(Event::Full, 409);
    assert_eq!(a[0], Action::Abort);
    assert!(matches!(a[1], Action::FatTime(_)));
    assert_eq!(a[2..], [Action::DataReady, Action::Arm(100)]);
    // verspaetetes Ereignis: erst die Frist
    h(Event::Half, 500);
    assert_eq!(h(Event::Full, 600), [Action::Abort, Action::Log(0x206), Action::Arm(100)]);
    assert_eq!(h(Event::ArmFailed, 600), [Action::Abort]);
    assert_eq!(h(Event::Tick, 609), []);
    assert_eq!(h(Event::Tick, 610), [Action::Arm(100)]);
}

#[test]
fn primary_data_errors() {
    for (b, extra) in [(pvt(E::Checksum), vec![Action::Log(0x30306)]), (pvt(E::Preamble), vec![Action::Log(8 | 0x0199 << 8), Action::Log(0x20306)])] {
        let mut d = PrimaryDriver::new(Receiver::M9n);
        let mut c = [0u8; 72];
        d.handle(Event::Start, 0, &b, &mut c);
        d.handle(Event::Half, 1, &b, &mut c);
        let mut want = vec![Action::Abort];
        want.extend(extra);
        assert_eq!(d.handle(Event::Full, 2, &b, &mut c).to_vec(), want);
        // erst nach der Ruhepause wieder scharf
        assert_eq!(d.handle(Event::Tick, 11, &b, &mut c).to_vec(), []);
        assert_eq!(d.handle(Event::Tick, 12, &b, &mut c).to_vec(), [Action::Arm(100)]);
    }
}

#[test]
fn f9p_config_messages() {
    let mut d = PrimaryDriver::new(Receiver::F9pF9p);
    let mut c = [0u8; 72];
    let b = [0u8; BUFFER_LEN];
    let mut h = |e, t| d.handle(e, t, &b, &mut c).to_vec();
    assert_eq!(h(Event::Start, 5), [Action::SetBaud(115200), Action::Transmit(&F9P_CONFIG_MESSAGES[0])]);
    assert_eq!(h(Event::Tick, 14), []);
    assert_eq!(h(Event::Tick, 15), [Action::Transmit(&F9P_CONFIG_MESSAGES[1])]);
    assert_eq!(h(Event::Tick, 25), [Action::Transmit(&F9P_CONFIG_MESSAGES[2])]);
    assert_eq!(h(Event::Tick, 35), [Action::Arm(172)]);
}

// ---- tests/second_gnss ----
/// (Zustand, geloescht um, wieder gesetzt um, Heading gueltig)
fn second(silent: core::ops::Range<u32>, until: u32) -> (u32, u32, u32, bool) {
    let mut d = SecondDriver::new();
    let mut c = [0u8; 72];
    let b = rel(0x137, 0);
    let (mut state, mut cleared, mut back, mut pending) = (0, 0, 0, None::<(u32, u32)>);
    for now in 0..until {
        // der Empfaenger liefert 2 ms nach dem Start beide Interrupts
        let ev = match pending {
            Some((t, n)) if now >= t && !silent.contains(&now) => { pending = (n > 1).then_some((t + 1, n - 1)); Event::Half }
            _ if now == 0 => Event::Start,
            _ => Event::Tick,
        };
        for a in d.handle(ev, now, &b, &mut c).iter() {
            match *a {
                Action::Arm(n) => { assert_eq!(n, 72); pending = Some((now + 1, 2)); }
                Action::SetState(s) => { if state & s == 0 && cleared != 0 && back == 0 { back = now; } state |= s; }
                Action::ClearState(s) => { state &= !s; if cleared == 0 { cleared = now; } }
                _ => {}
            }
        }
    }
    (state, cleared, back, c[43] & SAT_HEADING != 0)
}

#[test]
fn second_receiving() { assert_eq!(second(0..0, 10000), (D_GNSS_AVAILABLE, 0, 0, true)); }
#[test]
fn second_goes_silent() {
    let (state, cleared, _, valid) = second(3000..u32::MAX, 10000);
    assert!(state == 0 && !valid && cleared > 3800 && cleared < 4500, "{cleared}");
}
#[test]
fn second_never_starts() {
    let (state, _, _, valid) = second(0..u32::MAX, 5000);
    assert!(state == 0 && !valid);
}
#[test]
fn second_recovers() {
    let (state, _, back, valid) = second(3000..6000, 10000);
    assert!(state != 0 && valid && back >= 6000 && back < 6500, "{back}");
}

// ---- tests/gnss_stall ----
/// (Meldungen "kein Fix", erste um Tick, Navigator hat Fix, Systemzustand)
fn stall(r: Receiver, gap: core::ops::Range<u32>, mut state: u32, second_lost: bool) -> (u32, u32, bool, u32) {
    let mut w = Watchdog::default();
    let (mut reports, mut first, mut nav, mut fix) = (0, 0, false, 0);
    for tick in 1..=600u32 {
        if second_lost && tick == 200 { state &= !D_GNSS_AVAILABLE; }
        let new = tick % 10 == 0 && !gap.contains(&tick);
        if new { fix = SAT_FIX; }
        let s = w.cycle(new, r);
        if s.clear_fix { fix = 0; }
        state = (state | s.set_state) & !s.clear_state;
        if s.update_navigator {
            nav = fix != 0;
            if !nav { if reports == 0 { first = tick; } reports += 1; }
        }
    }
    (reports, first, nav, state)
}

#[test]
fn stall_reported_once() {
    let (n, first, nav, _) = stall(Receiver::M9n, 200..u32::MAX, 0, false);
    assert!(n == 1 && (280..=300).contains(&first) && !nav, "{n} {first}");
}
#[test]
fn stall_short_gap() {
    let (n, _, nav, _) = stall(Receiver::M9n, 200..280, 0, false);
    assert!(n == 0 && nav);
}
#[test]
fn stall_recovers() {
    let (n, _, nav, state) = stall(Receiver::M9n, 200..400, 0, false);
    assert!(n == 1 && nav && state & GNSS_AVAILABLE != 0);
}
#[test]
fn stall_second_receiver_lost() {
    let (.., state) = stall(Receiver::F9pF9h, 100000..100001, D_GNSS_AVAILABLE, true);
    assert_eq!(state, GNSS_AVAILABLE);
    assert_eq!(stall(Receiver::F9pF9p, 100000..100001, 0, false).3, GNSS_AVAILABLE | D_GNSS_AVAILABLE);
}

/// Empfaenger mit 10 Hz an einer nachgebildeten UART (87 us je Byte) samt DMA; vor dem dritten Datensatz kommen `stray` Stoerbytes.
/// Der Treiber wird sofort im Interrupt bedient. Ergebnis: (fehlerhafte Datensaetze, gute unter den letzten 5)
fn stream(r: Receiver, record: &[u8], stray: usize) -> (u32, u32) {
    let mut d = PrimaryDriver::new(r);
    let mut c: Coordinates = [0; 72];
    let mut buffer = [0u8; config::BUFFER_LEN];
    let (mut pos, mut len) = (0usize, 0usize);   // len 0 = DMA aus
    let (mut errors, mut good) = (0, 0);
    let mut line: Vec<(u32, u8)> = Vec::new();   // (Zeit in us, Byte)
    for n in 0..20u32 {
        let start = 100_000 * (n + 1);
        if n == 2 { for i in 0..stray { line.push((start - 87 * (stray - i) as u32, 0x55)); } }
        for (i, &b) in record.iter().enumerate() { line.push((start + 87 * i as u32, b)); }
    }
    let mut next = 0;
    let mut step = |e: Event, now_us: u32, buffer: &[u8], pos: &mut usize, len: &mut usize| {
        for a in d.handle(e, now_us / 1000, buffer, &mut c).iter() {
            match *a {
                Action::Arm(n) => { *pos = 0; *len = n; }
                Action::Abort => *len = 0,
                Action::DataReady => if now_us > 1_550_000 { good += 1; },
                Action::Log(l) if l & 0xffff == 0x0306 => errors += 1,
                _ => {}
            }
        }
    };
    step(Event::Start, 0, &buffer, &mut pos, &mut len);
    for us in 1..2_100_000u32 {
        if us % 1000 == 0 { step(Event::Tick, us, &buffer, &mut pos, &mut len); }
        while next < line.len() && line[next].0 == us {
            if len != 0 && pos < len {
                buffer[pos] = line[next].1; pos += 1;
                if pos == len / 2 { step(Event::Half, us, &buffer, &mut pos, &mut len); }
                else if pos == len { step(Event::Full, us, &buffer, &mut pos, &mut len); }
            }
            next += 1;
        }
    }
    (errors, good)
}
/// Stoerbytes vor einem Datensatz duerfen den Empfang nicht auf Dauer verschieben
#[test]
fn stray_bytes_do_not_shift_forever() {
    let cases = [(Receiver::M9n, pvt(E::Ok)), (Receiver::F9pF9h, pvt(E::Ok)),
                 (Receiver::F9pF9p, cat(pvt(E::Ok), rel(0x137, 100))), (Receiver::X20d, cat(pvt(E::Ok), dah(0x137, 100)))];
    for (r, record) in cases {
        assert_eq!(stream(r, &record, 0), (0, 5), "{r:?} ohne Stoerung");
        for stray in 1..=record.len() + 3 {
            let (errors, good) = stream(r, &record, stray);
            assert!(errors <= 2 && good == 5, "{r:?}, {stray} Stoerbytes: {errors} Fehler, {good} von 5 gut");
        }
    }
}
