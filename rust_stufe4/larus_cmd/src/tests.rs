//! Faelle der C++-Host-Tests (tests/can_listener, can_config_read, nmea_listener, mag_calc_request), Fehleingaben
//! und der Vergleich mit dem Original (`ref/run.sh`).
use super::*;

/// ein Wert fuer alle Parameter wie in den C++-Stubs
#[derive(Default)]
struct One { value: Option<f32>, writes: u32, airborne: bool, fail_write: bool }
impl Params for One {
    fn read(&mut self, _: u32) -> Option<f32> { self.value }
    fn write(&mut self, _: u32, v: f32) -> bool {
        self.writes += 1;
        if self.fail_write { return false; }
        self.value = Some(v);
        true
    }
    fn airborne(&mut self) -> bool { self.airborne }
}

fn frame(id: u16, dlc: u16, h0: u16, b2: u8, v: f32) -> CanFrame {
    let mut data = [0u8; 8];
    data[..2].copy_from_slice(&h0.to_le_bytes());
    data[2] = b2;
    data[4..].copy_from_slice(&v.to_le_bytes());
    CanFrame { id, dlc, data }
}
fn value(item: u16, dlc: u16, v: f32) -> CanFrame { frame(0x402, dlc, item, 0, v) }
fn param_write(dlc: u16, v: f32) -> CanFrame { frame(0x402, dlc, 0x2007, 1, v) }
fn tilt_write(dlc: u16, v: f32) -> CanFrame { frame(0x402, dlc, 0x2000, 1, v) }
fn all(dlc: u16, v: f32) -> Vec<CanFrame> {
    let mut f: Vec<_> = [ITEM_MC, ITEM_BUGS, ITEM_QNH, ITEM_BALLAST_FRACTION].iter().map(|&i| value(i, dlc, v)).collect();
    f.push(param_write(dlc, v));
    f
}

/// (Einstellungen, EEPROM-Schreibzugriffe, Neustarts der Lagerechnung)
fn run_can(frames: &[CanFrame], store: &mut One) -> (usize, u32, usize) {
    let mut l = CanListener::new();
    let (mut settings, mut restarts) = (0, 0);
    for f in frames {
        match l.on_frame(f, 0, store) {
            CanAction::Setting(_) => settings += 1,
            CanAction::Stored { effect: Some(Effect::SensorOrientationChanged), .. } => restarts += 1,
            _ => {}
        }
    }
    (settings, store.writes, restarts)
}

#[test]
fn can_full_frames() {
    let mut f = all(8, 1.0);
    f.push(value(ITEM_VARIO_MODE, 3, 0.0));
    assert_eq!(run_can(&f, &mut One::default()), (5, 1, 0));
}
#[test]
fn can_short_frames() {
    let mut f = all(2, 1.0);
    f.extend(all(4, 1.0));
    f.push(value(ITEM_VARIO_MODE, 2, 0.0));
    assert_eq!(run_can(&f, &mut One::default()), (0, 0, 0));
}
#[test]
fn can_not_finite() {
    let mut f = all(8, f32::NAN);
    f.extend(all(8, f32::INFINITY));
    f.extend(all(8, f32::NEG_INFINITY));
    assert_eq!(run_can(&f, &mut One::default()), (0, 0, 0));
}
#[test]
fn can_denormal() {
    assert_eq!(run_can(&all(8, 1e-40), &mut One::default()), (0, 0, 0));
}
#[test]
fn can_tilt_in_flight() {
    let mut s = One { value: Some(0.1), airborne: true, ..Default::default() };
    assert_eq!(run_can(&[tilt_write(8, 0.2), param_write(8, 3.0)], &mut s), (0, 1, 0));
}
#[test]
fn can_tilt_angle() {
    let mut s = One { value: Some(0.1), ..Default::default() };
    let mut short = tilt_write(2, 0.5);
    short.data[0] = 0x07; // VARIO_TC, ohne Byte 2
    assert_eq!(run_can(&[tilt_write(8, 0.1), tilt_write(8, 0.2), tilt_write(8, 0.2), short], &mut s), (0, 3, 1));
}

fn config_read(value_stored: Option<f32>, gets: &[u16]) -> (usize, usize) {
    let mut s = One { value: value_stored, ..Default::default() };
    let mut l = CanListener::new();
    let mut answers = 0;
    for &id in gets {
        if let CanAction::Answer(a) = l.on_frame(&frame(0x402, 3, id, 0, 0.0), 0, &mut s) {
            assert_eq!((a.id, a.dlc, a.h0(), f32::from_bits(a.w1())), (0x12f, 8, id, value_stored.unwrap()));
            answers += 1;
        }
    }
    let later = matches!(l.on_frame(&value(ITEM_MC, 8, 1.5), 0, &mut s), CanAction::Setting(_));
    (answers, later as usize)
}
#[test]
fn can_config_read_stored() { assert_eq!(config_read(Some(30.0), &[0x2007]), (1, 1)); }
#[test]
fn can_config_read_never_stored() { assert_eq!(config_read(None, &[0x2007]), (0, 1)); }
#[test]
fn can_config_read_all_never_stored() {
    let ids: Vec<u16> = (0x2000..0x2000 + 17).collect();
    assert_eq!(config_read(None, &ids), (0, 1));
}

#[test]
fn can_values_commands_and_unknown() {
    let mut l = CanListener::new();
    let mut s = One::default();
    let mut run = |f: CanFrame| l.on_frame(&f, 0, &mut s);
    let set = |a| match a { CanAction::Setting(s) => (s.kind, s.value), other => panic!("{other:?}") };
    assert_eq!(set(run(value(ITEM_MC, 8, 9.0))), (SettingType::McReady, 5.0));
    assert_eq!(set(run(value(ITEM_MC, 8, -1.0))), (SettingType::McReady, 0.0));
    assert_eq!(set(run(value(ITEM_QNH, 8, 1.0))), (SettingType::Qnh, 87000.0));
    assert_eq!(set(run(value(ITEM_QNH, 8, 1e9))), (SettingType::Qnh, 110000.0));
    assert_eq!(set(run(value(ITEM_BUGS, 8, -7.0))), (SettingType::Bugs, -7.0));
    assert_eq!(set(run(value(ITEM_BALLAST_FRACTION, 8, 7.0))), (SettingType::Ballast, 7.0));
    assert_eq!(set(run(frame(0x412, 3, ITEM_VARIO_MODE, 200, 0.0))), (SettingType::VarioMode, 200.0));
    for (i, c) in [Command::MeasureCalibLeft, Command::MeasureCalibRight, Command::MeasureCalibLevel,
                   Command::SetSensorRotation, Command::FineTuneCalib].iter().enumerate() {
        assert_eq!(run(value(0x3000 + i as u16, 2, 0.0)), CanAction::Command(*c));
    }
    assert_eq!(run(value(CMD_RESET_SENSOR, 2, 0.0)), CanAction::Reset);
    // unbekannte Elemente, falsche Kennung, falsche Laenge
    for item in [0u16, 2, 5, 0x1fff, 0x2011, 0x3006, 0xffff] {
        assert_eq!(run(frame(0x402, 8, item, 1, 1.0)), CanAction::None);
    }
    assert_eq!(run(frame(0x403, 8, ITEM_MC, 0, 1.0)), CanAction::None);
    assert_eq!(run(frame(0x522, 8, ITEM_MC, 0, 1.0)), CanAction::Setting(Setting { kind: SettingType::McReady, value: 1.0 }));
    assert_eq!(run(value(ITEM_MC, 1, 1.0)), CanAction::None);
    assert_eq!(run(value(CMD_TUNE, 1, 1.0)), CanAction::None);
    assert_eq!(run(frame(0x402, 8, 0x2007, 2, 1.0)), CanAction::None);
    assert_eq!(command_event(Command::HorizonLockChanged), 0x905);
}

#[test]
fn can_store_events_and_effects() {
    let mut l = CanListener::new();
    let mut s = One::default();
    let effects = [Some(Effect::SensorOrientationChanged); 3].into_iter()
        .chain([Some(Effect::Command(Command::TunePressureGauges)); 3])
        .chain([None])
        .chain([Some(Effect::Command(Command::TimeConstantChanged)); 4])
        .chain([None])
        .chain([Some(Effect::Command(Command::GnssConfigChanged)); 3])
        .chain([Some(Effect::Command(Command::TimeConstantChanged)), Some(Effect::Command(Command::HorizonLockChanged))]);
    for (i, effect) in effects.enumerate() {
        s.value = None;
        let got = l.on_frame(&frame(0x402, 8, 0x2000 + i as u16, 1, 1.0), 0, &mut s);
        assert_eq!(got, CanAction::Stored { event: 4 | (PARAMETER_LIST[i] << 8) + 0x10000, effect });
    }
    s.fail_write = true;
    assert_eq!(l.on_frame(&param_write(8, 1.0), 0, &mut s), CanAction::Stored { event: 4 | (30 << 8), effect: None });
}

#[test]
fn magnetometer_and_timeout() {
    let mut l = CanListener::new();
    let mut s = One::default();
    assert!(!l.magnetometer_expired(100));
    assert!(l.magnetometer_expired(101));
    let mut data = [0u8; 8];
    data[..6].copy_from_slice(&[75, 0, 0xb5, 0xff, 0xff, 0x7f]);
    let f = CanFrame { id: 0x070, dlc: 6, data };
    let k = 0.01333333f32;
    assert_eq!(l.on_frame(&f, u32::MAX - 10, &mut s), CanAction::Magnetometer([75.0 * k, -75.0 * k, 32767.0 * k]));
    assert!(!l.magnetometer_expired(89)); // Ueberlauf: genau 100 ms
    assert!(l.magnetometer_expired(90));
    for (id, dlc) in [(0x070, 5), (0x070, 8), (0x071, 6)] {
        assert_eq!(l.on_frame(&CanFrame { id, dlc, data }, 500, &mut s), CanAction::None);
    }
    assert!(l.magnetometer_expired(500));
}

fn sentence(body: &[u8]) -> Vec<u8> {
    let sum = body.iter().fold(0u8, |a, c| a ^ c);
    let mut s = vec![b'$'];
    s.extend_from_slice(body);
    s.extend_from_slice(format!("*{sum:02X}\r\n").as_bytes());
    s
}
/// jeder Lauf mit neuem Zustand (das C++ startet die Funktion jedes Mal neu)
fn run_nmea(data: &[u8]) -> Vec<CanFrame> {
    let mut l = NmeaListener::new();
    data.iter().filter_map(|&b| l.push(b)).collect()
}
fn f1(f: &CanFrame) -> f32 { f32::from_bits(f.w1()) }

#[test]
fn nmea_values() {
    let sent = run_nmea(&sentence(b"PLARS,H,MC,1.5"));
    assert_eq!(sent.len(), 1);
    assert_eq!((sent[0].id, sent[0].dlc, sent[0].h0(), f1(&sent[0])), (0x522, 8, ITEM_MC, 1.5));
}
#[test]
fn nmea_after_cut_sentence() {
    let mut d = b"$XY*4".to_vec();
    d.extend(sentence(b"PLARS,H,MC,1.5"));
    assert_eq!(run_nmea(&d).len(), 1);
}
#[test]
fn nmea_non_finite() {
    for v in ["1e999", "-1e999", "0e99"] {
        for name in ["MC", "BAL", "BUGS", "QNH"] {
            for p in run_nmea(&sentence(format!("PLARS,H,{name},{v}").as_bytes())) {
                assert!(f1(&p).is_finite());
            }
        }
    }
}
#[test]
fn nmea_unreadable() {
    for name in ["MC", "BAL", "BUGS", "QNH"] {
        for v in ["", "abc", " 1013", "-", "."] {
            assert!(run_nmea(&sentence(format!("PLARS,H,{name},{v}").as_bytes())).is_empty());
        }
    }
    for v in ["0", "500", "1500"] {
        assert!(run_nmea(&sentence(format!("PLARS,H,QNH,{v}").as_bytes())).is_empty());
    }
    let q = run_nmea(&sentence(b"PLARS,H,QNH,1013.25"));
    assert!(q.len() == 1 && (f1(&q[0]) - 101325.0).abs() < 1.0);
    assert_eq!(run_nmea(&sentence(b"PLARS,H,MC,.5")).len(), 1);
}
#[test]
fn nmea_random() {
    let pieces: [&[u8]; 18] = [b"$", b"*", b"PLARS,H,", b"MC,", b"BAL,", b"BUGS,", b"QNH,", b"CIR,", b"g,s0",
        b"e", b"-", b".", b"9", b"0", b",", b"\r\n", b"\0", b"\xff"];
    let mut seed = 1u32;
    let mut rand = move || { seed = seed.wrapping_mul(1_103_515_245).wrapping_add(12345); (seed >> 16) as usize };
    for _ in 0..200_000 {
        let mut body = Vec::new();
        for _ in 0..rand() % 24 { body.extend_from_slice(pieces[rand() % 18]); }
        let data = if rand() & 1 != 0 { sentence(&body) } else { body };
        for p in run_nmea(&data) {
            assert!(p.h0() == ITEM_VARIO_MODE || f1(&p).is_finite());
        }
    }
}
#[test]
fn nmea_all_sentences_checksum_split_and_length() {
    let mut l = NmeaListener::new();
    let mut feed = |d: &[u8]| d.iter().filter_map(|&b| l.push(b)).collect::<Vec<_>>();
    let mode = |v: Vec<CanFrame>| { assert_eq!((v.len(), v[0].h0()), (1, ITEM_VARIO_MODE)); v[0].data[2] };
    assert_eq!(mode(feed(&sentence(b"PLARS,H,CIR,0"))), 1);
    assert_eq!(mode(feed(&sentence(b"PLARS,H,CIR,1"))), 0);
    assert_eq!(mode(feed(&sentence(b"g,s0"))), 0);
    assert_eq!(mode(feed(&sentence(b"g,s1"))), 1);
    assert_eq!(f1(&feed(&sentence(b"PLARS,H,BUGS,99"))[0]), 50.0f32 * 0.01 + 1.0);
    assert_eq!(f1(&feed(&sentence(b"PLARS,H,BUGS,-3"))[0]), 1.0);
    assert_eq!(f1(&feed(&sentence(b"PLARS,H,BAL,0.5"))[0]), 0.5);
    // Zustand bleibt stehen: der Vario-Rahmen traegt den alten Wert in Byte 4..8
    assert_eq!(f1(&feed(&sentence(b"PLARS,H,CIR,0"))[0]), 0.5);
    // geteilte Lieferung
    let s = sentence(b"PLARS,H,MC,2");
    assert!(feed(&s[..7]).is_empty());
    assert_eq!(feed(&s[7..]).len(), 1);
    // falsche Pruefsumme, Kleinbuchstaben, fehlendes '$', unbekannter Satz
    assert!(feed(b"$PLARS,H,MC,2*00\r\n").is_empty());
    let mut low = sentence(b"PLARS,H,MC,1.5");
    low.make_ascii_lowercase();
    assert!(feed(&low).is_empty());
    assert!(feed(&sentence(b"PLARS,H,MC,2")[1..]).is_empty());
    assert!(feed(&sentence(b"GPGGA,1,2")).is_empty());
    // laengster Satz: 39 Zeichen bis zur zweiten Pruefsummenziffer
    let fit = format!("PLARS,H,MC,{:0>23}", 1); // 1 + 34 + 3 = 38
    assert_eq!(feed(&sentence(fit.as_bytes())).len(), 1);
    assert_eq!(feed(&sentence(format!("PLARS,H,MC,{:0>24}", 1).as_bytes())).len(), 1);
    assert!(feed(&sentence(format!("PLARS,H,MC,{:0>25}", 1).as_bytes())).is_empty());
    // Abbruch durch Zeitablauf
    assert!(feed(&s[..7]).is_empty());
    l.reset();
    assert!(s[7..].iter().all(|&b| l.push(b).is_none()));
}
#[test]
fn atof_and_checksum_edges() {
    assert_eq!(my_atof(b"-0").to_bits(), 0);
    assert_eq!(my_atof(b"-1e999"), f32::NEG_INFINITY);
    assert_eq!(my_atof(b"1e-45").to_bits(), 0);
    assert_eq!(my_atof(b"+12.5e1x"), 125.0);
    assert_eq!(my_atof(b""), 0.0);
    assert!(!nmea_checksum(b"") && !nmea_checksum(b"$") && !nmea_checksum(b"$*") && nmea_checksum(b"$*00"));
    assert!(!nmea_checksum(b"$*00x"));
}

#[test]
fn mag_calc_calculator_busy() {
    let mut q = CalcRequests::new();
    let accepted = (0..10).filter(|i| q.send(i & 1 != 0)).count();
    assert_eq!(accepted, 4);
    assert_eq!(core::iter::from_fn(|| q.receive()).count(), 4);
}
#[test]
fn mag_calc_hand_over() {
    let mut q = CalcRequests::new();
    q.send(false);
    q.send(true);
    assert_eq!(calibration_event(q.receive().unwrap(), true), MAG_CALIBRATION_DONE | 0x100);
    assert_eq!(calibration_event(q.receive().unwrap(), false), EXT_MAG_CALIBRATION_DONE);
    assert!(q.receive().is_none() && q.is_empty() && q.len() == 0);
}

// ---- Vergleich mit dem Original: ref/run.sh erzeugt die Protokolle ----

fn unhex(s: &str) -> Vec<u8> {
    if s == "-" { return Vec::new(); }
    (0..s.len()).step_by(2).map(|k| u8::from_str_radix(&s[k..k + 2], 16).unwrap()).collect()
}
fn hex(d: &[u8]) -> String { d.iter().map(|b| format!("{b:02x}")).collect() }
fn trace(name: &str) -> String {
    let dir = std::env::var("LARUS_CMD_REF").expect("LARUS_CMD_REF: Ordner mit den Protokollen, siehe ref/run.sh");
    std::fs::read_to_string(format!("{dir}/{name}")).unwrap()
}

/// wie der Speicher im C++-Treiber: je Kennung ein Wert, beim Schreiben werden die unteren 16 Bit verworfen,
/// Kennung 31 laesst sich nicht schreiben
struct Table { value: [Option<f32>; 64], airborne: bool }
impl Params for Table {
    fn read(&mut self, id: u32) -> Option<f32> { self.value[id as usize] }
    fn write(&mut self, id: u32, v: f32) -> bool {
        if id == 31 { return false; }
        self.value[id as usize] = Some(f32::from_bits(v.to_bits() & 0xffff_0000));
        true
    }
    fn airborne(&mut self) -> bool { self.airborne }
}

#[test]
#[ignore = "braucht ref/run.sh"]
fn differential_can() {
    let mut l = CanListener::new();
    let mut s = Table { value: [None; 64], airborne: false };
    let (mut n, mut active) = (0, 0);
    for line in trace("can.txt").lines() {
        // "now airborne rx id dlc daten | wirkungen"
        let (input, want) = line.split_once('|').unwrap();
        let t: Vec<&str> = input.split_whitespace().collect();
        let now: u32 = t[0].parse().unwrap();
        s.airborne = t[1] == "1";
        let mut got = String::new();
        if t[2] == "1" {
            let f = CanFrame { id: t[3].parse().unwrap(), dlc: t[4].parse().unwrap(), data: unhex(t[5]).try_into().unwrap() };
            match l.on_frame(&f, now, &mut s) {
                CanAction::None => {}
                CanAction::Magnetometer(m) => got = format!(" mag={:08x},{:08x},{:08x}", m[0].to_bits(), m[1].to_bits(), m[2].to_bits()),
                CanAction::Setting(x) => got = format!(" set={}:{:08x}", x.kind as u32, x.value.to_bits()),
                CanAction::Command(c) => got = format!(" cmd={}", c as u32),
                CanAction::Answer(a) => got = format!(" ans={}:{}:{}", a.id, a.dlc, hex(&a.data)),
                CanAction::Reset => got = " reset".into(),
                CanAction::Stored { event, effect } => {
                    got = format!(" ev={event}");
                    match effect {
                        Some(Effect::Command(c)) => got += &format!(" cmd={}", c as u32),
                        Some(Effect::SensorOrientationChanged) => got += " orient",
                        None => {}
                    }
                }
            }
        }
        if !got.is_empty() { active += 1; }
        if l.magnetometer_expired(now) { got += " expired"; }
        assert_eq!(got.trim(), want.trim(), "CAN Zeile {n}: {line}");
        n += 1;
    }
    println!("CAN: {n} Schritte, {active} mit Wirkung, alle gleich");
    assert!(n > 100_000);
}

#[test]
#[ignore = "braucht ref/run.sh"]
fn differential_nmea() {
    let mut l = NmeaListener::new();
    let mut pending: Vec<CanFrame> = Vec::new();
    let (mut bytes, mut frames, mut atof, mut sums) = (0, 0, 0, 0);
    for (n, line) in trace("nmea.txt").lines().enumerate() {
        let t: Vec<&str> = line.split_whitespace().collect();
        match t[0] {
            "I" => {
                assert!(pending.is_empty(), "Rust sendet mehr als C++, Zeile {n}");
                for b in unhex(t[1]) {
                    assert!(pending.is_empty(), "Rust sendet frueher als C++, Zeile {n}");
                    pending.extend(l.push(b));
                    bytes += 1;
                }
            }
            "O" => {
                let f = pending.pop().unwrap_or_else(|| panic!("Rust sendet nicht, Zeile {n}"));
                assert_eq!(format!("{} {} {}", f.id, f.dlc, hex(&f.data)), t[1..].join(" "), "Zeile {n}");
                frames += 1;
            }
            "T" => l.reset(),
            "A" => {
                assert_eq!(format!("{:08x}", my_atof(&unhex(t[1])).to_bits()), t[2], "my_atof Zeile {n}: {line}");
                atof += 1;
            }
            "C" => {
                assert_eq!(nmea_checksum(&unhex(t[1])), t[2] == "1", "Pruefsumme Zeile {n}: {line}");
                sums += 1;
            }
            _ => panic!("{line}"),
        }
    }
    assert!(pending.is_empty());
    println!("NMEA: {bytes} Bytes, {frames} Rahmen, {atof} my_atof, {sums} Pruefsummen, alle gleich");
    assert!(frames > 10_000);
}
