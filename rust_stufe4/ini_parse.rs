// Parser fuer larus_sensor_config.ini wie Communication/read_configuration_file.cpp (read_init_file) und
// find_parameter_from_name/PERSISTENT_DATA aus lib/Persistent_Data/persistent_data.cpp. Kein Heap; gemeinsame Quelle fuer Host und Firmware.
pub struct Param { pub id: u32, pub name: &'static str, pub angle: bool, pub default: f32 }
pub const HORIZON: u32 = 34;
pub const PARAMS: [Param; 17] = [
    Param { id: 1, name: "SensTilt_Roll", angle: true, default: 0.0 },
    Param { id: 2, name: "SensTilt_Pitch", angle: true, default: 0.0 },
    Param { id: 3, name: "SensTilt_Yaw", angle: true, default: 0.0 },
    Param { id: 4, name: "Pitot_Offset", angle: false, default: 0.0 },
    Param { id: 5, name: "Pitot_Span", angle: false, default: 1.0 },
    Param { id: 6, name: "QNH-delta", angle: false, default: 0.0 },
    Param { id: 17, name: "Mag_Auto_Calib", angle: false, default: 0.0 },
    Param { id: 30, name: "Vario_TC", angle: false, default: 2.0 },
    Param { id: 31, name: "Vario_Int_TC", angle: false, default: 30.0 },
    Param { id: 32, name: "Wind_TC", angle: false, default: 5.0 },
    Param { id: 33, name: "Mean_Wind_TC", angle: false, default: 30.0 },
    Param { id: HORIZON, name: "HorizBlockUntil", angle: false, default: 3.12969516e-34 },
    Param { id: 35, name: "Vario_P_TC", angle: false, default: 3.0 },
    Param { id: 40, name: "GNSS_CONFIG", angle: false, default: 1.0 },
    Param { id: 41, name: "ANT_BASELEN", angle: false, default: 1.0 },
    Param { id: 42, name: "ANT_SLAVE_DOWN", angle: false, default: 0.0 },
    Param { id: 43, name: "ANT_SLAVE_RIGHT", angle: false, default: 0.0 },
];
const LINE_BUFLEN: usize = 128;
const PI_F: f32 = 3.14159265358979323846;

fn is_mnemonic_char(c: u8) -> bool { c.is_ascii_alphanumeric() || c == b'_' || c == b'-' }
fn is_white(c: u8) -> bool { c == b' ' || c == b'\t' }
fn is_number_start(c: u8) -> bool { c.is_ascii_digit() || c == b'-' || c == b'+' }
fn at(s: &[u8], i: usize) -> u8 { if i < s.len() { s[i] } else { 0 } }

pub fn find_parameter(name: &[u8]) -> Option<&'static Param> {
    for p in PARAMS.iter() {
        let m = p.name.as_bytes();
        let mut eq = true;
        for (i, &c) in m.iter().enumerate() { if at(name, i) != c { eq = false; break; } }
        if eq && !is_mnemonic_char(at(name, m.len())) { return Some(p); }
    }
    None
}

/// atoi wie newlib (long = 32 Bit, saettigend), ab `s[0]`; liefert den Wert als i32
fn atoi(s: &[u8]) -> i32 {
    let mut i = 0;
    while matches!(at(s, i), b' ' | b'\t' | b'\n' | 11 | 12 | b'\r') { i += 1; }
    let neg = at(s, i) == b'-';
    if at(s, i) == b'-' || at(s, i) == b'+' { i += 1; }
    let mut v: i64 = 0;
    while at(s, i).is_ascii_digit() { v = v * 10 + (at(s, i) - b'0') as i64; if v > 1 << 40 { v = 1 << 40; } i += 1; }
    let v = if neg { -v } else { v };
    v.clamp(i32::MIN as i64, i32::MAX as i64) as i32
}
fn strchr_minus(s: &[u8]) -> Option<usize> { s.iter().position(|&c| c == b'-') }

/// f_gets mit _USE_STRFUNC == 2: Wagenruecklauf (CR) wird verworfen; 0 gelesene Zeichen = Dateiende
fn f_gets<S: FnMut() -> Option<u8>>(src: &mut S, buf: &mut [u8], len: usize) -> usize {
    let mut n = 0;
    while n < len - 1 {
        let c = match src() { Some(c) => c, None => break };
        if c == b'\r' { continue; }
        buf[n] = c; n += 1;
        if c == b'\n' { break; }
    }
    n
}
fn strlen(b: &[u8], n: usize) -> usize { b[..n].iter().position(|&c| c == 0).unwrap_or(n) }
/// Zeile holen wie ASCII_file_reader::fetch_line; Rueckgabe: Laenge (bis zum ersten NUL) oder None bei Dateiende
fn fetch_line<S: FnMut() -> Option<u8>>(src: &mut S, line: &mut [u8; LINE_BUFLEN]) -> Option<usize> {
    let n = f_gets(src, line, LINE_BUFLEN);
    if n == 0 { return None; }
    let len = strlen(line, n);
    if !(len == 0 || line[len - 1] == b'\n') {
        let mut rest = [0u8; 16];
        loop {
            let m = f_gets(src, &mut rest, 16);
            if m == 0 { break; }
            let l = strlen(&rest, m);
            if l == 0 || rest[l - 1] == b'\n' { break; }
        }
    }
    Some(len)
}

/// `read`: Wert aus dem EEPROM (None = fehlt); `write`: false = EEPROM voll. Rueckgabe wie das Original (false: Datei fehlt/leer oder Schreibfehler).
pub fn read_init_file<S: FnMut() -> Option<u8>>(mut src: S, read: &mut dyn FnMut(u32) -> Option<f32>, write: &mut dyn FnMut(u32, f32) -> bool) -> bool {
    let mut line = [0u8; LINE_BUFLEN];
    let mut len = match fetch_line(&mut src, &mut line) { Some(l) => l, None => return false };
    let mut write_failed = false;
    loop {
        let mut pos = 0usize;
        let l = &line[..len];
        if l.len() >= 3 && l[0] == 0xef && l[1] == 0xbb && l[2] == 0xbf { pos += 3; }
        while is_white(at(l, pos)) { pos += 1; }
        'one: {
            let p = match find_parameter(&l[pos.min(l.len())..]) { Some(p) => p, None => break 'one };
            pos += p.name.len();
            while is_white(at(l, pos)) { pos += 1; }
            if at(l, pos) != b'=' { break 'one; }
            pos += 1;
            while is_white(at(l, pos)) { pos += 1; }
            if !is_number_start(at(l, pos)) { break 'one; }
            if p.id == HORIZON {
                let year = atoi(&l[pos..]) as u32;
                if year < 2000 || year > 2100 { break 'one; }
                match strchr_minus(&l[pos..]) { Some(k) => pos += k + 1, None => break 'one }
                let month = atoi(&l[pos..]) as u32;
                if month > 12 { break 'one; }
                match strchr_minus(&l[pos..]) { Some(k) => pos += k + 1, None => break 'one }
                let day = atoi(&l[pos..]) as u32;
                if day > 31 { break 'one; }
                let new_u = (year << 16).wrapping_add(month << 8).wrapping_add(day);
                if let Some(old) = read(HORIZON) { if old.to_bits() > new_u { break 'one; } }
                if !write(p.id, f32::from_bits(new_u)) { write_failed = true; }
            } else {
                let mut value = larus_algo::ascii::my_atof(&l[pos..]);
                if !value.is_finite() { break 'one; }
                if p.angle {
                    value = ((value as f64) * (PI_F as f64 / 180.0)) as f32;
                    value = libm::remainderf(value, PI_F * 2.0);
                }
                if !write(p.id, value) { write_failed = true; }
            }
        }
        if write_failed { break; }
        len = match fetch_line(&mut src, &mut line) { Some(l) => l, None => break };
    }
    !write_failed
}
