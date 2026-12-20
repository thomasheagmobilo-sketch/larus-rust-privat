//! Portierung von `Output_Formatter/NMEA_format.cpp` (Zeilen $GPRMC, $GPGGA, $PLARD/B/F/A/W/V/S, Pruefsumme).
//! Nicht portiert: `format_NMEA_string_fast/slow` (setzen die Zeilen aus dem Zustandsvektor zusammen, haengen an AHRS/NAV-Datentypen).
//! Abgeleitet von Code von Dr. Klaus Schaefer (GPL-3.0); diese Bearbeitung GPL-3.0-or-later, nur lokal.
use crate::ascii::{format_integer, to_ascii_n_decimals};
use crate::cmsis::fm;
use crate::fmath;
use alloc::vec::Vec;

const MPS_TO_NMPH: f32 = 1.944;
const RAD_TO_DEGREE: f32 = 57.2958;
const MPS_TO_KMPH: f32 = 3.6;
const RECIPROCAL_GRAVITY: f32 = 0.1019368;
const HEX: &[u8; 16] = b"0123456789ABCDEF";

/// NMEA_append_tail: `p` zeigt auf '$' am Zeilenanfang (Index `start` im Puffer), ab dort wird die Pruefsumme gebildet,
/// der Text hinter '*' bzw. dem Ende wird ersetzt. Der Puffer endet danach mit "*HH\r\n".
pub fn append_tail(buf: &mut Vec<u8>, start: usize) {
    debug_assert!(buf[start] == b'$');
    let mut checksum: u8 = 0;
    let mut i = start + 1;
    while i < buf.len() && buf[i] != 0 && buf[i] != b'*' {
        checksum ^= buf[i];
        i += 1;
    }
    buf.truncate(i);
    buf.push(b'*');
    buf.push(HEX[(checksum >> 4) as usize]);
    buf.push(HEX[(checksum & 0x0f) as usize]);
    buf.push(b'\r');
    buf.push(b'\n');
}

pub fn nmea_checksum(line: &[u8]) -> bool {
    let at = |i: usize| -> u8 { if i < line.len() { line[i] } else { 0 } };
    if at(0) != b'$' { return false; }
    let mut checksum: u8 = 0;
    let mut p = 1;
    while at(p) != 0 && at(p) != b'*' {
        checksum ^= at(p);
        p += 1;
    }
    at(p) == b'*' && HEX[(checksum >> 4) as usize] == at(p + 1) && HEX[(checksum & 0x0f) as usize] == at(p + 2) && at(p + 3) == 0
}

pub fn angle_format(mut angle: f64, posc: u8, negc: u8, p: &mut Vec<u8>, force_5_digits: bool) {
    let pos = angle > 0.0f32 as f64;
    if !pos { angle = -angle; }
    let total = (angle * 6000000.0 + 0.5) as u32;
    let mut degree = (total / 6000000) as i32;
    let rest = total % 6000000;
    if force_5_digits {
        p.push((degree / 100 + '0' as i32) as u8);
        degree %= 100;
    }
    p.push((degree / 10 + '0' as i32) as u8);
    p.push((degree % 10 + '0' as i32) as u8);
    let mut min = (rest / 100000) as i32;
    p.push((min / 10 + '0' as i32) as u8);
    p.push((min % 10 + '0' as i32) as u8);
    p.push(b'.');
    min = (rest % 100000) as i32;
    let mut d = [0u8; 5];
    d[4] = (min % 10 + '0' as i32) as u8; min /= 10;
    d[3] = (min % 10 + '0' as i32) as u8; min /= 10;
    d[2] = (min % 10 + '0' as i32) as u8; min /= 10;
    d[1] = (min % 10 + '0' as i32) as u8; min /= 10;
    d[0] = (min % 10 + '0' as i32) as u8;
    p.extend_from_slice(&d);
    p.push(b',');
    p.push(if pos { posc } else { negc });
}

/// Die benutzten Felder von D_GNSS_coordinates_t
#[derive(Clone, Copy, Debug, Default)]
pub struct GnssCoordinates {
    pub latitude: f64,
    pub longitude: f64,
    pub gnss_msl_altitude: f32,
    pub year: u8,
    pub month: u8,
    pub day: u8,
    pub hour: u8,
    pub minute: u8,
    pub second: u8,
    pub sats_number: u8,
    pub sat_fix_type: u8,
    pub nano: i32,
    pub geo_sep_dm: i16,
}

fn digit2(p: &mut Vec<u8>, v: i32) {
    p.push((v / 10 + '0' as i32) as u8);
    p.push((v % 10 + '0' as i32) as u8);
}

pub fn format_gnss_timestamp(c: &GnssCoordinates, p: &mut Vec<u8>) {
    let hundredth: u32 = if c.nano < 0 {
        0
    } else {
        let h = (c.nano as u32 + 5000000) / 10000000;
        if h > 99 { 99 } else { h }
    };
    digit2(p, c.hour as i32);
    digit2(p, c.minute as i32);
    digit2(p, c.second as i32);
    p.push(b'.');
    p.push((hundredth / 10) as u8 + b'0');
    p.push((hundredth % 10) as u8 + b'0');
    p.push(b',');
}

pub fn format_rmc(c: &GnssCoordinates, ground_speed: f32, ground_track: f32, p: &mut Vec<u8>) {
    let line_start = p.len();
    p.extend_from_slice(b"$GPRMC,");
    format_gnss_timestamp(c, p);
    p.push(if c.sat_fix_type & 1 != 0 { b'A' } else { b'V' });
    p.push(b',');
    angle_format(c.latitude, b'N', b'S', p, false);
    p.push(b',');
    angle_format(c.longitude, b'E', b'W', p, true);
    p.push(b',');
    to_ascii_n_decimals(ground_speed * MPS_TO_NMPH, 1, p);
    p.push(b',');
    let mut true_track = ground_track * RAD_TO_DEGREE;
    if true_track < 0.0 { true_track += 360.0; }
    if true_track >= 359.95 { true_track = 0.0; }
    to_ascii_n_decimals(true_track, 1, p);
    p.push(b',');
    digit2(p, c.day as i32);
    digit2(p, c.month as i32);
    digit2(p, (c.year % 100) as i32);
    p.extend_from_slice(if c.sat_fix_type & 1 != 0 { if cfg!(feature = "mutant14") { b",,,B" } else { b",,,A" } } else { b",,,N" });
    append_tail(p, line_start);
}

pub fn format_gga(c: &GnssCoordinates, p: &mut Vec<u8>) {
    let line_start = p.len();
    p.extend_from_slice(b"$GPGGA,");
    format_gnss_timestamp(c, p);
    angle_format(c.latitude, b'N', b'S', p, false);
    p.push(b',');
    angle_format(c.longitude, b'E', b'W', p, true);
    p.push(b',');
    p.push(if c.sat_fix_type & 1 != 0 { b'1' } else { b'0' });
    p.push(b',');
    digit2(p, c.sats_number as i32);
    p.push(b',');
    p.extend_from_slice(b"1.0,");
    to_ascii_n_decimals(c.gnss_msl_altitude, 1, p);
    p.extend_from_slice(b",M,");
    to_ascii_n_decimals(c.geo_sep_dm as f32 * 0.1f32, 1, p);
    p.extend_from_slice(b",M,,");
    append_tail(p, line_start);
}

pub fn format_plard(density: f32, rtype: u8, p: &mut Vec<u8>) {
    let line_start = p.len();
    p.extend_from_slice(b"$PLARD,");
    to_ascii_n_decimals(density * 1e3f32, 2, p);
    p.push(b',');
    p.push(rtype);
    append_tail(p, line_start);
}

pub fn format_plarb(voltage: f32, p: &mut Vec<u8>) {
    let line_start = p.len();
    p.extend_from_slice(b"$PLARB,");
    to_ascii_n_decimals(voltage, 2, p);
    append_tail(p, line_start);
}

pub fn format_plarf(fw_version: &[u8], p: &mut Vec<u8>) {
    let line_start = p.len();
    p.extend_from_slice(b"$PLARF,");
    p.extend_from_slice(fw_version);
    append_tail(p, line_start);
}

pub fn format_plara(roll: f32, pitch: f32, mut yaw: f32, p: &mut Vec<u8>, attitude_valid: bool) {
    let line_start = p.len();
    p.extend_from_slice(b"$PLARA,");
    if attitude_valid { to_ascii_n_decimals(roll * RAD_TO_DEGREE, 1, p); }
    p.push(b',');
    if attitude_valid { to_ascii_n_decimals(pitch * RAD_TO_DEGREE, 1, p); }
    if yaw < 0.0 { yaw += 6.2832; }
    let mut heading = yaw * RAD_TO_DEGREE;
    if heading >= 359.95 { heading -= 360.0; }
    if heading < 0.0 { heading = 0.0; }
    p.push(b',');
    to_ascii_n_decimals(heading, 1, p);
    append_tail(p, line_start);
}

fn clip(x: f32, min: f32, max: f32) -> f32 { if x < min { min } else if x > max { max } else { x } }
fn round_i32(x: f32) -> i32 { libm::round(x as f64) as i32 }

pub fn format_plarw(wind_north: f32, wind_east: f32, windtype: u8, p: &mut Vec<u8>) {
    let line_start = p.len();
    p.extend_from_slice(b"$PLARW,");
    let wind_north = clip(wind_north, -150.0, 150.0);
    let wind_east = clip(wind_east, -150.0, 150.0);
    // SQR(we)+SQR(wn): erstes Produkt fusioniert (gemeinsames Produkt in beiden Summen, siehe Pruefstand)
    let sum_ew = fm(wind_east, wind_east, wind_north * wind_north);
    let direction = if MPS_TO_KMPH * fmath::sqrt(sum_ew) < 0.5 { 0.0 } else { fmath::atan2(-wind_east, -wind_north) };
    let mut angle = round_i32(direction * RAD_TO_DEGREE);
    if angle < 0 { angle += 360; }
    format_integer(p, angle);
    p.push(b',');
    let sum_ne = fm(wind_east, wind_east, wind_north * wind_north);
    let speed = round_i32(MPS_TO_KMPH * fmath::sqrt(sum_ne));
    format_integer(p, speed);
    p.push(b',');
    p.push(windtype);
    p.extend_from_slice(b",A");
    append_tail(p, line_start);
}

pub fn format_plarv(variometer: f32, avg_variometer: f32, pressure_altitude: f32, tas: f32, g_load: f32, p: &mut Vec<u8>) {
    let line_start = p.len();
    p.extend_from_slice(b"$PLARV,");
    let variometer = clip(variometer, -50.0, 50.0);
    let avg_variometer = clip(avg_variometer, -50.0, 50.0);
    let tas = clip(tas, 0.0, 150.0);
    to_ascii_n_decimals(variometer, 2, p);
    p.push(b',');
    to_ascii_n_decimals(avg_variometer, 2, p);
    p.push(b',');
    format_integer(p, round_i32(pressure_altitude));
    p.push(b',');
    format_integer(p, round_i32(tas * MPS_TO_KMPH));
    p.push(b',');
    to_ascii_n_decimals(g_load * RECIPROCAL_GRAVITY, 2, p);
    append_tail(p, line_start);
}

/// parameter_type aus parameter_setting.h
pub const MC_CREADY: u32 = 0;
pub const BALLAST: u32 = 1;
pub const BUGS: u32 = 2;
pub const QNH: u32 = 3;
pub const VARIO_MODE: u32 = 4;

pub fn format_plars(mut value: f32, ptype: u32, p: &mut Vec<u8>) {
    let line_start = p.len();
    p.extend_from_slice(b"$PLARS,L,");
    match ptype {
        MC_CREADY => {
            p.extend_from_slice(b"MC,");
            to_ascii_n_decimals(value, 1, p);
        }
        BALLAST => {
            value = clip(value, 0.0, 1.0);
            p.extend_from_slice(b"BAL,");
            to_ascii_n_decimals(value, 3, p);
        }
        BUGS => {
            value = clip(value, 1.0, 1.5);
            value = (value - 1.0) * 100.0;
            p.extend_from_slice(b"BUGS,");
            to_ascii_n_decimals(value, 2, p);
        }
        QNH => {
            p.extend_from_slice(b"QNH,");
            to_ascii_n_decimals(value * 0.01, 2, p);
        }
        VARIO_MODE => {
            p.extend_from_slice(b"CIR,");
            if value < 0.5 { p.extend_from_slice(b"1"); } else { p.extend_from_slice(b"0"); }
        }
        _ => {}
    }
    append_tail(p, line_start);
}
