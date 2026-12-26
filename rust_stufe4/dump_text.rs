// Texte der C++-Firmware, gemeinsame Quelle fuer Host und Firmware (ohne Hardware):
// Sensorwerte im Klartext (Communication/sensor_dump.cpp) und EEPROM-Auszug (write_EEPROM_dump in uSD_helpers.cpp).
// Abgeleitet von Code von Dr. Klaus Schaefer (GPL-3.0).
use alloc::vec::Vec;
use larus_algo::ascii::{format_2_digits, format_integer, my_ftoa, my_itoa, to_ascii_n_decimals, utox};
use larus_algo::cmsis::{arm_cos_f32, arm_sin_f32, atan2_fw};
use larus_algo::filters::Pt2;
use larus_algo::vector::Float3Vector;
use larus_update::sha256::sha256;

const RAD_2_DEGREES: f32 = 57.296;
const PI_F: f32 = 3.14159265358979323846;
/// Platz fuer den laengsten Sensortext (Grenze im Test `dump_text` geprueft)
pub const SENSOR_TEXT_MAX: usize = 1024;
/// Platz fuer den laengsten EEPROM-Auszug (ebenda)
pub const EEPROM_TEXT_MAX: usize = 2048;

fn text(s: &mut Vec<u8>, t: &str) { s.extend_from_slice(t.as_bytes()); }
fn nl(s: &mut Vec<u8>) { text(s, "\r\n"); }
fn num(s: &mut Vec<u8>, v: f32, decimals: u32) { to_ascii_n_decimals(v, decimals, s); }

// ---------------- sensor.readings ----------------
pub struct SensorDump {
    pabs_sum: u64, samples: u64, noise_energy: u64,
    heading_north: Pt2, heading_east: Pt2, inclination: Pt2, voltage: Pt2,
    /// letzte Statistik ueber mindestens 100 Messungen
    mean: f32, rms: f32,
}
/// Werte im Augenblick der Ausgabe
pub struct Reading<'a> {
    pub id: u32, pub firmware: &'a str,
    pub acc: [f32; 3], pub gyro: [f32; 3], pub mag: [f32; 3], pub pitot_pressure: f32, pub temperature: f32,
    pub sats: u8, pub speed_acc: f32, pub hour: u8, pub minute: u8, pub second: u8, pub sat_fix_type: u8,
    pub rel_pos_ned: [f32; 3], pub rel_pos_heading: f32,
    pub nav_induction: [f32; 3], pub magnetic_disturbance: f32,
}
impl SensorDump {
    pub fn new() -> Self {
        SensorDump { pabs_sum: 0, samples: 0, noise_energy: 0, heading_north: Pt2::new(0.01), heading_east: Pt2::new(0.01),
                     inclination: Pt2::new(0.01), voltage: Pt2::new(0.01), mean: 0.0, rms: 0.0 }
    }
    /// `decimate_sensor_observations`, 100 Hz
    pub fn decimate(&mut self, static_pressure: f32, supply_voltage: f32, yaw: f32, nav_induction: [f32; 3]) {
        self.pabs_sum = self.pabs_sum.wrapping_add(static_pressure as u64);
        self.samples += 1;
        let d = ((static_pressure + 0.5) as u64).wrapping_sub(self.pabs_sum / self.samples);
        self.noise_energy = self.noise_energy.wrapping_add(d.wrapping_mul(d));
        self.heading_north.respond(arm_cos_f32(yaw));
        self.heading_east.respond(arm_sin_f32(yaw));
        self.voltage.respond(supply_voltage);
        self.inclination.respond(atan2_fw(nav_induction[2], nav_induction[0]));
    }
    /// `format_sensor_dump`
    pub fn format(&mut self, r: &Reading, s: &mut Vec<u8>) {
        text(s, "Sensor ID: "); utox(s, r.id, 8); text(s, " Firmware: "); text(s, r.firmware); nl(s);
        text(s, "Acc m/s^2 ");
        for v in r.acc { num(s, v, 2); s.push(b' '); }
        num(s, Float3Vector::new(r.acc).abs(), 2); nl(s);
        text(s, "Gyro deg/s  ");
        for v in r.gyro { num(s, RAD_2_DEGREES * v, 1); s.push(b' '); }
        nl(s);
        text(s, "Magn.Ind.Sens ");
        for v in r.mag { num(s, v, 2); s.push(b' '); }
        num(s, Float3Vector::new(r.mag).abs(), 2); nl(s);
        text(s, "P_pitot / Pa "); num(s, r.pitot_pressure, 2); nl(s);
        if self.samples >= 100 {
            self.mean = (self.pabs_sum / self.samples) as f32;
            self.rms = larus_algo::fmath::sqrt(self.noise_energy as f32 / self.samples as f32);
            (self.samples, self.pabs_sum, self.noise_energy) = (0, 0, 0);
        }
        text(s, "Pabs / hPa "); num(s, self.mean * 0.01, 2); nl(s);
        text(s, "Pabs noise RMS / Pa "); num(s, self.rms, 2); nl(s);
        text(s, "Sensor Temp = "); num(s, r.temperature, 2); nl(s);
        text(s, "U_batt = "); num(s, self.voltage.get_output(), 2); nl(s);
        text(s, "Sats: "); format_integer(s, r.sats as i32);
        text(s, " Speed-Accuracy = "); num(s, r.speed_acc, 2);
        text(s, "m/s, GNSS time: ");
        format_2_digits(s, r.hour as u32); s.push(b':'); format_2_digits(s, r.minute as u32); s.push(b':'); format_2_digits(s, r.second as u32);
        nl(s);
        text(s, "Induction NED: ");
        for v in r.nav_induction { num(s, v, 2); s.push(b' '); }
        text(s, " Strength = "); num(s, Float3Vector::new(r.nav_induction).abs(), 2); nl(s);
        let mut heading = atan2_fw(self.heading_east.get_output(), self.heading_north.get_output());
        if heading < 0.0 { heading += 2.0 * PI_F; }
        text(s, "AHRS-Heading = "); num(s, RAD_2_DEGREES * heading, 1);
        text(s, " Inclination = "); num(s, RAD_2_DEGREES * self.inclination.get_output(), 1);
        text(s, " MagAnomaly = "); num(s, r.magnetic_disturbance * 100.0, 2); s.push(b'%'); nl(s);
        if r.sat_fix_type & 3 == 3 {
            text(s, "D-GNSS: BaseLength: "); num(s, Float3Vector::new(r.rel_pos_ned).abs(), 2);
            text(s, "m  SlaveDown = "); num(s, r.rel_pos_ned[2], 2);
            text(s, "m D-GNSS-Heading= "); num(s, RAD_2_DEGREES * r.rel_pos_heading, 1);
        } else {
            text(s, "No D-GNSS-fix");
        }
        nl(s);
    }
}

// ---------------- EEPROM-Auszug ----------------
pub struct EepromParam { pub name: &'static str, pub angle: bool, pub date: bool, pub value: Option<f32> }
pub struct EepromContents<'a> {
    /// Dateiname ohne ".EEPROM"
    pub path: &'a [u8],
    pub firmware_digest: [u8; 32], pub firmware: &'a str, pub uid: [u32; 4],
    pub params: &'a [EepromParam],
    pub mag: Option<[f32; 12]>, pub ext_mag: Option<[f32; 12]>, pub acc: Option<[f32; 6]>,
    pub option_bytes: u16,
}
fn digest_lines(s: &mut Vec<u8>, d: &[u8; 32]) {
    for half in d.chunks(16) { for &b in half { utox(s, b as u32, 2); } nl(s); }
}
fn matrix(s: &mut Vec<u8>, prefix: &str, m: &[f32]) {
    for (i, &v) in m.iter().enumerate() { text(s, prefix); utox(s, i as u32, 1); text(s, " = "); my_ftoa(s, v); nl(s); }
}
/// `write_EEPROM_dump` ohne die Kartenzugriffe; `s` muss leer sein (die Pruefsumme geht ueber alles davor)
pub fn eeprom_text(e: &EepromContents, s: &mut Vec<u8>) {
    s.extend_from_slice(e.path);
    // erste Zeile = der Dateiname samt Endung
    text(s, ".EEPROM"); nl(s);
    text(s, "SHA256(Flash Program) = \r\n");
    digest_lines(s, &e.firmware_digest);
    text(s, "Fw = "); text(s, e.firmware); nl(s);
    text(s, "Hw = "); for w in e.uid { utox(s, w, 8); } nl(s);
    for p in e.params {
        let Some(mut value) = p.value else { continue };
        // value *= 180.0 / M_PI_F: in double gerechnet
        if p.angle { value = (value as f64 * (180.0f64 / PI_F as f64)) as f32; }
        text(s, p.name); text(s, " = ");
        if p.date {
            let date = value.to_bits();
            my_itoa(s, (date >> 16) as i32); s.push(b'-');
            my_itoa(s, ((date & 0x0f00) >> 8) as i32); s.push(b'-');
            my_itoa(s, (date & 0x1f) as i32);
        } else {
            my_ftoa(s, value);
        }
        nl(s);
    }
    if let Some(m) = &e.mag { matrix(s, "Mag_", m); }
    if let Some(m) = &e.ext_mag { matrix(s, "XMag_", m); }
    if let Some(a) = &e.acc { matrix(s, "Acc_", a); }
    text(s, "Option bytes = "); utox(s, (e.option_bytes >> 8) as u32, 2); nl(s);
    let digest = sha256(b"presently a well-known string\0", s);
    text(s, "SHA256(text above) = \r\n");
    digest_lines(s, &digest);
}
