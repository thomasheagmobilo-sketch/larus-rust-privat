//! Host: CAN-Rahmen aus can_frames.rs fuer die Faelle aus ref/can_gen.py (Ausgabe wie ref/can_ref)
include!("../../../can_frames.rs");
fn hx(s: &str) -> u32 { u32::from_str_radix(s, 16).unwrap() }
fn fl(s: &str) -> f32 { f32::from_bits(hx(s)) }
fn main() {
    let txt = std::fs::read_to_string(std::env::args().nth(1).unwrap()).unwrap();
    let mut out = String::new();
    for line in txt.lines() {
        let t: Vec<&str> = line.split_whitespace().collect();
        let mut i = 0;
        let mut nx = || { i += 1; t[i - 1] };
        let hor = nx() == "1";
        let (roll, pitch, yaw, turn_rate, tas, ias, vario, vario_average) = (fl(nx()), fl(nx()), fl(nx()), fl(nx()), fl(nx()), fl(nx()), fl(nx()), fl(nx()));
        let wind = [fl(nx()), fl(nx()), fl(nx())];
        let wind_average = [fl(nx()), fl(nx()), fl(nx())];
        let (pressure_altitude, air_density, g_load, eff_vert_acc, slip_angle, pitch_angle, supply_voltage) = (fl(nx()), fl(nx()), fl(nx()), fl(nx()), fl(nx()), fl(nx()), fl(nx()));
        let flight_mode: u8 = nx().parse().unwrap();
        let (magnetic_disturbance, ground_track, ground_speed, speed_acc, msl_altitude) = (fl(nx()), fl(nx()), fl(nx()), fl(nx()), fl(nx()));
        let rel_ned = [fl(nx()), fl(nx()), fl(nx())];
        let rel_heading = fl(nx());
        let system_state = hx(nx());
        let mut b = [0u8; 9];
        for k in 0..8 { b[k] = nx().parse().unwrap(); }
        let geo_sep_dm: i16 = nx().parse().unwrap();
        let lat = f64::from_bits(u64::from_str_radix(nx(), 16).unwrap());
        let lon = f64::from_bits(u64::from_str_radix(nx(), 16).unwrap());
        let x = CanIn { roll, pitch, yaw, turn_rate, tas, ias, vario, vario_average, wind, wind_average, pressure_altitude, air_density, g_load, eff_vert_acc,
            slip_angle, pitch_angle, supply_voltage, flight_mode, magnetic_disturbance, ground_track, ground_speed, system_state,
            year: b[0], month: b[1], day: b[2], hour: b[3], minute: b[4], second: b[5], latitude: lat, longitude: lon, msl_altitude, geo_sep_dm, speed_acc,
            sats: b[6], fix_type: b[7], rel_ned, rel_heading };
        can_output(&x, hor, GIT_TAG_DEC, |id, dlc, d| {
            out += &format!("{:03x} {} ", id, dlc);
            for k in 0..8 { out += &format!("{:02x}", d[k]); }
            out += "\n";
        });
        out += "-\n";
    }
    print!("{}", out);
}
