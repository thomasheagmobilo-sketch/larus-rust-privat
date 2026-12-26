// CAN-Rahmen wie lib/Output_Formatter/CAN_output.cpp (ohne SUPPORT_D_GNSS_ACCURACY, wie die Firmware).
// Gemeinsame Quelle fuer Host-Test und Firmware (per include!). Kein Heap.
pub struct CanIn {
    pub roll: f32, pub pitch: f32, pub yaw: f32, pub turn_rate: f32,
    pub tas: f32, pub ias: f32, pub vario: f32, pub vario_average: f32,
    pub wind: [f32; 3], pub wind_average: [f32; 3],
    pub pressure_altitude: f32, pub air_density: f32,
    pub g_load: f32, pub eff_vert_acc: f32, pub slip_angle: f32, pub pitch_angle: f32,
    pub supply_voltage: f32, pub flight_mode: u8, pub magnetic_disturbance: f32,
    pub ground_track: f32, pub ground_speed: f32, pub system_state: u32,
    pub year: u8, pub month: u8, pub day: u8, pub hour: u8, pub minute: u8, pub second: u8,
    pub latitude: f64, pub longitude: f64, pub msl_altitude: f32, pub geo_sep_dm: i16, pub speed_acc: f32,
    pub sats: u8, pub fix_type: u8, pub rel_ned: [f32; 3], pub rel_heading: f32,
}
/// Testwert fuer die Vergleiche mit dem Original
pub const GIT_TAG_DEC: u32 = 0x1234_5678;
const PI_F: f32 = 3.14159265358979323846;
const SAT_HEADING: u8 = 2;

fn put_f(d: &mut [u8; 8], i: usize, v: f32) { d[4 * i..4 * i + 4].copy_from_slice(&v.to_le_bytes()); }

fn wind_frame(d: &mut [u8; 8], w: &[f32; 3]) {
    let mut dir = larus_algo::cmsis::atan2_fw(-w[1], -w[0]);
    if dir < 0.0 { dir += 2.0 * PI_F; }
    put_f(d, 0, dir);
    put_f(d, 1, larus_algo::fmath::sqrt(w[0] * w[0] + w[1] * w[1]));
}

/// Liefert die Rahmen in der Reihenfolge des Originals; emit(id, dlc, daten) (daten hinter dlc sind 0).
pub fn can_output<F: FnMut(u16, u8, &[u8; 8])>(x: &CanIn, horizon: bool, version: u32, mut emit: F) {
    let mut d = [0u8; 8];
    let mut send = |id: u16, dlc: u8, d: &[u8; 8]| {
        let mut o = [0u8; 8];
        o[..dlc as usize].copy_from_slice(&d[..dlc as usize]);
        emit(id, dlc, &o);
    };
    if horizon { put_f(&mut d, 0, x.roll); put_f(&mut d, 1, x.pitch); send(0x120, 8, &d); }
    put_f(&mut d, 0, x.yaw); put_f(&mut d, 1, x.turn_rate); send(0x121, 8, &d);
    put_f(&mut d, 0, x.tas); put_f(&mut d, 1, x.ias); send(0x122, 8, &d);
    put_f(&mut d, 0, x.vario); put_f(&mut d, 1, x.vario_average); send(0x123, 8, &d);
    wind_frame(&mut d, &x.wind); send(0x124, 8, &d);
    wind_frame(&mut d, &x.wind_average); send(0x125, 8, &d);
    let mut base = 1.0f32 - x.pressure_altitude / 44330.77f32;
    if !(base > 0.01) { base = 0.01; } else if base > 2.0 { base = 2.0; }
    put_f(&mut d, 0, 101325.0f32 * larus_algo::newlib_pow::powf(base, 5.255877f32));
    put_f(&mut d, 1, x.air_density); send(0x126, 8, &d);
    put_f(&mut d, 0, x.g_load); put_f(&mut d, 1, x.eff_vert_acc); send(0x127, 8, &d);
    put_f(&mut d, 0, x.slip_angle); put_f(&mut d, 1, x.pitch_angle); send(0x128, 8, &d);
    put_f(&mut d, 0, x.supply_voltage); d[4] = x.flight_mode; send(0x129, 5, &d);
    put_f(&mut d, 0, x.magnetic_disturbance); put_f(&mut d, 1, x.speed_acc); send(0x12b, 8, &d);
    let year = x.year as u16 + 2000;
    d[0..2].copy_from_slice(&year.to_le_bytes());
    d[2] = x.month; d[3] = x.day; d[4] = x.hour; d[5] = x.minute; d[6] = x.second;
    send(0x140, 7, &d);
    d = (x.latitude * core::f64::consts::PI / 180.0).to_le_bytes(); send(0x141, 8, &d);
    d = (x.longitude * core::f64::consts::PI / 180.0).to_le_bytes(); send(0x142, 8, &d);
    put_f(&mut d, 0, x.msl_altitude); put_f(&mut d, 1, x.geo_sep_dm as f32 * 0.1f32); send(0x143, 8, &d);
    put_f(&mut d, 0, if x.ground_track < 0.0 { x.ground_track + 2.0 * PI_F } else { x.ground_track });
    put_f(&mut d, 1, x.ground_speed); send(0x144, 8, &d);
    d[0] = x.sats; d[1] = x.fix_type & 3; send(0x145, 2, &d);
    if x.fix_type & SAT_HEADING != 0 {
        put_f(&mut d, 0, x.rel_ned[2]);
        put_f(&mut d, 1, larus_algo::fmath::sqrt(x.rel_ned[0] * x.rel_ned[0] + x.rel_ned[1] * x.rel_ned[1] + x.rel_ned[2] * x.rel_ned[2]));
        send(0x149, 8, &d);
        put_f(&mut d, 0, x.rel_heading); send(0x147, 4, &d);
        put_f(&mut d, 0, x.rel_ned[0]); put_f(&mut d, 1, x.rel_ned[1]); send(0x148, 8, &d);
    }
    d[0..4].copy_from_slice(&x.system_state.to_le_bytes());
    d[4..8].copy_from_slice(&version.to_le_bytes());
    send(0x12a, 8, &d);
}

/// feste Probe (Host und Firmware-Test geben die gleichen Rahmen aus)
pub fn fixture() -> CanIn {
    CanIn { roll: 0.1, pitch: -0.05, yaw: 3.0, turn_rate: 0.2, tas: 35.0, ias: 33.0, vario: 1.5, vario_average: 1.2,
        wind: [-5.0, 3.0, 0.1], wind_average: [-4.0, 2.5, 0.0], pressure_altitude: 1500.0, air_density: 1.05, g_load: 9.9, eff_vert_acc: 0.3,
        slip_angle: 0.01, pitch_angle: 0.02, supply_voltage: 12.4, flight_mode: 1, magnetic_disturbance: 0.1,
        ground_track: -1.0, ground_speed: 31.0, system_state: 0x0000_0201,
        year: 26, month: 12, day: 20, hour: 11, minute: 30, second: 59, latitude: 49.5, longitude: 8.25, msl_altitude: 1520.0, geo_sep_dm: 480, speed_acc: 0.2,
        sats: 14, fix_type: 3, rel_ned: [1.0, 2.0, -0.5], rel_heading: 1.1 }
}
