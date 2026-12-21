//! bxCAN (CAN1, PD0 RX / PD1 TX, AF9) wie Drivers/Custom/candriver.cpp: 1 MBit/s (APB1 42 MHz, Prescaler 6, BS1 4, BS2 2, SJW 1),
//! Normalmodus, Auto-Wiederholung, Filterbank 0: alles mit Standard-ID in FIFO0. Senden ueber den ersten freien Postkasten.
use crate::hw::{gpio_af, modify, rd, wr, GPIOD, RCC_APB1ENR};

pub const CAN1: u32 = 0x4000_6400;
pub const CAN2: u32 = 0x4000_6800;

fn wait(f: impl Fn() -> bool) -> bool { let mut n = 0u32; while !f() { n += 1; if n > 200_000 { return false; } } true }

/// `loopback` nur fuer Tests (BTR.LBKM). `bank`: Filterbank (CAN1: 0, CAN2: ab 14).
pub fn init(base: u32, bank: u32, loopback: bool) -> bool {
    modify(RCC_APB1ENR, 0, (1 << 25) | if base == CAN2 { 1 << 26 } else { 0 });
    if base == CAN1 { gpio_af(GPIOD, 0, 9, false, false); gpio_af(GPIOD, 1, 9, false, false); }
    modify(base, 1 << 1, 0);                              // Sleep verlassen
    if !wait(|| rd(base + 4) & (1 << 1) == 0) { return false; }
    modify(base, 0, 1);                                   // INRQ
    if !wait(|| rd(base + 4) & 1 != 0) { return false; }
    modify(base, (1 << 4) | (1 << 5) | (1 << 6), 0);       // NART=0 (Auto-Wiederholung), ABOM/AWUM aus
    wr(base + 0x1C, 5 | (3 << 16) | (1 << 20) | if loopback { 1 << 30 } else { 0 });
    // Filter: die gemeinsame Filter-Registerbank liegt bei CAN1
    let f = CAN1 + 0x200;
    modify(f, 0, 1);                                      // FINIT
    modify(f + 0x0C, 0, 1 << bank);                       // FS1R: 32 Bit
    modify(f + 4, 1 << bank, 0);                          // FM1R: Maskenmodus
    wr(CAN1 + 0x240 + 8 * bank, 0);                       // ID
    wr(CAN1 + 0x240 + 8 * bank + 4, 1 << 2);              // Maske: IDE muss 0 sein
    modify(f + 0x14, 1 << bank, 0);                       // FIFO0
    modify(f + 0x1C, 0, 1 << bank);                       // aktiv
    modify(f, 1, 0);
    modify(base, 1, 0);                                   // INRQ weg -> Normalbetrieb
    wait(|| rd(base + 4) & 1 == 0)
}

/// true = Postkasten angenommen
pub fn send(base: u32, id: u16, dlc: u8, d: &[u8; 8]) -> bool {
    let tsr = base + 8;
    if !wait(|| rd(tsr) & (7 << 26) != 0) { return false; }
    let mb = (rd(tsr) >> 24) & 3;                          // CODE: naechster freier Postkasten
    let m = base + 0x180 + 0x10 * mb;
    wr(m + 4, dlc as u32);
    wr(m + 8, u32::from_le_bytes([d[0], d[1], d[2], d[3]]));
    wr(m + 0xC, u32::from_le_bytes([d[4], d[5], d[6], d[7]]));
    wr(m, ((id as u32) << 21) | 1);
    true
}

/// Rahmen aus FIFO0 holen
pub fn recv(base: u32) -> Option<(u16, u8, [u8; 8])> {
    if rd(base + 0xC) & 3 == 0 { return None; }
    let r = base + 0x1B0;
    let id = (rd(r) >> 21) as u16; let dlc = (rd(r + 4) & 15) as u8;
    let (lo, hi) = (rd(r + 8), rd(r + 0xC));
    let mut d = [0u8; 8]; d[..4].copy_from_slice(&lo.to_le_bytes()); d[4..].copy_from_slice(&hi.to_le_bytes());
    modify(base + 0xC, 0, 1 << 5);                         // RFOM0
    Some((id, dlc, d))
}

#[allow(dead_code)]
pub fn selftest() {
    use crate::hw::{putc, puts};
    let ok1 = init(CAN1, 0, false); let ok2 = init(CAN2, 14, false);
    puts("CAN init "); putc(if ok1 && ok2 { b'1' } else { b'0' }); puts("\r\n");
    let x = super::can_frames::fixture();
    let (mut sent, mut recvd) = (0u32, 0u32);
    let line = |tag: &str, id: u16, dlc: u8, d: &[u8; 8]| {
        let hx = |n: u8| putc(if n < 10 { b'0' + n } else { b'a' + n - 10 });
        puts(tag);
        for sh in [8, 4, 0] { hx(((id >> sh) & 15) as u8); }
        putc(b' '); putc(b'0' + dlc); putc(b' ');
        for k in 0..dlc as usize { hx(d[k] >> 4); hx(d[k] & 15); }
        puts("\r\n");
    };
    super::can_frames::can_output(&x, true, |id, dlc, d| {
        if send(CAN1, id, dlc, d) { sent += 1; line("TX ", id, dlc, d); }
        let mut n = 0u32;
        while n < 100_000 { if let Some((i, l, dd)) = recv(CAN2) { recvd += 1; line("RX ", i, l, &dd); break; } n += 1; }
    });
    puts("CANTEST gesendet "); crate::hw::put_u32(sent); puts(" empfangen "); crate::hw::put_u32(recvd); puts("\r\nCANTEST FERTIG\r\n");
}

fn f32_at(b: &[u8; 72], o: usize) -> f32 { f32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]) }

/// Live: aus den Organizer-Ausgaben (comm::state_vector, coordinates, observations) die Rahmen bilden und mit 10 Hz senden.
/// Fehlt ein freier Postkasten (Bus ohne Gegenstelle), werden die Rahmen verworfen und gezaehlt.
#[no_mangle] pub static mut CAN_SENT: u32 = 0;
#[no_mangle] pub static mut CAN_DROPPED: u32 = 0;
pub fn cycle(n: u32) {
    if n % 10 != 7 { return; }
    let sv = unsafe { &*(&raw const crate::comm::state_vector) };
    let b = unsafe { &(*(&raw const crate::comm::coordinates)).0 };
    let obs = unsafe { &*(&raw const crate::comm::observations) };
    let mut a = [0u8; 8]; a.copy_from_slice(&b[0..8]); let lat = f64::from_le_bytes(a);
    a.copy_from_slice(&b[8..16]); let lon = f64::from_le_bytes(a);
    let x = super::can_frames::CanIn {
        roll: sv[17], pitch: sv[18], yaw: sv[19], turn_rate: sv[21], tas: sv[1], ias: sv[0], vario: sv[4], vario_average: sv[5],
        wind: [sv[6], sv[7], sv[8]], wind_average: [sv[9], sv[10], sv[11]], pressure_altitude: sv[25], air_density: sv[26],
        g_load: sv[24], eff_vert_acc: sv[20], slip_angle: sv[22], pitch_angle: sv[23], supply_voltage: obs.supply_voltage,
        flight_mode: sv[12] as u8, magnetic_disturbance: sv[27], ground_track: sv[3], ground_speed: sv[2],
        system_state: unsafe { crate::comm::system_state },
        year: b[36], month: b[37], day: b[38], hour: b[39], minute: b[40], second: b[41],
        latitude: lat, longitude: lon, msl_altitude: f32_at(b, 16), geo_sep_dm: i16::from_le_bytes([b[48], b[49]]), speed_acc: f32_at(b, 32),
        sats: b[42], fix_type: b[43], rel_ned: [f32_at(b, 52), f32_at(b, 56), f32_at(b, 60)], rel_heading: f32_at(b, 64),
    };
    super::can_frames::can_output(&x, true, |id, dlc, d| unsafe {
        if send_nowait(CAN1, id, dlc, d) { CAN_SENT += 1; } else { CAN_DROPPED += 1; }
    });
}

/// wie send(), wartet aber nicht (kein freier Postkasten -> false)
fn send_nowait(base: u32, id: u16, dlc: u8, d: &[u8; 8]) -> bool {
    let tsr = base + 8;
    if rd(tsr) & (7 << 26) == 0 { return false; }
    send(base, id, dlc, d)
}
