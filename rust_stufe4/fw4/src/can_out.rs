//! bxCAN (CAN1, PD0 RX / PD1 TX, AF9) wie Drivers/Custom/candriver.cpp: 1 MBit/s (APB1 42 MHz, Prescaler 6, BS1 4, BS2 2, SJW 1),
//! Normalmodus, Auto-Wiederholung, Filterbank 0: alles mit Standard-ID in FIFO0. Senden ueber den ersten freien Postkasten.
//! Sendeweg: Software-Warteschlange, geleert vom CAN1_TX-Interrupt (die bxCAN hat nur 3 Postkaesten, ein 10-Hz-Schub 17-21 Rahmen).
//! Fehlerweg: CAN1_SCE schaltet alles ab, nach 10 s Neuanlauf (candriver.cpp).
#![allow(static_mut_refs)]
use crate::update::SW_VERSION;
use crate::hw::{gpio_af, millis, modify, rd, wr, GPIOD, RCC_APB1ENR};
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use larus_cmd::{CanFrame, Fifo};
use stm32_metapac::Interrupt;

pub const CAN1: u32 = 0x4000_6400;
pub const CAN2: u32 = 0x4000_6800;

fn wait(f: impl Fn() -> bool) -> bool { let mut n = 0u32; while !f() { n += 1; if n > 30_000 { return false; } } true }   // einige ms: laeuft auch im Messzyklus

/// `loopback` nur fuer Tests (BTR.LBKM). `bank`: Filterbank (CAN1: 0, CAN2: ab 14).
pub fn init(base: u32, bank: u32, loopback: bool) -> bool {
    modify(RCC_APB1ENR, 0, (1 << 25) | if base == CAN2 { 1 << 26 } else { 0 });
    if base == CAN1 { gpio_af(GPIOD, 0, 9, false, true); gpio_af(GPIOD, 1, 9, false, true); }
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
    put(base, id, dlc, d)
}
/// in einen freien Postkasten legen; false = alle drei belegt
fn put(base: u32, id: u16, dlc: u8, d: &[u8; 8]) -> bool {
    let free = (rd(base + 8) >> 26) & 7;
    if free == 0 { return false; }
    let mb = free.trailing_zeros();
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
    // RFOM0 allein schreiben: FULL0/FOVR0 im selben Register werden durch Schreiben von 1 geloescht (Read-Modify-Write verloere
    // einen Ueberlauf). Die Hardware nimmt RFOM0 zurueck, wenn der Postkasten frei ist; vorher zeigt das FIFO noch den alten Rahmen.
    wr(base + 0xC, 1 << 5);
    wait(|| rd(base + 0xC) & (1 << 5) == 0);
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
    super::can_frames::can_output(&x, true, super::can_frames::GIT_TAG_DEC, |id, dlc, d| {
        if send(CAN1, id, dlc, d) { sent += 1; line("TX ", id, dlc, d); }
        let mut n = 0u32;
        while n < 100_000 { if let Some((i, l, dd)) = recv(CAN2) { recvd += 1; line("RX ", i, l, &dd); break; } n += 1; }
    });
    puts("CANTEST gesendet "); crate::hw::put_u32(sent); puts(" empfangen "); crate::hw::put_u32(recvd); puts("\r\nCANTEST FERTIG\r\n");
}

fn f32_at(b: &[u8; 72], o: usize) -> f32 { f32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]) }

/// Live: aus den Organizer-Ausgaben (comm::state_vector, coordinates, observations) die Rahmen bilden und mit 10 Hz senden.
/// CAN_DROPPED zaehlt verworfene Rahmen (Bus gestoert oder Warteschlange voll).
#[no_mangle] pub static mut CAN_SENT: u32 = 0;
#[no_mangle] pub static mut CAN_DROPPED: u32 = 0;
pub fn cycle(n: u32) {
    // wie im Original 5 s nach dem Start der Aufgabe (CAN_output_task.cpp:45, communicator.cpp:190: Zyklus 100) und gleich nach der
    // 10-Hz-Rechnung (communicator.cpp:299 "deliver it NOW"), die bei n % 10 == 0 laeuft
    if n % 10 != 0 || n < 600 { return; }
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
    super::can_frames::can_output(&x, x.system_state & crate::comm::HORIZON_NOT_AVAILABLE == 0, SW_VERSION, |id, dlc, d| enqueue(id, dlc, d));
    unsafe {
        SECOND += 1;
        if SECOND == 10 { SECOND = 0; heartbeat(); }
    }
}
static mut SECOND: u32 = 0;

/// CAN_heartbeat: einmal je Sekunde Lebenszeichen von Sensor und GNSS sowie die Firmware-Kennung
fn heartbeat() {
    let uid = crate::hw::unique_id()[0].to_le_bytes();
    let mut d = [2, 0, 0, 0, uid[0], uid[1], uid[2], uid[3]];
    enqueue(0x520, 8, &d);
    d[0] = 3;
    let tag = SW_VERSION.to_be_bytes();   // __REV
    enqueue(0x521, 8, &[1, 0, 0, 0, tag[0], tag[1], tag[2], tag[3]]);
    enqueue(0x540, 8, &d);
}

// ---- Warteschlange ----
/// C++: 20 Plaetze, der Sender wartet bei voller Schlange. Hier wartet die Hauptschleife nicht, dafuer passen zwei Schuebe hinein.
const QUEUE: usize = 64;
#[derive(Clone, Copy)] struct Frame { id: u16, dlc: u8, d: [u8; 8] }
struct Ring { f: [Frame; QUEUE], head: usize, tail: usize }
static mut TX: Ring = Ring { f: [Frame { id: 0, dlc: 0, d: [0; 8] }; QUEUE], head: 0, tail: 0 };
static LOCKED: AtomicBool = AtomicBool::new(true);
static LOCKED_SINCE: AtomicU32 = AtomicU32::new(0);
#[no_mangle] pub static mut CAN_QUEUE_PEAK: u32 = 0;
#[no_mangle] pub static mut CAN_BUS_ERRORS: u32 = 0;
const RESTART_MS: u32 = 10_000;
const IER: u32 = CAN1 + 0x14;
const TMEIE: u32 = 1;
const RQCP: u32 = 1 | (1 << 8) | (1 << 16);
/// CAN_IER_EWGIE | EPVIE | BOFIE | LECIE | ERRIE
const ERROR_IRQS: u32 = (1 << 8) | (1 << 9) | (1 << 10) | (1 << 11) | (1 << 15);

// ---- Empfang ----
/// C++: RX_queue mit 40 Plaetzen (candriver.cpp)
pub const RX_QUEUE: usize = 40;
static mut RX: Fifo<CanFrame, RX_QUEUE> = Fifo::new();
#[no_mangle] pub static mut CAN_RX_DROPPED: u32 = 0;
const FMPIE0: u32 = 1 << 1;
/// nur die Rahmen, die CAN_listener.cpp abonniert (CAN_distributor.cpp)
#[no_mangle]
pub extern "C" fn CAN1_RX0() {
    while let Some((id, dlc, data)) = recv(CAN1) {
        // die Bruecke bekommt alle Rahmen (CAN_distributor.cpp: vor der Verteilung)
        #[cfg(feature = "sd")]
        capture(id, dlc, &data, 0);
        if (id & 0x40F) != 0x402 && id != 0x070 { continue; }
        unsafe { if !RX.send(CanFrame { id, dlc: dlc as u16, data }) { CAN_RX_DROPPED += 1; } }
    }
}
pub fn take() -> Option<CanFrame> { cortex_m::interrupt::free(|_| unsafe { RX.receive() }) }

/// Betrieb starten (auch nach einem Busfehler): Filter, Interrupts, leere Warteschlange
pub fn start() -> bool {
    LOCKED.store(true, Ordering::Relaxed);
    if !init(CAN1, 0, false) { LOCKED_SINCE.store(millis(), Ordering::Relaxed); return false; }
    cortex_m::interrupt::free(|_| unsafe { TX.tail = TX.head; });
    wr(CAN1 + 4, 1 << 2);                                  // MSR.ERRI loeschen
    // erst freigeben, dann die Interrupts: ein sofortiger Busfehler setzt LOCKED im Interrupt, und das darf hier nicht ueberschrieben werden
    LOCKED.store(false, Ordering::SeqCst);
    wr(IER, ERROR_IRQS | FMPIE0);
    unsafe {
        cortex_m::peripheral::NVIC::unmask(Interrupt::CAN1_RX0);
        cortex_m::peripheral::NVIC::unmask(Interrupt::CAN1_TX);
        cortex_m::peripheral::NVIC::unmask(Interrupt::CAN1_SCE);
    }
    true
}
/// je Zyklus: 10 s nach einem Busfehler neu anlaufen
pub fn poll() {
    if LOCKED.load(Ordering::Relaxed) && millis().wrapping_sub(LOCKED_SINCE.load(Ordering::Relaxed)) >= RESTART_MS {
        modify(RCC_APB1RSTR, 0, 1 << 25); modify(RCC_APB1RSTR, 1 << 25, 0);   // HAL_CAN_DeInit: MCR.RESET
        let _ = start();
    }
}
const RCC_APB1RSTR: u32 = crate::hw::RCC + 0x20;

/// Postkaesten aus der Warteschlange fuellen (nur mit gesperrten Interrupts bzw. im Interrupt)
unsafe fn refill() {
    while TX.tail != TX.head {
        let f = TX.f[TX.tail];
        if !put(CAN1, f.id, f.dlc, &f.d) { return; }
        TX.tail = (TX.tail + 1) % QUEUE;
    }
    modify(IER, TMEIE, 0);
}
/// Nach einem Busfehler wird wie im Original verworfen (gezaehlt), bis der Bus neu anlaeuft
pub fn enqueue(id: u16, dlc: u8, d: &[u8; 8]) {
    // wie CAN_send: nur was wirklich auf den Bus geht, sieht die Bruecke
    let _sent = push(id, dlc, d);
    #[cfg(feature = "sd")]
    if _sent { capture(id, dlc, d, larus_link::protocol::CAN_FLAG_TX); }
}
fn push(id: u16, dlc: u8, d: &[u8; 8]) -> bool {
    cortex_m::interrupt::free(|_| unsafe {
        let next = (TX.head + 1) % QUEUE;
        if LOCKED.load(Ordering::Relaxed) || next == TX.tail { CAN_DROPPED += 1; return false; }
        TX.f[TX.head] = Frame { id, dlc, d: *d };
        TX.head = next;
        CAN_SENT += 1;
        let used = ((TX.head + QUEUE - TX.tail) % QUEUE) as u32;
        if used > CAN_QUEUE_PEAK { CAN_QUEUE_PEAK = used; }
        modify(IER, 0, TMEIE);
        refill();
        true
    })
}
#[no_mangle]
pub extern "C" fn CAN1_TX() {
    cortex_m::interrupt::free(|_| unsafe {
        wr(CAN1 + 8, rd(CAN1 + 8) & RQCP);                 // Fertig-Meldungen quittieren (Schreiben von 1 loescht)
        refill();
    });
}
#[no_mangle]
pub extern "C" fn CAN1_SCE() {
    wr(IER, 0);
    wr(CAN1 + 4, 1 << 2);
    unsafe { CAN_BUS_ERRORS += 1; }
    LOCKED_SINCE.store(millis(), Ordering::Relaxed);
    LOCKED.store(true, Ordering::Relaxed);
}

// ---- CAN-Bruecke (link.rs) ----
#[cfg(feature = "sd")]
pub fn ready() -> bool { !LOCKED.load(Ordering::Relaxed) }
/// `CAN_driver.send(p, 0)`: ohne Rueckgabe an die Bruecke
#[cfg(feature = "sd")]
pub fn send_unechoed(id: u16, dlc: u8, d: &[u8; 8]) -> bool { push(id, dlc, d) }
#[cfg(feature = "sd")]
pub fn tx_mailboxes_empty() -> bool { (rd(CAN1 + 8) >> 26) & 7 == 7 }
/// `can_bridge_active`
#[cfg(feature = "sd")]
pub static BRIDGE: AtomicBool = AtomicBool::new(false);
#[cfg(feature = "sd")]
#[derive(Clone, Copy)]
pub struct Captured { pub ms: u32, pub id: u16, pub dlc: u8, pub data: [u8; 8], pub flags: u8 }
/// wie `capture_queue` 128 Plaetze
#[cfg(feature = "sd")]
static mut CAPTURE: Fifo<Captured, 128> = Fifo::new();
#[cfg(feature = "sd")]
fn capture(id: u16, dlc: u8, data: &[u8; 8], flags: u8) {
    if !BRIDGE.load(Ordering::Relaxed) { return; }
    let f = Captured { ms: millis(), id, dlc, data: *data, flags };
    cortex_m::interrupt::free(|_| unsafe { if !CAPTURE.send(f) { CAPTURE_LOST.fetch_add(1, Ordering::Relaxed); } });
}
/// verlorene Rahmen seit dem letzten Aufruf (CAN_bridge.cpp:62 zaehlt jeden)
#[cfg(feature = "sd")]
static CAPTURE_LOST: AtomicU32 = AtomicU32::new(0);
#[cfg(feature = "sd")]
pub fn take_lost() -> u32 { CAPTURE_LOST.swap(0, Ordering::Relaxed) }
#[cfg(feature = "sd")]
pub fn take_captured() -> Option<Captured> { cortex_m::interrupt::free(|_| unsafe { CAPTURE.receive() }) }
