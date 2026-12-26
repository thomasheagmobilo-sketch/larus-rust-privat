//! Larus-Sensorbox in Rust (Stufe 4): Plattform + Treiber fuer den Renode-Simulator. Hardware nicht getestet.
#![no_std]
#![no_main]
extern crate alloc;

mod adc;
mod bluetooth;
mod cmd;
mod mic;
mod comm;
mod nmea_out;
mod can_out;
mod can_frames { include!("../../can_frames.rs"); }
#[cfg(feature = "sd")]
mod sd;
#[cfg(feature = "sd")]
mod sdlog;
#[cfg(feature = "sd")]
mod storage;
#[cfg(feature = "sd")]
mod link;
#[cfg(feature = "usb")]
mod usb;
mod civil;
mod crash;
mod panel;
mod measure;
mod update;
mod flash;
mod config;
mod gnss;
mod hw;
mod i2c;
mod ms5611;
mod mti;
mod pitot;

use core::panic::PanicInfo;
use cortex_m_rt::entry;


pub const MTI_SENSOR_AVAILABLE: u32 = 0x10;
pub const MS5611_STATIC_AVAILABLE: u32 = 0x80;
pub const PITOT_SENSOR_AVAILABLE: u32 = 0x200;

#[no_mangle] pub static mut CYCLES: u32 = 0;
#[no_mangle] pub static mut RESTARTS: u32 = 0;

/// Aus allen Warteschleifen aufgerufen: GNSS-Empfang, Befehle und NMEA laufen weiter, waehrend ein Sensor neu startet
/// (in der C++-Firmware eigene Aufgaben). Vor `SERVICES` ohne Wirkung.
pub fn background() {
    if unsafe { SERVICES } {
        gnss::poll(); cmd::service(); nmea_out::service();
        panel::service();
        bluetooth::service();
        mic::service();
        // laufen sonst im Messzyklus: ohne IMU muessen CAN nach einem Busfehler, USB und die uebrigen Sensoren trotzdem weitergehen
        can_out::poll();
        #[cfg(feature = "usb")]
        usb::poll();
        measure::without_imu();
        // nicht aus einem Messzyklus heraus (Neustart eines Sensors): ein Kartenzugriff hielte ihn an
        #[cfg(feature = "sd")]
        if !measure::active() { link::service(); }
    }
}
static mut SERVICES: bool = false;

fn state_set(m: u32) { unsafe { comm::system_state |= m; } }
fn state_clear(m: u32) { unsafe { comm::system_state &= !m; } }

#[panic_handler]
fn panic(info: &PanicInfo) -> ! {
    hw::debug_take();
    hw::puts("PANIC\r\n");
    let (file, line) = info.location().map(|l| (l.file(), l.line())).unwrap_or(("?", 0));
    crash::store_panic(file, line);
    cortex_m::peripheral::SCB::sys_reset();
}

#[entry]
fn main() -> ! {
    let mut core = cortex_m::Peripherals::take().unwrap();
    hw::clock_init(&mut core.SYST);
    hw::gpio_clock_all();
    bluetooth::hold_reset();
    hw::debug_init();
    hw::puts("LARUS-RS fw4 start\r\n");
    #[cfg(feature = "updatetest")]
    hw::puts("NEUE VERSION\r\n");

    comm::stack_paint();
    #[cfg(feature = "cantest")]
    { can_out::selftest(); loop { cortex_m::asm::wfi(); } }
    #[cfg(feature = "nmeatest")]
    { nmea_out::selftest(60); loop { cortex_m::asm::wfi(); } }
    #[cfg(feature = "cfgtest")]
    { config::selftest(); loop { cortex_m::asm::wfi(); } }
    #[cfg(feature = "logtest")]
    { sdlog::selftest(); loop { cortex_m::asm::wfi(); } }
    #[cfg(feature = "sdtest")]
    { sd::selftest(); loop { cortex_m::asm::wfi(); } }
    #[cfg(not(feature = "replay"))]
    update::at_start();
    crash::check_previous();
    #[cfg(feature = "crashtest")]
    crash::demo();
    #[cfg(feature = "flashtest")]
    { flash::selftest(); loop { cortex_m::asm::wfi(); } }
    // vor dem Watchdog: Loeschen haelt die CPU je Sektor 1 bis 2 s an
    #[cfg(not(feature = "replay"))]
    match flash::InternalFlash.erase_staging() {
        Ok(0) => {}
        Ok(_) => hw::puts("Zwischenablage geloescht\r\n"),
        Err(_) => hw::puts("Zwischenablage: Flash-Fehler\r\n"),
    }
    #[cfg(not(feature = "replay"))]
    crash::iwdg_start();
    #[cfg(not(feature = "replay"))]
    { if !config::init() { hw::puts("CONFIG: Flash-Fehler, Vorgaben\r\n"); } }
    #[cfg(all(feature = "sd", not(feature = "replay")))]
    let mut store = storage::start();
    comm::init_before();
    #[cfg(feature = "replay")]
    {
        // Wiedergabe-Betrieb (Renode): keine Sensoren, Eingaben setzt der Haken larus_replay_cycle (replay.py)
        for _ in 0..100 { hw::delay_ms(10); }
        comm::init_after();
        let mut next = hw::millis().wrapping_add(10);
        loop {
            while (hw::millis().wrapping_sub(next) as i32) < 0 { cortex_m::asm::wfi(); }
            next = next.wrapping_add(10);
            comm::cycle();
            unsafe { CYCLES += 1; }
            if unsafe { CYCLES } % 50 == 0 { comm::stack_scan(); }
        }
    }
    panel::init();
    adc::init();
    nmea_out::init();
    if !can_out::start() { hw::puts("CAN startet nicht\r\n"); }
    gnss::init(comm::receiver());
    unsafe { SERVICES = true; }
    #[cfg(feature = "sd")]
    link::init();
    #[cfg(feature = "usb")]
    usb::init();
    mic::init();
    let mut pitot = pitot::Pitot::new();
    let mut seen = 0u32;
    // Drucksensor (I2C2). Fehlt er, laeuft alles andere trotzdem; ms.poll() versucht es jede Sekunde neu.
    i2c::init(i2c::I2C2);
    let mut ms = ms5611::Ms5611::new();
    if ms.initialize() { state_set(MS5611_STATIC_AVAILABLE); hw::puts("MS5611 ok\r\n"); }
    else { ms.fail(); hw::puts("MS5611 fehlt\r\n"); }
    // Staudrucksensor (I2C1)
    hw::delay_ms(200);
    let _ = pitot.restart();
    hw::delay_ms(10);
    measure::init(measure::Sensors { ms, pitot });
    loop {
        // IMU: nur ihr Ausfall fuehrt hierher zurueck
        hw::wdt_feed();
        #[cfg(feature = "sd")]
        if crash::reset_requested() { store.shutdown(); }
        unsafe { RESTARTS += 1; }
        state_clear(MTI_SENSOR_AVAILABLE);
        let mut v = mti::MtiValues { acc: [0.0; 3], gyro: [0.0; 3], mag: [0.0; 3] };
        if !mti::bring_up(&mut seen, &mut v) { hw::puts("MTi neu\r\n"); continue; }
        hw::puts("MTi ok, 100 Hz\r\n");
        measure::start(seen);
        while measure::wait(15) {
            // Kartenzugriffe: waehrend die Karte arbeitet, laeuft der Messzyklus weiter (measure::poll_nested)
            #[cfg(feature = "sd")]
            if unsafe { CYCLES } > 100 { store.cycle(); }
            #[cfg(feature = "sd")]
            link::service();
        }
        seen = measure::stop();
        hw::puts("MTi Ausfall\r\n");
    }
}
