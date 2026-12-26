//! Larus-Sensorbox in Rust (Stufe 4): Plattform + Treiber fuer den Renode-Simulator. Hardware nicht getestet.
#![no_std]
#![no_main]
extern crate alloc;

mod adc;
mod bluetooth;
mod cmd;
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
mod crash;
mod panel;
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
static mut MS_STATIC: ms5611::Ms5611 = ms5611::Ms5611::new();

/// Aus allen Warteschleifen aufgerufen: GNSS-Empfang, Befehle und NMEA laufen weiter, waehrend ein Sensor neu startet
/// (in der C++-Firmware eigene Aufgaben). Vor `SERVICES` ohne Wirkung.
pub fn background() {
    if unsafe { SERVICES } {
        gnss::poll(); cmd::service(); nmea_out::service();
        panel::service();
        bluetooth::service();
        #[cfg(feature = "sd")]
        link::service();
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
    let mut pitot = pitot::Pitot::new();
    let mut seen = 0u32;
    // Drucksensor (I2C2). Fehlt er, laeuft alles andere trotzdem; ms.poll() versucht es jede Sekunde neu.
    i2c::init(i2c::I2C2);
    let ms = unsafe { &mut *core::ptr::addr_of_mut!(MS_STATIC) };
    if ms.initialize() { state_set(MS5611_STATIC_AVAILABLE); hw::puts("MS5611 ok\r\n"); }
    else { ms.fail(); hw::puts("MS5611 fehlt\r\n"); }
    // Staudrucksensor (I2C1)
    hw::delay_ms(200);
    let _ = pitot.restart();
    hw::delay_ms(10);
    loop {
        // IMU: nur ihr Ausfall fuehrt hierher zurueck
        hw::wdt_feed();
        unsafe { RESTARTS += 1; }
        state_clear(MTI_SENSOR_AVAILABLE);
        let mut v = mti::MtiValues { acc: [0.0; 3], gyro: [0.0; 3], mag: [0.0; 3] };
        if !mti::bring_up(&mut seen, &mut v) { hw::puts("MTi neu\r\n"); continue; }
        hw::puts("MTi ok, 100 Hz\r\n");
        let mut buf = [0u8; mti::BUF];
        loop {
            if !mti::wait_drdy(&mut seen, 15) { hw::puts("MTi Ausfall\r\n"); break; }
            hw::wdt_feed();
            mti::read_data(&mut buf, &mut v);
            state_set(MTI_SENSOR_AVAILABLE);
            // Sensoren: je 100-Hz-Zyklus ein Schritt, wie die 10-ms-Aufgaben der C++-Firmware
            if ms.poll() { state_set(MS5611_STATIC_AVAILABLE); } else { state_clear(MS5611_STATIC_AVAILABLE); }
            match pitot.poll() {
                pitot::PitotResult::Value(p) => { unsafe { comm::observations.pitot_pressure = p; } state_set(PITOT_SENSOR_AVAILABLE); }
                pitot::PitotResult::Failed { available } => { if !available { unsafe { comm::observations.pitot_pressure = 0.0; } state_clear(PITOT_SENSOR_AVAILABLE); } }
            }
            unsafe {
                comm::observations.acc = v.acc; comm::observations.gyro = v.gyro; comm::observations.mag = v.mag;
                if ms.pressure_octapascal > 0 { comm::observations.static_pressure = ms.pressure(); comm::observations.static_sensor_temperature = ms.temperature(); }
                if CYCLES % 10 == 0 { comm::observations.supply_voltage = adc::supply_voltage(); }
                CYCLES += 1;
            }
            gnss::poll();
            cmd::service();
            bluetooth::service();
            // Organizer/Navigator: nach 1 s stabiler Messung starten (wie communicator_runnable)
            unsafe {
                if CYCLES == 100 { comm::init_after(); nmea_out::start(); bluetooth::start(); }
                if CYCLES > 100 {
                    #[cfg(feature = "sd")]
                    let new_gnss = comm::GNSS_new_data_ready != 0;
                    comm::cycle(); nmea_out::service(); panel::service(); can_out::poll(); can_out::cycle(CYCLES);
                    #[cfg(feature = "sd")]
                    store.cycle(new_gnss);
                    #[cfg(feature = "sd")]
                    link::service();
                    #[cfg(feature = "usb")]
                    usb::poll();
                    if CYCLES % 50 == 0 { comm::stack_scan(); }
                }
                #[cfg(feature = "crashinject")]
                if CYCLES == 600 && crash::LAST_CRASH_KIND == 0 { core::arch::asm!("udf #0"); }
                #[cfg(feature = "hanginject")]
                if CYCLES == 600 && crash::LAST_CRASH_KIND == 0 { hw::puts("HAENGER\r\n"); loop { core::hint::spin_loop(); } }
            }
        }
    }
}
