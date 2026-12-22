//! Larus-WLAN-Link in Rust (esp-idf-svc, std). Gegenstueck zu `wlan_link.ino`.
mod app;
mod hal;
mod http;
mod netio;
mod spp;
mod wifi;

use std::sync::{Arc, Mutex};
use esp_idf_svc::eventloop::EspSystemEventLoop;
use esp_idf_svc::hal::peripherals::Peripherals;
use esp_idf_svc::hal::uart::{config::Config as UartCfg, UartDriver};
use esp_idf_svc::hal::units::Hertz;
use esp_idf_svc::http::server::EspHttpServer;
use esp_idf_svc::nvs::{EspDefaultNvsPartition, EspNvs};
use esp_idf_svc::sys::*;
use esp_idf_svc::wifi::EspWifi;
use larus_core::slcan::CanBridge;
use larus_core::wifi::{Mode, WifiConfig};
use wlan_proto::Link;

pub struct App {
    pub web: larus_web::Web<hal::EspHal, app::AppPlat>,
    pub can: CanBridge,
    pub can_net: netio::CanSock,
}

extern "C" { fn bootloader_random_enable(); fn bootloader_random_disable(); }

fn ap_identity(nvs: &EspDefaultNvsPartition) -> (String, String) {
    let mut mac = [0u8; 6];
    unsafe { esp_efuse_mac_get_default(mac.as_mut_ptr()); }
    // `ESP.getEfuseMac()`: Byte 0 = niedrigstes Byte
    let mut m: u64 = 0;
    for (i, b) in mac.iter().enumerate() { m |= (*b as u64) << (8 * i); }
    let ssid = larus_core::identity::ssid_from_efuse_mac(m);
    let mut pw = String::new();
    let store = EspNvs::new(nvs.clone(), larus_core::identity::NVS_NAMESPACE, true).ok();
    if let Some(n) = &store {
        let mut buf = [0u8; 80];
        if let Ok(Some(s)) = n.get_str(larus_core::identity::NVS_KEY_PASSWORD, &mut buf) { pw = s.to_string(); }
    }
    // Auch ohne NVS ein Zufallspasswort (wie das Original), sonst stuende der Access Point offen im Netz
    if pw.is_empty() {
        // Vor dem Start von WLAN/Bluetooth ist esp_random() nur ein Pseudozufall. C++ schaltet deshalb vorher WiFi.mode(WIFI_AP)
        // ein; hier liefert die SAR-ADC-Quelle des Bootloaders die Entropie (vor dem WLAN-Start wieder aus).
        let mut r = [0u8; 10];
        unsafe {
            bootloader_random_enable();
            esp_fill_random(r.as_mut_ptr() as *mut _, r.len());
            bootloader_random_disable();
        }
        pw = larus_core::identity::password_from_random(&r);
        match &store {
            Some(n) if n.set_str(larus_core::identity::NVS_KEY_PASSWORD, &pw).is_ok() => {}
            _ => log::error!("WLAN-Passwort nicht gespeichert: gilt nur bis zum naechsten Start"),
        }
    }
    (ssid, pw)
}

fn main() -> anyhow::Result<()> {
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();
    // getrennte, nicht eingebettete Funktionen: der Stack des Aufbaus ist frei, bevor die Hauptschleife beginnt
    let (app, _server) = aufbau()?;
    schleife(&app)
}

/// Hardware, WLAN, Bruecken und Webserver aufbauen.
#[inline(never)]
fn aufbau() -> anyhow::Result<(Arc<Mutex<App>>, EspHttpServer<'static>)> {
    let hal = hal::EspHal::new();
    let p = Peripherals::take()?;
    let sys = EspSystemEventLoop::take()?;
    let nvs = EspDefaultNvsPartition::take()?;
    let (wifi_modem, _bt_modem) = p.modem.split();

    let mk = |baud: u32| UartCfg::default().baudrate(Hertz(baud)).rx_fifo_size(larus_core::nmea::UART_RX_BUFFER_SIZE).tx_fifo_size(larus_core::nmea::BUFFER_SIZE);
    let uarts = vec![
        UartDriver::new(p.uart0, p.pins.gpio1, p.pins.gpio21, Option::<esp_idf_svc::hal::gpio::AnyIOPin>::None, Option::<esp_idf_svc::hal::gpio::AnyIOPin>::None, &mk(115200))?,
        UartDriver::new(p.uart1, p.pins.gpio17, p.pins.gpio16, Option::<esp_idf_svc::hal::gpio::AnyIOPin>::None, Option::<esp_idf_svc::hal::gpio::AnyIOPin>::None, &mk(38400))?,
        UartDriver::new(p.uart2, p.pins.gpio4, p.pins.gpio15, Option::<esp_idf_svc::hal::gpio::AnyIOPin>::None, Option::<esp_idf_svc::hal::gpio::AnyIOPin>::None, &mk(38400))?,
    ];

    let mut link = Link::new(hal);
    link.begin();
    let (ssid, password) = ap_identity(&nvs);
    #[cfg(feature = "qemu")]
    qemu_probe(&mut link, &ssid);
    let wifi = EspWifi::new(wifi_modem, sys.clone(), Some(nvs.clone()))?;
    let mut wp = wifi::EspWifiPlat::new(wifi, sys, nvs.clone())?;
    let mut cfg = WifiConfig::new();
    cfg.setup(&mut wp, ssid.as_bytes(), password.as_bytes());

    let nmea_io = netio::NmeaEsp::new(uarts, nvs)?;
    let plat = app::AppPlat::new(cfg, wp, nmea_io, ssid.clone());
    let mut can = CanBridge::new();
    can.setup();
    let app = Arc::new(Mutex::new(App { web: larus_web::Web::new(link, plat), can, can_net: netio::CanSock::new()? }));
    let server = http::start(app.clone())?;
    // App-Rollback: die neue Version gilt erst jetzt (WLAN, HTTP-Server, Bruecken stehen) als gut
    unsafe { esp_ota_mark_app_valid_cancel_rollback(); }
    // Wortlaut wie wlan_link.ino: scripts/generate_ap_label.py liest SSID und Passwort aus diesen Zeilen (Aufkleber)
    println!("Larus Sensor ESP32 ready");
    println!("WiFi AP SSID: {}", ssid);
    println!("WiFi AP password: {}", password);
    Ok((app, server))
}

#[inline(never)]
fn schleife(app: &Arc<Mutex<App>>) -> ! {
    let mut loops: u32 = 0;
    loop {
        {
            let mut g = app.lock().unwrap();
            let App { web, can, can_net } = &mut *g;
            let plat = &mut web.plat;
            if plat.wifi.flags.ap_joined.swap(false, std::sync::atomic::Ordering::SeqCst) { plat.cfg.on_ap_station_connected(&mut plat.wifi); }
            plat.cfg.tick(&mut plat.wifi);
            if plat.cfg.mode() == Mode::Off && !plat.nmea.bluetooth_active() {
                let now = plat.now();
                let name = plat.ssid.clone();
                plat.nmea.start_bluetooth_bridge(&mut plat.nmea_io, now, &name);
            }
            larus_web::Platform::poll_bridges(plat);
            plat.nmea.bt_tx_step(&mut plat.nmea_io, 4);
            can.handle(&mut web.link, can_net);
        }
        loops = loops.wrapping_add(1);
        if loops % 10000 == 0 { log::info!("Stack-Reserve (Bytes) main={}", unsafe { uxTaskGetStackHighWaterMark(core::ptr::null_mut()) }); }
        std::thread::sleep(std::time::Duration::from_millis(1));
    }
}

#[cfg(feature = "qemu")]
fn qemu_probe(link: &mut Link<hal::EspHal>, ssid: &str) -> ! {
    // Ohne STM32/WLAN: tiefste Link-Pfade einmal durchlaufen und die Stack-Reserve melden.
    let hwm = || unsafe { uxTaskGetStackHighWaterMark(core::ptr::null_mut()) };
    log::info!("QEMU-Probe, SSID {}, Reserve am Start {}", ssid, hwm());
    let _ = link.status_request(false);
    log::info!("nach status_request: Reserve {}", hwm());
    let mut buf = vec![0u8; wlan_proto::CHUNK_SIZE];
    let mut nr = 0u8;
    let _ = link.download_chunk(0, &mut buf, &mut nr);
    log::info!("nach download_chunk: Reserve {}", hwm());
    let mut cap = vec![wlan_proto::CanFrame::default(); wlan_proto::CAN_MAX_CAPTURED];
    let _ = link.can_exchange(&[], &mut cap);
    log::info!("nach can_exchange: Reserve {}", hwm());
    loop { std::thread::sleep(std::time::Duration::from_secs(1)); }
}
