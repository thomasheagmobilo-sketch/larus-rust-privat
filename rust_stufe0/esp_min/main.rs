// Minimalabbild fuer die Groessenmessung: WLAN (Access Point + Station), HTTP-Server, Bluetooth-Classic SPP.
// Nicht die Larus-Funktionen, nur die Plattform (esp-idf-svc), wie sie das Arduino-Programm wlan_link benutzt.
use std::sync::atomic::{AtomicU32, Ordering};
use esp_idf_svc::bt::{spp::{EspSpp, Mode, Role, Security, SppConfig, SppEvent}, BtClassic, BtDriver};
use esp_idf_svc::eventloop::EspSystemEventLoop;
use esp_idf_svc::hal::peripherals::Peripherals;
use esp_idf_svc::http::server::{Configuration as HttpConfig, EspHttpServer};
use esp_idf_svc::http::Method;
use esp_idf_svc::io::Write;
use esp_idf_svc::nvs::EspDefaultNvsPartition;
use esp_idf_svc::wifi::{AccessPointConfiguration, AuthMethod, BlockingWifi, ClientConfiguration, Configuration, EspWifi};

static HITS: AtomicU32 = AtomicU32::new(0);

fn main() -> anyhow::Result<()> {
    esp_idf_svc::sys::link_patches();
    esp_idf_svc::log::EspLogger::initialize_default();
    let p = Peripherals::take()?;
    let sys = EspSystemEventLoop::take()?;
    let nvs = EspDefaultNvsPartition::take()?;
    let (wifi_modem, bt_modem) = p.modem.split();

    let mut wifi = BlockingWifi::wrap(EspWifi::new(wifi_modem, sys.clone(), Some(nvs.clone()))?, sys)?;
    wifi.set_configuration(&Configuration::Mixed(
        ClientConfiguration { ssid: "heimnetz".try_into().unwrap(), password: "passwort".try_into().unwrap(), ..Default::default() },
        AccessPointConfiguration { ssid: "Larus-Test".try_into().unwrap(), password: "larus1234".try_into().unwrap(), auth_method: AuthMethod::WPA2Personal, ..Default::default() },
    ))?;
    wifi.start()?;

    let mut server = EspHttpServer::new(&HttpConfig::default())?;
    server.fn_handler("/", Method::Get, |req| {
        HITS.fetch_add(1, Ordering::Relaxed);
        req.into_ok_response()?.write_all(b"larus")?;
        Ok::<(), anyhow::Error>(())
    })?;
    server.fn_handler("/status", Method::Get, |req| {
        let mut r = req.into_ok_response()?;
        write!(r, "hits={}", HITS.load(Ordering::Relaxed))?;
        Ok::<(), anyhow::Error>(())
    })?;

    let bt = BtDriver::<BtClassic>::new(bt_modem, Some(nvs))?;
    let spp = EspSpp::new(&bt, &SppConfig { mode: Mode::Cb, ..Default::default() })?;
    spp.subscribe(|ev| {
        if let SppEvent::Init(_) = ev { log::info!("SPP bereit"); }
    })?;
    spp.start_server(Security::None, Role::Slave, 0, "Larus")?;
    loop { std::thread::sleep(std::time::Duration::from_secs(1)); }
}
