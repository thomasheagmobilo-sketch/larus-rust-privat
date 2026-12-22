//! Zusammenbau: `Platform` fuer die Web-Schicht (WLAN-Zustand, NMEA, OTA).
use esp_idf_svc::sys::*;
use larus_core::nmea::NmeaBridge;
use larus_core::wifi::WifiConfig;
use larus_web::Platform;
use crate::netio::NmeaEsp;
use crate::wifi::EspWifiPlat;

/// Kennung dieses Baus (build.rs): Version der App und Stand der Quellen, nicht die der C++-Firmware
pub const GIT_TAG_INFO: &str = env!("LARUS_ESP_VERSION");

pub struct AppPlat {
    pub cfg: WifiConfig,
    pub wifi: EspWifiPlat,
    pub nmea: NmeaBridge,
    pub nmea_io: NmeaEsp,
    pub ssid: String,
    ota_handle: esp_ota_handle_t,
    ota_part: *const esp_partition_t,
    ota_active: bool,
    ota_err: Vec<u8>,
}
unsafe impl Send for AppPlat {}

impl AppPlat {
    pub fn new(cfg: WifiConfig, wifi: EspWifiPlat, nmea_io: NmeaEsp, ssid: String) -> Self {
        AppPlat { cfg, wifi, nmea: NmeaBridge::new(), nmea_io, ssid, ota_handle: 0, ota_part: core::ptr::null(), ota_active: false, ota_err: Vec::new() }
    }
    pub fn now(&self) -> u32 { (unsafe { esp_timer_get_time() } / 1000) as u32 }
    fn fail(&mut self, what: &str, e: esp_err_t) { self.ota_err = format!("{} (error {})", what, e).into_bytes(); }
}

impl Platform for AppPlat {
    fn poll_bridges(&mut self) { let now = self.now(); self.nmea.handle(&mut self.nmea_io, now); }
    fn wifi_sta_mode(&self) -> bool { self.cfg.mode() == larus_core::wifi::Mode::Sta }
    fn sta_configured(&self) -> bool { self.cfg.sta_configured() }
    fn sta_ssid(&self) -> Vec<u8> { self.cfg.sta_ssid().to_vec() }
    fn always_on(&self) -> bool { self.cfg.always_on() }
    fn ip_string(&self, sta: bool) -> String { if sta { self.wifi.sta_ip() } else { self.wifi.ap_ip() } }
    fn save_wifi_and_restart(&mut self, ssid: &[u8], password: &[u8]) { self.cfg.save_config_and_restart(&mut self.wifi, ssid, password); }
    fn save_always_on(&mut self, enabled: bool) -> bool { self.cfg.save_always_on(&mut self.wifi, enabled) }
    fn update_begin(&mut self) -> bool {
        unsafe {
            self.ota_err.clear();
            let part = esp_ota_get_next_update_partition(core::ptr::null());
            if part.is_null() { self.ota_err = b"no OTA partition".to_vec(); return false; }
            let mut h: esp_ota_handle_t = 0;
            let e = esp_ota_begin(part, OTA_SIZE_UNKNOWN as usize, &mut h);
            if e != ESP_OK as esp_err_t { self.fail("begin failed", e); return false; }
            self.ota_handle = h; self.ota_part = part; self.ota_active = true;
        }
        true
    }
    fn update_write(&mut self, data: &[u8]) -> bool {
        if !self.ota_active { return false; }
        let e = unsafe { esp_ota_write(self.ota_handle, data.as_ptr() as *const _, data.len()) };
        if e != ESP_OK as esp_err_t { self.fail("write failed", e); return false; }
        true
    }
    fn update_end(&mut self) -> bool {
        if !self.ota_active { return false; }
        self.ota_active = false;
        unsafe {
            let e = esp_ota_end(self.ota_handle);
            if e != ESP_OK as esp_err_t { self.fail("image check failed", e); return false; }
            let e = esp_ota_set_boot_partition(self.ota_part);
            if e != ESP_OK as esp_err_t { self.fail("set boot failed", e); return false; }
        }
        true
    }
    fn update_abort(&mut self) { if self.ota_active { unsafe { esp_ota_abort(self.ota_handle); } self.ota_active = false; } }
    fn update_error(&self) -> Vec<u8> { self.ota_err.clone() }
    fn restart(&mut self) { unsafe { esp_restart(); } }
    fn git_tag_info(&self) -> &str { GIT_TAG_INFO }
}
