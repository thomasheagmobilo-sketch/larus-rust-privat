//! WLAN-Zustandsmaschine (Access Point + Station mit Rueckfall), Portierung von `wifi_config.cpp`.
//! Ohne ESP-Abhaengigkeit: alle Plattformzugriffe laufen ueber [`WifiPlat`].

pub const MDNS_HOSTNAME: &str = "larus";
pub const NVS_NAMESPACE: &str = "wificfg";
pub const NVS_KEY_SSID: &str = "ssid";
pub const NVS_KEY_PASSWORD: &str = "password";
pub const NVS_KEY_ALWAYS_ON: &str = "wifialwayson";
pub const STA_CONNECT_TIMEOUT_MS: u32 = 15000;
pub const STA_RETRY_CONNECT_TIMEOUT_MS: u32 = 8000;
pub const STA_RETRY_INTERVAL_MS: u32 = 60 * 1000;
pub const STA_LOST_GRACE_MS: u32 = 10000;
pub const AP_IDLE_TO_BLUETOOTH_MS: u32 = 5 * 60 * 1000;
const SSID_BUF: usize = 33;
const PW_BUF: usize = 64;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Mode { Ap, Sta, Off }

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum RadioMode { Off = 0, Sta = 1, Ap = 2, ApSta = 3 }

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum TxPower { Dbm13 = 52, Dbm19_5 = 78 }

pub trait WifiPlat {
    fn millis(&mut self) -> u32;
    fn delay_ms(&mut self, ms: u32);
    fn nvs_begin(&mut self, ns: &str, read_only: bool) -> bool;
    fn nvs_get_string(&mut self, key: &str) -> Vec<u8>;
    fn nvs_get_bool(&mut self, key: &str, default: bool) -> bool;
    fn nvs_put_string(&mut self, key: &str, v: &[u8]) -> usize;
    fn nvs_put_bool(&mut self, key: &str, v: bool) -> usize;
    fn nvs_end(&mut self);
    fn set_hostname(&mut self, name: &str);
    fn radio_mode(&mut self, m: RadioMode);
    fn soft_ap(&mut self, ssid: &[u8], password: &[u8]);
    fn soft_ap_config(&mut self);
    fn set_tx_power(&mut self, p: TxPower);
    fn soft_ap_disconnect(&mut self, wifioff: bool);
    fn disconnect(&mut self, wifioff: bool);
    fn begin(&mut self, ssid: &[u8], password: &[u8]);
    fn connected(&mut self) -> bool;
    fn station_num(&mut self) -> u32;
    fn mdns_end(&mut self);
    fn mdns_begin(&mut self, host: &str) -> bool;
    fn mdns_add_service(&mut self, service: &str, proto: &str, port: u16);
    fn ap_netif_handle(&mut self) -> bool;
    fn ap_netif_impl(&mut self) -> bool;
    fn lock_tcpip(&mut self);
    fn etharp_gratuitous(&mut self);
    fn unlock_tcpip(&mut self);
    fn restart(&mut self);
}

/// Wie `strncpy(dst, src, cap-1)` + NUL, aber als Bytefolge bis zum ersten NUL.
fn copy_trunc(src: &[u8], cap: usize) -> Vec<u8> {
    let mut v = Vec::new();
    for &b in src.iter().take(cap - 1) {
        if b == 0 { break; }
        v.push(b);
    }
    v
}

pub struct WifiConfig {
    ap_ssid: Vec<u8>,
    ap_password: Vec<u8>,
    sta_ssid: Vec<u8>,
    sta_password: Vec<u8>,
    mode: Mode,
    sta_lost_since: u32,
    last_retry: u32,
    retry_in_progress: bool,
    retry_started: u32,
    ap_idle_since: u32,
    always_on: bool,
}

impl WifiConfig {
    pub fn new() -> Self {
        WifiConfig { ap_ssid: vec![], ap_password: vec![], sta_ssid: vec![], sta_password: vec![], mode: Mode::Ap, sta_lost_since: 0, last_retry: 0, retry_in_progress: false, retry_started: 0, ap_idle_since: 0, always_on: false }
    }

    fn load_sta_config<P: WifiPlat>(&mut self, p: &mut P) {
        p.nvs_begin(NVS_NAMESPACE, true);
        let ssid = p.nvs_get_string(NVS_KEY_SSID);
        let pw = p.nvs_get_string(NVS_KEY_PASSWORD);
        self.always_on = p.nvs_get_bool(NVS_KEY_ALWAYS_ON, false);
        p.nvs_end();
        self.sta_ssid = copy_trunc(&ssid, SSID_BUF);
        self.sta_password = copy_trunc(&pw, PW_BUF);
    }

    fn restart_mdns<P: WifiPlat>(&mut self, p: &mut P) {
        p.mdns_end();
        if p.mdns_begin(MDNS_HOSTNAME) { p.mdns_add_service("http", "tcp", 80); }
    }

    fn send_gratuitous_arp_for_ap<P: WifiPlat>(&mut self, p: &mut P) {
        if !p.ap_netif_handle() { return; }
        if !p.ap_netif_impl() { return; }
        p.lock_tcpip();
        p.etharp_gratuitous();
        p.unlock_tcpip();
    }

    /// Ereignis ARDUINO_EVENT_WIFI_AP_STACONNECTED.
    pub fn on_ap_station_connected<P: WifiPlat>(&mut self, p: &mut P) { self.send_gratuitous_arp_for_ap(p); }

    fn start_access_point<P: WifiPlat>(&mut self, p: &mut P) {
        p.radio_mode(RadioMode::Ap);
        p.soft_ap(&self.ap_ssid.clone(), &self.ap_password.clone());
        p.delay_ms(200);
        p.soft_ap_config();
        p.set_tx_power(TxPower::Dbm13);
        self.mode = Mode::Ap;
        self.ap_idle_since = p.millis();
        self.sta_lost_since = 0;
        self.last_retry = p.millis();
        self.restart_mdns(p);
    }

    fn switch_wifi_off<P: WifiPlat>(&mut self, p: &mut P) {
        p.mdns_end();
        p.soft_ap_disconnect(true);
        p.disconnect(true);
        p.radio_mode(RadioMode::Off);
        self.mode = Mode::Off;
    }

    fn handle_ap_idle_timeout<P: WifiPlat>(&mut self, p: &mut P, now: u32) {
        if p.station_num() > 0 {
            self.ap_idle_since = now;
            return;
        }
        if self.retry_in_progress || self.always_on { return; }
        if now.wrapping_sub(self.ap_idle_since) >= AP_IDLE_TO_BLUETOOTH_MS { self.switch_wifi_off(p); }
    }

    pub fn setup<P: WifiPlat>(&mut self, p: &mut P, ap_ssid: &[u8], ap_password: &[u8]) {
        self.ap_ssid = copy_trunc(ap_ssid, SSID_BUF);
        self.ap_password = copy_trunc(ap_password, PW_BUF);
        self.load_sta_config(p);
        let host: String = self.ap_ssid.iter().take(SSID_BUF - 1).map(|&c| if c == b'_' { '-' } else { c as char }).collect();
        p.set_hostname(&host);
        self.start_access_point(p);
        if self.sta_ssid.is_empty() { return; }
        p.radio_mode(RadioMode::ApSta);
        p.begin(&self.sta_ssid.clone(), &self.sta_password.clone());
        let start = p.millis();
        while !p.connected() && p.millis().wrapping_sub(start) < STA_CONNECT_TIMEOUT_MS { p.delay_ms(250); }
        if p.connected() {
            self.mode = Mode::Sta;
            p.soft_ap_disconnect(true);
            p.radio_mode(RadioMode::Sta);
            p.set_tx_power(TxPower::Dbm19_5);
            self.restart_mdns(p);
        } else {
            let idle = self.ap_idle_since;
            self.start_access_point(p);
            self.ap_idle_since = idle;
        }
    }

    /// Von `loop()` zyklisch aufrufen.
    pub fn tick<P: WifiPlat>(&mut self, p: &mut P) {
        let now = p.millis();
        if self.mode == Mode::Off { return; }
        if self.mode == Mode::Sta {
            if p.connected() { self.sta_lost_since = 0; return; }
            if self.sta_lost_since == 0 { self.sta_lost_since = now; return; }
            if now.wrapping_sub(self.sta_lost_since) >= STA_LOST_GRACE_MS { self.start_access_point(p); }
            return;
        }
        self.handle_ap_idle_timeout(p, now);
        if self.mode == Mode::Off { return; }
        if self.sta_ssid.is_empty() { return; }
        if self.retry_in_progress {
            if p.connected() {
                self.retry_in_progress = false;
                self.mode = Mode::Sta;
                self.sta_lost_since = 0;
                if p.station_num() > 0 {
                    self.retry_in_progress = false;
                    self.mode = Mode::Ap;
                    self.last_retry = now;
                    p.disconnect(false);
                    p.radio_mode(RadioMode::Ap);
                    return;
                }
                p.soft_ap_disconnect(true);
                p.radio_mode(RadioMode::Sta);
                p.set_tx_power(TxPower::Dbm19_5);
                self.restart_mdns(p);
                return;
            }
            if now.wrapping_sub(self.retry_started) >= STA_RETRY_CONNECT_TIMEOUT_MS {
                self.retry_in_progress = false;
                let idle = self.ap_idle_since;
                if p.station_num() > 0 {
                    p.disconnect(false);
                    p.radio_mode(RadioMode::Ap);
                    self.last_retry = now;
                } else {
                    self.start_access_point(p);
                }
                self.ap_idle_since = idle;
            }
            return;
        }
        if p.station_num() > 0 {
            self.last_retry = now;
        } else if now.wrapping_sub(self.last_retry) >= STA_RETRY_INTERVAL_MS {
            self.retry_in_progress = true;
            self.retry_started = now;
            p.radio_mode(RadioMode::ApSta);
            p.begin(&self.sta_ssid.clone(), &self.sta_password.clone());
        }
    }

    pub fn save_config_and_restart<P: WifiPlat>(&mut self, p: &mut P, ssid: &[u8], password: &[u8]) {
        p.nvs_begin(NVS_NAMESPACE, false);
        p.nvs_put_string(NVS_KEY_SSID, ssid);
        p.nvs_put_string(NVS_KEY_PASSWORD, password);
        p.nvs_end();
        p.restart();
    }

    pub fn save_always_on<P: WifiPlat>(&mut self, p: &mut P, enabled: bool) -> bool {
        if !p.nvs_begin(NVS_NAMESPACE, false) { return false; }
        let stored = p.nvs_put_bool(NVS_KEY_ALWAYS_ON, enabled) > 0;
        p.nvs_end();
        if !stored { return false; }
        self.always_on = enabled;
        self.ap_idle_since = p.millis();
        true
    }

    pub fn always_on(&self) -> bool { self.always_on }
    pub fn mode(&self) -> Mode { self.mode }
    pub fn sta_configured(&self) -> bool { !self.sta_ssid.is_empty() }
    pub fn sta_ssid(&self) -> &[u8] { &self.sta_ssid }
}
