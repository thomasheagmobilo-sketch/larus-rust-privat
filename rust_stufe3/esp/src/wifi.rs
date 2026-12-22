//! `WifiPlat` ueber ESP-IDF (esp_wifi_*), NVS ueber EspNvs, mDNS ueber die espressif/mdns-Komponente.
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use esp_idf_svc::eventloop::{EspSubscription, EspSystemEventLoop, System};
use esp_idf_svc::mdns::EspMdns;
use esp_idf_svc::nvs::{EspDefaultNvsPartition, EspNvs, NvsDefault};
use esp_idf_svc::sys::*;
use esp_idf_svc::handle::RawHandle;
use esp_idf_svc::wifi::{EspWifi, WifiEvent};
use esp_idf_svc::netif::IpEvent;
use larus_core::wifi::{RadioMode, TxPower, WifiPlat};

extern "C" {
    fn etharp_request(netif: *mut core::ffi::c_void, ipaddr: *const u32) -> i8;
}

/// Laeuft im tcpip-Thread (unter dessen Sperre) - Ersatz fuer LOCK_TCPIP_CORE()+etharp_gratuitous().
unsafe extern "C" fn garp_cb(ctx: *mut core::ffi::c_void) -> esp_err_t {
    let h = ctx as *mut esp_netif_obj;
    let n = esp_netif_get_netif_impl(h);
    if n.is_null() { return ESP_OK as esp_err_t; }
    let mut info: esp_netif_ip_info_t = core::mem::zeroed();
    esp_netif_get_ip_info(h, &mut info);
    etharp_request(n as *mut _, &info.ip.addr);
    ESP_OK as esp_err_t
}

pub struct Flags { pub sta_ip: AtomicBool, pub ap_joined: AtomicBool, want_sta: AtomicBool, first_try: AtomicBool }

/// Wiederverbinden wie Arduino STA.cpp (`_is_staReconnectableReason`); 8 = ASSOC_LEAVE ist das gewollte Trennen
fn reconnectable(reason: u16) -> bool { matches!(reason, 1..=7 | 9 | 14..=17 | 23 | 49 | 200 | 201 | 203..=207) }

pub struct EspWifiPlat {
    pub wifi: EspWifi<'static>,
    nvs_part: EspDefaultNvsPartition,
    nvs: Option<EspNvs<NvsDefault>>,
    mdns: Option<EspMdns>,
    pub flags: Arc<Flags>,
    started: bool,
    off: bool,
    _subs: (EspSubscription<'static, System>, EspSubscription<'static, System>),
}

impl EspWifiPlat {
    pub fn new(wifi: EspWifi<'static>, sys: EspSystemEventLoop, nvs_part: EspDefaultNvsPartition) -> anyhow::Result<Self> {
        let flags = Arc::new(Flags { sta_ip: AtomicBool::new(false), ap_joined: AtomicBool::new(false), want_sta: AtomicBool::new(false), first_try: AtomicBool::new(false) });
        let f1 = flags.clone();
        let s1 = sys.subscribe::<WifiEvent, _>(move |ev| match ev {
            WifiEvent::StaDisconnected(d) => {
                f1.sta_ip.store(false, Ordering::SeqCst);
                // ESP-IDF verbindet nicht von selbst neu: ohne dies bleibt nach jedem Aussetzer nur der Rueckfall auf den Access Point
                let r = d.reason();
                if f1.want_sta.load(Ordering::SeqCst) && r != 8 && (f1.first_try.swap(false, Ordering::SeqCst) || reconnectable(r)) { unsafe { esp_wifi_connect(); } }
            }
            WifiEvent::StaStopped => f1.sta_ip.store(false, Ordering::SeqCst),
            WifiEvent::ApStaConnected(_) => f1.ap_joined.store(true, Ordering::SeqCst),
            _ => {}
        })?;
        let f2 = flags.clone();
        let s2 = sys.subscribe::<IpEvent, _>(move |ev| { if let IpEvent::DhcpIpAssigned(_) = ev { f2.sta_ip.store(true, Ordering::SeqCst); } })?;
        Ok(EspWifiPlat { wifi, nvs_part, nvs: None, mdns: None, flags, started: false, off: false, _subs: (s1, s2) })
    }

    pub fn ap_ip(&self) -> String { self.wifi.ap_netif().get_ip_info().map(|i| i.ip.to_string()).unwrap_or_default() }
    pub fn sta_ip(&self) -> String { self.wifi.sta_netif().get_ip_info().map(|i| i.ip.to_string()).unwrap_or_default() }
}

fn fill(dst: &mut [u8], src: &[u8]) { let n = src.len().min(dst.len()); dst[..n].copy_from_slice(&src[..n]); }

impl WifiPlat for EspWifiPlat {
    fn millis(&mut self) -> u32 { (unsafe { esp_timer_get_time() } / 1000) as u32 }
    fn delay_ms(&mut self, ms: u32) { std::thread::sleep(std::time::Duration::from_millis(ms as u64)) }
    fn nvs_begin(&mut self, ns: &str, read_only: bool) -> bool {
        match EspNvs::new(self.nvs_part.clone(), ns, !read_only) { Ok(n) => { self.nvs = Some(n); true } Err(_) => false }
    }
    fn nvs_get_string(&mut self, key: &str) -> Vec<u8> {
        let mut buf = [0u8; 160];
        match self.nvs.as_ref().and_then(|n| n.get_str(key, &mut buf).ok().flatten()) { Some(s) => s.as_bytes().to_vec(), None => Vec::new() }
    }
    fn nvs_get_bool(&mut self, key: &str, default: bool) -> bool {
        match self.nvs.as_ref().and_then(|n| n.get_u8(key).ok().flatten()) { Some(v) => v != 0, None => default }
    }
    fn nvs_put_string(&mut self, key: &str, v: &[u8]) -> usize {
        let s = String::from_utf8_lossy(v).into_owned();
        match self.nvs.as_mut().map(|n| n.set_str(key, &s)) { Some(Ok(_)) => v.len(), _ => 0 }
    }
    fn nvs_put_bool(&mut self, key: &str, v: bool) -> usize {
        match self.nvs.as_mut().map(|n| n.set_u8(key, v as u8)) { Some(Ok(_)) => 1, _ => 0 }
    }
    fn nvs_end(&mut self) { self.nvs = None; }
    fn set_hostname(&mut self, name: &str) {
        if let Ok(c) = std::ffi::CString::new(name) { unsafe { esp_netif_set_hostname(self.wifi.sta_netif().handle(), c.as_ptr()); } }
    }
    fn radio_mode(&mut self, m: RadioMode) {
        if matches!(m, RadioMode::Off | RadioMode::Ap) { self.flags.want_sta.store(false, Ordering::SeqCst); }
        unsafe {
            match m {
                // wie Arduino WiFi.mode(WIFI_OFF): Treiber ganz abbauen, damit Bluetooth den Speicher bekommt. Endgueltig bis zum
                // Neustart (die Zustandsmaschine verlaesst Mode::Off nicht); `wifi` wird nie verworfen, sein Drop riefe deinit erneut.
                RadioMode::Off => {
                    esp_wifi_stop();
                    let e = esp_wifi_deinit();
                    if e != ESP_OK as esp_err_t { log::warn!("esp_wifi_deinit: {}", e); }
                    self.started = false;
                    self.off = true;
                }
                _ if self.off => log::warn!("WLAN ist bis zum Neustart abgebaut"),
                _ => {
                    let mode = match m { RadioMode::Sta => wifi_mode_t_WIFI_MODE_STA, RadioMode::Ap => wifi_mode_t_WIFI_MODE_AP, _ => wifi_mode_t_WIFI_MODE_APSTA };
                    esp_wifi_set_mode(mode);
                    if !self.started { esp_wifi_start(); self.started = true; }
                }
            }
        }
    }
    fn soft_ap(&mut self, ssid: &[u8], password: &[u8]) {
        unsafe {
            let mut cfg: wifi_config_t = core::mem::zeroed();
            fill(&mut cfg.ap.ssid, ssid);
            cfg.ap.ssid_len = ssid.len().min(32) as u8;
            fill(&mut cfg.ap.password, password);
            cfg.ap.channel = 1;
            cfg.ap.authmode = if password.len() >= 8 { wifi_auth_mode_t_WIFI_AUTH_WPA2_PSK } else { wifi_auth_mode_t_WIFI_AUTH_OPEN };
            cfg.ap.max_connection = 4;
            cfg.ap.beacon_interval = 100;
            esp_wifi_set_config(wifi_interface_t_WIFI_IF_AP, &mut cfg);
        }
    }
    fn soft_ap_config(&mut self) {
        // 192.168.4.1/24, Gateway = eigene Adresse (wie softAPConfig(ip, ip, netmask))
        unsafe {
            let h = self.wifi.ap_netif().handle();
            esp_netif_dhcps_stop(h);
            let mut info: esp_netif_ip_info_t = core::mem::zeroed();
            info.ip.addr = u32::from_le_bytes([192, 168, 4, 1]);
            info.gw.addr = info.ip.addr;
            info.netmask.addr = u32::from_le_bytes([255, 255, 255, 0]);
            esp_netif_set_ip_info(h, &info);
            esp_netif_dhcps_start(h);
        }
    }
    fn set_tx_power(&mut self, p: TxPower) { unsafe { esp_wifi_set_max_tx_power(p as i8); } }
    fn soft_ap_disconnect(&mut self, _wifioff: bool) {
        unsafe {
            let mut mode = 0;
            esp_wifi_get_mode(&mut mode);
            if mode == wifi_mode_t_WIFI_MODE_APSTA { esp_wifi_set_mode(wifi_mode_t_WIFI_MODE_STA); }
            else if mode == wifi_mode_t_WIFI_MODE_AP { esp_wifi_set_mode(wifi_mode_t_WIFI_MODE_NULL); }
        }
    }
    fn disconnect(&mut self, _wifioff: bool) { self.flags.want_sta.store(false, Ordering::SeqCst); unsafe { esp_wifi_disconnect(); } self.flags.sta_ip.store(false, Ordering::SeqCst); }
    fn begin(&mut self, ssid: &[u8], password: &[u8]) {
        unsafe {
            let mut cfg: wifi_config_t = core::mem::zeroed();
            fill(&mut cfg.sta.ssid, ssid);
            fill(&mut cfg.sta.password, password);
            esp_wifi_set_config(wifi_interface_t_WIFI_IF_STA, &mut cfg);
            self.flags.first_try.store(true, Ordering::SeqCst);
            self.flags.want_sta.store(true, Ordering::SeqCst);
            esp_wifi_connect();
        }
    }
    fn connected(&mut self) -> bool { self.flags.sta_ip.load(Ordering::SeqCst) }
    fn station_num(&mut self) -> u32 {
        unsafe { let mut l: wifi_sta_list_t = core::mem::zeroed(); if esp_wifi_ap_get_sta_list(&mut l) == ESP_OK as esp_err_t { l.num as u32 } else { 0 } }
    }
    fn mdns_end(&mut self) { self.mdns = None; }
    fn mdns_begin(&mut self, host: &str) -> bool {
        match EspMdns::take() { Ok(mut m) => { let ok = m.set_hostname(host).is_ok(); self.mdns = Some(m); ok } Err(_) => false }
    }
    fn mdns_add_service(&mut self, service: &str, proto: &str, port: u16) {
        if let Some(m) = self.mdns.as_mut() { let _ = m.add_service(None, &format!("_{}", service), &format!("_{}", proto), port, &[]); }
    }
    fn ap_netif_handle(&mut self) -> bool { true }
    fn ap_netif_impl(&mut self) -> bool { true }
    fn lock_tcpip(&mut self) {}
    fn etharp_gratuitous(&mut self) { unsafe { esp_netif_tcpip_exec(Some(garp_cb), self.wifi.ap_netif().handle() as *mut _); } }
    fn unlock_tcpip(&mut self) {}
    fn restart(&mut self) { unsafe { esp_restart(); } }
}
