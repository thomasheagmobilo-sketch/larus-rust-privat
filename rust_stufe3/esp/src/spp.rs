//! Bluetooth-SPP-Server wie `BluetoothSerial` des Arduino-Kerns: Ablauf, Grenzen und Rueckmeldungen nachgebaut.
//! Direkt auf `esp_spp_*`: `EspSpp` aus esp-idf-svc belegt seinen Platz auch nach einem Fehlschlag, jeder weitere Versuch
//! scheiterte dann bis zum Neustart. Ausserdem startet der Server hier erst nach ESP_SPP_INIT_EVT.
use std::collections::VecDeque;
use std::sync::{Mutex, MutexGuard};
use std::time::{Duration, Instant};
use esp_idf_svc::bt::{BtClassic, BtDriver};
use esp_idf_svc::nvs::EspDefaultNvsPartition;
use esp_idf_svc::sys::*;

/// Empfangspuffer wie `RX_QUEUE_SIZE`: was nicht hineinpasst, wird verworfen
const RX_MAX: usize = 512;
/// groesster Block je `esp_spp_write` wie `SPP_TX_MAX`
const TX_BLOCK: usize = 330;
/// Aufgestautes je Verbindung (das Original haelt 32 Bloecke in der Warteschlange)
const TX_MAX: usize = 32 * TX_BLOCK;
/// gleichzeitige Verbindungen wie `kMaxSppPeers`
const PEERS_MAX: usize = CONFIG_BTDM_CTRL_BR_EDR_MAX_ACL_CONN_EFF as usize;

struct Peer { handle: u32, congested: bool, writing: bool, tx: VecDeque<u8> }
struct State { rx: VecDeque<u8>, peers: Vec<Peer>, running: bool, failed: bool, stopped: bool }
static ST: Mutex<State> = Mutex::new(State { rx: VecDeque::new(), peers: Vec::new(), running: false, failed: false, stopped: false });
fn st() -> MutexGuard<'static, State> { ST.lock().unwrap_or_else(|e| e.into_inner()) }
fn ok(what: &str, e: esp_err_t) -> bool { if e != ESP_OK as esp_err_t { log::error!("{}: {}", what, e); } e == ESP_OK as esp_err_t }

/// Wie BluetoothSerial ohne eigene Handler: Zahlenvergleich annehmen, alte PIN-Anfragen sofort ablehnen
#[allow(non_upper_case_globals)]
unsafe extern "C" fn gap_cb(event: esp_bt_gap_cb_event_t, param: *mut esp_bt_gap_cb_param_t) {
    match event {
        esp_bt_gap_cb_event_t_ESP_BT_GAP_CFM_REQ_EVT => { esp_bt_gap_ssp_confirm_reply((*param).cfm_req.bda.as_mut_ptr(), true); }
        esp_bt_gap_cb_event_t_ESP_BT_GAP_PIN_REQ_EVT => { let mut pin = [0u8; 16]; esp_bt_gap_pin_reply((*param).pin_req.bda.as_mut_ptr(), false, 0, pin.as_mut_ptr()); }
        _ => {}
    }
}

/// Laeuft im Bluetooth-Task. Nie bei gehaltener Sperre in den Stack rufen.
#[allow(non_upper_case_globals)]
unsafe extern "C" fn spp_cb(event: esp_spp_cb_event_t, param: *mut esp_spp_cb_param_t) {
    let p = &*param;
    match event {
        esp_spp_cb_event_t_ESP_SPP_INIT_EVT => {
            if p.init.status != esp_spp_status_t_ESP_SPP_SUCCESS { st().failed = true; return; }
            // sichtbar und verbindbar schalten: ohne das findet kein Telefon das Geraet
            let a = ok("esp_bt_gap_set_scan_mode", esp_bt_gap_set_scan_mode(esp_bt_connection_mode_t_ESP_BT_CONNECTABLE, esp_bt_discovery_mode_t_ESP_BT_GENERAL_DISCOVERABLE));
            let b = ok("esp_spp_start_srv", esp_spp_start_srv(ESP_SPP_SEC_AUTHENTICATE as _, esp_spp_role_t_ESP_SPP_ROLE_SLAVE, 0, c"ESP32SPP".as_ptr()));
            if !a || !b { st().failed = true; }
        }
        esp_spp_cb_event_t_ESP_SPP_START_EVT => { let good = p.start.status == esp_spp_status_t_ESP_SPP_SUCCESS; let mut g = st(); if good { g.running = true } else { g.failed = true } }
        esp_spp_cb_event_t_ESP_SPP_UNINIT_EVT => st().stopped = true,
        esp_spp_cb_event_t_ESP_SPP_SRV_OPEN_EVT => {
            let handle = p.srv_open.handle;
            if p.srv_open.status != esp_spp_status_t_ESP_SPP_SUCCESS { return; }
            let accepted = {
                let mut g = st();
                let frei = g.peers.len() < PEERS_MAX;
                if frei { g.peers.push(Peer { handle, congested: false, writing: false, tx: VecDeque::new() }); }
                frei
            };
            if !accepted { log::warn!("Bluetooth: zu viele Verbindungen, {} abgewiesen", handle); esp_spp_disconnect(handle); }
        }
        // nur die eigene Verbindung austragen: das Ende einer abgewiesenen darf die bestehende nicht stumm schalten
        esp_spp_cb_event_t_ESP_SPP_CLOSE_EVT => { let h = p.close.handle; st().peers.retain(|x| x.handle != h); }
        esp_spp_cb_event_t_ESP_SPP_DATA_IND_EVT => {
            let d = std::slice::from_raw_parts(p.data_ind.data, p.data_ind.len as usize);
            let mut g = st();
            let platz = RX_MAX.saturating_sub(g.rx.len()).min(d.len());
            g.rx.extend(d[..platz].iter().copied());
        }
        esp_spp_cb_event_t_ESP_SPP_CONG_EVT => { let (h, c) = (p.cong.handle, p.cong.cong); if let Some(x) = st().peers.iter_mut().find(|x| x.handle == h) { x.congested = c; } }
        esp_spp_cb_event_t_ESP_SPP_WRITE_EVT => { let (h, c) = (p.write.handle, p.write.cong); if let Some(x) = st().peers.iter_mut().find(|x| x.handle == h) { x.writing = false; x.congested = c; } }
        _ => {}
    }
}

fn wait(max: Duration, f: impl Fn(&State) -> bool) -> bool {
    let t = Instant::now();
    loop {
        if f(&st()) { return true; }
        if t.elapsed() >= max { return false; }
        std::thread::sleep(Duration::from_millis(10));
    }
}

pub fn begin(name: &str, nvs: EspDefaultNvsPartition) -> bool {
    let Ok(cname) = std::ffi::CString::new(name) else { return false };
    { let mut g = st(); g.rx.clear(); g.peers.clear(); g.running = false; g.failed = false; g.stopped = false; }
    // Das Modem wird je Versuch neu entliehen; es laeuft nur ein Stack zugleich. BtDriver schaltet Controller und Bluedroid ein.
    let modem = unsafe { esp_idf_svc::hal::modem::BluetoothModem::steal() };
    match BtDriver::<BtClassic>::new(modem, Some(nvs)) {
        // Abbau macht `stack_off`: das Drop von BtDriver bricht das ganze Programm ab, wenn ein Schritt fehlschlaegt
        Ok(d) => core::mem::forget(d),
        Err(e) => { log::error!("Bluetooth-Start: {}", e); stack_off(); return false; }
    }
    let started = unsafe {
        let mut cfg: esp_spp_cfg_t = core::mem::zeroed();
        cfg.mode = esp_spp_mode_t_ESP_SPP_MODE_CB;
        cfg.enable_l2cap_ertm = true;
        cfg.tx_buffer_size = ESP_SPP_MAX_TX_BUFFER_SIZE as _;
        ok("esp_bt_gap_register_callback", esp_bt_gap_register_callback(Some(gap_cb)))
            && ok("esp_spp_register_callback", esp_spp_register_callback(Some(spp_cb)))
            && ok("esp_bt_dev_set_device_name", esp_bt_dev_set_device_name(cname.as_ptr()))
            && ok("esp_spp_enhanced_init", esp_spp_enhanced_init(&cfg))
    };
    if started && wait(Duration::from_secs(5), |s| s.running || s.failed) && !st().failed { return true; }
    log::error!("Bluetooth-Server nicht gestartet, naechster Versuch folgt");
    end();
    false
}

/// `SerialBT.end()`; auch nach einem halben Start
pub fn end() {
    // esp_spp_deinit() arbeitet asynchron: Rueckmeldung abwarten, bevor der Stack verschwindet
    if unsafe { esp_spp_deinit() } == ESP_OK as esp_err_t { wait(Duration::from_secs(1), |s| s.stopped); }
    stack_off();
    let mut g = st();
    g.running = false;
    g.peers.clear();
}

/// Bluedroid und Controller aus jedem Zwischenzustand abschalten
fn stack_off() {
    unsafe {
        if esp_bluedroid_get_status() == esp_bluedroid_status_t_ESP_BLUEDROID_STATUS_ENABLED { ok("esp_bluedroid_disable", esp_bluedroid_disable()); }
        if esp_bluedroid_get_status() == esp_bluedroid_status_t_ESP_BLUEDROID_STATUS_INITIALIZED { ok("esp_bluedroid_deinit", esp_bluedroid_deinit()); }
        if esp_bt_controller_get_status() == esp_bt_controller_status_t_ESP_BT_CONTROLLER_STATUS_ENABLED { ok("esp_bt_controller_disable", esp_bt_controller_disable()); }
        if esp_bt_controller_get_status() == esp_bt_controller_status_t_ESP_BT_CONTROLLER_STATUS_INITED { ok("esp_bt_controller_deinit", esp_bt_controller_deinit()); }
    }
}

pub fn has_client() -> bool { !st().peers.is_empty() }
pub fn available() -> usize { st().rx.len() }
pub fn read() -> u8 { st().rx.pop_front().unwrap_or(0) }

/// An alle Verbindungen. Ist eine so weit im Rueckstand, dass der Block nicht mehr passt, entfaellt er fuer sie ganz.
pub fn write(data: &[u8]) {
    for x in st().peers.iter_mut() { if x.tx.len() + data.len() <= TX_MAX { x.tx.extend(data.iter().copied()); } }
    pump();
}

/// Je Verbindung hoechstens ein Block unterwegs; der naechste folgt nach ESP_SPP_WRITE_EVT und nicht bei Stau
pub fn pump() {
    loop {
        let (h, mut block) = {
            let mut g = st();
            let Some(x) = g.peers.iter_mut().find(|x| !x.congested && !x.writing && !x.tx.is_empty()) else { return };
            let n = x.tx.len().min(TX_BLOCK);
            x.writing = true;
            (x.handle, x.tx.drain(..n).collect::<Vec<u8>>())
        };
        if !ok("esp_spp_write", unsafe { esp_spp_write(h, block.len() as _, block.as_mut_ptr()) }) {
            if let Some(x) = st().peers.iter_mut().find(|x| x.handle == h) { x.writing = false; x.tx.clear(); }
        }
    }
}
