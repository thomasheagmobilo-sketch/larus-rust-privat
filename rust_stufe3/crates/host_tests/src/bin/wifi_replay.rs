use host_tests::*;
use larus_core::wifi::*;
use std::collections::VecDeque;
use std::io::BufRead;

struct R { ev: VecDeque<String>, clock: u64, bad: Option<String>, n: u64 }
impl R {
    fn fail(&mut self, m: String) { if self.bad.is_none() { self.bad = Some(m); } }
    fn act(&mut self, s: String) {
        self.n += 1;
        let want = format!("t{} A {}", self.clock, s);
        match self.ev.pop_front() { Some(l) if l == want => {}, other => self.fail(format!("Rust `{}` gegen C++ `{:?}`", want, other)) }
    }
    fn query(&mut self, name: &str, extra: &str) -> String {
        self.n += 1;
        let pre = format!("t{} Q {}", self.clock, name);
        match self.ev.pop_front() {
            Some(l) if l.starts_with(&pre) => {
                let rest = l[pre.len()..].trim_start().to_string();
                if !extra.is_empty() && !rest.starts_with(extra) { self.fail(format!("Q {}: Schluessel {} erwartet, C++ {}", name, extra, rest)); }
                rest
            }
            other => { self.fail(format!("Rust Q {} gegen C++ {:?}", pre, other)); String::new() }
        }
    }
}
impl WifiPlat for R {
    fn millis(&mut self) -> u32 { (self.clock / 1000) as u32 }
    fn delay_ms(&mut self, ms: u32) { self.act(format!("delay {}", ms)); self.clock += ms as u64 * 1000; }
    fn nvs_begin(&mut self, ns: &str, ro: bool) -> bool { self.act(format!("nvs_begin {} {}", ns, ro as u8)); self.query("nvs_ok", "") == "1" }
    fn nvs_get_string(&mut self, key: &str) -> Vec<u8> { let r = self.query("nvs_getString", key); let h = r.split(' ').nth(1).unwrap_or("-").to_string(); unhex(&h) }
    fn nvs_get_bool(&mut self, key: &str, _d: bool) -> bool { let r = self.query("nvs_getBool", key); r.split(' ').nth(1) == Some("1") }
    fn nvs_put_string(&mut self, key: &str, v: &[u8]) -> usize { self.act(format!("nvs_putString {} {}", key, hex(v))); v.len() }
    fn nvs_put_bool(&mut self, key: &str, v: bool) -> usize { self.act(format!("nvs_putBool {} {}", key, v as u8)); if self.query("nvs_put_ok", "") == "1" { 1 } else { 0 } }
    fn nvs_end(&mut self) { self.act("nvs_end".into()); }
    fn set_hostname(&mut self, n: &str) { self.act(format!("hostname {}", n)); }
    fn radio_mode(&mut self, m: RadioMode) { self.act(format!("mode {}", m as i32)); }
    fn soft_ap(&mut self, s: &[u8], p: &[u8]) { self.act(format!("softAP {} {}", hex(s), hex(p))); }
    fn soft_ap_config(&mut self) { self.act("softAPConfig".into()); }
    fn set_tx_power(&mut self, p: TxPower) { self.act(format!("txpower {}", p as i32)); }
    fn soft_ap_disconnect(&mut self, w: bool) { self.act(format!("softAPdisconnect {}", w as u8)); }
    fn disconnect(&mut self, w: bool) { self.act(format!("disconnect {}", w as u8)); }
    fn begin(&mut self, s: &[u8], p: &[u8]) { self.act(format!("begin {} {}", hex(s), hex(p))); }
    fn connected(&mut self) -> bool { self.query("status", "") == "1" }
    fn station_num(&mut self) -> u32 { self.query("stations", "").parse().unwrap_or(0) }
    fn mdns_end(&mut self) { self.act("mdns_end".into()); }
    fn mdns_begin(&mut self, h: &str) -> bool { self.act(format!("mdns_begin {}", h)); true }
    fn mdns_add_service(&mut self, a: &str, b: &str, c: u16) { self.act(format!("mdns_service {} {} {}", a, b, c)); }
    fn ap_netif_handle(&mut self) -> bool { self.query("netif", "") == "1" }
    fn ap_netif_impl(&mut self) -> bool { self.query("netif_impl", "") == "1" }
    fn lock_tcpip(&mut self) { self.act("lock".into()); }
    fn etharp_gratuitous(&mut self) { self.act("etharp".into()); }
    fn unlock_tcpip(&mut self) { self.act("unlock".into()); }
    fn restart(&mut self) { self.act("restart".into()); }
}

fn main() {
    let path = std::env::args().nth(1).unwrap();
    let f = std::io::BufReader::new(std::fs::File::open(&path).unwrap());
    let mut p = R { ev: VecDeque::new(), clock: 0, bad: None, n: 0 };
    let mut w = WifiConfig::new();
    let (mut calls, mut fails) = (0u64, 0u64);
    let mut cur: Vec<String> = vec![];
    let mut ok_expect = None::<String>;
    for line in f.lines() {
        let line = line.unwrap();
        if line.starts_with("SEED") || line == "END" { continue; }
        if line.starts_with("CALL ") { cur = line.split(' ').map(String::from).collect(); p.ev.clear(); continue; }
        if let Some(c) = line.strip_prefix("CLOCK ") { p.clock = c.parse().unwrap(); continue; }
        if let Some(o) = line.strip_prefix("OK ") { ok_expect = Some(o.to_string()); continue; }
        if !line.starts_with("RET") { p.ev.push_back(line); continue; }
        p.bad = None;
        let mut ok_got = None::<String>;
        match cur[1].as_str() {
            "setup" => w.setup(&mut p, &unhex(&cur[2]), &unhex(&cur[3])),
            "tick" => { p.clock += cur[2].parse::<u64>().unwrap(); w.tick(&mut p); }
            "alwayson" => { let r = w.save_always_on(&mut p, cur[2] == "1"); ok_got = Some((r as u8).to_string()); }
            "event" => { if cur[2] == "0" { w.on_ap_station_connected(&mut p); } }
            "saveconfig" => w.save_config_and_restart(&mut p, &unhex(&cur[2]), &unhex(&cur[3])),
            x => panic!("{}", x),
        }
        if !p.ev.is_empty() { let m = format!("C++ hatte noch {} Ereignisse, erstes {}", p.ev.len(), p.ev[0]); p.fail(m); }
        let mode = match w.mode() { Mode::Ap => 0, Mode::Sta => 1, Mode::Off => 2 };
        let ret = format!("RET {} {} {} {}", mode, w.sta_configured() as u8, hex(w.sta_ssid()), w.always_on() as u8);
        if p.bad.is_none() && ret != line { let m = format!("Zustand Rust `{}` gegen C++ `{}`", ret, line); p.fail(m); }
        if p.bad.is_none() && ok_got != ok_expect && ok_got.is_some() { let m = format!("OK Rust {:?} C++ {:?}", ok_got, ok_expect); p.fail(m); }
        ok_expect = None;
        calls += 1;
        if let Some(b) = p.bad.take() { fails += 1; if fails <= 5 { eprintln!("ABWEICHUNG {} {}: {}", path, cur.join(" ").chars().take(70).collect::<String>(), b); } }
    }
    println!("{} Aufrufe {} Ereignisse {} Abweichungen", calls, p.n, fails);
    if calls == 0 || p.n == 0 { eprintln!("Spur ohne Aufrufe oder Ereignisse: nichts geprueft"); }
    std::process::exit((fails != 0 || calls == 0 || p.n == 0) as i32);
}
