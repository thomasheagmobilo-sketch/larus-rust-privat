use host_tests::*;
use larus_web::*;
use std::io::BufRead;
use wlan_proto::*;

#[derive(Default)]
pub struct RecOut {
    status: u32, ctype: String, cl: String, hdrs: Vec<(String, Vec<u8>)>, body: Vec<u8>, sc: Vec<usize>,
    stopped: bool, disconnected: bool, cfail: i64, disc_after: i64, written: i64, writes: i64,
}
impl Out for RecOut {
    fn send(&mut self, code: u16, ctype: &str, body: &[u8]) { self.status = code as u32; self.ctype = ctype.into(); self.body.extend_from_slice(body); }
    fn send_header(&mut self, k: &str, v: &[u8]) { self.hdrs.push((k.into(), v.to_vec())); }
    fn set_content_length(&mut self, n: Option<u64>) { self.cl = match n { None => "unk".into(), Some(n) => n.to_string() }; }
    fn send_content(&mut self, body: &[u8]) { self.body.extend_from_slice(body); self.sc.push(body.len()); self.writes += 1; }
    fn client_write(&mut self, d: &[u8]) -> usize {
        if self.disconnected { return 0; }
        if self.cfail >= 0 && self.written + d.len() as i64 > self.cfail { return 0; }
        self.body.extend_from_slice(d); self.written += d.len() as i64; self.writes += 1; d.len()
    }
    fn client_connected(&mut self) -> bool { if self.disc_after >= 0 && self.writes >= self.disc_after { return false; } !self.disconnected }
    fn client_stop(&mut self) { self.stopped = true; self.disconnected = true; }
}

struct SimPlat { sta: bool, sta_cfg: bool, sta_ssid: Vec<u8>, always_on: bool, save_ok: bool, ip_sta: String, ufail: i32, uwrites: i32, fx: Vec<String>, git: String }
impl Platform for SimPlat {
    fn poll_bridges(&mut self) {}
    fn wifi_sta_mode(&self) -> bool { self.sta }
    fn sta_configured(&self) -> bool { self.sta_cfg }
    fn sta_ssid(&self) -> Vec<u8> { self.sta_ssid.clone() }
    fn always_on(&self) -> bool { self.always_on }
    fn ip_string(&self, sta: bool) -> String { if sta { self.ip_sta.clone() } else { "192.168.4.1".into() } }
    fn save_wifi_and_restart(&mut self, ssid: &[u8], pw: &[u8]) { self.fx.push(format!("wifi({},{})", hex(ssid), hex(pw))); self.fx.push("restart".into()); }
    fn save_always_on(&mut self, e: bool) -> bool { self.fx.push(format!("always{}", e as u8)); self.save_ok }
    fn update_begin(&mut self) -> bool { self.fx.push("ub".into()); self.ufail != 1 }
    fn update_write(&mut self, d: &[u8]) -> bool { self.fx.push(format!("uw{}", d.len())); self.uwrites += 1; !(self.ufail == 2 && self.uwrites >= 2) }
    fn update_end(&mut self) -> bool { self.fx.push("ue".into()); self.ufail != 3 }
    fn update_abort(&mut self) { self.fx.push("ua".into()); }
    fn update_error(&self) -> Vec<u8> { match self.ufail { 1 => "begin failed", 2 => "write failed", _ => "end failed" }.as_bytes().to_vec() }
    fn restart(&mut self) { self.fx.push("restart".into()); }
    fn git_tag_info(&self) -> &str { &self.git }
}

fn fnv(b: &[u8]) -> u64 { let mut h: u64 = 1469598103934665603; for &c in b { h ^= c as u64; h = h.wrapping_mul(1099511628211); } h }

fn main() {
    let path = std::env::args().nth(1).expect("Spur-Datei");
    let f = std::io::BufReader::new(std::fs::File::open(&path).unwrap());
    let mut web: Option<Web<Replay, SimPlat>> = None;
    let mut git = String::new();
    let (mut calls, mut fails, mut events) = (0u64, 0u64, 0u64);
    let mut cur = String::new();
    let mut evs: Vec<Ev> = vec![];
    let mut in_call = false;
    let mut link0 = Some(Link::new(Replay::new()));
    let mut stats: std::collections::BTreeMap<String, u64> = Default::default();
    for line in f.lines() {
        let line = line.unwrap();
        if let Some(g) = line.strip_prefix("GIT ") { git = g.to_string(); continue; }
        if line.starts_with("SEED") || line == "END" { continue; }
        if line.starts_with("CALL ") { in_call = true; cur = line.clone(); evs.clear(); continue; }
        if !in_call { continue; }
        if !line.starts_with("RET") { if let Some(e) = parse_event(&line) { evs.push(e); } continue; }
        in_call = false;
        let c: Vec<&str> = cur.split(' ').collect();
        let expect = line.clone();
        if c[1] == "begin" {
            let mut l = link0.take().unwrap();
            l.hal.events = evs.drain(..).collect();
            l.begin();
            l.hal.finish_call();
            if let Some(m) = l.hal.mismatch.take() { eprintln!("ABWEICHUNG begin: {}", m); fails += 1; }
            let plat = SimPlat { sta: false, sta_cfg: false, sta_ssid: vec![], always_on: false, save_ok: true, ip_sta: String::new(), ufail: 0, uwrites: 0, fx: vec![], git: git.clone() };
            web = Some(Web::new(l, plat));
            continue;
        }
        let w = web.as_mut().unwrap();
        // c: CALL http M path host origin nargs [k v]* upmode upname upsize chunkseed updata cfail disc ufail sta stacfg stassid always saveok ipsta
        let method = if c[2] == "GET" { Method::Get } else { Method::Post };
        let hostb = unhex(c[4]);
        let origin = if c[5] == "~" { None } else { let o = unhex(c[5]); if o.is_empty() { None } else { Some(o) } };
        let nargs: usize = c[6].parse().unwrap();
        let mut args = vec![];
        for i in 0..nargs { args.push((unhex(c[7 + 2 * i]), unhex(c[8 + 2 * i]))); }
        let mut k = 7 + 2 * nargs;
        let upmode: i32 = c[k].parse().unwrap();
        let upname = unhex(c[k + 1]);
        let upsize: usize = c[k + 2].parse().unwrap();
        let chunkseed: u32 = c[k + 3].parse().unwrap();
        let updata = unhex(c[k + 4]);
        let cfail: i64 = c[k + 5].parse().unwrap();
        let disc: i64 = c[k + 6].parse().unwrap();
        w.plat.ufail = c[k + 7].parse().unwrap();
        w.plat.sta = c[k + 8] == "1";
        w.plat.sta_cfg = c[k + 9] == "1";
        w.plat.sta_ssid = unhex(c[k + 10]);
        w.plat.always_on = c[k + 11] == "1";
        w.plat.save_ok = c[k + 12] == "1";
        w.plat.ip_sta = c[k + 13].to_string();
        k += 0;
        w.plat.uwrites = 0;
        w.plat.fx.clear();
        let req = Request { args, host: hostb, origin };
        let route = Route::lookup(method, c[3]).expect("Route");
        let mut out = RecOut { cfail, disc_after: disc, ..Default::default() };
        w.link.hal.events = evs.drain(..).collect();
        w.link.hal.run = None;
        w.link.hal.mismatch = None;
        let mut call_handler = true;
        if route.has_upload() && upmode != 0 {
            w.upload_start(route, &upname, &req);
            let mut st = chunkseed;
            let mut off = 0usize; let mut pi = 0usize; const PAT: [usize; 5] = [4095, 1, 4097, 4096, 2];
            let limit = if upmode == 2 { upsize / 2 } else { upsize };
            while off < limit {
                st = st.wrapping_mul(1664525).wrapping_add(1013904223);
                let mut n = 1 + ((st >> 8) % 1500) as usize; if chunkseed & 7 == 0 { n = PAT[pi % 5]; pi += 1; }
                if off + n > limit { n = limit - off; }
                w.upload_write(route, &updata[off..off + n]);
                off += n;
            }
            if upmode == 1 { w.upload_end(route, upsize); } else { w.upload_abort(route); call_handler = false; }
        }
        if call_handler { w.handle(route, &req, &mut out); }
        w.link.hal.finish_call();
        events += w.link.hal.n_events; w.link.hal.n_events = 0;
        let hd: String = out.hdrs.iter().map(|h| format!("{}:{},", hex(h.0.as_bytes()), hex(&h.1))).collect();
        let fx: String = w.plat.fx.iter().map(|f| format!("{};", f)).collect();
        let dg = format!("RET status={} ctype={} cl={} hdrs={} body={}:{:016x} sc={} stopped={} fx={}", out.status, hex(out.ctype.as_bytes()), if out.cl.is_empty() { "auto" } else { &out.cl }, if hd.is_empty() { "-" } else { &hd }, out.body.len(), fnv(&out.body), if out.sc.is_empty() { "-".to_string() } else { out.sc.iter().map(|n| format!("{},", n)).collect::<String>() }, out.stopped as u8, if fx.is_empty() { "-" } else { &fx });
        calls += 1;
        *stats.entry(format!("{} {}", c[2], c[3])).or_default() += 1;
        let mut bad = w.link.hal.mismatch.take();
        if bad.is_none() && dg != expect { bad = Some(format!("Antwort: Rust `{}` gegen C++ `{}`", dg, expect)); }
        if let Some(b) = bad { fails += 1; if fails <= 5 { eprintln!("ABWEICHUNG {}: {}: {}", path, &cur[..cur.len().min(80)], b); } }
    }
    println!("{} Anfragen {} SPI-Ereignisse {} Abweichungen", calls, events, fails);
    if calls == 0 || events == 0 { eprintln!("Spur ohne Anfragen oder Ereignisse: nichts geprueft"); }
    if std::env::var("KINDS").is_ok() { println!("{:?}", stats); }
    std::process::exit((fails != 0 || calls == 0 || events == 0) as i32);
}
