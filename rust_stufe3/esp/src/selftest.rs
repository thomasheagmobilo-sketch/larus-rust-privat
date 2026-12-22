//! Selbsttest auf dem Chip: spricht Webseite und TCP-Ports ueber 127.0.0.1 an (nur Probebau).
use std::io::{Read, Write};
use std::net::TcpStream;
use std::time::{Duration, Instant};
use esp_idf_svc::nvs::{EspDefaultNvsPartition, EspNvs};
use esp_idf_svc::sys::*;

macro_rules! st { ($($t:tt)*) => { log::info!("ST: {}", format!($($t)*)) } }
fn ms(t: Instant) -> u128 { t.elapsed().as_millis() }
fn sleep(m: u64) { std::thread::sleep(Duration::from_millis(m)) }
fn show(b: &[u8], n: usize) -> String { String::from_utf8_lossy(&b[..b.len().min(n)]).escape_debug().to_string() }
fn heap() -> u32 { unsafe { esp_get_free_heap_size() } }
fn conn(port: u16) -> Option<TcpStream> {
    let s = TcpStream::connect_timeout(&([127, 0, 0, 1], port).into(), Duration::from_secs(4)).ok()?;
    let _ = s.set_write_timeout(Some(Duration::from_secs(20)));
    Some(s)
}
/// liest bis `idle` ms nichts mehr kommt, das Chunk-Ende erreicht ist oder die Gegenseite schliesst
fn rd(s: &mut TcpStream, first: u64, idle: u64) -> (Vec<u8>, bool) {
    let mut o = Vec::new(); let mut b = [0u8; 1024];
    let _ = s.set_read_timeout(Some(Duration::from_millis(first)));
    loop {
        match s.read(&mut b) {
            Ok(0) => return (o, true),
            Ok(n) => {
                if o.len() > 8192 { let l = o.len(); o.drain(1024..l - 1024); }
                o.extend_from_slice(&b[..n]);
                if o.ends_with(b"\r\n0\r\n\r\n") { return (o, false); }
                let _ = s.set_read_timeout(Some(Duration::from_millis(idle)));
            }
            Err(_) => return (o, false),
        }
    }
}
fn http(label: &str, req: &[u8]) {
    let t = Instant::now();
    let Some(mut s) = conn(80) else { st!("{label}: KEINE VERBINDUNG"); return };
    if s.write_all(req).is_err() { st!("{label}: Senden fehlgeschlagen"); }
    let (r, closed) = rd(&mut s, 30000, 1500);
    let el = ms(t);
    let split = r.windows(4).position(|w| w == b"\r\n\r\n").map(|p| p + 4).unwrap_or(r.len());
    let head = String::from_utf8_lossy(&r[..split]).to_lowercase();
    let status = head.lines().next().unwrap_or("(leer)").to_string();
    let end = r.ends_with(b"\r\n0\r\n\r\n");
    st!("{label}: [{status}] {el}ms clen={} chunked={} chunk_ende={end} zu={closed} body({})={}", head.contains("content-length"), head.contains("chunked"), r.len() - split, show(&r[split..], 220));
}
fn get(label: &str, path: &str) { http(label, format!("GET {path} HTTP/1.1\r\nHost: 192.168.4.1\r\n\r\n").as_bytes()) }
fn post_h(label: &str, path: &str, extra: &str, body: &str) {
    http(label, format!("POST {path} HTTP/1.1\r\n{extra}Content-Type: application/x-www-form-urlencoded\r\nContent-Length: {}\r\n\r\n{body}", body.len()).as_bytes())
}
fn post(label: &str, path: &str, body: &str) { post_h(label, path, "Host: 192.168.4.1\r\n", body) }

const B: &str = "XxLarusProbe";
fn mp_head() -> String { format!("--{B}\r\nContent-Disposition: form-data; name=\"update\"; filename=\"probe.bin\"\r\nContent-Type: application/octet-stream\r\n\r\n") }
fn mp_tail() -> String { format!("\r\n--{B}--\r\n") }
fn mp_req(path: &str, total: usize) -> String { format!("POST {path} HTTP/1.1\r\nHost: 192.168.4.1\r\nContent-Type: multipart/form-data; boundary={B}\r\nContent-Length: {total}\r\n\r\n") }
fn upload(label: &str, path: &str, data: &[u8]) {
    let (h, t) = (mp_head(), mp_tail());
    let mut v = mp_req(path, h.len() + data.len() + t.len()).into_bytes();
    v.extend_from_slice(h.as_bytes()); v.extend_from_slice(data); v.extend_from_slice(t.as_bytes());
    http(label, &v);
}
/// halber Upload, dann halb schliessen (`stall_ms` = 0) oder haengen bleiben
fn upload_broken(label: &str, path: &str, data: &[u8], stall_ms: u64) {
    let t0 = Instant::now();
    let Some(mut s) = conn(80) else { st!("{label}: KEINE VERBINDUNG"); return };
    let h = mp_head();
    let _ = s.write_all(mp_req(path, h.len() + data.len() * 2 + mp_tail().len()).as_bytes());
    let _ = s.write_all(h.as_bytes()); let _ = s.write_all(data);
    if stall_ms == 0 { sleep(500); let _ = s.shutdown(std::net::Shutdown::Write); }
    let (r, closed) = rd(&mut s, if stall_ms == 0 { 8000 } else { stall_ms }, 500);
    st!("{label}: Ende nach {}ms zu={closed}: '{}'", ms(t0), show(&r, 200));
}
fn part(p: *const esp_partition_t) -> String { if p.is_null() { return "-".into(); } unsafe { core::ffi::CStr::from_ptr((*p).label.as_ptr()).to_string_lossy().into_owned() } }
fn parts(when: &str) {
    unsafe {
        let run = esp_ota_get_running_partition(); let mut state = 0; esp_ota_get_state_partition(run, &mut state);
        st!("Partitionen {when}: laeuft={} boot={} ota_state={state} heap={} min={}", part(run), part(esp_ota_get_boot_partition()), heap(), esp_get_minimum_free_heap_size());
    }
}
/// Laenge des laufenden App-Images aus dem Image-Format
fn image_len(p: *const esp_partition_t) -> usize {
    let rdp = |off: usize, b: &mut [u8]| unsafe { esp_partition_read(p, off, b.as_mut_ptr() as *mut _, b.len()); };
    let mut h = [0u8; 24]; rdp(0, &mut h);
    let mut off = 24;
    for _ in 0..h[1] { let mut s = [0u8; 8]; rdp(off, &mut s); off += 8 + u32::from_le_bytes([s[4], s[5], s[6], s[7]]) as usize; }
    off = (off + 16) & !15;
    if h[23] == 1 { off += 32; }
    off
}
fn ota_self() {
    let p = unsafe { esp_ota_get_running_partition() };
    let len = image_len(p);
    st!("OTA: sende eigenes Image, {len} Byte");
    let (h, t) = (mp_head(), mp_tail());
    let t0 = Instant::now();
    let Some(mut s) = conn(80) else { st!("OTA: keine Verbindung"); return };
    let _ = s.write_all(mp_req("/update_esp32", h.len() + len + t.len()).as_bytes());
    let _ = s.write_all(h.as_bytes());
    let mut buf = vec![0u8; 2048]; let mut off = 0;
    while off < len {
        let n = buf.len().min(len - off);
        unsafe { esp_partition_read(p, off, buf.as_mut_ptr() as *mut _, n); }
        if let Err(e) = s.write_all(&buf[..n]) { st!("OTA: Abbruch bei {off}: {e}"); break; }
        off += n;
    }
    let _ = s.write_all(t.as_bytes());
    let (r, _) = rd(&mut s, 30000, 300);
    st!("OTA: Antwort nach {}ms: '{}'", ms(t0), show(&r, 200));
}

fn web_tests() {
    st!("=== Web ===");
    for p in ["/", "/audio", "/debug", "/status", "/status", "/microphone", "/files", "/files?root=1", "/files/download", "/files/download?name=a.igc", "/files/download?name=%2e%2e%2fx%22y", "/nix", "/format", "/status?x=%", "//"] { get(&format!("GET {p}"), p); }
    get("Name zu lang", &format!("/files/download?name={}", "a".repeat(200)));
    get("URI 600", &format!("/{}", "a".repeat(600)));
    http("Header 2000", format!("GET / HTTP/1.1\r\nHost: 192.168.4.1\r\nX-A: {}\r\n\r\n", "b".repeat(2000)).as_bytes());
    http("PUT /", b"PUT / HTTP/1.1\r\nHost: 192.168.4.1\r\n\r\n");
    http("HEAD /", b"HEAD / HTTP/1.1\r\nHost: 192.168.4.1\r\n\r\n");
    http("Muell", b"\x00\x01\x02 quatsch\r\n\r\n");
    http("ohne Host", b"GET /status HTTP/1.1\r\n\r\n");
    post("delete ohne name", "/files/delete", "");
    post("delete", "/files/delete", "name=a.igc");
    post("format falsch", "/format", "confirm=nein");
    post("format", "/format", "confirm=YES_FORMAT");
    post("log stop", "/logging/stop", "");
    post("log start", "/logging/start", "");
    post("update ohne Datei", "/update", "");
    post("esp32 ohne Datei", "/update_esp32", "");
    post("wifi ohne", "/wifi/config", "");
    post("wifi kurzes PW", "/wifi/config", "ssid=a&password=123");
    post("wifi lange SSID", "/wifi/config", &format!("ssid={}&password=12345678", "s".repeat(40)));
    post("wifi langes PW", "/wifi/config", &format!("ssid=a&password={}", "p".repeat(70)));
    post("always_on falsch", "/wifi/always_on", "enabled=2");
    post("always_on 0", "/wifi/always_on", "enabled=0");
    post("Formular >4096", "/wifi/always_on", &format!("x={}&enabled=0", "y".repeat(5000)));
    post_h("fremder Host", "/format", "Host: evil.example.com\r\n", "confirm=YES_FORMAT");
    post_h("fremder Origin", "/format", "Host: 192.168.4.1\r\nOrigin: http://evil.example.com\r\n", "confirm=YES_FORMAT");
    post_h("eigener Origin", "/format", "Host: larus.local\r\nOrigin: http://larus.local\r\n", "confirm=nein");
    parts("vor Uploads");
    st!("=== Uploads ===");
    let junk = vec![0x5Au8; 6000];
    upload("STM32-Upload ohne Gegenstelle", "/update", &junk);
    upload_broken("STM32 abgebrochen", "/update", &junk, 0);
    upload("ESP32 Muell komplett", "/update_esp32", &junk);
    let mut fake = vec![0u8; 6000]; fake[0] = 0xE9;
    upload("ESP32 falsches Image", "/update_esp32", &fake);
    upload_broken("ESP32 abgebrochen", "/update_esp32", &fake, 0);
    post("esp32 ohne Datei nach Abbruch", "/update_esp32", "");
    upload_broken("ESP32 haengt", "/update_esp32", &fake, 15000);
    get("status danach", "/status");
    parts("nach Uploads");
    st!("=== Last ===");
    if let Some(mut slow) = conn(80) {
        let _ = slow.write_all(b"GET / HTTP/1.1\r\nHo");
        sleep(100);
        get("status neben haengendem Client", "/status");
        let (r, c) = rd(&mut slow, 8000, 500); st!("haengender Client: zu={c} '{}'", show(&r, 80));
    }
    { let idle: Vec<_> = (0..12).filter_map(|_| conn(80)).collect(); st!("{} stumme Verbindungen offen", idle.len()); sleep(500); get("GET /status trotz stummer Verbindungen", "/status"); }
    sleep(500);
    let h0 = heap(); let t = Instant::now(); let mut ok = 0;
    for _ in 0..100 { if let Some(mut s) = conn(80) { let _ = s.write_all(b"GET /nix HTTP/1.1\r\nHost: a\r\n\r\n"); if rd(&mut s, 5000, 200).0.starts_with(b"HTTP/1.1 404") { ok += 1; } } }
    st!("100x neu verbinden (HTTP): {ok} ok, {}ms, Heap {h0} -> {}", ms(t), heap());
    st!("=== Abbruch mitten in der Antwort (Nachbau Download-Fehler) ===");
    get("wie jetzt", "/st_trunc");
    get("mit Socket-Abbruch", "/st_trunc_fix");
}

fn drain(s: &mut TcpStream) -> Vec<u8> { rd(s, 700, 200).0 }
fn nmea_tests() {
    st!("=== NMEA ===");
    // UART0 (Port 8882) haengt am CH343: der Pi liest mit und antwortet
    if let Some(mut s) = conn(8882) {
        sleep(300);
        let _ = s.write_all(b"$TCP2UART,hallo*00\r\n");
        sleep(500);
        st!("UARTWAIT");
        let (r, c) = rd(&mut s, 6000, 1000);
        st!("8882 empfangen ({} Byte, zu={c}): '{}'", r.len(), show(&r, 200));
    } else { st!("8882: keine Verbindung"); }
    unsafe { uart_set_loop_back(1, true); uart_set_loop_back(2, true); }
    for port in [8881u16, 8880] {
        let (Some(mut a), Some(mut b)) = (conn(port), conn(port)) else { st!("{port}: keine Verbindung"); continue };
        sleep(200); drain(&mut a); drain(&mut b);
        let t = Instant::now();
        let _ = a.write_all(b"$LOOP,123*00\r\n");
        let (ra, _) = rd(&mut a, 2000, 200); let el = ms(t).saturating_sub(200); let (rb, _) = rd(&mut b, 1000, 200);
        st!("{port} Schleife: a='{}' b='{}' ~{el}ms", show(&ra, 80), show(&rb, 80));
        drain(&mut a);
        let t = Instant::now(); let _ = a.write_all(b"ohne Zeilenende"); let (ra, _) = rd(&mut a, 2000, 20);
        st!("{port} ohne Zeilenende: '{}' nach {}ms", show(&ra, 80), ms(t));
    }
    {
        sleep(500);
        let mut c: Vec<TcpStream> = Vec::new();
        for _ in 0..5 { c.extend(conn(8881)); sleep(150); }
        for (i, s) in c.iter_mut().enumerate() { let (_, closed) = rd(s, 100, 50); st!("8881 Client {}: zu={closed}", i + 1); }
    }
    sleep(500);
    let h0 = heap(); let mut ok = 0; let t = Instant::now();
    for _ in 0..50 { if let Some(mut s) = conn(8881) { sleep(30); let _ = s.write_all(b"$R*00\r\n"); if rd(&mut s, 1000, 50).0.windows(2).any(|w| w == b"$R") { ok += 1; } } sleep(30); }
    st!("50x neu verbinden (8881): {ok} ok, {}ms, Heap {h0} -> {}", ms(t), heap());
    // ein nicht lesender Client darf den lesenden nicht ausbremsen
    if let (Some(_dead), Some(mut live)) = (conn(8881), conn(8881)) {
        if let Some(mut tx) = conn(8881) {
            sleep(300);
            let line = b"$FLOOD,abcdefghijklmnopqrstuvwxyz0123456789*00\r\n"; let mut got = 0; let t = Instant::now(); let mut b = [0u8; 1024];
            let _ = live.set_nonblocking(true); let _ = tx.set_nonblocking(true);
            for _ in 0..600 { let _ = tx.write(line); sleep(10); while let Ok(n) = live.read(&mut b) { if n == 0 { break; } got += n; } while let Ok(n) = tx.read(&mut b) { if n == 0 { break; } } }
            let _ = live.set_nonblocking(false);
            got += drain(&mut live).len();
            st!("Stau: gesendet {} Byte, lesender Client bekam {got} in {}ms", line.len() * 600, ms(t));
        }
    }
    unsafe { uart_set_loop_back(1, false); uart_set_loop_back(2, false); }
}
fn cmd(s: &mut TcpStream, c: &[u8]) { let t = Instant::now(); let _ = s.write_all(c); let (r, z) = rd(s, 6000, 100); st!("SLCAN '{}' -> '{}' {}ms zu={z}", show(c, 40), show(&r, 60), ms(t).saturating_sub(100)); }
fn slcan_tests() {
    st!("=== SLCAN ===");
    let Some(mut a) = conn(3333) else { st!("3333: keine Verbindung"); return };
    sleep(100);
    for c in [&b"V\r"[..], b"N\r", b"F\r", b"S8\r", b"S6\r", b"\r", b"t1232AABB\r", b"O\r", b"Z1\r", b"t1232AABB\r", b"t8001AA\r", b"t12\r", b"T000001230\r", b"0123456789012345678901234567890123456789\r", b"V\r\n", b"L\r", b"t1230\r", b"C\r", b"X\r"] { cmd(&mut a, c); }
    let _ = a.write_all(b"V"); sleep(100); cmd(&mut a, b"\r");
    cmd(&mut a, "V\r".repeat(50).as_bytes());
    let b = conn(3333); sleep(150); let c = conn(3333); sleep(300);
    for (n, s) in [("2", b), ("3", c)] { match s { Some(mut s) => { let (_, z) = rd(&mut s, 200, 50); st!("SLCAN Client {n}: zu={z}"); } None => st!("SLCAN Client {n}: keine Verbindung") } }
    drop(a); sleep(300);
    let h0 = heap(); let mut ok = 0; let t = Instant::now();
    for _ in 0..50 { if let Some(mut s) = conn(3333) { sleep(20); let _ = s.write_all(b"V\r"); if rd(&mut s, 5000, 20).0 == b"V0101\r" { ok += 1; } } sleep(20); }
    st!("50x neu verbinden (3333): {ok} ok, {}ms, Heap {h0} -> {}", ms(t), heap());
}

fn run(nvs: EspDefaultNvsPartition) {
    let Ok(n) = EspNvs::new(nvs, "selftest", true) else { st!("NVS nicht offen"); return };
    let mut n = n;
    let stage = n.get_u8("stage").ok().flatten().unwrap_or(0);
    sleep(2000);
    st!("##### Stufe {stage}, Reset-Grund {}", unsafe { esp_reset_reason() });
    parts("beim Start");
    match stage {
        0 => {
            web_tests(); nmea_tests(); slcan_tests(); parts("nach Tests");
            st!("Stack-Reserve selftest={}", unsafe { uxTaskGetStackHighWaterMark(core::ptr::null_mut()) });
            let _ = n.set_u8("stage", 1); ota_self();
            sleep(8000); st!("OTA: KEIN Neustart erfolgt");
        }
        1 => {
            get("status nach OTA", "/status");
            let _ = n.set_u8("stage", 2);
            post("wifi falsche SSID speichern", "/wifi/config", "ssid=larus-probe-nichtda&password=12345678");
        }
        2 => {
            for i in 0..16 { get(&format!("STA-Fehlversuch t={}s", i * 5), "/status"); sleep(5000); }
            let _ = n.set_u8("stage", 3);
            post("wifi loeschen", "/wifi/config", "ssid=&password=");
        }
        3 => {
            get("status", "/status");
            st!("LEERLAUF: warte 330 s ohne Station");
            sleep(330_000);
            get("status nach Leerlauf", "/status");
            if let Some(mut s) = conn(8882) { let _ = s.write_all(b"$NACHOFF*00\r\n"); let (r, z) = rd(&mut s, 3000, 500); st!("8882 nach WLAN-Aus: zu={z} {} Byte", r.len()); } else { st!("8882 nach WLAN-Aus: keine Verbindung"); }
            post("always_on 1", "/wifi/always_on", "enabled=1");
            let _ = n.set_u8("stage", 4); unsafe { esp_restart(); }
        }
        4 => {
            get("status", "/status");
            st!("LEERLAUF mit alwaysOn: warte 330 s");
            sleep(330_000);
            get("status nach Leerlauf (alwaysOn)", "/status");
            parts("Ende");
            let _ = n.set_u8("stage", 5); st!("##### FERTIG");
        }
        _ => st!("##### FERTIG (Wiederholung)"),
    }
}

pub fn start(nvs: EspDefaultNvsPartition) -> anyhow::Result<()> {
    std::thread::Builder::new().stack_size(20480).spawn(move || run(nvs))?;
    Ok(())
}
