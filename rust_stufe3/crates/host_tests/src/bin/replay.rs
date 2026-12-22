use host_tests::*;
use std::io::BufRead;
use wlan_proto::*;

fn nack0() -> u8 { 0xEE }

fn main() {
    let path = std::env::args().nth(1).expect("Spur-Datei");
    let f = std::io::BufReader::new(std::fs::File::open(&path).unwrap());
    let mut link = Link::new(Replay::new());
    let mut calls = 0u64;
    let mut fails = 0u64;
    let mut cur: Vec<String> = vec![];
    let mut in_call = false;
    let mut kinds: std::collections::BTreeMap<String, (u64, u64)> = Default::default();
    let mut dbuf = vec![0u8; 5000];
    let mut events_total = 0u64;
    for line in f.lines() {
        let line = line.unwrap();
        if line.starts_with("SEED") || line == "END" { continue; }
        if line.starts_with("CALL ") {
            in_call = true;
            cur = vec![line.clone()];
            link.hal.events.clear();
            link.hal.run = None;
            link.hal.mismatch = None;
            continue;
        }
        if !in_call { continue; }
        if !line.starts_with("RET") {
            if let Some(e) = parse_event(&line) { link.hal.events.push_back(e); }
            continue;
        }
        // RET: jetzt Aufruf ausfuehren und vergleichen
        let call: Vec<&str> = cur[0].split(' ').collect();
        let expect_ret = line.clone();
        let mut ret = String::from("RET");
        match call[1] {
            "begin" => { link.begin(); }
            "wait" => { let ok = link.wait_for_link_ready(call[2].parse().unwrap()); ret += &format!(" {}", ok as u8); }
            "status" => {
                let r = link.status_request(call[2] == "1");
                match r { Some(s) => ret += &format!(" 1 {}", hex(&s.0)), None => ret += " 0 -" }
            }
            "list" => {
                let r = link.list_request(call[2].parse().unwrap(), call[3] == "1");
                match r { Some(s) => ret += &format!(" 1 {}", hex(&s.0)), None => ret += " 0 -" }
            }
            "upbegin" => { let mut n = nack0(); let ok = link.upload_begin(&unhex(call[2]), call[3].parse().unwrap(), &mut n); ret += &format!(" {} {}", ok as u8, n); }
            "upchunk" => { let mut n = nack0(); let d = unhex(call[3]); let d = if call[3] == "-" { vec![] } else { d }; let ok = link.upload_chunk(call[2].parse().unwrap(), &d, &mut n); ret += &format!(" {} {}", ok as u8, n); }
            "upend" => { let mut n = nack0(); let ok = link.upload_end(call[2].parse().unwrap(), &mut n); ret += &format!(" {} {}", ok as u8, n); }
            "upabort" => { link.upload_abort(); }
            "dlbegin" => { let mut n = nack0(); let r = link.download_begin(&unhex(call[2]), &mut n, call[3] == "1"); ret += &format!(" {} {} {}", r.is_some() as u8, r.unwrap_or(0), n); }
            "dlchunk" => {
                let mut n = nack0();
                let r = link.download_chunk(call[2].parse().unwrap(), &mut dbuf, &mut n);
                match r { Some(v) => ret += &format!(" 1 {} {} {}", v, n, hex(&dbuf[..v as usize])), None => ret += &format!(" 0 0 {} -", n) }
            }
            "dlend" => { link.download_end(); }
            "del" => { let mut n = nack0(); let ok = link.delete_file(&unhex(call[2]), &mut n, call[3] == "1"); ret += &format!(" {} {}", ok as u8, n); }
            "format" => { let mut n = nack0(); let ok = link.format_sd_card(&mut n); ret += &format!(" {} {}", ok as u8, n); }
            "stoplog" => { let ok = link.stop_logging(); ret += &format!(" {}", ok as u8); }
            "startlog" => { let ok = link.start_logging(); ret += &format!(" {}", ok as u8); }
            "mic" => {
                let r = link.microphone_request();
                let (ok, sup, m) = match r { Some((m, s)) => (1, s as u8, m), None => (0, 0, Microphone::zeroed()) };
                // C++ druckt "sup" mit Anfangswert true; bei Verbindungsfehler setzt microphoneRequest supportedOut=false
                ret += &format!(" {} {} {}", ok, sup, hex(&m.0));
            }
            "can" => {
                let n: usize = call[2].parse().unwrap();
                let raw = unhex(call[3]);
                let frames: Vec<CanFrame> = (0..n).map(|i| CanFrame::from_bytes(&raw[i * 20..(i + 1) * 20])).collect();
                let mut cap = vec![CanFrame::default(); 130];
                let r = link.can_exchange(&frames, &mut cap);
                match r {
                    Some((resp, true)) => {
                        let mut c = Vec::new();
                        for f in &cap[..resp.frame_count as usize] { c.extend_from_slice(&f.to_bytes()); }
                        ret += &format!(" 1 1 {} {}", hex(&resp.to_bytes()), hex(&c));
                    }
                    Some((_, false)) => ret += " 1 0 - -",
                    None => ret += " 0 0 - -",
                }
            }
            "crc" => {
                let d = unhex(call[2]);
                let c32 = crc32_update(crc32_init(), &d[..d.len() & !3]);
                ret += &format!(" {} {}", c32, crc16_ccitt(&d));
            }
            x => panic!("unbekannter Aufruf {}", x),
        }
        link.hal.finish_call();
        events_total += link.hal.n_events; link.hal.n_events = 0;
        calls += 1;
        let k = kinds.entry(call[1].to_string()).or_default();
        k.0 += 1;
        let mut bad = link.hal.mismatch.take();
        if bad.is_none() && ret != expect_ret {
            bad = Some(format!("Ergebnis: Rust `{}` gegen C++ `{}`", &ret[..ret.len().min(120)], &expect_ret[..expect_ret.len().min(120)]));
        }
        if let Some(b) = bad {
            fails += 1;
            k.1 += 1;
            if fails <= 5 { eprintln!("ABWEICHUNG {}: {} -> {}", path, cur[0].chars().take(80).collect::<String>(), b); }
        }
        in_call = false;
    }
    println!("{} Aufrufe {} Ereignisse {} Abweichungen", calls, events_total, fails);
    if calls == 0 || events_total == 0 { eprintln!("Spur ohne Aufrufe oder Ereignisse: nichts geprueft"); }
    if std::env::var("KINDS").is_ok() { println!("{:?}", kinds); }
    std::process::exit((fails != 0 || calls == 0 || events_total == 0) as i32);
}
