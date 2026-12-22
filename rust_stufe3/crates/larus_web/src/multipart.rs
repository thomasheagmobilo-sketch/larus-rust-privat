//! Streaming-Parser fuer `multipart/form-data` (nur die erste Datei-Teilnahme zaehlt, wie beim
//! Upload-Handler des Arduino-WebServers). Ersetzt dessen `_parseForm`/`_uploadWriteByte`.

#[derive(Debug, PartialEq, Eq)]
pub enum Event<'a> {
    /// Beginn eines Dateiteils (Dateiname aus Content-Disposition).
    Start(Vec<u8>),
    Data(&'a [u8]),
    /// Ende des Dateiteils, Gesamtgroesse.
    End(usize),
}

/// groesster Block, den der Aufrufer von `feed` uebergeben sollte
pub const READ_BLOCK: usize = 2048;

#[derive(PartialEq, Eq)]
enum St { Preamble, AfterDelim, Headers, Body, Done }

pub struct Multipart {
    delim: Vec<u8>,
    buf: Vec<u8>,
    st: St,
    is_file: bool,
    total: usize,
    pub bad: bool,
}

/// Aus dem Content-Type-Kopf die Grenze ziehen.
pub fn boundary_of(content_type: &str) -> Option<String> {
    let lower = content_type.to_ascii_lowercase();
    if !lower.trim_start().starts_with("multipart/form-data") { return None; }
    let i = lower.find("boundary=")?;
    let rest = &content_type[i + 9..];
    let b = if let Some(r) = rest.strip_prefix('"') { r.split('"').next()? } else { rest.split(';').next()?.trim() };
    if b.is_empty() { None } else { Some(b.to_string()) }
}

fn find(h: &[u8], n: &[u8]) -> Option<usize> {
    if n.is_empty() || h.len() < n.len() { return None; }
    h.windows(n.len()).position(|w| w == n)
}

fn filename_of(headers: &[u8]) -> Option<Vec<u8>> {
    // Content-Disposition: form-data; name="x"; filename="y"
    for line in headers.split(|&c| c == b'\n') {
        let line = if line.last() == Some(&b'\r') { &line[..line.len() - 1] } else { line };
        let lower: Vec<u8> = line.iter().map(|c| c.to_ascii_lowercase()).collect();
        if !lower.starts_with(b"content-disposition") { continue; }
        let key = b"filename=\"";
        let p = find(&lower, key)?;
        let rest = &line[p + key.len()..];
        let end = rest.iter().position(|&c| c == b'"').unwrap_or(rest.len());
        return Some(rest[..end].to_vec());
    }
    None
}

impl Multipart {
    pub fn new(boundary: &str) -> Multipart {
        let mut delim = b"\r\n--".to_vec();
        delim.extend_from_slice(boundary.as_bytes());
        // Platz fuer einen Leseblock (2048) samt zurueckgehaltenem Rest vorab: sonst verdoppelt sich der Puffer mitten im Upload auf
        // 4100 Byte; auf dem ESP32-S3 fehlte dafuer einmal der Speicher, und die Box startete neu.
        let mut buf = Vec::with_capacity(READ_BLOCK + 2 * delim.len() + 2);
        // Der Strom beginnt ohne fuehrendes CRLF; wir setzen eins vor.
        buf.extend_from_slice(b"\r\n");
        Multipart { delim, buf, st: St::Preamble, is_file: false, total: 0, bad: false }
    }

    /// Daten einspeisen; `f` bekommt die Ereignisse in Reihenfolge.
    pub fn feed(&mut self, data: &[u8], f: &mut dyn FnMut(Event)) {
        self.buf.extend_from_slice(data);
        loop {
            match self.st {
                St::Done => { self.buf.clear(); return; }
                St::Preamble => match find(&self.buf, &self.delim) {
                    Some(i) => { self.buf.drain(..i + self.delim.len()); self.st = St::AfterDelim; }
                    None => { let keep = self.delim.len() - 1; if self.buf.len() > keep { let n = self.buf.len() - keep; self.buf.drain(..n); } return; }
                },
                St::AfterDelim => {
                    if self.buf.len() < 2 { return; }
                    if &self.buf[..2] == b"--" { self.st = St::Done; continue; }
                    if &self.buf[..2] == b"\r\n" { self.buf.drain(..2); self.st = St::Headers; continue; }
                    self.bad = true; self.st = St::Done;
                }
                St::Headers => match find(&self.buf, b"\r\n\r\n") {
                    Some(i) => {
                        let name = filename_of(&self.buf[..i]);
                        self.buf.drain(..i + 4);
                        self.total = 0;
                        self.is_file = name.is_some();
                        if let Some(n) = name { f(Event::Start(n)); }
                        self.st = St::Body;
                    }
                    None => { if self.buf.len() > 8192 { self.bad = true; self.st = St::Done; } return; }
                },
                St::Body => match find(&self.buf, &self.delim) {
                    Some(i) => {
                        if self.is_file {
                            if i > 0 { f(Event::Data(&self.buf[..i])); }
                            self.total += i;
                            f(Event::End(self.total));
                        }
                        self.buf.drain(..i + self.delim.len());
                        self.st = St::AfterDelim;
                    }
                    None => {
                        let keep = self.delim.len() - 1;
                        if self.buf.len() > keep {
                            let n = self.buf.len() - keep;
                            if self.is_file { f(Event::Data(&self.buf[..n])); }
                            self.total += n;
                            self.buf.drain(..n);
                        }
                        return;
                    }
                },
            }
        }
    }

    pub fn finished(&self) -> bool { self.st == St::Done }
}

#[cfg(test)]
mod tests {
    use super::*;
    struct Rng(u64);
    impl Rng { fn n(&mut self) -> u32 { self.0 ^= self.0 << 13; self.0 ^= self.0 >> 7; self.0 ^= self.0 << 17; (self.0 >> 16) as u32 } }

    #[test]
    fn zufall_und_grenzfaelle() {
        let mut r = Rng(88172645463325252);
        for round in 0..3000 {
            let b = format!("----WebKitFormBoundary{:08x}", r.n());
            let len = if round % 7 == 0 { 0 } else { (r.n() % 6000) as usize };
            let mut data: Vec<u8> = (0..len).map(|_| r.n() as u8).collect();
            // Fallen: Teile der Trennzeile im Inhalt
            if round % 3 == 0 && len > 40 { let p = (r.n() as usize) % (len - 30); let d = format!("\r\n--{}", &b[..(r.n() as usize) % b.len()]); let d = d.as_bytes(); let n = d.len().min(len - p); data[p..p + n].copy_from_slice(&d[..n]); }
            let name = if round % 5 == 0 { "" } else { "larus_sensor_1.bin" };
            let mut body = Vec::new();
            if round % 4 == 0 { body.extend_from_slice(format!("--{}\r\nContent-Disposition: form-data; name=\"x\"\r\n\r\nfeld\r\n", b).as_bytes()); }
            body.extend_from_slice(format!("--{}\r\nContent-Disposition: form-data; name=\"file\"; filename=\"{}\"\r\nContent-Type: application/octet-stream\r\n\r\n", b, name).as_bytes());
            body.extend_from_slice(&data);
            body.extend_from_slice(format!("\r\n--{}--\r\n", b).as_bytes());
            let mut mp = Multipart::new(&b);
            let (mut got, mut fname, mut total, mut starts) = (Vec::new(), None, None, 0);
            let mut i = 0;
            while i < body.len() {
                let n = 1 + (r.n() as usize) % 700;
                let e = (i + n).min(body.len());
                mp.feed(&body[i..e], &mut |ev| match ev { Event::Start(nm) => { starts += 1; fname = Some(nm); } Event::Data(d) => got.extend_from_slice(d), Event::End(t) => total = Some(t) });
                i = e;
            }
            assert_eq!(starts, 1, "Runde {}", round);
            assert_eq!(fname.unwrap(), name.as_bytes());
            assert_eq!(got, data, "Runde {}", round);
            assert_eq!(total, Some(len));
            assert!(mp.finished() && !mp.bad);
        }
    }
    #[test]
    fn puffer_waechst_beim_upload_nicht() {
        let b = "----WebKitFormBoundary0123456789abcdef";
        let mut body = format!("--{b}\r\nContent-Disposition: form-data; name=\"file\"; filename=\"x.bin\"\r\n\r\n").into_bytes();
        body.extend(vec![0x55u8; 50_000]);
        body.extend(format!("\r\n--{b}--\r\n").into_bytes());
        let mut mp = Multipart::new(b);
        let vorher = mp.buf.capacity();
        let mut n = 0;
        for c in body.chunks(READ_BLOCK) { mp.feed(c, &mut |ev| if let Event::Data(d) = ev { n += d.len() }); }
        assert!(mp.finished());
        assert_eq!((n, mp.buf.capacity()), (50_000, vorher));
    }
    #[test]
    fn grenze() {
        assert_eq!(boundary_of("multipart/form-data; boundary=abc"), Some("abc".into()));
        assert_eq!(boundary_of("multipart/form-data; boundary=\"a b\"; x=1"), Some("a b".into()));
        assert_eq!(boundary_of("text/plain"), None);
    }
}
