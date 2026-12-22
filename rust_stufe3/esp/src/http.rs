//! HTTP-Kleber: 15 Routen -> `larus_web::Web`. Mehrteilige Uploads werden gestreamt.
use std::sync::{Arc, Mutex};
use esp_idf_svc::http::server::{Configuration, EspHttpConnection, EspHttpServer, Request};
use esp_idf_svc::http::Method as HM;
use esp_idf_svc::io::{Read, Write};
use larus_web::multipart::{boundary_of, Event, Multipart};
use larus_web::{Method, Out, Request as Req, Route};
use crate::App;

fn hexv(c: u8) -> Option<u8> { match c { b'0'..=b'9' => Some(c - b'0'), b'a'..=b'f' => Some(c - b'a' + 10), b'A'..=b'F' => Some(c - b'A' + 10), _ => None } }
fn urldecode(s: &[u8]) -> Vec<u8> {
    let mut o = Vec::new(); let mut i = 0;
    while i < s.len() {
        match s[i] {
            b'+' => o.push(b' '),
            b'%' if i + 2 < s.len() + 0 && hexv(s[i + 1]).is_some() && hexv(s[i + 2]).is_some() => { o.push(hexv(s[i + 1]).unwrap() * 16 + hexv(s[i + 2]).unwrap()); i += 2; }
            c => o.push(c),
        }
        i += 1;
    }
    o
}
fn parse_args(q: &[u8], args: &mut Vec<(Vec<u8>, Vec<u8>)>) {
    for pair in q.split(|&c| c == b'&') {
        if pair.is_empty() { continue; }
        let (k, v) = match pair.iter().position(|&c| c == b'=') { Some(p) => (&pair[..p], &pair[p + 1..]), None => (pair, &pair[0..0]) };
        args.push((urldecode(k), urldecode(v)));
    }
}

pub struct HttpOut<'r, 'a> {
    req: Option<Request<&'r mut EspHttpConnection<'a>>>,
    resp: Option<esp_idf_svc::http::server::Response<&'r mut EspHttpConnection<'a>>>,
    hdrs: Vec<(String, String)>,
    clen: Option<u64>,
    chunk: bool,
    pub failed: bool,
}
impl<'r, 'a> HttpOut<'r, 'a> {
    fn begin(&mut self, code: u16, ctype: &str) {
        let req = match self.req.take() { Some(r) => r, None => return };
        let mut h: Vec<(String, String)> = vec![("Content-Type".into(), ctype.into())];
        if let (false, Some(n)) = (self.chunk, self.clen) { h.push(("Content-Length".into(), n.to_string())); }
        h.extend(self.hdrs.drain(..));
        let refs: Vec<(&str, &str)> = h.iter().map(|(k, v)| (k.as_str(), v.as_str())).collect();
        match req.into_response(code, None, &refs) { Ok(r) => self.resp = Some(r), Err(_) => self.failed = true }
    }
}
impl<'r, 'a> Out for HttpOut<'r, 'a> {
    fn send(&mut self, code: u16, ctype: &str, body: &[u8]) {
        if !self.chunk && self.clen.is_none() { self.clen = Some(body.len() as u64); }
        self.begin(code, ctype);
        if !body.is_empty() { self.send_content(body); }
    }
    fn send_header(&mut self, k: &str, v: &[u8]) { self.hdrs.push((k.into(), String::from_utf8_lossy(v).into_owned())); }
    fn set_content_length(&mut self, n: Option<u64>) { self.clen = n; self.chunk = n.is_none(); }
    fn send_content(&mut self, body: &[u8]) {
        if let Some(r) = self.resp.as_mut() { if !body.is_empty() && r.write_all(body).is_err() { self.failed = true; } }
    }
    fn client_write(&mut self, d: &[u8]) -> usize {
        match self.resp.as_mut() { Some(r) => match r.write_all(d) { Ok(_) => d.len(), Err(_) => { self.failed = true; 0 } }, None => 0 }
    }
    fn client_connected(&mut self) -> bool { !self.failed }
    fn client_stop(&mut self) { self.failed = true; }
}

fn method_of(m: HM) -> Option<Method> { match m { HM::Get => Some(Method::Get), HM::Post => Some(Method::Post), _ => None } }

fn handle_one(app: &Arc<Mutex<App>>, mut req: Request<&mut EspHttpConnection>, hm: HM) -> anyhow::Result<()> {
    let uri = req.uri().to_string();
    #[cfg(feature = "selftest")]
    if uri.starts_with("/st_trunc") {
        // wie ein Download, dem nach 100 von 1000 Byte die Quelle wegbricht
        use esp_idf_svc::handle::RawHandle as _;
        let fd = unsafe { esp_idf_svc::sys::httpd_req_to_sockfd(req.connection().raw_connection()?.handle()) };
        let mut out = HttpOut { req: Some(req), resp: None, hdrs: Vec::new(), clen: None, chunk: false, failed: false };
        out.set_content_length(Some(1000));
        out.send(200, "application/octet-stream", b"");
        out.client_write(&[b'x'; 100]);
        if uri == "/st_trunc_fix" { unsafe { esp_idf_svc::sys::lwip_shutdown(fd, 2); } }
        anyhow::bail!("Quelle weg");
    }
    let (path, query) = match uri.find('?') { Some(i) => (&uri[..i], &uri[i + 1..]), None => (&uri[..], "") };
    let route = method_of(hm).and_then(|m| Route::lookup(m, path));
    let route = match route {
        Some(r) => r,
        None => { req.into_response(404, None, &[("Content-Type", "text/plain")])?.write_all(b"Not found")?; return Ok(()); }
    };
    let mut r = Req::default();
    parse_args(query.as_bytes(), &mut r.args);
    r.host = req.header("Host").unwrap_or("").as_bytes().to_vec();
    r.origin = match req.header("Origin") { Some(o) if !o.is_empty() => Some(o.as_bytes().to_vec()), _ => None };
    let ctype = req.header("Content-Type").unwrap_or("").to_string();
    let len: usize = req.header("Content-Length").and_then(|v| v.parse().ok()).unwrap_or(0);

    if route.has_upload() && boundary_of(&ctype).is_some() {
        let mut mp = Multipart::new(&boundary_of(&ctype).unwrap());
        let mut buf = vec![0u8; 2048];
        let mut got = 0usize;
        let mut started = false;
        loop {
            let n = match req.read(&mut buf) { Ok(n) => n, Err(_) => { app.lock().unwrap().web.upload_abort(route); return Ok(()); } };
            if n == 0 { break; }
            got += n;
            {
                let mut g = app.lock().unwrap();
                let web = &mut g.web;
                mp.feed(&buf[..n], &mut |ev| match ev {
                    Event::Start(name) => { started = true; web.upload_start(route, &name, &r) }
                    Event::Data(d) => web.upload_write(route, d),
                    Event::End(total) => web.upload_end(route, total),
                });
            }
            if mp.finished() || (len > 0 && got >= len) { break; }
        }
        let _ = started;
        // Verbindung vor dem letzten Trennstring beendet: nie als fertig behandeln (sonst "ok" fuer eine halbe Firmware
        // und beim ESP32-Update ein Neustart). Der Arduino-WebServer ruft hier UPLOAD_FILE_ABORTED auf.
        if !mp.finished() {
            app.lock().unwrap().web.upload_abort(route);
            req.into_response(400, None, &[("Content-Type", "text/plain")])?.write_all(b"upload aborted")?;
            return Ok(());
        }
    } else if !route.has_upload() && len > 0 && len <= 4096 && ctype.starts_with("application/x-www-form-urlencoded") {
        let mut body = vec![0u8; len]; let mut off = 0;
        while off < len { let n = req.read(&mut body[off..])?; if n == 0 { break; } off += n; }
        parse_args(&body[..off], &mut r.args);
    }
    let mut out = HttpOut { req: Some(req), resp: None, hdrs: Vec::new(), clen: None, chunk: false, failed: false };
    app.lock().unwrap().web.handle(route, &r, &mut out);
    log::info!("HTTP-Stack-Reserve (Bytes): {}", unsafe { esp_idf_svc::sys::uxTaskGetStackHighWaterMark(core::ptr::null_mut()) });
    if out.failed { anyhow::bail!("Verbindung abgebrochen"); }
    Ok(())
}

pub fn start(app: Arc<Mutex<App>>) -> anyhow::Result<EspHttpServer<'static>> {
    let cfg = Configuration { stack_size: 16384, max_uri_handlers: 4, uri_match_wildcard: true, max_open_sockets: 6, ..Default::default() };
    let mut server = EspHttpServer::new(&cfg)?;
    let a = app.clone();
    server.fn_handler::<anyhow::Error, _>("/*", HM::Get, move |req| handle_one(&a, req, HM::Get))?;
    let a = app.clone();
    server.fn_handler::<anyhow::Error, _>("/*", HM::Post, move |req| handle_one(&a, req, HM::Post))?;
    Ok(server)
}
