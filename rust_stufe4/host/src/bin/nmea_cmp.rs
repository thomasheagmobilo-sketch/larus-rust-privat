//! Host: gibt die NMEA-Testfaelle aus (Referenz fuer fw4 im Renode; die Formatierfunktionen sind in Stufe 0 gegen NMEA_format.cpp geprueft)
extern crate alloc;
include!("../../../nmea_cases.rs");
fn main() {
    let n: u32 = std::env::args().nth(1).and_then(|s| s.parse().ok()).unwrap_or(60);
    let mut out = std::io::stdout();
    use std::io::Write;
    run_cases(n, &mut |l: &[u8]| { out.write_all(l).unwrap(); });
}
