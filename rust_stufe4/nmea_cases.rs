// Gemeinsame Testfaelle fuer die NMEA-Ausgabe (host/nmea_cmp.rs und fw4/nmea_out.rs per include!).
// Gleiche Eingaben -> gleiche Zeilen, Vergleich Host gegen Firmware im Renode.
use larus_algo::nmea::*;
use alloc::vec::Vec;

struct R(u32);
impl R {
    fn next(&mut self) -> u32 { let mut x = self.0; x ^= x << 13; x ^= x >> 17; x ^= x << 5; self.0 = x; x }
    fn f(&mut self, lo: f32, hi: f32) -> f32 { lo + (hi - lo) * ((self.next() >> 8) as f32 / 16777216.0) }
}

pub fn run_cases(n: u32, emit: &mut dyn FnMut(&[u8])) {
    let mut r = R(0x1234_5678);
    for i in 0..n {
        let c = GnssCoordinates {
            latitude: (r.f(-90.0, 90.0)) as f64 + (r.next() as f64) * 1e-12,
            longitude: (r.f(-180.0, 180.0)) as f64 + (r.next() as f64) * 1e-12,
            gnss_msl_altitude: r.f(-100.0, 5000.0),
            year: (20 + (r.next() % 20)) as u8, month: (1 + r.next() % 12) as u8, day: (1 + r.next() % 28) as u8,
            hour: (r.next() % 24) as u8, minute: (r.next() % 60) as u8, second: (r.next() % 60) as u8,
            sats_number: (r.next() % 30) as u8, sat_fix_type: if i % 5 == 0 { 0 } else { (1 + (r.next() % 4) * 2) as u8 },
            nano: (r.next() % 1_000_000_000) as i32 - if i % 7 == 0 { 100_000_000 } else { 0 },
            geo_sep_dm: (r.next() % 800) as i16 - 400,
        };
        let mut p: Vec<u8> = Vec::new();
        format_rmc(&c, r.f(0.0, 80.0), r.f(-3.2, 6.4), &mut p); emit(&p); p.clear();
        format_gga(&c, &mut p); emit(&p); p.clear();
        format_plard(r.f(0.5, 1.3), (r.next() % 3) as u8, &mut p); emit(&p); p.clear();
        format_plarb(r.f(0.0, 14.0), &mut p); emit(&p); p.clear();
        format_plarf(b"0.8.2.155", &mut p); emit(&p); p.clear();
        format_plara(r.f(-3.2, 3.2), r.f(-1.6, 1.6), r.f(-3.2, 6.4), &mut p, i % 4 != 0); emit(&p); p.clear();
        format_plarw(r.f(-30.0, 30.0), r.f(-30.0, 30.0), (r.next() % 2) as u8, &mut p); emit(&p); p.clear();
        format_plarv(r.f(-8.0, 8.0), r.f(-5.0, 5.0), r.f(-100.0, 6000.0), r.f(0.0, 80.0), r.f(-2.0, 6.0), &mut p); emit(&p); p.clear();
        format_plars(r.f(-8.0, 8.0), r.next() % 6, &mut p); emit(&p); p.clear();
        emit(&[]); // Ende des Falls (Firmware setzt hier ihren Arena-Speicher zurueck)
    }
}
