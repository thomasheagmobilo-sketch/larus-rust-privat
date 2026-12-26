//! Vergleich mit dem Original-C++: liest die Datei aus `ref/diff_driver.cpp` (Start ueber `ref/run_diff.sh`).
use larus_gnss::{parse, Receiver};

const RECORD: usize = 1 + 72 + 172 + 72 + 1 + 1 + 8 + 4;

#[test]
#[ignore = "braucht die C++-Ergebnisse: ref/run_diff.sh"]
fn cpp_reference() {
    let path = std::env::var("LARUS_GNSS_DIFF").expect("LARUS_GNSS_DIFF");
    let all = std::fs::read(path).unwrap();
    assert!(!all.is_empty() && all.len() % RECORD == 0);
    let mut results = [[0u32; 8]; 5];
    for (n, r) in all.chunks_exact(RECORD).enumerate() {
        let (kind, data) = (r[0], &r[73..245]);
        let mut c: parse::Coordinates = r[1..73].try_into().unwrap();
        let receiver = match kind { 1 => Receiver::M9n, 2 => Receiver::F9pF9p, 3 | 16 => Receiver::F9pF9h, 4 => Receiver::X20d, k => panic!("{k}") };
        let d = match kind {
            16 => parse::update_delta_f9x(&mut c, data),
            1 | 3 => parse::update(&mut c, data),
            _ => parse::update_combined(&mut c, data, receiver),
        };
        let ready = kind != 16 && parse::pvt_data_updated(d.result, receiver, data);
        assert_eq!(c[..], r[245..317], "Fall {n} Art {kind}: Koordinaten");
        assert_eq!(d.result as u8, r[317], "Fall {n} Art {kind}: Ergebnis");
        assert_eq!(ready as u8, r[318], "Fall {n} Art {kind}: neue Daten");
        assert_eq!(d.fat_time.unwrap_or(0x5555_5555_5555_5555), u64::from_le_bytes(r[319..327].try_into().unwrap()), "Fall {n}: FAT");
        assert_eq!(d.log_event.unwrap_or(0), u32::from_le_bytes(r[327..331].try_into().unwrap()), "Fall {n}: Ereignis");
        results[if kind == 16 { 0 } else { kind as usize }][d.result as usize] += 1;
    }
    println!("{} Faelle gleich. Je Art (16, M9N, F9P+F9P, F9P+F9H, X20D) Anzahl je Ergebnis 0..7: {results:?}", all.len() / RECORD);
}
