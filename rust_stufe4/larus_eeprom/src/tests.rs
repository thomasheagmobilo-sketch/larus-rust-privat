//! Tests ohne C++-Referenz: Verhalten nach Programmierfehlern, Umgang mit dem alten Format, Start aus allen Zustaenden.
use super::*;
use std::vec::Vec;
use std::vec;

const N: usize = LOWEST_UNUSED_EEPROM_ID;

struct Mem { m: Vec<u32>, ops: usize, fail_at: Option<usize>, /** Wert, der beim Fehler trotzdem ankommt (Teilprogrammierung) */ partial: u32, erased: [u32; 2] }
impl Mem { fn new() -> Mem { Mem { m: vec![ERASED_WORD; FLASH_WORDS], ops: 0, fail_at: None, partial: ERASED_WORD, erased: [0; 2] } } }
impl Flash for Mem {
    fn read(&self, w: usize) -> u32 { self.m[w] }
    fn program(&mut self, w: usize, v: u32) -> Result<(), FlashError> {
        let o = self.ops; self.ops += 1;
        if self.fail_at == Some(o) { self.m[w] &= v | self.partial; return Err(FlashError); }
        self.m[w] &= v; Ok(())
    }
    fn erase_page(&mut self, p: usize) -> Result<(), FlashError> {
        self.erased[p] += 1;
        for w in &mut self.m[p * PAGE_WORDS..(p + 1) * PAGE_WORDS] { *w = ERASED_WORD; }
        Ok(())
    }
}
fn start(m: &mut Mem) -> EepromFs<N> { let mut fs = EepromFs::new(0, 0); recover_and_initialize_flash(&mut fs, m, &mut RefuseLegacy).unwrap(); fs }
fn get<const K: usize>(fs: &EepromFs<N>, m: &Mem, id: usize) -> Option<[u32; K]> { let mut t = [0; K]; fs.retrieve_words(m, id, K, &mut t).then_some(t) }

#[test]
fn virgin_store_restart() {
    let mut m = Mem::new();
    let mut fs = start(&mut m);
    assert_eq!(fs.store_slice(&mut m, 7, &[1, 2, 3]), Ok(true));
    assert_eq!(fs.store_u8(&mut m, 9, 0xa5), Ok(true));
    assert_eq!(fs.store_slice(&mut m, 7, &[4, 5, 6]), Ok(true));
    let fs = start(&mut m);
    assert_eq!(get(&fs, &m, 7), Some([4, 5, 6]));
    assert_eq!(fs.retrieve_u8(&m, 9).map(|x| x.1), Some(0xa5));
    assert_eq!(get::<2>(&fs, &m, 7), None, "falsche Laenge");
}

/// Programmierfehler an jeder Stelle eines Satzes, mit und ohne Teilprogrammierung: der alte Wert bleibt, spaeter
/// gespeicherte Werte sind sofort und nach einem Neustart lesbar.
#[test]
fn program_error_keeps_old_value_and_later_records() {
    for partial in [ERASED_WORD, 0, 0xffff_00ff, 0xffff_ff00, 0x0f0f_0f0f] {
        for at in 0..4 {
            let mut m = Mem::new();
            let mut fs = start(&mut m);
            fs.store_slice(&mut m, 7, &[1, 2, 3]).unwrap();
            m.fail_at = Some(m.ops + at); m.partial = partial;
            // hat das fehlerhafte Wort trotzdem seinen Sollwert, ist der Satz nur unvollstaendig
            assert!(fs.store_slice(&mut m, 7, &[0x11, 0x12, 0x13]).is_err());
            m.fail_at = None;
            assert_eq!(get(&fs, &m, 7), Some([1, 2, 3]), "partial {partial:08x} at {at}");
            let before = m.m.clone();
            let stored = fs.store_slice(&mut m, 8, &[0x21, 0x22]).unwrap();
            if stored { assert_eq!(get(&fs, &m, 8), Some([0x21, 0x22]), "partial {partial:08x} at {at}"); }
            else { assert_eq!(before, m.m, "volle Seite darf nicht beschrieben werden"); }
            let mut fs = start(&mut m);
            assert!(fs.is_consistent(&m), "partial {partial:08x} at {at}");
            // Beim Fehler im letzten Wort kann der neue Satz vollstaendig angekommen sein
            let v = get(&fs, &m, 7);
            assert!(v == Some([1, 2, 3]) || (at == 3 && v == Some([0x11, 0x12, 0x13])), "partial {partial:08x} at {at}: {v:?}");
            if stored { assert_eq!(get(&fs, &m, 8), Some([0x21, 0x22]), "partial {partial:08x} at {at}"); }
            assert_eq!(fs.store_slice(&mut m, 8, &[0x31, 0x32]), Ok(true));
            assert_eq!(get(&start(&mut m), &m, 8), Some([0x31, 0x32]));
        }
    }
}
#[test]
fn program_error_short_record() {
    for partial in [ERASED_WORD, 0, 0x00ff_ffff] {
        let mut m = Mem::new();
        let mut fs = start(&mut m);
        fs.store_u8(&mut m, 9, 7).unwrap();
        m.fail_at = Some(m.ops); m.partial = partial;
        assert!(fs.store_u8(&mut m, 9, 8).is_err());
        m.fail_at = None;
        assert_eq!(fs.retrieve_u8(&m, 9).map(|x| x.1), Some(7));
        let stored = fs.store_u8(&mut m, 10, 33).unwrap();
        let fs = start(&mut m);
        if stored { assert_eq!(fs.retrieve_u8(&m, 10).map(|x| x.1), Some(33)); }
    }
}

#[test]
fn full_page_is_reported_not_overwritten() {
    let mut m = Mem::new();
    let mut fs = start(&mut m);
    let mut last = 0;
    for i in 1.. { match fs.store_slice(&mut m, 5, &[i; 100]) { Ok(true) => last = i, Ok(false) => break, Err(_) => panic!() } }
    assert_eq!(get(&fs, &m, 5), Some([last; 100]));
    // der Start verdichtet
    let fs = start(&mut m);
    assert_eq!(get(&fs, &m, 5), Some([last; 100]));
    assert!(fs.get_remaining_space_words() > PAGE_WORDS - 200);
}

/// Daten der allerersten Firmware: ohne Alt-Import wird nichts geloescht oder geschrieben
#[test]
fn legacy_data_is_not_erased() {
    for (from, other) in [(PAGE_0, None), (PAGE_1, None), (0xE000, None), (PAGE_0, Some(PAGE_1)), (PAGE_1, Some(PAGE_0))] {
        let mut m = Mem::new();
        if let Some(o) = other { let mut fs = EepromFs::<N>::new(o, o + PAGE_WORDS); fs.store_slice(&mut m, 7, &[1, 2, 3]).unwrap(); }
        m.m[from] = 0xffff_0000;
        for i in 1..20 { m.m[from + i] = 0x0001_0000 * i as u32 + 0x1234; }
        let before = m.m.clone();
        let mut fs = EepromFs::<N>::new(0, 0);
        assert_eq!(recover_and_initialize_flash(&mut fs, &mut m, &mut RefuseLegacy), Err(RecoverError::LegacyData), "ab {from:x}");
        assert_eq!(m.erased, [0, 0]);
        assert!(m.m == before);
    }
}
/// Statuswort 0 ohne Saetze (leerer Speicher, Simulator): normaler Neustart, die andere Seite bleibt erhalten
#[test]
fn zero_page_without_records_is_usable() {
    let mut m = Mem::new();
    for w in &mut m.m { *w = 0; }
    let mut fs = start(&mut m);
    assert_eq!(fs.store_slice(&mut m, 7, &[1, 2]), Ok(true));
    assert_eq!(get(&start(&mut m), &m, 7), Some([1, 2]));
    for w in &mut m.m[PAGE_1..] { *w = 0; }
    assert_eq!(get(&start(&mut m), &m, 7), Some([1, 2]));
    assert_eq!(m.erased[0], 1);
}
/// Der Vergleichs-Importer verhaelt sich wie der C++-Pruefstand: Aufruf gezaehlt, alte Seite geloescht
#[test]
fn counting_importer_still_erases() {
    let mut m = Mem::new();
    m.m[0] = 0xffff_0000; m.m[1] = 0x1234_5678;
    let (mut fs, mut leg) = (EepromFs::<N>::new(0, 0), NoLegacy(0));
    recover_and_initialize_flash(&mut fs, &mut m, &mut leg).unwrap();
    assert_eq!(leg.0, 1);
    assert_eq!(m.m[1], ERASED_WORD);
}
#[test]
fn flash_error_at_start_is_reported() {
    struct Bad(Mem);
    impl Flash for Bad {
        fn read(&self, w: usize) -> u32 { self.0.read(w) }
        fn program(&mut self, w: usize, v: u32) -> Result<(), FlashError> { self.0.program(w, v) }
        fn erase_page(&mut self, _: usize) -> Result<(), FlashError> { Err(FlashError) }
    }
    let mut b = Bad(Mem::new());
    for w in &mut b.0.m { *w = 0; }
    let mut fs = EepromFs::<N>::new(0, 0);
    assert_eq!(recover_and_initialize_flash(&mut fs, &mut b, &mut RefuseLegacy), Err(RecoverError::Flash));
}
