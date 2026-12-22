//! Interner Flash des STM32F407 als `larus_eeprom::Flash` (Abfragebetrieb, ohne FLASH-Interrupt):
//! Seite 0 = Sektor 10 (0x080C0000), Seite 1 = Sektor 11 (0x080E0000), Wortprogrammierung (PSIZE x32).
use crate::hw::{rd, wr};
use larus_eeprom::{Flash, FlashError};

const FLASH_R: u32 = 0x4002_3C00;
const KEYR: u32 = FLASH_R + 4;
const SR: u32 = FLASH_R + 0xC;
const CR: u32 = FLASH_R + 0x10;
const BASE: u32 = 0x080C_0000;
const BSY: u32 = 1 << 16;
const ERR_MASK: u32 = (1 << 1) | (1 << 4) | (1 << 5) | (1 << 6) | (1 << 7); // OPERR WRPERR PGAERR PGPERR PGSERR

pub struct InternalFlash;

impl InternalFlash {
    fn unlock(&self) { if rd(CR) & (1 << 31) != 0 { wr(KEYR, 0x4567_0123); wr(KEYR, 0xCDEF_89AB); } }
    /// alte Fehlerbits loeschen: sonst meldet der naechste Zugriff einen Fehler von vorher (und PG startet nicht)
    fn clear_errors(&self) { wr(SR, ERR_MASK | 1); }
    /// wie FLASH_FlushCaches der HAL nach dem Loeschen: sonst liefert der Datencache noch den alten Sektorinhalt
    fn flush_caches(&self) {
        let acr = rd(FLASH_R);
        wr(FLASH_R, acr & !(3 << 9));
        wr(FLASH_R, (acr & !(3 << 9)) | (3 << 11));
        wr(FLASH_R, acr & !(3 << 9) & !(3 << 11));
        wr(FLASH_R, acr & !(3 << 11));
    }
    fn lock(&self) { wr(CR, rd(CR) | (1 << 31)); }
    fn wait(&self) -> Result<(), FlashError> {
        let mut n = 0u32;
        while rd(SR) & BSY != 0 { n += 1; if n & 0xFFFF == 0 { crate::hw::wdt_feed(); } if n > 50_000_000 { return Err(FlashError); } }
        let s = rd(SR);
        wr(SR, s & (ERR_MASK | 1));
        if s & ERR_MASK != 0 { Err(FlashError) } else { Ok(()) }
    }
}

impl Flash for InternalFlash {
    fn read(&self, word: usize) -> u32 { rd(BASE + 4 * word as u32) }
    fn program(&mut self, word: usize, value: u32) -> Result<(), FlashError> {
        self.unlock();
        self.clear_errors();
        wr(CR, (2 << 8) | 1);               // PSIZE = 32 Bit, PG
        wr(BASE + 4 * word as u32, value);
        let r = self.wait();
        wr(CR, rd(CR) & !1);
        self.lock();
        r
    }
    fn erase_page(&mut self, page: usize) -> Result<(), FlashError> {
        self.unlock();
        self.clear_errors();
        let sector = if page == 0 { 10 } else { 11 };
        wr(CR, (2 << 8) | (1 << 1) | (sector << 3));    // SER, SNB
        wr(CR, rd(CR) | (1 << 16));                      // STRT
        let r = self.wait();
        wr(CR, rd(CR) & !((1 << 1) | (0xF << 3)));
        self.flush_caches();
        self.lock();
        r
    }
}

/// Selbsttest (Feature flashtest): Wiederanlauf, Schreiben, Lesen, Seitenwechsel, erneuter Wiederanlauf
pub fn selftest() {
    use larus_eeprom::{recover_and_initialize_flash, EepromFs, NoLegacy, LOWEST_UNUSED_EEPROM_ID as N};
    use crate::hw::{puts, put_u32};
    let mut f = InternalFlash;
    let mut fs = EepromFs::<N>::new(0, 0);
    let mut leg = NoLegacy(0);
    let mut fail = 0u32;
    let mut chk = |ok: bool, name: &str| { if !ok { fail += 1; puts("FEHLER: "); puts(name); puts("\r\n"); } };
    chk(recover_and_initialize_flash(&mut fs, &mut f, &mut leg).is_ok(), "start");
    chk(fs.store_u8(&mut f, 3, 7).is_ok(), "store_u8");
    chk(fs.store_slice(&mut f, 10, &[0x11111111, 0x22222222, 0x33333333]).is_ok(), "store_slice");
    chk(fs.retrieve_u8(&f, 3) == Some((1, 7)) || fs.retrieve_u8(&f, 3).map(|x| x.1) == Some(7), "retrieve_u8");
    let mut t = [0u32; 3];
    chk(fs.retrieve_words(&f, 10, 3, &mut t) && t == [0x11111111, 0x22222222, 0x33333333], "retrieve_words");
    // viele Schreibvorgaenge: erzwingt Seitenwechsel (Seite 128 KB = 32768 Woerter)
    let mut i = 0u32; let mut nostore = 0u32; let mut swaps = 0u32;
    while i < 12000 {
        // wie EEPROM_data_file_implementation.cpp: bei weniger als 3/4 Seite Restplatz Seitenwechsel
        if fs.get_remaining_space_words() < (larus_eeprom::PAGE_WORDS - (larus_eeprom::PAGE_WORDS >> 2)) {
            if larus_eeprom::file_system_page_swap(&mut fs, &mut f).is_err() { chk(false, "page_swap"); break; }
            swaps += 1;
        }
        let d = [i, !i, i ^ 0x5a5a5a5a, i.wrapping_mul(3)];
        match fs.store_slice(&mut f, 12, &d) {
            Err(_) => { chk(false, "store_loop"); break; }
            Ok(false) => { nostore += 1; if nostore == 1 {
                puts("erster Ok(false) bei i="); put_u32(i); puts(" frei="); put_u32(fs.get_remaining_space_words() as u32); puts("\r\n");
                let e = f.erase_page(1); puts("erase_page(1): "); puts(if e.is_ok() { "ok" } else { "Fehler" }); puts(" erstes Wort="); crate::hw::put_hex(f.read(larus_eeprom::PAGE_1)); puts("\r\n");
                let pr = f.program(larus_eeprom::PAGE_1, 0x1234_5678); puts("program: "); puts(if pr.is_ok() { "ok" } else { "Fehler" }); puts(" gelesen="); crate::hw::put_hex(f.read(larus_eeprom::PAGE_1)); puts("\r\n");
                let e = f.erase_page(1); puts("erase_page(1) nochmal: "); puts(if e.is_ok() { "ok" } else { "Fehler" }); puts(" erstes Wort="); crate::hw::put_hex(f.read(larus_eeprom::PAGE_1)); puts("\r\n");
            } }
            Ok(true) => {}
        }
        i += 1;
    }
    puts("Schreibvorgaenge: "); put_u32(i); puts(" nicht gespeichert: "); put_u32(nostore); puts(" Seitenwechsel: "); put_u32(swaps); puts("\r\n");
    { let mut w = [0u32; 4]; let ok = fs.retrieve_words(&f, 12, 4, &mut w); puts("gleiche Instanz: "); puts(if ok { "gefunden " } else { "fehlt " }); put_u32(w[0]); puts("\r\n"); }
    // neu starten: alles aus dem Flash wiederfinden
    let mut fs2 = EepromFs::<N>::new(0, 0);
    chk(recover_and_initialize_flash(&mut fs2, &mut f, &mut leg).is_ok(), "restart");
    let mut u = [0u32; 3];
    chk(fs2.retrieve_words(&f, 10, 3, &mut u) && u == [0x11111111, 0x22222222, 0x33333333], "restart_words");
    chk(fs2.retrieve_u8(&f, 3).map(|x| x.1) == Some(7), "restart_u8");
    let mut v = [0u32; 4];
    let last = 11999u32;
    let okv = fs2.retrieve_words(&f, 12, 4, &mut v);
    puts("nach Neustart: "); puts(if okv { "gefunden " } else { "fehlt " }); put_u32(v[0]); puts("\r\n");
    chk(okv && v == [last, !last, last ^ 0x5a5a5a5a, last.wrapping_mul(3)], "restart_last");
    chk(fs2.is_consistent(&f), "konsistent");
    puts(if fail == 0 { "FLASHTEST OK\r\n" } else { "FLASHTEST FEHLER\r\n" });
    unsafe { FLASHTEST_RESULT = if fail == 0 { 1 } else { 2 }; }
}
#[no_mangle] pub static mut FLASHTEST_RESULT: u32 = 0;
