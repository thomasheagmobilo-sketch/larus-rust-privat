//! Absturzbericht und Fenster-Watchdog (WWDG) wie `Core/Src/watchdog_handler.cpp` (Prescaler 8, Fenster 0x60, Zaehler 127,
//! Fruehwarnung). Der Bericht liegt in nicht initialisiertem RAM und ueberlebt den Reset. Mit Feature sd schreibt ihn storage.rs beim
//! naechsten Start auf die Karte; er bleibt bis dahin stehen (uSD_helpers.cpp: `secure_crash_report`, `write_pending_crash_report`).
#![allow(static_mut_refs)]
use crate::hw::{modify, put_hex, puts, rd, wr, RCC_APB1ENR};
use core::mem::MaybeUninit;
use cortex_m_rt::{exception, ExceptionFrame};

const WWDG_BASE: u32 = 0x4000_2C00;
const MAGIC: u32 = 0xC4A5_D002;

const FILE_LEN: usize = 48;
/// wie CRASH_REPORT_MAX_WRITE_ATTEMPTS: haengt oder stuerzt das Schreiben selbst ab, ist nach 2 Starts Schluss
#[cfg(feature = "sd")]
const MAX_WRITE_ATTEMPTS: u32 = 2;

#[repr(C)]
#[derive(Clone, Copy)]
pub struct CrashDump {
    pub magic: u32,
    pub kind: u32,       // 1 HardFault, 2 Panic, 3 Watchdog-Fruehwarnung, 4 IWDG-Reset (Haenger), 5 gewollter Neustart (CAN)
    pub regs: [u32; 8],  // r0 r1 r2 r3 r12 lr pc xpsr
    pub sp: u32,
    pub cfsr: u32, pub hfsr: u32, pub mmfar: u32, pub bfar: u32,
    pub ms: u32,
    pub info: u32,       // Panic: Zeilennummer
    pub ipsr: u32,       // Ausnahme, in der der Fehler behandelt wurde (HardFault: 3)
    pub attempts: u32,   // Starts, die den Bericht zu schreiben begannen
    pub date: [u8; 8],   // GNSS: Jahr-2000, Monat, Tag, Stunde, Minute, Sekunde, Satelliten, Fix
    pub file: [u8; FILE_LEN], // Panic: Quelldatei (Ende des Pfads), mit 0 aufgefuellt
    pub check: u32,
}
impl CrashDump {
    pub fn set_file(&mut self, f: &str) {
        let b = f.as_bytes(); let b = &b[b.len().saturating_sub(FILE_LEN - 1)..];
        self.file = [0; FILE_LEN];
        self.file[..b.len()].copy_from_slice(b);
    }
    /// Text der Quellenzeile im Bericht (C++: `crashfile`)
    #[cfg(feature = "sd")]
    pub fn source(&self) -> &str {
        match self.kind {
            1 => "HardFault",
            2 | 5 => { let n = self.file.iter().position(|&c| c == 0).unwrap_or(FILE_LEN); core::str::from_utf8(&self.file[..n]).unwrap_or("?") }
            3 => "WATCHDOG",
            4 => "IWDG",
            _ => "?",
        }
    }
}
#[link_section = ".uninit.CRASH_DUMP"]
#[no_mangle] pub static mut CRASH_DUMP: MaybeUninit<CrashDump> = MaybeUninit::uninit();
/// Kopie des beim Start gefundenen Berichts (fuer Renode-Auswertung); LAST_CRASH_KIND = 0: keiner
#[no_mangle] pub static mut LAST_CRASH: CrashDump = blank();
#[no_mangle] pub static mut LAST_CRASH_KIND: u32 = 0;
/// Simulator-Hilfe (nicht initialisiert, 0 im Renode-RAM): 1 = Zugriff auf ungueltige Adresse, 2 = Refresh einstellen, 3 = panic!
#[link_section = ".uninit.CRASH_TRIGGER"]
#[no_mangle] pub static mut CRASH_TRIGGER: MaybeUninit<u32> = MaybeUninit::uninit();
#[no_mangle] pub static mut WWDG_EWI_COUNT: u32 = 0;

fn checksum(d: &CrashDump) -> u32 {
    let p = d as *const CrashDump as *const u32;
    let mut s = 0x1234_5678u32;
    for i in 0..(core::mem::size_of::<CrashDump>() / 4 - 1) { s = s.rotate_left(5) ^ unsafe { core::ptr::read(p.add(i)) }; }
    s
}
/// noch nicht auf die Karte geschriebener Bericht
fn pending() -> Option<CrashDump> {
    let d = unsafe { core::ptr::read_volatile(CRASH_DUMP.as_ptr()) };
    if d.magic == MAGIC && d.check == checksum(&d) { Some(d) } else { None }
}
fn put(d: &mut CrashDump) { d.magic = MAGIC; d.check = checksum(d); unsafe { core::ptr::write_volatile(CRASH_DUMP.as_mut_ptr(), *d); } }
fn clear() { unsafe { core::ptr::write_volatile(CRASH_DUMP.as_mut_ptr(), blank()); } }
/// Ein noch ausstehender Bericht bleibt: der erste Absturz zaehlt (die folgenden sind oft nur seine Folge)
fn store(mut d: CrashDump) {
    if pending().is_some() { return; }
    d.ms = crate::hw::millis();
    let c = unsafe { &(*(&raw const crate::comm::coordinates)).0 };
    d.date.copy_from_slice(&c[36..44]);
    put(&mut d);
}
/// Bericht zum Schreiben holen. Der Versuch wird vorher gezaehlt.
#[cfg(feature = "sd")]
pub fn pending_for_writing() -> Option<CrashDump> {
    let mut d = pending()?;
    if d.attempts >= MAX_WRITE_ATTEMPTS { puts("ABSTURZBERICHT verworfen\r\n"); clear(); return None; }
    d.attempts += 1;
    put(&mut d);
    Some(d)
}
#[cfg(feature = "sd")]
pub fn written() { clear(); }
/// `crash_report_pending_unplanned`: Absturz, kein gewollter Neustart (kind 5)
#[cfg(feature = "sd")]
pub fn unplanned_pending() -> bool { pending().is_some_and(|d| d.kind != 5) }
pub const fn blank() -> CrashDump { CrashDump { magic: 0, kind: 0, regs: [0; 8], sp: 0, cfsr: 0, hfsr: 0, mmfar: 0, bfar: 0, ms: 0, info: 0, ipsr: 0, attempts: 0, date: [0; 8], file: [0; FILE_LEN], check: 0 } }
fn ipsr() -> u32 { let v: u32; unsafe { core::arch::asm!("mrs {}, IPSR", out(reg) v, options(nomem, nostack)); } v }

/// Beim Start: Bericht des letzten Absturzes sichern und melden
pub fn check_previous() {
    if let Some(d) = pending() {
        unsafe { LAST_CRASH = d; LAST_CRASH_KIND = d.kind; }
        puts("ABSTURZBERICHT kind="); put_hex(d.kind); puts(" pc="); put_hex(d.regs[6]); puts(" lr="); put_hex(d.regs[5]);
        puts(" cfsr="); put_hex(d.cfsr); puts(" hfsr="); put_hex(d.hfsr); puts(" t="); put_hex(d.ms); puts("\r\n");
        #[cfg(not(feature = "sd"))]
        clear();
    } else if rd(RCC_CSR) & (1 << 29) != 0 {
        // Reset durch den IWDG (Haenger, kein Bericht moeglich): fuer den Bericht auf der Karte festhalten
        let mut d = blank(); d.kind = 4;
        unsafe { LAST_CRASH = d; LAST_CRASH_KIND = 4; }
        #[cfg(feature = "sd")]
        put(&mut d);
        puts("ABSTURZBERICHT kind=4 (IWDG)\r\n");
    }
    modify(RCC_CSR, 0, 1 << 24);   // RMVF: Reset-Flags loeschen
}
const RCC_CSR: u32 = 0x4002_3874;

pub fn trigger() -> u32 { unsafe { core::ptr::read_volatile(CRASH_TRIGGER.as_ptr()) } }

/// IWDG starten: Teiler 64, Nachladewert 4095 -> 8,2 s bei LSI 32 kHz (Datenblatt LSI 17..47 kHz: 5,6..15,4 s).
/// Laenger als das langste gewollte Blockieren der Hauptschleife (Flash-Sektor loeschen max. 2 s, SD-Zeitlimits), dafuer ohne
/// Fruehwarnung; der Grund des Resets steht beim naechsten Start in RCC_CSR (IWDGRSTF) und wird als Bericht kind=4 gemeldet.
/// Bewusst nicht der WWDG der C++-Firmware: dessen 50-ms-Fenster passt nicht zu den blockierenden SD-/Flash-Zugriffen dieser Schleife.
pub fn iwdg_start() {
    use crate::hw::IWDG;
    wr(IWDG, 0xCCCC);
    wr(IWDG, 0x5555);
    wr(IWDG + 4, 4);          // PR: /64
    wr(IWDG + 8, 0xFFF);      // RLR
    let mut n = 0u32; while rd(IWDG + 0xC) & 3 != 0 { n += 1; if n > 1_000_000 { break; } }
    crate::hw::wdt_feed();
}

pub fn wwdg_init() {
    modify(RCC_APB1ENR, 0, 1 << 11);
    wr(WWDG_BASE + 4, (1 << 9) | (3 << 7) | 0x60);   // EWI, WDGTB = 3 (Teiler 8), Fenster 0x60
    wr(WWDG_BASE, 0x80 | 127);                       // WDGA, T = 127
    unsafe { cortex_m::peripheral::NVIC::unmask(stm32_metapac::Interrupt::WWDG); }
}
pub fn wwdg_refresh() { wr(WWDG_BASE, 0x80 | 127); }
pub fn wwdg_counter() -> u32 { rd(WWDG_BASE) & 0x7f }

#[no_mangle]
pub extern "C" fn WWDG() {
    // Fruehwarnung: wie HAL_WWDG_EarlyWakeupCallback; Bericht sichern, dann den Reset zulassen
    wr(WWDG_BASE + 8, 0);
    unsafe { WWDG_EWI_COUNT += 1; }
    let mut d = blank(); d.kind = 3; d.ipsr = ipsr();
    store(d);
    unsafe { if WWDG_EWI_COUNT < 2 { /* Zeit zum Sichern, dann Reset durch den Watchdog */ } }
}

#[exception]
unsafe fn HardFault(ef: &ExceptionFrame) -> ! {
    let mut d = blank(); d.kind = 1; d.ipsr = ipsr();
    d.regs = [ef.r0(), ef.r1(), ef.r2(), ef.r3(), ef.r12(), ef.lr(), ef.pc(), ef.xpsr()];
    d.sp = ef as *const _ as u32;
    d.cfsr = rd(0xE000_ED28); d.hfsr = rd(0xE000_ED2C); d.mmfar = rd(0xE000_ED34); d.bfar = rd(0xE000_ED38);
    store(d);
    cortex_m::peripheral::SCB::sys_reset();
}

pub fn store_panic(file: &str, line: u32) {
    let mut d = blank(); d.kind = 2; d.info = line; d.ipsr = ipsr(); d.set_file(file);
    d.regs[5] = cortex_m::register::pc::read();
    store(d);
}

/// Neustart auf Verlangen (C++: `user_initiated_reset` + ASSERT): der Bericht wird ein *.REBOOT
pub fn user_reset(file: &str, line: u32) -> ! {
    let mut d = blank(); d.kind = 5; d.info = line; d.ipsr = ipsr(); d.set_file(file);
    store(d);
    cortex_m::peripheral::SCB::sys_reset();
}

/// Selbsttest (Feature crashtest): Watchdog bedienen, nach 3 s den ueber CRASH_TRIGGER gewaehlten Fehler ausloesen
pub fn demo() -> ! {
    wwdg_init();
    puts("crashtest: Start, Trigger="); put_hex(trigger()); puts("\r\n");
    let mut n = 0u32;
    loop {
        crate::hw::delay_ms(10);
        n += 1;
        unsafe { crate::CYCLES = n; }
        let t = trigger();
        if n % 4 == 0 && !(t == 2 && n > 300) { wwdg_refresh(); }
        if n == 300 {
            match t {
                1 => unsafe { core::arch::asm!("udf #0"); },
                3 => panic!("crashtest"),
                _ => {}
            }
        }
    }
}
