//! Firmware-Update beim Start (uSD_handler.cpp, uSD_helpers.cpp): Ablauf und Pruefungen in `larus_update::install`, hier Flash,
//! Karte, Merker und der Sprung in die Kopierroutine des Images.
#![allow(static_mut_refs)]
use crate::hw::{rd, wr};
use core::mem::MaybeUninit;
use larus_update::{install, STAGING_ADDR, STAGING_SIZE};

/// laufende Version wie `GIT_TAG_DEC`: erste Stelle im hoechsten Byte
/// Feature updatetest: dieselbe Firmware als 200.0.0, damit der Renode-Test "update" ein neueres Image hat
pub const SW_VERSION: u32 = if cfg!(feature = "updatetest") { 200 << 24 } else {
    (number(env!("CARGO_PKG_VERSION_MAJOR")) << 24) | (number(env!("CARGO_PKG_VERSION_MINOR")) << 16) | (number(env!("CARGO_PKG_VERSION_PATCH")) << 8)
        | number(env!("LARUS_BUILD"))   // Bauzaehler (build.rs): sonst gilt ein neuer Bau derselben Version als schon installiert
};
const fn number(s: &str) -> u32 {
    let (b, mut i, mut v) = (s.as_bytes(), 0, 0);
    while i < b.len() { v = v * 10 + (b[i] - b'0') as u32; i += 1; }
    assert!(v < 256);
    v
}

/// `firmware_update_retry_marker`: ueberlebt einen Neustart, nicht das Ausschalten
#[link_section = ".uninit.UPDATE_MARKER"]
#[no_mangle] pub static mut UPDATE_MARKER: MaybeUninit<u32> = MaybeUninit::uninit();
fn marker() -> u32 { unsafe { core::ptr::read_volatile(UPDATE_MARKER.as_ptr()) } }
fn set_marker(v: u32) { unsafe { core::ptr::write_volatile(UPDATE_MARKER.as_mut_ptr(), v); } }

const RCC_CSR: u32 = 0x4002_3874;

fn staged() -> &'static [u8] {
    unsafe { core::slice::from_raw_parts(core::hint::black_box(STAGING_ADDR as *const u8), STAGING_SIZE) }
}

/// `jump_to_pending_flash_update_if_any`: vor allem anderen und vor dem Watchdog (die Kopierroutine bedient ihn nicht).
/// Vor `crash::check_previous`, das die Reset-Flags loescht.
pub fn at_start() {
    // Einschalten (PORRSTF, BORRSTF): ein kurzes Aus kann den Merker im RAM behalten haben
    if rd(RCC_CSR) & ((1 << 27) | (1 << 25)) != 0 { set_marker(0); }
    let mut m = marker();
    let target = install::pending_jump(staged(), &mut m, SW_VERSION);
    if m != marker() { set_marker(m); }
    let Some(address) = target else { return };
    crate::hw::puts("Update: Kopierroutine\r\n");
    crate::hw::delay_ms(5); // Ausgabe zu Ende senden
    // Die Kopierroutine loescht auch die Vektortabelle: ab hier darf kein Interrupt mehr kommen
    cortex_m::interrupt::disable();
    wr(0xE000_E010, 0);                                          // SysTick aus
    for i in 0..3 { wr(0xE000_E180 + 4 * i, !0); wr(0xE000_E280 + 4 * i, !0); }
    wr(0xE000_ED04, 1 << 25);                                    // wartenden SysTick loeschen
    // Reset-Flags jetzt loeschen (uSD_handler.cpp:379 tut es vor dem Sprung): stuende PORRSTF nach einer gescheiterten Kopie noch,
    // gaelte der naechste Start wieder als Einschalten, der Merker finge bei 0 an und die Box startete endlos neu
    wr(RCC_CSR, rd(RCC_CSR) | 1 << 24);
    crate::flash::InternalFlash.clear_errors();                  // alte Fehlerbits brechen die Routine nach dem ersten Sektor ab
    cortex_m::asm::dsb();
    cortex_m::asm::isb();
    // Adresse geprueft: ungerade, in der Zwischenablage, Inhalt durch die CRC gedeckt
    let copy: extern "C" fn() = unsafe { core::mem::transmute(address as usize) };
    copy();
    cortex_m::peripheral::SCB::sys_reset();
}

#[cfg(feature = "sd")]
extern "C" {
    fn larus_update_find(first: i32, name: *mut u8, cap: u32) -> i32;
    fn larus_update_find_end();
    fn larus_update_aside(name: *const u8);
    fn larus_link_open(name: *const u8, create: i32) -> i32;
    fn larus_link_close();
    fn larus_link_size() -> u32;
    fn larus_link_seek(offset: u32) -> i32;
    fn larus_link_read(p: *mut u8, n: u32) -> i32;
    fn larus_link_unlink(name: *const u8) -> i32;
}
#[cfg(feature = "sd")]
struct CardAndFlash;
#[cfg(feature = "sd")]
impl install::Medium for CardAndFlash {
    fn find(&mut self, first: bool, name: &mut install::Name) -> Result<bool, ()> {
        match unsafe { larus_update_find(first as i32, name.as_mut_ptr(), name.len() as u32) } { 0 => Ok(false), 1 => Ok(true), _ => Err(()) }
    }
    fn end_find(&mut self) { unsafe { larus_update_find_end() } }
    fn open(&mut self, name: &install::Name) -> bool { unsafe { larus_link_open(name.as_ptr(), 0) == 0 } }
    fn size(&mut self) -> u32 { unsafe { larus_link_size() } }
    fn read(&mut self, out: &mut [u8]) -> Option<usize> {
        crate::hw::wdt_feed();
        usize::try_from(unsafe { larus_link_read(out.as_mut_ptr(), out.len() as u32) }).ok()
    }
    fn rewind(&mut self) -> bool { unsafe { larus_link_seek(0) == 0 } }
    fn close(&mut self) { unsafe { larus_link_close() } }
    fn unlink(&mut self, name: &install::Name) -> bool { unsafe { larus_link_unlink(name.as_ptr()) == 0 } }
    fn set_aside(&mut self, name: &install::Name) { unsafe { larus_update_aside(name.as_ptr()) } }
    fn program(&mut self, offset: u32, word: u32) -> bool { crate::flash::InternalFlash.program_staging(offset, word).is_ok() }
    fn staged(&mut self) -> &[u8] {
        crate::hw::wdt_feed();
        crate::flash::InternalFlash.flush_caches();
        staged()
    }
}

/// `read_software_update` nach dem Anmelden der Karte; kehrt nicht zurueck, wenn ein neues Image bereitliegt.
/// Nur beim Einschalten bzw. gewollten Neustart: nach einem Absturz (vielleicht im Flug) dauert das Kopieren zu lange.
#[cfg(feature = "sd")]
pub fn from_card(after_crash: bool) {
    if after_crash { return; }
    let mut buf = [0u8; 4096];
    if !install::stage_update(&mut CardAndFlash, &mut buf, marker(), SW_VERSION) { return; }
    set_marker(0x1234_4321); // FIRMWARE_UPDATE_JUST_STAGED
    crate::hw::puts("Update bereit, Neustart\r\n");
    crate::sdlog::write_reboot_report("firmware update from the SD card");
    extern "C" { fn larus_unmount(); }
    unsafe { larus_unmount(); }
    crate::hw::delay_ms(100);
    cortex_m::peripheral::SCB::sys_reset();
}

/// Version zum Auslesen aus der ELF-Datei (host/src/bin/pack_image.rs): Kopf des Images und Firmware stimmen so immer ueberein
#[used]
#[no_mangle]
pub static LARUS_SW_VERSION: u32 = SW_VERSION;

/// ein neuer Upload ist ein neuer Versuch, auch nach einem gescheiterten (wlan_link_handler.cpp:1046)
#[cfg(feature = "sd")]
pub fn allow_retry() { set_marker(0); }

/// `make_firmware_digest`: SHA-256 ueber das Image bis zum Ende der Anfangswerte von .data
#[cfg(feature = "sd")]
pub fn digest() -> [u8; 32] {
    extern "C" { static __sidata: u8; static __sdata: u8; static __edata: u8; }
    static mut DIGEST: Option<[u8; 32]> = None;
    unsafe {
        let end = &raw const __sidata as usize + (&raw const __edata as usize - &raw const __sdata as usize);
        *DIGEST.get_or_insert_with(|| larus_update::sha256::sha256(b"presently a well-known string\0", core::slice::from_raw_parts(core::hint::black_box(0x0800_0000 as *const u8), end - 0x0800_0000)))
    }
}
