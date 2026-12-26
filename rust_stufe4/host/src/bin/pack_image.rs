//! Update-Datei bauen wie scripts/pack.py. Aufruf: pack_image KOPIERROUTINE.elf ANWENDUNG.elf VERSION|- ZIEL.bin ("-": Version aus der Anwendung, a.b.c.d nur fuer Tests)
use larus_update::*;
use std::fs;

fn u16_(b: &[u8], i: usize) -> usize { u16::from_le_bytes([b[i], b[i + 1]]) as usize }
fn u32_(b: &[u8], i: usize) -> usize { u32::from_le_bytes([b[i], b[i + 1], b[i + 2], b[i + 3]]) as usize }
/// `ReadApp.get_binary`: Segmente, deren Ladeadresse im Bereich liegt
fn binary(elf: &[u8], start: usize, end: usize) -> Vec<u8> {
    let mut out = Vec::new();
    for i in 0..u16_(elf, 44) {
        let h = u32_(elf, 28) + i * u16_(elf, 42);
        let (offset, addr, len) = (u32_(elf, h + 4), u32_(elf, h + 12), u32_(elf, h + 16));
        if u32_(elf, h) != 1 || addr < start || addr >= end || len == 0 { continue; }
        out.resize(out.len().max(addr - start + len), 0);
        out[addr - start..][..len].copy_from_slice(&elf[offset..offset + len]);
    }
    while out.len() % 4 != 0 { out.push(0); }
    out
}
fn symbol(elf: &[u8], name: &str) -> Option<u32> {
    let sections = u32_(elf, 32);
    let head = |i: usize| sections + i * u16_(elf, 46);
    let table = (0..u16_(elf, 48)).map(head).find(|&h| u32_(elf, h + 4) == 2)?;
    let names = u32_(elf, head(u32_(elf, table + 24)) + 16);
    (0..u32_(elf, table + 20) / 16).map(|i| u32_(elf, table + 16) + 16 * i).find(|&s| {
        elf[names + u32_(elf, s)..].split(|&b| b == 0).next() == Some(name.as_bytes())
    }).map(|s| u32_(elf, s + 4) as u32)
}

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let (copy, app) = (fs::read(&a[0]).unwrap(), fs::read(&a[1]).unwrap());
    let version = if a[2] != "-" { parse_version(&a[2]).unwrap() } else {
        let at = symbol(&app, "LARUS_SW_VERSION").expect("keine fw4-Anwendung") as usize - 0x0800_0000;
        (u32_(&binary(&app, 0x0800_0000, 0x0805_ffff), at) as u32).swap_bytes()
    };
    let p = PackParams { addr_storage: STAGING_ADDR, app_addr_start: 0x0800_0000, copy_addr_start: STAGING_ADDR + 0x1000,
        hw_version: parse_version("1.1.1.0").unwrap(), sw_version: version, copy_func: symbol(&copy, "main").unwrap() };
    let mut out = vec![0u8; STAGING_SIZE];
    let n = build_image(&p, &binary(&copy, 0x0806_1000, 0x0806_1fff), &binary(&app, 0x0800_0000, 0x0805_ffff), &mut out).unwrap();
    fs::write(&a[3], &out[..n]).unwrap();
    println!("{n} Byte, Einsprung {:08x}", p.copy_func);
}
