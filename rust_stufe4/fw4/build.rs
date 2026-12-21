use std::{env, fs, path::PathBuf};
fn main() {
    let out = PathBuf::from(env::var("OUT_DIR").unwrap());
    fs::copy("memory.x", out.join("memory.x")).unwrap();
    println!("cargo:rustc-link-search={}", out.display());
    println!("cargo:rerun-if-changed=memory.x");
    println!("cargo:rerun-if-changed=fatfs/glue.c");
    if env::var("CARGO_FEATURE_SD").is_ok() {
        // FatFs (ChaN, aus der C++-Firmware) per FFI; Treiber (SDIO, diskio) sind Rust
        // Quellen der C++-Firmware (FatFs, ffconf): LARUS_SW, sonst die mitgelieferte Kopie
        let sw = env::var("LARUS_SW").unwrap_or_else(|_| format!("{}/../../ref/sw_stm32", env!("CARGO_MANIFEST_DIR")));
        let tc = env::var("LARUS_ARM_GCC").unwrap_or_else(|_| "arm-none-eabi-gcc".into());
        cc::Build::new()
            .compiler(&tc)
            .target("thumbv7em-none-eabihf")
            .flag("-mcpu=cortex-m4").flag("-mthumb").flag("-mfpu=fpv4-sp-d16").flag("-mfloat-abi=hard")
            .opt_level_str("s")
            .flag("-ffunction-sections").flag("-fdata-sections")
            .include("fatfs/cinc")
            .include(format!("{sw}/Middlewares/Third_Party/FatFs/src"))
            .include(format!("{sw}/FATFS/Target"))
            .file(format!("{sw}/Middlewares/Third_Party/FatFs/src/ff.c"))
            .file(format!("{sw}/Middlewares/Third_Party/FatFs/src/option/ccsbcs.c"))
            .file("fatfs/glue.c")
            .warnings(false)
            .compile("fatfs");
    }
}
