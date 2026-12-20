use std::{env, path::PathBuf, fs};
fn main() {
    let out = PathBuf::from(env::var("OUT_DIR").unwrap());
    fs::copy("memory.x", out.join("memory.x")).unwrap();
    println!("cargo:rustc-link-search={}", out.display());
    println!("cargo:rerun-if-changed=memory.x");
    println!("cargo:rerun-if-changed=glue.c");
    let sw = "/Volumes/Arbeit/bau/larus/larus-fixes/sw_sensor/sw_stm32";
    let tc = "/Volumes/Arbeit/bau/larus/tc/arm-gnu-toolchain-14.3.rel1-darwin-arm64-arm-none-eabi/bin/arm-none-eabi-gcc";
    cc::Build::new()
        .compiler(tc)
        .target("thumbv7em-none-eabihf")
        .flag("-mcpu=cortex-m4").flag("-mthumb").flag("-mfpu=fpv4-sp-d16").flag("-mfloat-abi=hard")
        .opt_level_str("s")
        .flag("-ffunction-sections").flag("-fdata-sections")
        .include("cinc")
        .include(format!("{sw}/Middlewares/Third_Party/FatFs/src"))
        .include(format!("{sw}/FATFS/Target"))
        .file(format!("{sw}/Middlewares/Third_Party/FatFs/src/ff.c"))
        .file(format!("{sw}/Middlewares/Third_Party/FatFs/src/option/ccsbcs.c"))
        .file("glue.c")
        .warnings(false)
        .compile("fatfs");
}
