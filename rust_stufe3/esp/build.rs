fn git(args: &[&str]) -> Option<String> {
    let o = std::process::Command::new("git").args(args).output().ok()?;
    let s = String::from_utf8(o.stdout).ok()?.trim().to_string();
    (o.status.success() && !s.is_empty()).then_some(s)
}
fn main() {
    embuild::espidf::sysenv::output();
    // Versionskennung fuer Web-Oberflaeche und /status: "rs-0.1.0-g1a2b3c4[-dirty]"
    println!("cargo:rerun-if-env-changed=GITHUB_SHA");
    for p in ["src", "Cargo.toml", "../crates"] { println!("cargo:rerun-if-changed={p}"); }
    if let Some(p) = git(&["rev-parse", "--git-path", "logs/HEAD"]) { println!("cargo:rerun-if-changed={p}"); }
    let stand = git(&["rev-parse", "--short=7", "HEAD"])
        .map(|h| if git(&["status", "--porcelain", "--untracked-files=no", "src", "Cargo.toml", "../crates"]).is_some() { format!("{h}-dirty") } else { h })
        .or_else(|| std::env::var("GITHUB_SHA").ok().map(|s| s.chars().take(7).collect()))
        .unwrap_or_else(|| "unbekannt".into());
    println!("cargo:rustc-env=LARUS_ESP_VERSION=rs-{}-g{}", std::env::var("CARGO_PKG_VERSION").unwrap(), stand);
}
