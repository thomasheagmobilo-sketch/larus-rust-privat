#!/bin/zsh
# Rust-ESP-Umgebung komplett unter /Volumes/Arbeit/bau/larus/rust_esp (HOME umgebogen, nichts im echten Home)
R=/Volumes/Arbeit/bau/larus/rust_esp
export HOME=$R/home RUSTUP_HOME=$R/home/.rustup CARGO_HOME=$R/home/.cargo
export PATH=$CARGO_HOME/bin:/opt/homebrew/bin:/usr/bin:/bin
if [[ ! -x $CARGO_HOME/bin/rustup ]]; then
  curl -sSf https://sh.rustup.rs -o $R/rustup-init.sh && sh $R/rustup-init.sh -y --no-modify-path --profile minimal --default-toolchain stable
fi
[[ -x $CARGO_HOME/bin/espup ]] || nice cargo install espup --locked -j 2
nice espup install --targets esp32s3 --export-file $R/export-esp.sh --log-level info
