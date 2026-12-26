#!/bin/sh
# Vergleich Rust <-> C++-Original (in Git Bash starten): sh larus_cmd/ref/run.sh [Ordner von sw_stm32]
# Baut die unveraenderten CAN_listener.cpp / NMEA_listener.cpp mit g++ in WSL, erzeugt Protokolle und prueft sie mit cargo test.
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
SW=${1:-/c/larus/larus-sensor-privat/sw_stm32}
OUT=/c/larus/bau/cmd/ref
mkdir -p "$OUT"
wsl_path() { echo "/mnt$1"; }
MSYS_NO_PATHCONV=1 wsl.exe -e sh "$(wsl_path "$HERE")/build.sh" "$(wsl_path "$SW")" "$(wsl_path "$OUT")"
. /c/larus/werkzeug/rust/env.sh
export CARGO_TARGET_DIR=C:/larus/bau/cmd
cd "$HERE/../.."
LARUS_CMD_REF=C:/larus/bau/cmd/ref cargo test -j2 --release -p larus_cmd differential -- --ignored --nocapture
rm -rf "$OUT"
