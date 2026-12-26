#!/bin/sh
# Vergleich Rust <-> Original (C++). Aus Git Bash: sh larus_link/ref/run.sh
# 1. Rust erzeugt Anfragefolgen und eigene Antworten, 2. das Original wird in WSL mit g++ gebaut und
# spielt dieselben Folgen, 3. byteweiser Vergleich. Alles Erzeugte liegt unter $BUILD (nicht im Repo).
set -e
cd "$(dirname "$0")/../.."
BUILD=${BUILD:-C:/larus/bau/link}
SENSOR=${SENSOR:-/mnt/c/larus/larus-sensor-privat/sw_stm32}
mkdir -p "$BUILD/diff"
. /c/larus/werkzeug/rust/env.sh
LARUS_LINK_DIFF="$BUILD/diff" CARGO_TARGET_DIR="$BUILD" cargo test -j2 --release -p larus_link differential_emit >/dev/null
W=$(echo "$BUILD" | sed 's#^\([A-Za-z]\):#/mnt/\L\1#')
R=$(pwd -W 2>/dev/null | sed 's#^\([A-Za-z]\):#/mnt/\L\1#')/larus_link/ref
MSYS_NO_PATHCONV=1 wsl.exe -e sh "$R/build.sh" "$SENSOR" "$R" "$W/diff"
