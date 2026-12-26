#!/usr/bin/env bash
# Vergleich Rust <-> Original-C++ (Git Bash unter Windows, g++ in WSL, x86-64 mit FMA).
#   ref/run_diff.sh [Faelle]        Pfade aenderbar: SW_STM32, WORK, CARGO_TARGET_DIR
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
SW_STM32="${SW_STM32:-/c/larus/larus-sensor-privat/sw_stm32}"
WORK="${WORK:-/c/larus/bau/gnss}"
CASES="${1:-200000}"
wsl_path() { echo "/mnt${1}"; }
mkdir -p "$WORK/include"
# Kopien, damit die Includes zuerst die Stubs finden
cp "$SW_STM32/Drivers/Custom/GNSS.cpp" "$WORK/GNSS_host.cpp"
cp "$SW_STM32/Communication/GNSS_driver.h" "$WORK/include/GNSS_driver.h"
S="$(wsl_path "$SW_STM32")"; W="$(wsl_path "$WORK")"; H="$(wsl_path "$here")"
# gnu++14 -O3 wie die Firmware; -mfma zieht a*b+c so zusammen wie vfma auf dem Cortex-M4F
MSYS_NO_PATHCONV=1 wsl.exe -e sh -c "g++ -std=gnu++14 -O3 -mfma -ffp-contract=fast -Wall \
  -I$S/tests/gnss_new_data/stubs -I$W/include -I$S/lib/tests/stubs -I$S/lib/Generic_Algorithms -I$S/lib/NAV_Algorithms \
  -I$S/lib/Output_Formatter -I$S/lib/Persistent_Data -I$S/lib/ARM_math \
  $H/diff_driver.cpp $W/GNSS_host.cpp -o $W/diff_driver \
  && echo \"vfmadd-Befehle: \$(objdump -d $W/diff_driver | grep -c vfmadd)\" && $W/diff_driver $W/diff.bin $CASES"
source /c/larus/werkzeug/rust/env.sh
export CARGO_TARGET_DIR="${CARGO_TARGET_DIR:-C:/larus/bau/gnss}"
cd "$here/../.."
LARUS_GNSS_DIFF="$(cygpath -m "$WORK/diff.bin")" cargo test --release -j2 -p larus_gnss --test diff -- --ignored --nocapture
rm -f "$WORK/diff.bin" "$WORK/diff_driver" "$WORK/GNSS_host.cpp" "$WORK/include/GNSS_driver.h"
