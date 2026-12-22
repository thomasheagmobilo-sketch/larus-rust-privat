#!/bin/bash
# Differenzlauf: unveraenderte wifi_config.cpp gegen die Rust-Zustandsmaschine.
# Aufruf: run_wifi_diff.sh VON BIS [OPS]; Ausgang ungleich 0 bei Abweichung, Baufehler oder unvollstaendiger Spur.
cd "$(dirname "$0")" && . ./diff_lauf.sh
diff_lauf wifi_trace wifi_replay build_wifi.sh "${1:-1}" "${2:-50}" "${3:-300}"
