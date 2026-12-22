#!/bin/bash
# Differenzlauf: unveraenderte uart_bridge.cpp (NMEA 8880-8882, Bluetooth) gegen den Rust-Port.
# Aufruf: run_nmea_diff.sh VON BIS [OPS]; Ausgang ungleich 0 bei Abweichung, Baufehler oder unvollstaendiger Spur.
cd "$(dirname "$0")" && . ./diff_lauf.sh
diff_lauf nmea_trace nmea_replay build_nmea.sh "${1:-1}" "${2:-50}" "${3:-300}"
