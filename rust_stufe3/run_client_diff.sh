#!/bin/bash
# Differenzlauf: unveraenderte wlan_link_client.cpp gegen den Rust-Port.
# Aufruf: run_client_diff.sh VON BIS [OPS]; Ausgang ungleich 0 bei Abweichung, Baufehler oder unvollstaendiger Spur.
cd "$(dirname "$0")" && . ./diff_lauf.sh
diff_lauf client_trace replay build.sh "${1:-1}" "${2:-50}" "${3:-250}"
