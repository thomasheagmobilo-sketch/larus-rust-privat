#!/bin/bash
# Differenzlauf: unveraenderte can_bridge.cpp (SLCAN) gegen den Rust-Port.
# Aufruf: run_can_diff.sh VON BIS [OPS]; Ausgang ungleich 0 bei Abweichung, Baufehler oder unvollstaendiger Spur.
cd "$(dirname "$0")" && . ./diff_lauf.sh
diff_lauf can_trace can_replay build_can.sh "${1:-1}" "${2:-50}" "${3:-300}"
