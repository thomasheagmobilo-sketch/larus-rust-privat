#!/bin/bash
# Differenzlauf: unveraenderte web_server.cpp (15 Routen) gegen den Rust-Port.
# Aufruf: run_web_diff.sh VON BIS [OPS]; Ausgang ungleich 0 bei Abweichung, Baufehler oder unvollstaendiger Spur.
cd "$(dirname "$0")" && . ./diff_lauf.sh
diff_lauf web_trace web_replay build_web.sh "${1:-1}" "${2:-50}" "${3:-120}"
