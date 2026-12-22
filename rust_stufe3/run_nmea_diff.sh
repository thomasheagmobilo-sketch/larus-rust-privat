#!/bin/bash
# Differenzlauf Phase 5: unveraenderte uart_bridge.cpp (NMEA 8880-8882, Bluetooth) gegen den Rust-Port.
cd "$(dirname "$0")"
export PATH=/opt/homebrew/bin:$HOME/.cargo/bin:$PATH
FROM=${1:-1}; TO=${2:-50}; OPS=${3:-300}
mkdir -p out
[ -x cpp/out/nmea_trace ] || (cd cpp && ./build_nmea.sh)
nice cargo build --release -j 2 -q 2>&1 | grep -E "^error" -A5
tot=0; bad=0
for s in $(seq $FROM $TO); do
  ./cpp/out/nmea_trace $s $OPS > out/nm_$s.txt
  r=$(./target/release/nmea_replay out/nm_$s.txt 2>&1); rc=$?
  tot=$((tot+1)); [ $rc -ne 0 ] && { bad=$((bad+1)); echo "$r" | head -8; }
  rm -f out/nm_$s.txt
done
echo "Seeds: $tot, mit Abweichung: $bad"
