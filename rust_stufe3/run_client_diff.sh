#!/bin/bash
# Differenzlauf Phase 1: unveraenderte C++-Client-Quelle gegen Rust-Nachspieler, N Seeds.
# Aufruf: run_client_diff.sh VON BIS [OPS]
cd "$(dirname "$0")"
export PATH=/opt/homebrew/bin:$HOME/.cargo/bin:$PATH
FROM=${1:-1}; TO=${2:-50}; OPS=${3:-250}
mkdir -p out
[ -x cpp/out/client_trace ] || (cd cpp && ./build.sh)
nice cargo build --release -j 2 -q 2>&1 | tail -5
tot=0; bad=0
for s in $(seq $FROM $TO); do
  nice ./cpp/out/client_trace $s $OPS > out/trace_$s.txt
  r=$(nice ./target/release/replay out/trace_$s.txt 2>&1); rc=$?
  tot=$((tot+1)); [ $rc -ne 0 ] && { bad=$((bad+1)); echo "$r" | head -8; }
  rm -f out/trace_$s.txt
done
echo "Seeds: $tot, mit Abweichung: $bad"
