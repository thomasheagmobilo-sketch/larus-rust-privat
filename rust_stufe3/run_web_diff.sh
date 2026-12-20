#!/bin/bash
# Differenzlauf Phase 2: unveraenderte web_server.cpp (15 Routen) gegen Rust-Nachspieler.
cd "$(dirname "$0")"
export PATH=/opt/homebrew/bin:$HOME/.cargo/bin:$PATH
FROM=${1:-1}; TO=${2:-50}; OPS=${3:-120}
mkdir -p out
[ -x cpp/out/web_trace ] || (cd cpp && ./build_web.sh)
nice cargo build --release -j 2 -q 2>&1 | tail -5
tot=0; bad=0
for s in $(seq $FROM $TO); do
  nice ./cpp/out/web_trace $s $OPS > out/wtrace_$s.txt
  r=$(nice ./target/release/web_replay out/wtrace_$s.txt 2>&1); rc=$?
  tot=$((tot+1)); [ $rc -ne 0 ] && { bad=$((bad+1)); echo "$r" | head -8; }
  rm -f out/wtrace_$s.txt
done
echo "Seeds: $tot, mit Abweichung: $bad"
