#!/bin/bash
# Mutationspruefung Phase 3: ./mut_core.sh wifi|can|nmea  (Muster stehen unten)
cd "$(dirname "$0")"
export PATH=/opt/homebrew/bin:$HOME/.cargo/bin:$PATH
KIND=$1; SEEDS=${2:-30}
case $KIND in
  wifi) SRC=crates/larus_core/src/wifi.rs; RUN="./run_wifi_diff.sh 1 $SEEDS 300";;
  nmea) SRC=crates/larus_core/src/nmea.rs; RUN="./run_nmea_diff.sh 1 $SEEDS 300";;
  web)  SRC=crates/larus_web/src/lib.rs; RUN="./run_web_diff.sh 1 $SEEDS 150";;
  can)  SRC=crates/larus_core/src/slcan.rs; RUN="./run_can_diff.sh 1 $SEEDS 300";;
esac
cp $SRC /tmp/mut_core_orig.rs
n=0; killed=0
while IFS= read -r line; do
  [ -z "$line" ] && continue
  old="${line%%|||*}"; new="${line##*|||}"
  python3 - "$SRC" "$old" "$new" <<'PY'
import sys
f, old, new = sys.argv[1], sys.argv[2], sys.argv[3]
old=old.replace("\\n","\n").replace("\\|","|"); new=new.replace("\\n","\n").replace("\\|","|")
s = open(f).read()
assert s.count(old) >= 1, "Muster nicht gefunden: " + old
open(f, "w").write(s.replace(old, new, 1))
PY
  [ $? -ne 0 ] && { cp /tmp/mut_core_orig.rs $SRC; echo "MUSTER FEHLT: $old"; continue; }
  n=$((n+1))
  res=$($RUN 2>&1 | tail -1)
  if echo "$res" | grep -q "mit Abweichung: 0"; then echo "M$n UEBERLEBT: $old -> $new"; else killed=$((killed+1)); echo "M$n erkannt: $old -> $new"; fi
  cp /tmp/mut_core_orig.rs $SRC
done < "${MUTS:-mutants_$KIND.txt}"
echo "Mutanten: $n, erkannt: $killed"
