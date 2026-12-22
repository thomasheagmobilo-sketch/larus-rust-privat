#!/bin/zsh
# Differenztest: Skript -> C++-Original und Rust, Ausgaben muessen Byte fuer Byte gleich sein
cd $(dirname $0)/..
export PATH=/opt/homebrew/bin:$HOME/.cargo/bin:$PATH
BIN=${BIN:-target/release/eeprom_cmp}
mkdir -p build/skripte
for p in $BIN ref/build/eeprom_ref; do test -x $p || { echo "FEHLER: $p fehlt (cargo build -p host, ref/build.sh)"; exit 1; }; done
fail=0
vergleiche() { # name args...
  n=$1; shift
  $BIN gen "$@" > build/skripte/$n.txt
  ref/build/eeprom_ref < build/skripte/$n.txt > build/skripte/$n.cpp.out || { echo "ABBRUCH $n (C++-Referenz)"; fail=1; return; }
  nice $BIN run < build/skripte/$n.txt > build/skripte/$n.rs.out || { echo "ABBRUCH $n (Rust)"; fail=1; return; }
  zeilen=$(wc -l < build/skripte/$n.txt)
  # leeres Skript (Werkzeug fehlt/abgestuerzt): beide Ausgaben leer und "gleich" -> frueher OK ohne Pruefung
  if [ "$zeilen" -eq 0 ] || [ ! -s build/skripte/$n.cpp.out ]; then echo "LEER  $n ($zeilen Zeilen) - nichts geprueft"; fail=1; return; fi
  if cmp -s build/skripte/$n.cpp.out build/skripte/$n.rs.out; then
    echo "OK    $n ($zeilen Zeilen)"
  else
    echo "DIFF  $n ($zeilen Zeilen)"; diff build/skripte/$n.cpp.out build/skripte/$n.rs.out | head -6; fail=1
  fi
}
for k in ${=KINDS:-swap recovery tie}; do vergleiche $k $k; done
for s in $(seq 1 ${ZUFALL:-40}); do vergleiche zufall$s random $s 600; done
for s in $(seq 1 ${GROSS:-10}); do vergleiche gross$s random $((1000+s)) 1500 big; done
exit $fail
