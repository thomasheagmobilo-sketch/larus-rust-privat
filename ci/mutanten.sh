#!/bin/bash
# Host-Mutantentests der Rust-Algorithmen (Stufe 0). Aufruf: ci/mutanten.sh SHARD ANZAHL_SHARDS
# Jeder Mutant baut den Pruefstand neu und muss Abweichungen gegenueber der C++-Referenz melden (dann "ERKANNT").
# Laeuft auf ARM-Linux: dort ist der Pruefstand ohne Mutation abweichungsfrei (Ausgang 0), s. pruefstand.yml.
# Ausgang ungleich 0: Baufehler, Absturz des Pruefstands oder ein Mutant ueberlebt, der nicht in BEKANNT steht.
# BEKANNT: fallen im Pruefstand bisher nicht auf (Luecke des Pruefstands, Gleichwertigkeit nicht bewiesen); alle anderen muessen auffallen.
BEKANNT=" 20 24 25 26 28 30 31 46 "
cd "$(dirname "$0")/../rust_stufe0/algo" || exit 1
export LARUS_SW=$PWD/../../ref/sw_stm32 LARUS_CXX=g++ LARUS_CC=gcc
SHARD=${1:-0}; N=${2:-4}; i=0; ERKANNT=0; UEBERLEBT=0; FEHLER=0
D=$PWD/../../ergebnis/mutanten_shard$SHARD.txt
mkdir -p ../../ergebnis
: > "$D"
sag() { echo "$*" | tee -a "$D"; }
for m in $(seq 4 47); do
  if [ $((i % N)) -eq "$SHARD" ]; then
    if ! cargo build --release -j 4 -p harness --features cmsis,mutant$m > /dev/null 2>&1; then
      sag "mutant$m: BAUFEHLER"; FEHLER=$((FEHLER+1))
    else
      ./target/release/harness > /tmp/m.txt 2>&1; rc=$?
      # Mutanten in persistent.rs beenden den Pruefstand vor der Zeile GESAMT, dann zaehlt die Zeile Persistent_Data
      r=$(grep -E '^GESAMT|^Persistent_Data.* [1-9][0-9]* Abweichungen' /tmp/m.txt | tail -1)
      if [ $rc -eq 0 ]; then
        UEBERLEBT=$((UEBERLEBT+1))
        case "$BEKANNT" in *" $m "*) sag "mutant$m: ueberlebt (bekannt)";; *) sag "mutant$m: UEBERLEBT UNERWARTET"; FEHLER=$((FEHLER+1));; esac
      elif [ $rc -eq 1 ] && [ -n "$r" ]; then
        ERKANNT=$((ERKANNT+1)); sag "mutant$m: ERKANNT, $r"
      else
        FEHLER=$((FEHLER+1)); sag "mutant$m: ABBRUCH (Ausgang $rc): $(tail -n 2 /tmp/m.txt | cut -c1-300)"
      fi
    fi
  fi
  i=$((i+1))
done
sag "Shard $SHARD: erkannt=$ERKANNT ueberlebt=$UEBERLEBT Fehler=$FEHLER"
[ $((ERKANNT+UEBERLEBT)) -gt 0 ] && [ $FEHLER -eq 0 ]
