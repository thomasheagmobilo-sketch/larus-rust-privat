#!/bin/bash
# Host-Mutantentests der Rust-Algorithmen (Stufe 0). Aufruf: ci/mutanten.sh SHARD ANZAHL_SHARDS
# Jeder Mutant baut den Pruefstand neu und muss Abweichungen gegenueber der C++-Referenz melden (dann "ERKANNT").
cd "$(dirname "$0")/../rust_stufe0/algo" || exit 1
export LARUS_SW=$PWD/../../ref/sw_stm32 LARUS_CXX=g++ LARUS_CC=gcc
SHARD=${1:-0}; N=${2:-4}; i=0; ERKANNT=0; UEBERLEBT=0
mkdir -p ../../ergebnis
for m in $(seq 4 47); do
  if [ $((i % N)) -eq "$SHARD" ]; then
    cargo build --release -j 4 -p harness --features cmsis,mutant$m > /dev/null 2>&1 || { echo "mutant$m: BAUFEHLER" | tee -a ../../ergebnis/mutanten_shard$SHARD.txt; i=$((i+1)); continue; }
    ./target/release/harness > /tmp/m.txt 2>&1
    r=$(grep GESAMT /tmp/m.txt | tail -1)
    if diff -q ../../ci/erwartet_linux_x86.txt /tmp/m.txt > /dev/null; then r="$r [gleich Grundlinie]"; fi
    echo "mutant$m (host,cmsis): $r" | tee -a ../../ergebnis/mutanten_shard$SHARD.txt
    case "$r" in *"gleich Grundlinie"*) UEBERLEBT=$((UEBERLEBT+1));; *) ERKANNT=$((ERKANNT+1));; esac
  fi
  i=$((i+1))
done
echo "Shard $SHARD: erkannt=$ERKANNT ueberlebt(auf Host nicht erkannt)=$UEBERLEBT" | tee -a ../../ergebnis/mutanten_shard$SHARD.txt
