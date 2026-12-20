#!/bin/bash
# Host-Mutantentests der Rust-Algorithmen (Stufe 0). Aufruf: ci/mutanten.sh SHARD ANZAHL_SHARDS
# Jeder Mutant baut den Pruefstand neu und muss Abweichungen gegenueber der C++-Referenz melden (dann "ERKANNT").
cd "$(dirname "$0")/../rust_stufe0/algo" || exit 1
export LARUS_SW=$PWD/../../ref/sw_stm32 LARUS_CXX=g++ LARUS_CC=gcc
SHARD=${1:-0}; N=${2:-4}; i=0; ERKANNT=0; UEBERLEBT=0
mkdir -p ../../ergebnis
for m in $(seq 4 47); do
  if [ $((i % N)) -eq "$SHARD" ]; then
    r=$(cargo run --release -j 4 -p harness --features cmsis,mutant$m 2>&1 | grep -E "GESAMT" | tail -1)
    echo "mutant$m (host,cmsis): $r" | tee -a ../../ergebnis/mutanten_shard$SHARD.txt
    case "$r" in *"Faelle: 0"*) UEBERLEBT=$((UEBERLEBT+1));; *) ERKANNT=$((ERKANNT+1));; esac
  fi
  i=$((i+1))
done
echo "Shard $SHARD: erkannt=$ERKANNT ueberlebt(auf Host nicht erkannt)=$UEBERLEBT" | tee -a ../../ergebnis/mutanten_shard$SHARD.txt
