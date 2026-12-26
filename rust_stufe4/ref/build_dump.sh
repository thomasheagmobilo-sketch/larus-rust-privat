#!/bin/bash
# baut die C++-Referenz aus den Originalen (nur gelesen) und schreibt dump_ref.txt. Linux/WSL, g++ auf x86_64.
# OUT=<Ordner> fuer die Bauausgaben (Vorgabe: ./build)
set -e
cd "$(dirname "$0")"
S=${LARUS_SW:-$PWD/../../ref/sw_stm32}
B=${OUT:-$PWD/build}
mkdir -p "$B"
python3 gen_dump_inc.py "$S/Communication/uSD_helpers.cpp" "$S/lib/Persistent_Data/persistent_data.cpp" "$B"
cp "$S/Communication/sensor_dump.cpp" "$B/sensor_dump.cpp"   # Kopie: sonst gewinnen die Kopfdateien neben dem Original
INC="-Idump_stubs -I$S/lib/Output_Formatter -I$S/Communication -I$S/lib/Generic_Algorithms -I$S/lib/Persistent_Data -I$S/Math_functions -I$S/lib/ARM_math -I$B"
CXX="g++ -std=gnu++14 -w -DGIT_TAG_INFO=\"fw4-0.9.0\" -x c++"
OBJ=()
# Optimierung wie .cproject (Release): Communication -O0; lib/Output_Formatter und Math_functions -O3 mit FMA
for f in "$S/lib/Output_Formatter/ascii_support.cpp" "$S/Math_functions/arm_sin_f32.c" "$S/Math_functions/arm_cos_f32.c" \
         "$S/Math_functions/arm_atan2_f32.c"; do
  o="$B/$(basename "${f%.*}").o"; OBJ+=("$o")
  $CXX $INC -O3 -mfma -ffp-contract=fast -c "$f" -o "$o"
done
o="$B/arm_common_tables.o"; OBJ+=("$o"); gcc -w -Dconst= $INC -c "$S/Math_functions/arm_common_tables.c" -o "$o"   # nur Tabellen, als C (Kopf sagt const, Definition nicht)
for f in "$B/sensor_dump.cpp" "$S/Communication/SHA256.cpp" dump_ref.cpp; do
  o="$B/$(basename "${f%.*}").o"; OBJ+=("$o")
  $CXX $INC -O0 -ffp-contract=off -c "$f" -o "$o"
done
g++ "${OBJ[@]}" -o "$B/dump_ref"
"$B/dump_ref" < dump_faelle.txt > dump_ref.txt
wc -c dump_ref.txt
