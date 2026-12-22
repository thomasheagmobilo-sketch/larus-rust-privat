#!/bin/zsh
# ini-Datei: Rust (ini_parse.rs) gegen ORIGINAL read_init_file() (read_configuration_file.cpp + persistent_data.cpp)
cd $(dirname $0)/..
export PATH=/opt/homebrew/bin:$HOME/.cargo/bin:/usr/bin:/bin:$PATH
N=${1:-1500}
S=${LARUS_SW:-$PWD/../ref/sw_stm32}
mkdir -p ref/build
clang++ -std=gnu++14 -O1 -w -I$S/tests/config_file/stubs -I$S/Communication -I$S/lib/tests/stubs -I$S/lib/Persistent_Data -I$S/lib/Output_Formatter ref/ini_ref.cpp $S/Communication/read_configuration_file.cpp $S/lib/Persistent_Data/persistent_data.cpp $S/lib/Output_Formatter/ascii_support.cpp -o ref/build/ini_ref || exit 1
nice cargo build -j 2 --release -q -p host --bin ini_cmp || { echo "FEHLER: ini_cmp baut nicht"; exit 1; }
rm -rf ref/build/ini; python3 ref/ini_gen.py ref/build/ini $N || exit 1
: > ref/build/ini_cpp.txt
for f in ref/build/ini/*.ini; do echo "# $f" >> ref/build/ini_cpp.txt; ref/build/ini_ref $f >> ref/build/ini_cpp.txt || { echo "FEHLER: Referenz abgebrochen bei $f"; exit 1; }; done
target/release/ini_cmp ref/build/ini/*.ini > ref/build/ini_rs.txt || { echo "FEHLER: ini_cmp abgebrochen"; exit 1; }
grep -q '^W' ref/build/ini_cpp.txt || { echo "FEHLER: Referenz ohne Schreibzugriffe - nichts geprueft"; exit 1; }
echo "Dateien: $N  Schreibzugriffe: $(grep -c '^W' ref/build/ini_cpp.txt)  Rueckgabe 1: $(grep -c 'RET 1' ref/build/ini_cpp.txt)  Rueckgabe 0: $(grep -c 'RET 0' ref/build/ini_cpp.txt)"
cmp ref/build/ini_cpp.txt ref/build/ini_rs.txt && echo "OK  alle Schreibzugriffe und Rueckgaben gleich" || exit 1
