#!/bin/zsh
# Update-Format: Rust gegen ORIGINAL pack.py (Image byteweise) und ORIGINAL-Pruefroutinen der C++-Firmware (458 Mutationen).
# Braucht pack.py, pack.toml und die Kopierroutine aus sw_sensor/sw_stm32/scripts sowie ein Python mit toml und pyelftools
# (PYTHON=...) und ein Firmware-ELF (APP_ELF=...). Diese Dateien liegen NICHT im Repo; dort laeuft nur `cargo test -p larus_update`.
cd $(dirname $0)/..
S=${LARUS_SW:-$PWD/../ref/sw_stm32}
B=target/release/update_cmp; P=build/pk/sw_stm32
PY=${PYTHON:-$PWD/venv/bin/python}; ELF=${APP_ELF:-${LARUS_BAU:-.}/renode_sim/larus/firmware/larus.elf}
for f in $S/scripts/pack.py $S/scripts/pack.toml $S/scripts/copy_stm32f407_1m-806.elf $ELF $PY; do
  test -e $f || { echo "FEHLER: $f fehlt - Vergleich nicht moeglich"; exit 1; }
done
nice cargo build -j 2 --release -q -p host --bin update_cmp || exit 1
ref/build.sh || { echo "FEHLER: Referenz baut nicht"; exit 1; }
rm -rf build/pk build/upd; mkdir -p $P/scripts $P/Release build/upd
cp $S/scripts/pack.py $S/scripts/pack.toml $S/scripts/copy_stm32f407_1m-806.elf $P/scripts/ && cp $ELF $P/Release/sw_sensor.elf || exit 1
(cd $P/scripts && $PY pack.py > ../../pack.log) || { echo "FEHLER: pack.py"; exit 1; }
# Name und Version aus pack.toml, damit ein neuer Versionsstand den Vergleich nicht still leer laufen laesst
IMG=build/pk/build/$(sed -n 's/^name *= *"\(.*\)"/\1/p' $P/scripts/pack.toml)
VER=$(sed -n 's/^sw_version *= *"\(.*\)"/\1/p' $P/scripts/pack.toml)
test -s $IMG || { echo "FEHLER: pack.py hat $IMG nicht geschrieben"; exit 1; }
fail=0
$B pack $P/Release/sw_sensor.elf $P/scripts/copy_stm32f407_1m-806.elf $VER build/upd/rust.bin || fail=1
cmp build/upd/rust.bin $IMG && echo "OK  Image byteweise gleich pack.py ($(wc -c < build/upd/rust.bin) Byte)" || fail=1
$B appbin $P/Release/sw_sensor.elf $P/scripts/copy_stm32f407_1m-806.elf build/upd/app.bin || fail=1
$B mutate $IMG build/upd/mut || fail=1
ref/build/update_ref build/upd/mut/*.bin > build/upd/cpp.txt || fail=1
$B verify build/upd/mut/*.bin > build/upd/rs.txt || fail=1
test -s build/upd/cpp.txt || { echo "FEHLER: keine Mutationen geprueft"; fail=1; }
cmp build/upd/cpp.txt build/upd/rs.txt && echo "OK  Pruefung gleich bei $(wc -l < build/upd/cpp.txt) Mutationen (crc=1: $(grep -c crc=1 build/upd/cpp.txt), hdr=1: $(grep -c hdr=1 build/upd/cpp.txt))" || fail=1
$B copytest build/upd/rust.bin build/upd/app.bin || fail=1
exit $fail
