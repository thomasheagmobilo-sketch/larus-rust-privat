#!/bin/zsh
# Update-Format: Rust gegen ORIGINAL pack.py (Image byteweise) und ORIGINAL-Pruefroutinen der C++-Firmware (458 Mutationen)
cd $(dirname $0)/..
S=/Volumes/Arbeit/bau/larus/larus-fixes/sw_sensor/sw_stm32
B=target/release/update_cmp; P=build/pk/sw_stm32; mkdir -p $P/scripts $P/Release build/upd
cp $S/scripts/pack.py $S/scripts/pack.toml $S/scripts/copy_stm32f407_1m-806.elf $P/scripts/
cp ${APP_ELF:-/Volumes/Arbeit/bau/renode_sim/larus/firmware/larus.elf} $P/Release/sw_sensor.elf
(cd $P/scripts && ../../../../venv/bin/python pack.py > ../../pack.log)
SW=$(grep "Software Version" $P/../pack.log | head -1)
$B pack $P/Release/sw_sensor.elf $P/scripts/copy_stm32f407_1m-806.elf 0.8.2.155 build/upd/rust.bin
cmp build/upd/rust.bin build/pk/build/larus_sensor_stm32_v0.8.2-155.bin && echo "OK  Image byteweise gleich pack.py ($(wc -c < build/upd/rust.bin) Byte)"
$B appbin $P/Release/sw_sensor.elf $P/scripts/copy_stm32f407_1m-806.elf build/upd/app.bin
rm -rf build/upd/mut; $B mutate build/pk/build/larus_sensor_stm32_v0.8.2-155.bin build/upd/mut
ref/build/update_ref build/upd/mut/*.bin > build/upd/cpp.txt; $B verify build/upd/mut/*.bin > build/upd/rs.txt
cmp build/upd/cpp.txt build/upd/rs.txt && echo "OK  Pruefung gleich bei $(wc -l < build/upd/cpp.txt) Mutationen (crc=1: $(grep -c crc=1 build/upd/cpp.txt), hdr=1: $(grep -c hdr=1 build/upd/cpp.txt))"
$B copytest build/upd/rust.bin build/upd/app.bin
