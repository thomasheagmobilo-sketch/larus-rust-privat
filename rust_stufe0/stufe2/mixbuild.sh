#!/bin/zsh
# Gemischte Firmware bauen: $1 = Build-Verzeichnisname (Release-ci-rs), $2 = Defines
export PATH=/Volumes/Arbeit/bau/larus/tc/arm-gnu-toolchain-14.3.rel1-darwin-arm64-arm-none-eabi/bin:/opt/homebrew/bin:$PATH
K=/Volumes/Arbeit/bau/larus/stufe2_kopie/sw_sensor/sw_stm32
cd $K
export LARUS_RS_FLAGS="-I$K/lib/rust_bridge $2"
[[ -n $3 ]] && export LARUS_RS_LIB=$3
nice python3 scripts/ci_build.py -j 4 --build-dir $K/$1 --json $K/../../$1.json 2>&1 | grep -v "^#define" | tail -${TAILN:-22}
arm-none-eabi-size $K/$1/sw_sensor.elf
