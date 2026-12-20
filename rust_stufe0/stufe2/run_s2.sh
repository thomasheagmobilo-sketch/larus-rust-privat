#!/bin/zsh
# Stufe 2: ein Renode-Lauf je Firmware, nacheinander (nie zwei gleichzeitig). Aufruf: run_s2.sh NAME ELF [SEKUNDEN]
export PATH=/Volumes/Arbeit/bau/larus/tc/arm-gnu-toolchain-14.3.rel1-darwin-arm64-arm-none-eabi/bin:/opt/homebrew/bin:$PATH
cd /Volumes/Arbeit/bau/renode_sim/larus_s2 || exit 1
NAME=$1; export LARUS_ELF=$2; SEK=${3:-1050}; export ELF=$2
arm-none-eabi-nm "$LARUS_ELF" > symbole.nm
bash gnss/symbole_holen.sh > /dev/null
export UART_DIR=$PWD/laeufe/${NAME}_uart; rm -rf $UART_DIR; mkdir -p $UART_DIR
date +%s > laeufe/$NAME.start
bash ./lauf.sh $NAME $SEK "" fluege_sensor/synthetisch_sensoren.csv
date +%s > laeufe/$NAME.ende
