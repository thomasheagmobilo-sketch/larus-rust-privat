#!/bin/zsh
# Aufruf: run_real.sh NAME ELF SEK  -> echter Welle-Ausschnitt
export PATH=/Volumes/Arbeit/bau/larus/tc/arm-gnu-toolchain-14.3.rel1-darwin-arm64-arm-none-eabi/bin:/opt/homebrew/bin:$PATH
cd /Volumes/Arbeit/bau/renode_sim/larus_s2 || exit 1
NAME=$1; export LARUS_ELF=$2; SEK=${3:-150}; export ELF=$2
arm-none-eabi-nm "$LARUS_ELF" > symbole.nm
bash gnss/symbole_holen.sh > /dev/null
export GNSS_CSV=$PWD/gnss/fluege/real_welle.csv
export UART_DIR=$PWD/laeufe/${NAME}_uart; rm -rf $UART_DIR; mkdir -p $UART_DIR
date +%s > laeufe/$NAME.start
bash ./lauf.sh $NAME $SEK "" fluege_sensor/real_welle_sensoren.csv
date +%s > laeufe/$NAME.ende
