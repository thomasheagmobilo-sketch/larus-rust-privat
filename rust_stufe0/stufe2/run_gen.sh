#!/bin/zsh
# Aufruf: run_gen.sh NAME ELF SEK SENSOR_CSV [GNSS_CSV] [GNSS_MODUS] [SD_SRC]
export PATH=/Volumes/Arbeit/bau/larus/tc/arm-gnu-toolchain-14.3.rel1-darwin-arm64-arm-none-eabi/bin:/opt/homebrew/bin:$PATH
cd /Volumes/Arbeit/bau/renode_sim/larus_s2 || exit 1
NAME=$1; export LARUS_ELF=$2; SEK=$3; SENS=$4; export ELF=$2
[[ -n $5 ]] && export GNSS_CSV=$PWD/$5
[[ -n $6 ]] && export GNSS_MODUS=$6
[[ -n $7 ]] && export SD_SRC=$7
arm-none-eabi-nm "$LARUS_ELF" > symbole.nm
bash gnss/symbole_holen.sh > /dev/null
export UART_DIR=$PWD/laeufe/${NAME}_uart; rm -rf $UART_DIR; mkdir -p $UART_DIR
date +%s > laeufe/$NAME.start
bash ./lauf.sh $NAME $SEK "" $SENS
date +%s > laeufe/$NAME.ende
