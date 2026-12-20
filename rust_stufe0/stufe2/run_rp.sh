#!/bin/zsh
# Aufruf: run_gen.sh NAME ELF SEK SENSOR_CSV [GNSS_CSV] [GNSS_MODUS] [SD_SRC]
export PATH=/Volumes/Arbeit/bau/larus/tc/arm-gnu-toolchain-14.3.rel1-darwin-arm64-arm-none-eabi/bin:/opt/homebrew/bin:$PATH
cd /Volumes/Arbeit/bau/renode_sim/larus_s2 || exit 1
NAME=$1; export LARUS_ELF=$2; SEK=$3; SENS=$4; export ELF=$2
[[ -n $5 ]] && export GNSS_CSV=$PWD/$5
[[ -n $6 ]] && export GNSS_MODUS=$6
[[ -n $7 ]] && export SD_SRC=$7
arm-none-eabi-nm "$LARUS_ELF" > symbole.nm
export PD_ADDR=$(awk '$3=="PERSISTENT_DATA"{print $1}' symbole.nm)
bash gnss/symbole_holen.sh > /dev/null
export UART_DIR=$PWD/laeufe/${NAME}_uart; rm -rf $UART_DIR; mkdir -p $UART_DIR
date +%s > laeufe/$NAME.start
arm-none-eabi-nm -S "$LARUS_ELF" | grep stack_buffer > laeufe/$NAME.stacks
export PROBE_CAL=${PROBE_CAL:-1} PROBE_STACKS=$PWD/laeufe/$NAME.stacks
bash ./lauf_rp.sh $NAME $SEK "" $SENS ${START:-0}
date +%s > laeufe/$NAME.ende
