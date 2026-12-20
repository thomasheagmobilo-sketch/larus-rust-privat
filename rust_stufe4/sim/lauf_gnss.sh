#!/bin/zsh
# GNSS-Treiber (USART3+DMA) von fw4 gegen die Renode-Einspeisung: lauf_gnss.sh NAME SEKUNDEN [CSV] [ELF]
cd $(dirname $0)
NAME=$1; SEK=$2; CSV=${3:-/Volumes/Arbeit/bau/renode_sim/larus/gnss/fluege/synthetisch.csv}; ELF=${4:-../fw4/target/thumbv7em-none-eabihf/release/fw4}
NM=/Volumes/Arbeit/bau/larus/tc/arm-gnu-toolchain-14.3.rel1-darwin-arm64-arm-none-eabi/bin/arm-none-eabi-nm
mkdir -p laeufe
export NM_FILE=$PWD/laeufe/$NAME.nm; $NM $ELF > $NM_FILE
R=laeufe/$NAME.resc
cat > $R <<EOR
using sysbus
mach create "larus_rs"
machine LoadPlatformDescription @/Volumes/Arbeit/bau/renode_sim/larus/stm32f4_168.repl
machine LoadPlatformDescription @/Volumes/Arbeit/bau/renode_sim/larus/larus_ergaenzung.repl
sysbus LoadELF @$(cd $(dirname $ELF) && pwd)/$(basename $ELF)
logLevel 3
include @/Volumes/Arbeit/bau/renode_sim/larus/sensoren/sensoren.resc
sysbus.usart6 CreateFileBackend @$PWD/laeufe/$NAME.usart6 true
sysbus Unregister sysbus.usart3
machine LoadPlatformDescription @/Volumes/Arbeit/bau/renode_sim/larus/gnss/gnss_ergaenzung.repl
python "import sys; sys.path.insert(0,'$PWD'); import gnss_check; gnss_check.lauf(monitor, '$CSV', $SEK, 3.0)"
quit
EOR
rm -f laeufe/$NAME.usart6
nice -n 5 /Volumes/Arbeit/bau/renode_sim/Renode.app/Contents/MacOS/renode --disable-xwt --console $R < /dev/null 2>&1 | sed "s/\x1b\[[0-9;]*m//g" | grep -v "^\s*$" > laeufe/$NAME.log
