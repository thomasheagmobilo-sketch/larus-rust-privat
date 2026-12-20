#!/bin/zsh
# Wiedergabe einer C++-Aufzeichnung (.rec) in fw4 (Feature replay): lauf_replay.sh NAME SEKUNDEN REC [ELF]
cd $(dirname $0)
NAME=$1; SEK=$2; REC=$3; ELF=${4:-../fw4/target/thumbv7em-none-eabihf/release/fw4}
NM=/Volumes/Arbeit/bau/larus/tc/arm-gnu-toolchain-14.3.rel1-darwin-arm64-arm-none-eabi/bin/arm-none-eabi-nm
mkdir -p laeufe
export NM_FILE=$PWD/laeufe/$NAME.nm; $NM $ELF > $NM_FILE
export REPLAY_MODE=play REPLAY_FILE=$REC UART_DIR=$NAME
R=laeufe/$NAME.resc
cat > $R <<EOR
using sysbus
mach create "larus_rs"
machine LoadPlatformDescription @/Volumes/Arbeit/bau/renode_sim/larus/stm32f4_168.repl
machine LoadPlatformDescription @/Volumes/Arbeit/bau/renode_sim/larus/larus_ergaenzung.repl
sysbus LoadELF @$(cd $(dirname $ELF) && pwd)/$(basename $ELF)
logLevel 3
${CFG_OVR:+sysbus WriteDoubleWord $(awk '$3=="GNSS_CFG_OVERRIDE"{print "0x"$1}' $NM_FILE) $CFG_OVR}
sysbus.usart6 CreateFileBackend @$PWD/laeufe/$NAME.usart6 true
python "import sys; sys.path.insert(0,'$PWD'); import replay_rs; replay_rs.installieren(monitor)"
emulation RunFor "00:00:$SEK"
echo "STACK_USED_MAX, STACK_FREE_MIN, CYCLES"
sysbus ReadDoubleWord $(awk '$3=="STACK_USED_MAX"{print "0x"$1}' $NM_FILE)
sysbus ReadDoubleWord $(awk '$3=="STACK_FREE_MIN"{print "0x"$1}' $NM_FILE)
sysbus ReadDoubleWord $(awk '$3=="CYCLES"{print "0x"$1}' $NM_FILE)
python "import replay_rs; replay_rs.bericht()"
quit
EOR
rm -f laeufe/$NAME.usart6
nice -n 5 /Volumes/Arbeit/bau/renode_sim/Renode.app/Contents/MacOS/renode --disable-xwt --console $R < /dev/null 2>&1 | sed "s/\x1b\[[0-9;]*m//g" | grep -v "^\s*$" > laeufe/$NAME.log
