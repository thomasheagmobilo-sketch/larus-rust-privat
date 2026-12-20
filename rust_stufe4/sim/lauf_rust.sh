#!/bin/zsh
# Rust-Firmware im Renode: lauf_rust.sh NAME SEKUNDEN [ELF] -> laeufe/NAME.log, laeufe/NAME.usart6
cd $(dirname $0)
NAME=$1; SEK=$2; ELF=${3:-../fw4/target/thumbv7em-none-eabihf/release/fw4}
NM=/Volumes/Arbeit/bau/larus/tc/arm-gnu-toolchain-14.3.rel1-darwin-arm64-arm-none-eabi/bin/arm-none-eabi-nm
mkdir -p laeufe
sym() { $NM $ELF | awk -v s="$1" -v l="$(echo $1 | tr A-Z a-z)" "\$3==s||\$3==l{print \"0x\"\$1; exit}"; }
OBS=$(sym OBSERVATIONS); CYC=$(sym CYCLES); STATE=$(sym SYSTEM_STATE); RST=$(sym RESTARTS)
CYC=${CYC:-0x08000000}; RST=${RST:-0x08000000}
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
${EXTRA}
emulation RunFor "00:00:$SEK"
${POST}
echo "ENDE cycles"
sysbus ReadDoubleWord $CYC
echo "state"
sysbus ReadDoubleWord $STATE
echo "restarts"
sysbus ReadDoubleWord $RST
echo "obs"
$(for i in 0 1 2 3 4 5 6 7 8 9 10 11 12; do echo "sysbus ReadDoubleWord $((OBS + 4*i))"; done)
quit
EOR
rm -f laeufe/$NAME.usart6
nice -n 5 /Volumes/Arbeit/bau/renode_sim/Renode.app/Contents/MacOS/renode --disable-xwt --console $R < /dev/null 2>&1 | sed "s/\x1b\[[0-9;]*m//g" | grep -v "^\s*$" > laeufe/$NAME.log
