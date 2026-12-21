#!/bin/zsh
# Konfiguration: EEPROM-Vorgaben, ini von der SD lesen, Umbenennen, Neustart des Dateisystems (Feature cfgtest, Renode mit SD-Karte)
cd $(dirname $0)/..
export PATH=/opt/homebrew/bin:$HOME/.cargo/bin:/usr/bin:/bin:$PATH
(cd fw4 && nice cargo build -j 2 --release --features cfgtest -q 2>&1 | grep -E "^error" -A8)
cp sim/laeufe/sd1.img sim/laeufe/sdcfg.img
cd sim
IMG=$PWD/laeufe/sdcfg.img
EXTRA="include @${LARUS_BAU:-.}/renode_sim/larus/sd/stm32f4_sdio.cs
machine LoadPlatformDescription @${LARUS_BAU:-.}/renode_sim/larus/sd/sdio.repl
sdio SetImage \"$IMG\"
sdio InsertCard" ./lauf_rust.sh cfg 8
tr -d "\r" < laeufe/cfg.usart6
DEV=$(hdiutil attach -imagekey diskimage-class=CRawDiskImage -nobrowse -readonly $IMG 2>/dev/null | head -1 | awk "{print \$1}")
ls /Volumes/LARUSSD | grep -i ini
hdiutil detach $DEV >/dev/null 2>&1
