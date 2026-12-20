#!/bin/bash
# Ein Simulatorlauf. Aufruf: lauf.sh NAME SEKUNDEN "EREIGNISSE" [SENSOR_CSV|-] [START]
# Läuft auf Pi und Mac (relativer Pfad). Ergebnis: laeufe/NAME.log, laeufe/NAME.img
cd "$(dirname "$0")" || exit 1
NAME=$1; SEK=$2; EV=$3; SENS=${4:--}; START=${5:-0}
RENODE=$(ls ../Renode.app/Contents/MacOS/renode 2>/dev/null || ls ../renode_1.17.1-portable/renode)
mkdir -p laeufe; cp ${SD_SRC:-sd/sdkarte.img} laeufe/$NAME.img
export SD_IMAGE=$PWD/laeufe/$NAME.img GNSS_SEKUNDEN=$SEK GNSS_START=$START GNSS_EREIGNISSE="$EV"
[ "$SENS" != "-" ] && export SENSOR_CSV=$PWD/$SENS
# stdin offen halten: Renodes Konsole stürzt nach Stunden ab, wenn stdin geschlossen/EOF ist (SemaphoreFullException)
FIFO=laeufe/$NAME.in; rm -f $FIFO; mkfifo $FIFO
sleep 200000 > $FIFO & SP=$!
nice -n 10 "$RENODE" --disable-xwt --console gesamt_rp.resc < $FIFO 2>&1 | sed 's/\x1b\[[0-9;]*m//g' | grep -v -E "WARNING|spi2: Enabled|^\s*$" > laeufe/$NAME.log
kill $SP 2>/dev/null; rm -f $FIFO
echo "fertig $NAME" >> laeufe/$NAME.log
