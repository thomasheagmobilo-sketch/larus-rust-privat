#!/bin/bash
# Renode-Laeufe fuer fw4. Aufruf aus rust_stufe4: SIM=<larus-sim-privat> RENODE=<renode> ci/renode.sh can|nmea|cfg|log|gesamt|crash|haenger|zyklus
# Plattform-Modelle (Sensoren, SD, GNSS) kommen aus larus-sim-privat (vorher dort ci/pfade.sh).
# Laeuft in einer frischen Arbeitskopie (CI): out/ ist leer.
set -u
cd "$(dirname "$0")/.."
R4=$PWD; OUT=$R4/out; mkdir -p $OUT
export GNSS_DIR=$SIM/gnss
FAIL=0
chk() { if [ "$2" = 0 ]; then echo "OK     $1"; else echo "FEHLER $1"; FAIL=1; fi; }
sym() { arm-none-eabi-nm $ELF | awk -v s="$1" '$3==s{print "0x"$1; exit}'; }
hms() { printf '%02d:%02d:%02d' $(($1/3600)) $(($1/60%60)) $(($1%60)); }
# run NAME SEKUNDEN  (EXTRA = vor dem Lauf, POST = danach, RUN = statt RunFor)
run() {
  local n=$1
  cat > $OUT/$n.resc <<EOR
using sysbus
mach create "larus_rs"
machine LoadPlatformDescription @$SIM/stm32f4_168.repl
machine LoadPlatformDescription @$SIM/larus_ergaenzung.repl
sysbus LoadELF @$ELF
logLevel 3
include @$SIM/sensoren/sensoren.resc
sysbus.usart6 CreateFileBackend @$OUT/$n.usart6 true
${EXTRA:-}
${RUN:-emulation RunFor \"$(hms $2)\"}
${POST:-}
quit
EOR
  timeout ${LIMIT:-900} $RENODE --disable-xwt --console $OUT/$n.resc < /dev/null 2>&1 | sed 's/\x1b\[[0-9;]*m//g' | tr -d '\r' | grep -v -E '^\s*$|WARNING' > $OUT/$n.log
  if [ -f $OUT/$n.usart6 ]; then tr -d '\r' < $OUT/$n.usart6 > $OUT/$n.txt; else : > $OUT/$n.txt; fi
}
sdcard() { bash $SIM/sd/make_image.sh $1 >/dev/null; }   # frisches FAT-Image mit logger/
sdcmds() { printf 'include @%s/sd/stm32f4_sdio.cs\nmachine LoadPlatformDescription @%s/sd/sdio.repl\nsdio SetImage "%s"\nsdio InsertCard' $SIM $SIM $1; }
CANHUB='emulation CreateCANHub "canHub"
connector Connect sysbus.can1 canHub
connector Connect sysbus.can2 canHub'

case $1 in
can)
  ELF=$OUT/cantest.elf; EXTRA="$CANHUB"; run can 2
  cargo build -j 4 --release -q -p host --bin can_fix
  grep '^TX' $OUT/can.txt | sed 's/^TX //' > $OUT/can_tx.txt; grep '^RX' $OUT/can.txt | sed 's/^RX //' > $OUT/can_rx.txt
  target/release/can_fix | tr -d '\r' > $OUT/can_host.txt
  test -s $OUT/can_tx.txt && cmp $OUT/can_tx.txt $OUT/can_host.txt; chk "CAN: Firmware-Rahmen == Host-Rahmen ($(wc -l < $OUT/can_tx.txt))" $?
  cmp $OUT/can_tx.txt $OUT/can_rx.txt; chk "CAN: unveraendert ueber den Hub empfangen" $? ;;
nmea)
  ELF=$OUT/nmeatest.elf; run nmea 20
  cargo build -j 4 --release -q -p host --bin nmea_cmp
  grep '^\$' $OUT/nmea.txt > $OUT/nmea_fw.txt; target/release/nmea_cmp | tr -d '\r' | grep '^\$' > $OUT/nmea_host.txt
  grep -q "NMEATEST FERTIG" $OUT/nmea.txt && cmp $OUT/nmea_fw.txt $OUT/nmea_host.txt; chk "NMEA: Firmware == Host ($(wc -l < $OUT/nmea_fw.txt) Zeilen)" $? ;;
cfg)
  IMG=$OUT/sdcfg.img; sdcard $IMG; mdel -i $IMG ::larus_sensor_config.ini
  ELF=$OUT/cfgtest.elf; EXTRA="$(sdcmds $IMG)"; run cfg 10
  cat $OUT/cfg.txt; grep -q "CFGTEST OK" $OUT/cfg.txt; chk "Konfig: EEPROM + ini von SD" $? ;;
log)
  S=$R4/../ref/sw_stm32; B=$R4/ref/build; mkdir -p $B
  g++ -std=gnu++14 -O1 -w -I$S/lib/tests/stubs -I$S/lib/Persistent_Data -I$S/lib/Generic_Algorithms -I$S/lib/NAV_Algorithms ref/log_ref.cpp $S/lib/Persistent_Data/flexible_log_file.cpp $S/lib/Persistent_Data/CRC16_table.cpp -o $B/log_ref
  g++ -std=gnu++14 -O1 -w -I$S/lib/tests/stubs -I$S/lib/Output_Formatter ref/crash_ref.cpp $S/lib/Output_Formatter/ascii_support.cpp -o $B/crash_ref
  $B/log_ref $B/log_cpp.lrsx; $B/crash_ref $B/crash_cpp.txt
  IMG=$OUT/sdlog.img; sdcard $IMG
  ELF=$OUT/logtest.elf; EXTRA="$(sdcmds $IMG)"; run log 10
  grep LOGTEST $OUT/log.txt
  mcopy -o -i $IMG ::logger/260101_120000.lrsx $OUT/log_rs.lrsx; mcopy -o -i $IMG ::261220_113059.CRASHDUMP $OUT/crash_rs.txt
  cmp $OUT/log_rs.lrsx $B/log_cpp.lrsx; chk ".lrsx == Original-C++" $?
  cmp $OUT/crash_rs.txt $B/crash_cpp.txt; chk "Absturzbericht == Original-Textformat" $? ;;
gesamt|crash|haenger)
  cargo build -j 4 --release -q -p host --bin lrsx_check
  IMG=$OUT/sd_$1.img; sdcard $IMG
  printf 'Vario_TC = 3\r\n' > $OUT/t.ini; mcopy -o -i $IMG $OUT/t.ini ::larus_sensor_config.ini
  # vorhandenes Log mit dem Namen, den die Firmware beim ersten Fix waehlt (synthetischer Flug 20.06.26 10:00:00): darf nicht ueberschrieben werden
  VORHER=260620_100000.lrsx
  [ $1 = gesamt ] && { printf 'VORHER-LOG, darf nicht ueberschrieben werden\n' > $OUT/vorher.lrsx; mcopy -o -i $IMG $OUT/vorher.lrsx ::logger/$VORHER; }
  ELF=$OUT/gesamt.elf; [ $1 = crash ] && ELF=$OUT/crashinject.elf; [ $1 = haenger ] && ELF=$OUT/hanginject.elf
  export NM_FILE=$OUT/$1.nm; arm-none-eabi-nm $ELF > $NM_FILE
  SYMS="CYCLES RESTARTS STACK_USED_MAX STACK_FREE_MIN SDLOG_BYTES SDLOG_ERRORS SDLOG_MAX_MS CAN_SENT CAN_DROPPED CFG_WRITES ARENA_PEAK LAST_CRASH_KIND GNSS_ERRORS"
  POST=$(for s in $SYMS; do a=$(sym $s); [ -n "$a" ] && printf 'echo "SYM %s"\nsysbus ReadDoubleWord %s\n' $s $a; done)
  EXTRA="$CANHUB
$(sdcmds $IMG)
sensoren LoadFlight @$SIM/fluege_sensor/synthetisch_sensoren.csv
sysbus.usart1 CreateFileBackend @$OUT/$1.usart1 true
$([ $1 != gesamt ] && echo "include @$SIM/reset/reset.resc")
sysbus Unregister sysbus.usart3
machine LoadPlatformDescription @$SIM/gnss/gnss_ergaenzung.repl"
  # haenger: reset.resc bringt das Boot-Alias (Flash ab Adresse 0); ohne es setzt Renodes IWDG-Reset die CPU auf PC=0 ins Leere
  RUN="python \"import sys; sys.path.insert(0,'$R4/sim'); import gnss_check; gnss_check.lauf(monitor, '$SIM/gnss/fluege/synthetisch.csv', 60, 3.0)\""
  LIMIT=1500; run $1 0
  head -30 $OUT/$1.txt
  # Renode gibt Werte hexadezimal aus
  awk '/^SYM /{n=$2; getline; print n" "$1}' $OUT/$1.log | while read n v; do echo "$n=$((v))"; done | tee $OUT/$1.werte
  grep -E "^GNSS" $OUT/$1.log
  val() { grep "^$1=" $2 | cut -d= -f2; }
  W=$OUT/$1.werte
  starts=$(grep -c "LARUS-RS fw4 start" $OUT/$1.txt)
  if [ $1 = haenger ]; then
    # Endlosschleife ab Zyklus 600 ohne Watchdog-Bedienung: der IWDG muss neu starten
    grep -q HAENGER $OUT/$1.txt; chk "Haenger eingespeist" $?
    [ "$starts" -ge 2 ]; chk "IWDG startet nach Haenger neu ($starts Starts)" $?
    exit $FAIL
  fi
  [ $1 = gesamt ] && { [ "$starts" = 1 ]; chk "kein Watchdog-Reset im Normalbetrieb ($starts Start)" $?; }
  [ $1 = crash ] || { grep -q "ini angewendet" $OUT/$1.txt; chk "ini von SD angewendet" $?; }
  c=$(val CYCLES $W); [ "${c:-0}" -gt 3000 ]; chk "Zyklen laufen (${c:-0})" $?
  s=$(val SDLOG_BYTES $W); [ "${s:-0}" -gt 100000 ]; chk "Log waechst (${s:-0} Byte)" $?
  e=$(val SDLOG_ERRORS $W); [ "${e:-1}" = 0 ]; chk "keine Schreibfehler" $?
  k=$(val CAN_SENT $W); [ "${k:-0}" -gt 1000 ]; chk "CAN-Rahmen gesendet (${k:-0})" $?
  n=$(grep -c '^\$' $OUT/$1.usart1); [ "$n" -gt 500 ]; chk "NMEA auf USART1 ($n Zeilen)" $?
  mdir -/ -i $IMG :: | tee $OUT/$1.dir
  mkdir -p $OUT/logger_$1; mcopy -o -i $IMG '::logger/*' $OUT/logger_$1/
  if [ $1 = gesamt ]; then
    cmp $OUT/vorher.lrsx $OUT/logger_$1/$VORHER; chk "vorhandenes Log nicht ueberschrieben" $?
    test -s $OUT/logger_$1/${VORHER%.lrsx}_01.lrsx; chk "neues Log als ${VORHER%.lrsx}_01.lrsx" $?
    rm -f $OUT/logger_$1/$VORHER
  fi
  for f in $OUT/logger_$1/*; do echo "$f"; target/release/lrsx_check $f; done | tee $OUT/$1.lrsx.txt
  # JEDE Datei braucht Saetze und 0 fehlerhafte (vorher genuegte eine Zeile "fehlerhaft 0", auch von einer leeren Datei)
  awk '/^Saetze/{n++; if ($2 == 0 || $4 != 0) bad++} END{exit (n > 0 && bad == 0) ? 0 : 1}' $OUT/$1.lrsx.txt
  chk "jede Log-Datei hat Saetze, alle mit Original-CRC gueltig ($(grep -c '^Saetze' $OUT/$1.lrsx.txt) Dateien)" $?
  if [ $1 = crash ]; then mdir -i $IMG :: | grep -q -i CRASHD; chk "CRASHDUMP nach Neustart auf der Karte" $?; fi ;;
zyklus)
  # C++-Firmware (mit Haken) auf synthetischen Daten aufzeichnen, in fw4 wiedergeben, Ausgaben je Zyklus vergleichen
  SEK=${SEK:-150}
  cp sim/cpp_replay/cppR.elf $SIM/firmware/larus.elf; cp sim/cpp_replay/replay.py $SIM/
  cd $SIM
  sed -i 's/auswertung.installieren(monitor)/auswertung.installieren(monitor); import replay; replay.installieren(monitor)/; s/auswertung.bericht(monitor)/auswertung.bericht(monitor); import replay; replay.bericht()/' gesamt.resc
  sed -i "s|^RENODE=.*|RENODE=$RENODE|" lauf.sh
  bash sd/make_image.sh sd/sdkarte.img >/dev/null; bash ci/ereignis_symbole.sh >/dev/null; arm-none-eabi-nm firmware/larus.elf > symbole.nm   # ohne -C: replay.py braucht die Namen ohne Leerzeichen
  REPLAY_MODE=rec REPLAY_FILE=$OUT/cpp.rec LARUS_ELF=$SIM/firmware/larus.elf timeout 1500 bash lauf.sh cpprec $SEK "" fluege_sensor/synthetisch_sensoren.csv
  cp laeufe/cpprec.log $OUT/; ls -l $OUT/cpp.rec
  cd $R4
  ELF=$OUT/replay.elf; export NM_FILE=$OUT/replay.nm; arm-none-eabi-nm $ELF > $NM_FILE
  export REPLAY_MODE=play REPLAY_FILE=$OUT/cpp.rec UART_DIR=rs
  EXTRA="python \"import sys; sys.path.insert(0,'$R4/sim'); import replay_rs; replay_rs.installieren(monitor)\""
  POST="python \"import replay_rs; replay_rs.bericht()\"
$(for s in CYCLES STACK_USED_MAX; do printf 'echo "SYM %s"\nsysbus ReadDoubleWord %s\n' $s $(sym $s); done)"
  LIMIT=2400; run rsplay $((SEK+3))
  grep -E -A1 "^SYM|REPLAY" $OUT/rsplay.log
  python3 sim/svcmp.py $OUT/cpp.rec $OUT/cpp.rec.rs.play | tee $OUT/zyklus.txt
  z=$(grep -o 'Ausgabe: [0-9]* von [0-9]*' $OUT/zyklus.txt)
  d=$(echo "$z" | awk '{print $2}'); t=$(echo "$z" | awk '{print $4}')
  [ "${t:-0}" -gt 100 ] && [ "${d:-999999}" -le 1 ]; chk "Zyklus-Vergleich: ${d:-?} abweichende von ${t:-0}" $? ;;
*) echo "unbekannt: $1"; exit 2 ;;
esac
exit $FAIL
