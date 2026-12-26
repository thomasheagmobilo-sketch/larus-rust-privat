#!/bin/bash
# Renode-Laeufe fuer fw4. Aufruf aus rust_stufe4: SIM=<larus-sim-privat> RENODE=<renode> ci/renode.sh can|nmea|cfg|flash|log|update|gesamt|crash|haenger|stoerung|zyklus
# Langsamer Rechner: LIMIT=<Sekunden je Renode-Lauf>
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
  # stdin offen halten: an /dev/null (EOF) stuerzt Renodes Konsole in langen Laeufen ab (SemaphoreFullException), wie in lauf.sh
  rm -f $OUT/$n.in; mkfifo $OUT/$n.in
  timeout ${LIMIT:-900} $RENODE --disable-xwt --console $OUT/$n.resc 0<> $OUT/$n.in 2>&1 | sed 's/\x1b\[[0-9;]*m//g' | tr -d '\r' | grep -v -E '^\s*$|WARNING' > $OUT/$n.log
  rm -f $OUT/$n.in
  if grep -q 'Unhandled exception' $OUT/$n.log; then chk "Renode ohne Absturz ($n)" 1; fi
  if [ -f $OUT/$n.usart6 ]; then tr -d '\r' < $OUT/$n.usart6 > $OUT/$n.txt; else : > $OUT/$n.txt; fi
}
sdcard() { bash $SIM/sd/make_image.sh $1 >/dev/null; }   # frisches FAT-Image mit logger/
sdcmds() { printf 'include @%s/sd/stm32f4_sdio.cs\nmachine LoadPlatformDescription @%s/sd/sdio.repl\nsdio SetImage "%s"\nsdio InsertCard' $SIM $SIM $1; }
# jede Log-Datei Satz fuer Satz: Saetze vorhanden, keiner fehlerhaft, bis zum letzten Wort gelesen; mindestens $2 Dateien
# $3: so viele Dateien duerfen mit einem abgeschnittenen letzten Satz enden (Schreiben scheiterte mittendrin). lrsx_check bricht beim ersten
# falschen CRC ab; "1 fehlerhaft" und Lesen ueber das Ende hinaus heisst deshalb: alle Saetze davor sind gueltig.
lrsx_pruefen() {
  for f in $OUT/logger_$1/*; do echo "$f"; target/release/lrsx_check $f; done | tee $OUT/$1.lrsx.txt
  awk -v soll=$2 -v schnitt=${3:-0} '/^Saetze/{n++; if ($2 > 1 && $4 == 1 && $7 > $9) cut++; else if ($2 == 0 || $4 != 0 || $7 == 0 || $7 != $9) bad++} END{exit (n >= soll && bad == 0 && cut+0 <= schnitt) ? 0 : 1}' $OUT/$1.lrsx.txt
  local r=$?   # vor $(...) sichern: sonst zaehlt der Ausgang von grep
  chk "jede Log-Datei hat Saetze, alle mit Original-CRC gueltig, vollstaendig gelesen ($(grep -c '^Saetze' $OUT/$1.lrsx.txt) Dateien, hoechstens ${3:-0} mit abgeschnittenem Ende)" $r
}
# Absturzbericht auf der Karte: Quelle, Programmstelle ungleich 0, dazu die Messwerte (.f34, 66 Worte)
bericht_pruefen() {
  rm -rf $OUT/bericht_$1; mkdir -p $OUT/bericht_$1; mcopy -o -i $IMG "::*.CRASHDUMP" "::*.f34" $OUT/bericht_$1/
  cat $OUT/bericht_$1/*.CRASHDUMP | tr -d "\r" | tee $OUT/$1.bericht | head -16
  grep -q "^$2 Line:" $OUT/$1.bericht && grep -q "^PC:       08" $OUT/$1.bericht; chk "CRASHDUMP auf der Karte: $2 mit Programmstelle" $?
  [ "$(cat $OUT/bericht_$1/*.f34 | wc -c)" = 264 ]; chk "Messwerte zum Absturz (.f34)" $?
}
CANHUB='emulation CreateCANHub "canHub"
connector Connect sysbus.can1 canHub
connector Connect sysbus.can2 canHub'

case $1 in
can)
  ELF=$OUT/cantest.elf; EXTRA="$CANHUB"; run can 2
  cargo build -j 4 --release -q -p host --bin can_fix
  grep '^TX' $OUT/can.txt | sed 's/^TX //' > $OUT/can_tx.txt; grep '^RX' $OUT/can.txt | sed 's/^RX //' > $OUT/can_rx.txt
  target/release/can_fix | tr -d '\r' > $OUT/can_host.txt
  test -s $OUT/can_tx.txt && cmp $OUT/can_tx.txt $OUT/can_host.txt; r=$?
  chk "CAN: Firmware-Rahmen == Host-Rahmen ($(wc -l < $OUT/can_tx.txt))" $r
  cmp $OUT/can_tx.txt $OUT/can_rx.txt; chk "CAN: unveraendert ueber den Hub empfangen" $? ;;
nmea)
  ELF=$OUT/nmeatest.elf; run nmea 20
  cargo build -j 4 --release -q -p host --bin nmea_cmp
  grep '^\$' $OUT/nmea.txt > $OUT/nmea_fw.txt; target/release/nmea_cmp | tr -d '\r' | grep '^\$' > $OUT/nmea_host.txt
  grep -q "NMEATEST FERTIG" $OUT/nmea.txt && cmp $OUT/nmea_fw.txt $OUT/nmea_host.txt; r=$?
  chk "NMEA: Firmware == Host ($(wc -l < $OUT/nmea_fw.txt) Zeilen)" $r ;;
cfg)
  IMG=$OUT/sdcfg.img; sdcard $IMG; mdel -i $IMG ::larus_sensor_config.ini
  ELF=$OUT/cfgtest.elf; EXTRA="$(sdcmds $IMG)"; run cfg 10
  cat $OUT/cfg.txt; grep -q "CFGTEST OK" $OUT/cfg.txt; chk "Konfig: EEPROM + ini von SD" $? ;;
flash)
  ELF=$OUT/flashtest.elf; run flash ${FLASHZEIT:-60}
  cat $OUT/flash.txt; grep -q "FLASHTEST OK" $OUT/flash.txt; chk "Flash: Zwischenablage, altes Format, Schreiben, Seitenwechsel, Neustart" $? ;;
update)
  # ganzer Weg: neueres Image auf der Karte -> Zwischenablage -> Neustart -> Kopierroutine aus scripts/ des Originals -> neue Version;
  # daneben eine beschaedigte Datei mit hoeherer Version: die darf nur beiseite gelegt werden (eigener Lauf)
  cargo build -j 4 --release -q -p host --bin pack_image
  C=${COPY_ELF:-$R4/../ref/sw_stm32/scripts/copy_stm32f407_1m-806.elf}
  target/release/pack_image $C $OUT/updatetest.elf - $OUT/upd_neu.bin; chk "Image gebaut" $?
  target/release/pack_image $C $OUT/updatetest.elf 201.0.0.0 $OUT/upd_kaputt.bin; printf X | dd of=$OUT/upd_kaputt.bin bs=1 seek=70000 conv=notrunc 2>/dev/null
  ELF=$OUT/gesamt.elf
  IMG=$OUT/sdupd.img; sdcard $IMG; mcopy -o -i $IMG $OUT/upd_neu.bin ::upd_neu.bin
  EXTRA="$(sdcmds $IMG)
include @$SIM/reset/reset.resc"; run update 12
  cat $OUT/update.txt; T=$OUT/update.txt
  [ "$(grep -c "Update bereit" $T)" = 1 ] && [ "$(grep -c "Update: Kopierroutine" $T)" = 1 ]; chk "einmal bereitgelegt, einmal kopiert" $?
  [ "$(grep -c "fw4 start" $T)" = 3 ] && [ "$(grep -c "NEUE VERSION" $T)" = 1 ]; chk "danach laeuft die neue Version ohne weiteren Neustart" $?
  mdir -b -i $IMG :: > $OUT/update.dir; cat $OUT/update.dir
  ! grep -qi upd_neu $OUT/update.dir; chk "installiertes Image von der Karte entfernt" $?
  grep -qi "\.REBOOT" $OUT/update.dir; chk "REBOOT-Bericht auf der Karte" $?
  IMG=$OUT/sdupk.img; sdcard $IMG; mcopy -o -i $IMG $OUT/upd_kaputt.bin ::upd_kaputt.bin
  EXTRA="$(sdcmds $IMG)
include @$SIM/reset/reset.resc"; run update_kaputt 8
  T=$OUT/update_kaputt.txt; cat $T
  [ "$(grep -c "fw4 start" $T)" = 1 ] && ! grep -q "Update" $T; chk "beschaedigtes Image: kein Neustart, alte Version laeuft" $?
  mdir -b -i $IMG :: | grep -qi "upd_kaputt.bin.bad"; chk "beschaedigtes Image beiseite gelegt" $? ;;
log)
  S=$R4/../ref/sw_stm32; B=$R4/ref/build; mkdir -p $B
  g++ -std=gnu++14 -O1 -w -I$S/lib/tests/stubs -I$S/lib/Persistent_Data -I$S/lib/Generic_Algorithms -I$S/lib/NAV_Algorithms ref/log_ref.cpp $S/lib/Persistent_Data/flexible_log_file.cpp $S/lib/Persistent_Data/CRC16_table.cpp -o $B/log_ref
  g++ -std=gnu++14 -O1 -w -I$S/lib/tests/stubs -I$S/lib/Output_Formatter ref/crash_ref.cpp $S/lib/Output_Formatter/ascii_support.cpp -o $B/crash_ref
  V=fw4-$(sed -n 's/^version = "\(.*\)"/\1/p' fw4/Cargo.toml | head -1)
  $B/log_ref $B/log_cpp.lrsx $V && $B/crash_ref $B/crash_cpp.txt $V; chk "C++-Referenzdateien erzeugt ($V)" $?
  IMG=$OUT/sdlog.img; sdcard $IMG
  ELF=$OUT/logtest.elf; EXTRA="$(sdcmds $IMG)"; run log 10
  grep LOGTEST $OUT/log.txt
  mcopy -o -i $IMG ::logger/260101_120000.lrsx $OUT/log_rs.lrsx; mcopy -o -i $IMG ::261220_113059.CRASHDUMP $OUT/crash_rs.txt
  cmp $OUT/log_rs.lrsx $B/log_cpp.lrsx; chk ".lrsx == Original-C++" $?
  cmp $OUT/crash_rs.txt $B/crash_cpp.txt; chk "Absturzbericht == Original-Textformat" $? ;;
gesamt|crash|haenger|stoerung|langsam|karte)
  cargo build -j 4 --release -q -p host --bin lrsx_check
  IMG=$OUT/sd_$1.img; sdcard $IMG
  printf 'Vario_TC = 3\r\n' > $OUT/t.ini; mcopy -o -i $IMG $OUT/t.ini ::larus_sensor_config.ini
  # vorhandenes Log mit dem Namen, den die Firmware beim ersten Fix waehlt (synthetischer Flug 20.06.26 10:00:00): darf nicht ueberschrieben werden
  VORHER=260620_100000.lrsx
  if [ $1 = stoerung ]; then
    # Flugzeit s: Ausfaelle einspeisen, dazwischen Werte ablesen ("SYM name" + Wert)
    rd() { printf '%s:echo "SYM %s";%s:sysbus ReadDoubleWord %s;' $1 $2 $1 $3; }
    E=$OUT/gesamt.elf; ELF=$E; C=$(sym coordinates); ST=$(sym system_state); CY=$(sym CYCLES)
    # 5 s: ein Stoerbyte vor dem GNSS-Rahmen; MS5611 fehlt beim Start und kommt bei 12 s; 14-16 s Pitot-Fehler;
    # 20-24 s IMU-Ausfall; 30-33 s kein Fix (im Startlauf, also mit Geschwindigkeit)
    export EREIGNISSE="5:sysbus.usart3 WriteChar 0x55;$(rd 11 ZYKLEN_OHNE_MS $CY)$(rd 11 STATUS_OHNE_MS $ST)12:sensoren Ms5611Present true;$(rd 14 STATUS_MIT_MS $ST)14:sensoren PitotValid false;$(rd 14.2 STATUS_PITOT_200MS $ST)$(rd 15.8 STATUS_PITOT_AUS $ST)16:sensoren PitotValid true;$(rd 17 STATUS_PITOT_AN $ST)20:sensoren MtiPresent false;24:sensoren MtiPresent true;$(rd 29.5 STATUS_SPAET $ST)$(rd 29.8 VN_FIX $((C+20)))$(rd 29.8 VE_FIX $((C+24)))30:fixoff;$(rd 32 VN_KEIN_FIX $((C+20)))$(rd 32 VE_KEIN_FIX $((C+24)))$(rd 32 HOEHE_KEIN_FIX $((C+16)))33:fixon;40:sdio RemoveCard;43:sdio InsertCard"
  fi
  [ $1 = gesamt ] && { printf 'VORHER-LOG, darf nicht ueberschrieben werden\n' > $OUT/vorher.lrsx; mcopy -o -i $IMG $OUT/vorher.lrsx ::logger/$VORHER; }
  # Der simulierte Empfaenger sendet erst 3 s nach dem Start; bis dahin laeuft die 250-ms-Frist zu Recht ab. Stand nach 1 s Flug festhalten.
  [ $1 = gesamt -o $1 = langsam ] && { ELF=$OUT/gesamt.elf; [ $1 = langsam ] && ELF=$OUT/slowcard.elf; export EREIGNISSE="1:echo \"SYM GNSS_TIMEOUTS_VORLAUF\";1:sysbus ReadDoubleWord $(sym GNSS_TIMEOUTS)"; }
  ELF=$OUT/gesamt.elf; [ $1 = crash ] && ELF=$OUT/crashinject.elf; [ $1 = haenger ] && ELF=$OUT/hanginject.elf; [ $1 = langsam ] && ELF=$OUT/slowcard.elf; [ $1 = karte ] && ELF=$OUT/cardfail.elf
  export NM_FILE=$OUT/$1.nm; arm-none-eabi-nm $ELF > $NM_FILE
  SYMS="CYCLES RESTARTS STACK_USED_MAX STACK_FREE_MIN SDLOG_BYTES SDLOG_ERRORS SDLOG_SAVED SDLOG_MAX_MS CAN_SENT CAN_DROPPED CAN_QUEUE_PEAK CAN_BUS_ERRORS NMEA_BUSY COMPASS_CALCULATIONS CFG_WRITES CFG_WRITE_ERRORS ARENA_PEAK LAST_CRASH_KIND GNSS_ERRORS GNSS_TIMEOUTS SDLOG_FILES SD_RETRIES CYCLES_NESTED IMU_MISSED SDLOG_OVERRUNS SDLOG_RING_PEAK"
  POST=$(for s in $SYMS; do a=$(sym $s); [ -n "$a" ] && printf 'echo "SYM %s"\nsysbus ReadDoubleWord %s\n' $s $a; done; printf 'echo "SYM GPIOD_ODR"\nsysbus ReadDoubleWord 0x40020C14\n')
  EXTRA="$CANHUB
$(sdcmds $IMG)
sensoren LoadFlight @$SIM/fluege_sensor/synthetisch_sensoren.csv
sysbus.usart1 CreateFileBackend @$OUT/$1.usart1 true
sysbus.usart2 CreateFileBackend @$OUT/$1.usart2 true
$([ $1 = stoerung ] && echo 'sensoren Ms5611Present false')
$([ $1 = crash -o $1 = haenger ] && echo "include @$SIM/reset/reset.resc")
sysbus Unregister sysbus.usart3
machine LoadPlatformDescription @$SIM/gnss/gnss_ergaenzung.repl"
  # haenger: reset.resc bringt das Boot-Alias (Flash ab Adresse 0); ohne es setzt Renodes IWDG-Reset die CPU auf PC=0 ins Leere
  RUN="python \"import sys; sys.path.insert(0,'$R4/sim'); import gnss_check; gnss_check.lauf(monitor, '$SIM/gnss/fluege/synthetisch.csv', ${FLUG:-60}, 3.0)\""
  LIMIT=${LIMIT:-1500}; run $1 0
  head -30 $OUT/$1.txt
  # Renode gibt Werte hexadezimal aus
  grep -v '^EREIGNIS' $OUT/$1.log | awk '/^SYM /{n=$2; getline; print n" "$1}' | while read n v; do echo "$n=$((v))"; done | tee $OUT/$1.werte
  grep -E "^GNSS" $OUT/$1.log
  val() { grep "^$1=" $2 | cut -d= -f2; }
  W=$OUT/$1.werte
  starts=$(grep -c "LARUS-RS fw4 start" $OUT/$1.txt)
  if [ $1 = haenger ]; then
    # Endlosschleife ab Zyklus 600 ohne Watchdog-Bedienung: der Waechter im SysTick meldet sie nach 2 s und startet neu, der IWDG bleibt Reserve
    grep -q HAENGER $OUT/$1.txt; chk "Haenger eingespeist" $?
    [ "$starts" = 2 ]; chk "genau ein Neustart nach dem Haenger ($starts Starts)" $?
    grep -q "ABSTURZBERICHT kind=00000003" $OUT/$1.txt; chk "Haenger als Bericht mit Programmstelle gemeldet" $?
    bericht_pruefen $1 WATCHDOG
    exit $FAIL
  fi
  if [ $1 = stoerung ]; then
    # ein fehlender Messwert (Renode vorzeitig beendet) ist ein Fehler und darf keine Pruefung ueberspringen
    for z in ZYKLEN_OHNE_MS STATUS_OHNE_MS STATUS_MIT_MS STATUS_PITOT_200MS STATUS_PITOT_AUS STATUS_PITOT_AN STATUS_SPAET VN_FIX VE_FIX VN_KEIN_FIX VE_KEIN_FIX HOEHE_KEIN_FIX GNSS_ERRORS SDLOG_FILES SDLOG_BYTES; do
      [ -n "$(val $z $W)" ] || { chk "Messwert $z vorhanden" 1; echo "$z=0" >> $W; }
    done
    bit() { [ $(( $(val $1 $W) & $2 )) -ne 0 ]; }
    # Ohne Boot-Alias bleibt die CPU nach einem Reset stehen, $starts bleibt dann 1: deshalb auch Zyklen und Ausgaenge am Ende ansehen
    c=$(val CYCLES $W); o=$(val GPIOD_ODR $W)
    [ "$starts" = 1 ] && [ "${c:-0}" -gt 5000 ] && [ $((${o:-0} >> 15 & 1)) = 1 ]; chk "kein Neustart, laeuft bis zum Ende ($starts Start, ${c:-0} Zyklen, PD15 = $((${o:-0} >> 15 & 1)))" $?
    c=$(val ZYKLEN_OHNE_MS $W); [ "${c:-0}" -gt 900 ]; chk "ohne MS5611 laeuft alles weiter (${c:-0} Zyklen bei 14 s)" $?
    ! bit STATUS_OHNE_MS 0x80 && bit STATUS_MIT_MS 0x80; chk "MS5611 wird nach dem Ausfall im Betrieb wieder aufgenommen" $?
    bit STATUS_PITOT_200MS 0x200; chk "Pitot: 200 ms Stoerung gelten noch nicht als Ausfall" $?
    ! bit STATUS_PITOT_AUS 0x200 && bit STATUS_PITOT_AN 0x200; chk "Pitot: Ausfall gemeldet und behoben" $?
    bit STATUS_SPAET 0x10; chk "IMU nach dem Ausfall wieder da" $?
    r=$(val RESTARTS $W); [ "${r:-0}" -ge 2 ]; chk "IMU-Ausfall fand statt (${r:-0} Anlaeufe)" $?
    # ohne IMU: zwei RMC-Zeilen ohne PLARV dazwischen (C++ sendet Position und Spannung weiter)
    tr -d '\r' < $OUT/$1.usart1 | awk -F, '/^\$GPRMC/{if (r && !v) ok=1; r=1; v=0} /^\$PLARV/{v=1} END{exit !ok}'; chk "NMEA-Position laeuft ohne IMU weiter" $?
    g=$(val GNSS_ERRORS $W); [ "${g:-99}" -ge 1 ] && [ "$g" -le 2 ]; chk "GNSS richtet sich nach einem Stoerbyte wieder aus (${g:-?} Fehler)" $?
    [ $(( $(val VN_FIX $W) | $(val VE_FIX $W) )) -ne 0 ]; chk "mit Fix Geschwindigkeit ungleich 0" $?
    [ $(( ($(val VN_KEIN_FIX $W) | $(val VE_KEIN_FIX $W) | $(val HOEHE_KEIN_FIX $W)) & 0x7fffffff )) -eq 0 ]; chk "ohne Fix Geschwindigkeit und Hoehe 0 (report_dead_GNSS)" $?
    # Karte bei 40 s gezogen, bei 43 s wieder da: Log geht in einer neuen Datei weiter, beide Dateien sind lesbar
    n=$(val SDLOG_FILES $W); [ "${n:-0}" -ge 2 ]; chk "nach Kartenausfall neue Log-Datei (${n:-0} Dateien)" $?
    n=$(val SDLOG_BYTES $W); [ "${n:-0}" -gt 20000 ]; chk "neue Datei waechst (${n:-0} Byte)" $?
    rm -rf $OUT/logger_$1; mkdir -p $OUT/logger_$1; mcopy -o -i $IMG '::logger/*' $OUT/logger_$1/
    lrsx_pruefen $1 2
    exit $FAIL
  fi
  if [ $1 = karte ]; then
    # jedes Schreiben scheitert, bis die Karte neu angemeldet ist: Datei schliessen, neue beginnen, Messung laeuft weiter
    [ "$starts" = 1 ]; chk "kein Neustart ($starts Start)" $?
    n=$(val SD_RETRIES $W); [ "${n:-0}" -ge 1 ]; chk "Schreibfehler eingespeist (${n:-0} Wiederholungen)" $?
    n=$(val SDLOG_ERRORS $W); [ "${n:-0}" = 1 ]; chk "genau ein Logfehler (${n:-?})" $?
    n=$(val SDLOG_SAVED $W); [ "${n:-0}" = 1 ]; chk "alte Datei nach dem Fehler geschlossen (${n:-?})" $?
    n=$(val SDLOG_FILES $W); [ "${n:-0}" = 2 ]; chk "Log geht in einer neuen Datei weiter (${n:-?} Dateien)" $?
    c=$(val CYCLES $W); [ "${c:-0}" -ge 6100 ]; chk "Messung laeuft durch (${c:-0} Zyklen)" $?
    n=$(val IMU_MISSED $W); [ "${n:-99}" -le 20 ]; chk "hoechstens 20 IMU-Daten verpasst (${n:-?})" $?
    rm -rf $OUT/logger_$1; mkdir -p $OUT/logger_$1; mcopy -o -i $IMG '::logger/*' $OUT/logger_$1/; ls -l $OUT/logger_$1
    lrsx_pruefen $1 2 1
    exit $FAIL
  fi
  [ $1 = gesamt ] && { [ "$starts" = 1 ]; chk "kein Watchdog-Reset im Normalbetrieb ($starts Start)" $?; }
  [ $1 = crash ] || { grep -q "ini angewendet" $OUT/$1.txt; chk "ini von SD angewendet" $?; }
  # 63 s Laufzeit: ohne Neustart gut 6200 Zyklen, mit einem Absturz nach 600 Zyklen entsprechend weniger
  min=6100; [ $1 = crash ] && min=5000
  c=$(val CYCLES $W); [ "${c:-0}" -ge $min ]; chk "Zyklen laufen (${c:-0}, mindestens $min)" $?
  grep -q '^GNSS_VERGLEICH OK' $OUT/$1.log; chk "GNSS-Werte im Speicher == eingespeiste Flugdaten" $?
  r=$(val RESTARTS $W); [ "${r:-0}" = 1 ]; chk "kein IMU-Ausfall (${r:-?} Anlauf)" $?
  for z in CAN_BUS_ERRORS GNSS_ERRORS CFG_WRITE_ERRORS SD_RETRIES SDLOG_OVERRUNS IMU_MISSED; do k=$(val $z $W); [ "${k:-1}" = 0 ]; chk "$z = ${k:-?}" $?; done
  # nur vor dem ersten Rahmen (hoechstens 3 s / 250 ms), danach keine einzige; nach einem Absturz zaehlt der Neustart von 0
  k=$(val GNSS_TIMEOUTS $W); v=0; [ $1 != crash ] && v=$(val GNSS_TIMEOUTS_VORLAUF $W)
  [ -n "$k" ] && [ "$k" = "$v" ] && [ "$v" -le 12 ]; chk "GNSS_TIMEOUTS nach dem ersten Rahmen: $(( ${k:-99} - ${v:-0} )) (vorher ${v:-?})" $?
  s=$(val SDLOG_BYTES $W); [ "${s:-0}" -gt 300000 ]; chk "Log waechst (${s:-0} Byte)" $?
  e=$(val SDLOG_ERRORS $W); [ "${e:-1}" = 0 ]; chk "keine Schreibfehler" $?
  k=$(val CAN_SENT $W); [ "${k:-0}" -gt 8000 ]; chk "CAN-Rahmen gesendet (${k:-0})" $?
  # GPS_RESETN (PD15) muss auf 1 stehen, sonst sendet der echte Empfaenger nie (GPIOD_ODR)
  k=$(val GPIOD_ODR $W); [ -n "$k" ] && [ $((k >> 15 & 1)) = 1 ]; chk "GNSS-Empfaenger nicht im Reset (PD15 = 1)" $?
  k=$(val CAN_DROPPED $W); [ "${k:-1}" = 0 ]; chk "kein CAN-Rahmen verworfen" $?
  k=$(val NMEA_BUSY $W); [ "${k:-1}" = 0 ]; chk "kein NMEA-Block ausgefallen" $?
  cmp $OUT/$1.usart1 $OUT/$1.usart2; chk "USART2 sendet dasselbe wie USART1" $?
  for z in GPRMC GPGGA PLARA PLARB PLARD PLARF PLARV PLARW; do grep -q "^.$z," $OUT/$1.usart1; chk "Zeile $z vorhanden" $?; done
  n=$(grep -c '^\$' $OUT/$1.usart1); [ "$n" -gt 900 ]; chk "NMEA auf USART1 ($n Zeilen)" $?
  mdir -/ -i $IMG :: | tee $OUT/$1.dir
  mkdir -p $OUT/logger_$1; mcopy -o -i $IMG '::logger/*' $OUT/logger_$1/
  if [ $1 = gesamt ]; then
    cmp $OUT/vorher.lrsx $OUT/logger_$1/$VORHER; chk "vorhandenes Log nicht ueberschrieben" $?
    test -s $OUT/logger_$1/${VORHER%.lrsx}_01.lrsx; chk "neues Log als ${VORHER%.lrsx}_01.lrsx" $?
    rm -f $OUT/logger_$1/$VORHER
  fi
  lrsx_pruefen $1 1
  if [ $1 = langsam ]; then
    # Karte haelt jeden 100. Block 300 ms fest: die Messung laeuft waehrenddessen weiter und kein Log-Satz fehlt
    m=$(val SDLOG_MAX_MS $W); [ "${m:-0}" -ge 300 ]; chk "langsame Karte eingespeist (laengster Zugriff ${m:-?} ms)" $?
    k=$(val CYCLES_NESTED $W); [ "${k:-0}" -ge 30 ]; chk "Messzyklen waehrend der Kartenzugriffe (${k:-?})" $?
    k=$(val SDLOG_RING_PEAK $W); [ "${k:-0}" -ge 400 ]; chk "Zwischenspeicher wurde gebraucht (${k:-?} von 4096 Worten)" $?
  fi
  [ $1 = crash ] && bericht_pruefen $1 HardFault
  exit $FAIL ;;
zyklus)
  # C++-Firmware (mit Haken) auf synthetischen Daten aufzeichnen, in fw4 wiedergeben, Ausgaben je Zyklus vergleichen
  # synthetischer Flug: Schlepp bis 198 s, Freiflug ab 203 s, Kreisen ab 299 s, Landung 992 s. 600 s decken Schlepp, Geradeausflug,
  # gut 200 s Kreisen (Windschaetzung, Kompasseichung) und Abgleiten ab; die Landung braucht SEK=1010 (Handstart des Workflows)
  SEK=${SEK:-600}
  cp sim/cpp_replay/cppR.elf $SIM/firmware/larus.elf; cp sim/cpp_replay/replay.py $SIM/
  cd $SIM
  sed -i 's/auswertung.installieren(monitor)/auswertung.installieren(monitor); import replay; replay.installieren(monitor)/; s/auswertung.bericht(monitor)/auswertung.bericht(monitor); import replay; replay.bericht()/' gesamt.resc
  sed -i "s|^RENODE=.*|RENODE=$RENODE|" lauf.sh
  bash sd/make_image.sh sd/sdkarte.img >/dev/null; bash ci/ereignis_symbole.sh >/dev/null; arm-none-eabi-nm firmware/larus.elf > symbole.nm   # ohne -C: replay.py braucht die Namen ohne Leerzeichen
  REPLAY_MODE=rec REPLAY_FILE=$OUT/cpp.rec LARUS_ELF=$SIM/firmware/larus.elf timeout 2400 bash lauf.sh cpprec $SEK "" fluege_sensor/synthetisch_sensoren.csv; rc=$?
  # eine abgelaufene Frist sieht sonst nur wie "zu wenige Zyklen" aus
  chk "C++-Aufzeichnung in der Frist (Ausgang $rc, ${SECONDS} s)" $rc
  cp laeufe/cpprec.log $OUT/; ls -l $OUT/cpp.rec
  sed -n 's/^REPLAY zyklen/::notice title=Aufzeichnung::&/p' $OUT/cpprec.log   # als Anmerkung des Laufs auch ohne Anmeldung lesbar
  cd $R4
  ELF=$OUT/replay.elf; export NM_FILE=$OUT/replay.nm; arm-none-eabi-nm $ELF > $NM_FILE
  export REPLAY_MODE=play REPLAY_FILE=$OUT/cpp.rec UART_DIR=rs
  EXTRA="python \"import sys; sys.path.insert(0,'$R4/sim'); import replay_rs; replay_rs.installieren(monitor)\""
  POST="python \"import replay_rs; replay_rs.bericht()\"
$(for s in CYCLES STACK_USED_MAX; do printf 'echo "SYM %s"\nsysbus ReadDoubleWord %s\n' $s $(sym $s); done)"
  T0=$SECONDS; LIMIT=2400; run rsplay $((SEK+3)); d=$((SECONDS-T0))
  [ $d -lt $LIMIT ]; chk "Rust-Wiedergabe in der Frist ($d s)" $?
  grep -E -A1 "^SYM|REPLAY" $OUT/rsplay.log
  streng="--mindestens $((SEK * 100 - 100))"; [ $SEK -ge 400 ] && streng="$streng --kreisflug"
  python3 sim/svcmp.py $OUT/cpp.rec $OUT/cpp.rec.rs.play $streng > $OUT/zyklus.txt; e=$?; cat $OUT/zyklus.txt
  z=$(grep -o 'Ausgabe: [0-9]* von [0-9]*' $OUT/zyklus.txt)
  d=$(echo "$z" | awk '{print $2}'); t=$(echo "$z" | awk '{print $4}')
  chk "Zyklus-Vergleich: ${d:-?} abweichende von ${t:-0}, $(tail -1 $OUT/zyklus.txt)" $e ;;
*) echo "unbekannt: $1"; exit 2 ;;
esac
exit $FAIL
