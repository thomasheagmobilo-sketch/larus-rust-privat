#!/bin/sh
# laeuft in WSL: build.sh <sw_stm32> <Ausgabeordner>
set -e
SW=$1
OUT=$2
REF=$(dirname "$0")
INC=$OUT/inc
mkdir -p "$INC"

# Kennungen und CLIP aus den echten Quellen ziehen
grep -E '^#define +(SYSWIDECONFIG_ITEM_ID|CMD_(MEASURE|CALCULATE|TUNE|RESET))' "$SW/lib/Output_Formatter/CAN_output.h" > "$INC/can_ids.h"
sed -n '/^template <typename type> type CLIP/,/^}/p' "$SW/Core/Inc/embedded_math.h" > "$INC/clip.h"
sed -n 's/.*EXTERNAL_MAGNETOMETER_AVAILABLE *= *\(0x[0-9a-fA-F]*\).*/enum { EXTERNAL_MAGNETOMETER_AVAILABLE = \1 };/p' "$SW/lib/Output_Formatter/system_state.h" > "$INC/state_bits.h"

# Kopien, damit ihre Includes zuerst die Stubs finden (wie in den C++-Tests)
mkdir -p "$OUT/nmea_inc"
cp "$SW/Communication/CAN_listener.cpp" "$INC/"
cp "$SW/Communication/NMEA_listener.cpp" "$INC/can_ids.h" "$OUT/nmea_inc/"

# CAN_listener.cpp: jeder Firmware-Header wird zu firmware_stubs.h
for h in system_configuration FreeRTOS_wrapper common CAN_output communicator candriver CAN_distributor NMEA_format \
         watchdog_handler system_state uSD_handler signal_flight_event CAN_listener; do
  echo '#include "firmware_stubs.h"' > "$INC/$h.h"
done
g++ -std=gnu++14 -O1 -w -I"$REF" -I"$INC" -I"$SW" -I"$SW/lib/NAV_Algorithms" -o "$OUT/can_ref" "$REF/can_driver.cpp"

# NMEA_listener.cpp mit den Stubs des C++-Tests; davor nur die echten CAN-Kennungen
printf '#pragma once\n#include "lib/Output_Formatter/generic_CAN_driver.h"\n#include "can_ids.h"\nbool CAN_enqueue( const CANpacket & p, uint32_t wait);\n' > "$OUT/nmea_inc/generic_CAN_driver.h"
LIB=$SW/lib
g++ -std=gnu++14 -O1 -w -I"$OUT/nmea_inc" -I"$SW" -I"$SW/tests/nmea_listener/stubs" -I"$LIB/tests/stubs" \
  -I"$LIB/Generic_Algorithms" -I"$LIB/NAV_Algorithms" -I"$LIB/Output_Formatter" -I"$LIB/Persistent_Data" -I"$LIB/ARM_math" \
  -o "$OUT/nmea_ref" "$REF/nmea_driver.cpp" "$OUT/nmea_inc/NMEA_listener.cpp" \
  "$LIB/Output_Formatter/ascii_support.cpp" "$LIB/Output_Formatter/NMEA_format.cpp" -lm

"$OUT/can_ref" > "$OUT/can.txt"
"$OUT/nmea_ref" > "$OUT/nmea.txt"
rm -rf "$OUT/can_ref" "$OUT/nmea_ref" "$INC" "$OUT/nmea_inc"
