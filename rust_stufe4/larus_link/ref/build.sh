#!/bin/sh
# laeuft in WSL (von run.sh): build.sh <sw_stm32> <ref> <arbeitsordner>
set -e
S=$1; REF=$2; D=$3
rm -rf "$D/c"; mkdir -p "$D/c/link" "$D/c/linkinc" "$D/c/can" "$D/c/caninc"
cp "$S"/tests/wlan_link/stubs/* "$D/c/link/"
cp "$S"/tests/can_bridge/stubs/* "$D/c/can/"
cp "$S"/Communication/wlan_link_handler.cpp "$S"/Communication/wlan_link_protocol.cpp "$D/c/linkinc/"
cp "$S"/Communication/wlan_link_handler.h "$S"/Communication/wlan_link_protocol.h "$S"/Communication/fatfs_access.h "$D/c/linkinc/"
cp "$S"/Communication/CAN_bridge.cpp "$S"/Communication/CAN_bridge.h "$S"/Communication/wlan_link_protocol.h "$D/c/caninc/"

# die Stubs des Originaltests, aber mit eigener Karte, eigenem Mikrofon und der echten CAN-Bruecke
F="$D/c/link/firmware_stubs.h"
sed -i -e '/^inline FRESULT f_/d' -e '/^inline bool sd_card_has_room/d' -e '/^inline int microphone_get_state/d' \
  -e '/^inline bool microphone_get_latest/d' -e '/^inline uint32_t can_bridge_exchange/d' \
  -e '/^inline void can_bridge_check_idle/d' \
  -e 's/^#define GIT_TAG_INFO .*/#define GIT_TAG_INFO "v1.2.3-45-gabcdef0123456789abcdef"/' \
  -e 's/^typedef uint64_t FSIZE_t;/typedef uint32_t FSIZE_t; \/\/ _FS_EXFAT 0/' \
  -e 's/^struct DIR .*/struct DIR { char prefix[16]; char last[256]; };/' "$F"
cat >> "$F" <<'END'
FRESULT f_mkdir (const char *);
FRESULT f_mkfs (const char *, uint8_t, DWORD, void *, UINT);
FRESULT f_mount (FATFS *, const char *, uint8_t);
FRESULT f_opendir (DIR *, const char *);
FRESULT f_closedir (DIR *);
FRESULT f_readdir (DIR *, FILINFO *);
FRESULT f_getfree (const char *, DWORD *, FATFS **);
bool sd_card_has_room_for_logging (void);
int microphone_get_state (void);
bool microphone_get_latest (microphone_record_t &);
uint32_t can_bridge_exchange (const uint8_t *, uint32_t, uint8_t *, uint32_t);
bool can_bridge_check_idle (void);
END

CXX="g++ -std=gnu++17 -O1 -w"
for f in "$D/c/linkinc/wlan_link_handler.cpp" "$D/c/linkinc/wlan_link_protocol.cpp" "$REF/driver.cpp"; do
  $CXX -I"$D/c/link" -I"$D/c/linkinc" -c "$f" -o "$D/c/$(basename "$f" .cpp).o"
done
for f in "$D/c/caninc/CAN_bridge.cpp" "$REF/can_side.cpp"; do
  $CXX -DxTaskGetTickCount=cb_tick -Ddelay=cb_delay -I"$D/c/can" -I"$D/c/caninc" -I"$S/lib/Output_Formatter" \
    -idirafter "$D/c/link" -c "$f" -o "$D/c/$(basename "$f" .cpp).o"
done
g++ "$D"/c/*.o -o "$D/c/ref"
"$D/c/ref" "$D/script.txt" > "$D/cpp.txt"
wc -l "$D/script.txt" "$D/rust.txt" "$D/cpp.txt"
printf 'Folgen %s, Anfragen %s, Antworten %s, CAN-Frames gesendet %s\n' "$(grep -c '^N ' "$D/cpp.txt")" \
  "$(grep -c '^F ' "$D/script.txt")" "$(grep -c '^R ' "$D/cpp.txt")" "$(grep -c '^T ' "$D/cpp.txt")"
if cmp "$D/rust.txt" "$D/cpp.txt"; then echo "GLEICH"; else diff "$D/rust.txt" "$D/cpp.txt" | head -20 | cut -c1-200; exit 1; fi
