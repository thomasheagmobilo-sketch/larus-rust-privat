#!/bin/zsh
# baut die C++-Referenz (Original-Header aus larus-fixes, nur gelesen)
set -e
cd $(dirname $0)
S=${LARUS_SW:-$PWD/../../ref/sw_stm32}
mkdir -p build
rm -f build/eeprom_ref build/update_ref   # sonst liefe bei einem Baufehler die alte Referenz weiter
python3 gen_inc.py $S/Drivers/Custom/EEPROM_data_file_implementation.cpp build
clang++ -std=gnu++14 -O2 -w -I$S/lib/tests/stubs -I$S/lib/Persistent_Data -I$S/lib/Generic_Algorithms -I$S/lib/NAV_Algorithms -Ibuild eeprom_ref.cpp $S/lib/Persistent_Data/CRC16_table.cpp -o build/eeprom_ref
python3 gen_update_inc.py $S/Communication/uSD_helpers.cpp $S/Communication/uSD_handler.cpp $S/Communication/wlan_link_protocol.cpp build
clang++ -std=gnu++14 -O2 -w -Ibuild update_ref.cpp -o build/update_ref
