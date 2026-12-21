#!/bin/zsh
# .lrsx-Log + Absturzbericht auf der SD: fw4 (Feature logtest) schreibt im Renode ins Karten-Image; Vergleich mit dem Original-C++ (ref/log_ref, ref/crash_ref)
cd $(dirname $0)/..
export PATH=/opt/homebrew/bin:$HOME/.cargo/bin:/usr/bin:/bin:$PATH
S=${LARUS_BAU:-.}/larus/larus-fixes/sw_sensor/sw_stm32
(cd fw4 && nice cargo build -j 2 --release --features logtest -q 2>&1 | grep -E "^error" -A8)
nice cargo build -j 2 --release -q -p host --bin lrsx_check 2>&1 | grep -E "^error" -A8
clang++ -std=gnu++14 -O1 -w -I$S/lib/tests/stubs -I$S/lib/Persistent_Data -I$S/lib/Generic_Algorithms -I$S/lib/NAV_Algorithms ref/log_ref.cpp $S/lib/Persistent_Data/flexible_log_file.cpp $S/lib/Persistent_Data/CRC16_table.cpp -o ref/build/log_ref
clang++ -std=gnu++14 -O1 -w -I$S/lib/tests/stubs -I$S/lib/Output_Formatter ref/crash_ref.cpp $S/lib/Output_Formatter/ascii_support.cpp -o ref/build/crash_ref
ref/build/log_ref ref/build/log_cpp.lrsx; ref/build/crash_ref ref/build/crash_cpp.txt
cp sim/laeufe/sd1.img sim/laeufe/sdlog.img    # Karte mit logger/ und alten C++-Logs
cd sim
IMG=$PWD/laeufe/sdlog.img
EXTRA="include @${LARUS_BAU:-.}/renode_sim/larus/sd/stm32f4_sdio.cs
machine LoadPlatformDescription @${LARUS_BAU:-.}/renode_sim/larus/sd/sdio.repl
sdio SetImage \"$IMG\"
sdio InsertCard" ./lauf_rust.sh sdlog 6
cat laeufe/sdlog.usart6 | tr -d "\r" | grep LOGTEST
DEV=$(hdiutil attach -imagekey diskimage-class=CRawDiskImage -nobrowse -readonly $IMG 2>/dev/null | head -1 | awk "{print \$1}")
cp /Volumes/LARUSSD/logger/260101_120000.lrsx laeufe/log_rs.lrsx
cp /Volumes/LARUSSD/261220_113059.CRASHDUMP laeufe/crash_rs.txt
hdiutil detach $DEV >/dev/null 2>&1
cmp laeufe/log_rs.lrsx ../ref/build/log_cpp.lrsx && echo "OK  .lrsx-Datei von der SD == Original-C++-Satzfolge ($(wc -c < laeufe/log_rs.lrsx) Byte)"
cmp laeufe/crash_rs.txt ../ref/build/crash_cpp.txt && echo "OK  Absturzbericht == Original-Textformat ($(wc -c < laeufe/crash_rs.txt) Byte)"
../target/release/lrsx_check laeufe/log_rs.lrsx
