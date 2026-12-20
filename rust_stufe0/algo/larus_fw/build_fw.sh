#!/bin/zsh
# Baut die Firmware-Staticlib und isoliert sie:
#  - compiler_builtins-Objekte (Soft-Double, memcpy, sinf/cosf ...) werden NICHT mitgenommen: libgcc/Newlib der Firmware liefern sie
#    (sonst ueberschreiben sie im C++-Link die Newlib-Funktionen sinf/cosf/powf/memcpy - das aendert das Verhalten des C++-Codes)
#  - nur die larus_*-Symbole bleiben global
# Aufruf: cd algo && zsh larus_fw/build_fw.sh [Features]   -> target/larus_rs.o
export PATH=/Volumes/Arbeit/bau/larus/tc/arm-gnu-toolchain-14.3.rel1-darwin-arm64-arm-none-eabi/bin:/opt/homebrew/bin:$HOME/.cargo/bin:$PATH
cd "$(dirname $0)/.." || exit 1
nice cargo build --profile fw -j 2 -p larus_fw --target thumbv7em-none-eabihf ${1:+--features} ${1:+$1} 2>&1 | grep -E "^error|Finished"
SRC=target/thumbv7em-none-eabihf/fw/liblarus_fw.a
A=target/liblarus_fw_nocb.a
cp $SRC $A
for m in $(arm-none-eabi-ar t $A | grep compiler_builtins); do arm-none-eabi-ar d $A $m; done
arm-none-eabi-nm -g --defined-only $SRC 2>/dev/null | awk '$3 ~ /^larus_/ && $2=="T" {print $3}' | sort -u > target/larus_exports.txt
U=(); for s in $(cat target/larus_exports.txt); do U+=(-u $s); done
arm-none-eabi-ld -r --gc-sections -o target/larus_rs_full.o $U $A || exit 1
arm-none-eabi-objcopy --keep-global-symbols=target/larus_exports.txt target/larus_rs_full.o target/larus_rs.o
echo "exportiert: $(wc -l < target/larus_exports.txt) Symbole"
cp target/larus_rs.o target/larus_rs${1:+_$1}.o; arm-none-eabi-size target/larus_rs.o
echo -n "undefiniert (muss libgcc/Newlib liefern): "; arm-none-eabi-nm target/larus_rs.o | grep " U " | awk '{print $2}' | sort -u | tr '\n' ' '; echo
