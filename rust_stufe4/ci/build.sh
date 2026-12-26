#!/bin/bash
# baut alle fw4-Varianten (thumbv7em) und misst Flash/RAM. Aufruf aus rust_stufe4: ci/build.sh
set -eo pipefail
cd "$(dirname "$0")/.."
mkdir -p out
(
echo "Variante;text;data;bss;Flash(text+data) Byte"
for v in "live:" "gesamt:sd" "gesamt_usb:sd usb" "crashinject:sd crashinject" "hanginject:sd hanginject" "slowcard:sd slowcard" "cardfail:sd cardfail" "replay:replay" "cantest:cantest" "nmeatest:nmeatest" \
         "cfgtest:cfgtest" "logtest:logtest" "crashtest:crashtest" "flashtest:flashtest" "sdtest:sdtest" "updatetest:updatetest"; do
  n=${v%%:*}; f=${v#*:}
  (cd fw4 && cargo build -j 4 --release ${f:+--features "$f"}) >&2
  cp fw4/target/thumbv7em-none-eabihf/release/fw4 out/$n.elf
  arm-none-eabi-size out/$n.elf | awk -v n=$n 'NR==2{print n";"$1";"$2";"$3";"$1+$2}'
done
) | tee out/groessen.txt
