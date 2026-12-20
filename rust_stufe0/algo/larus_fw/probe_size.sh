#!/bin/zsh
# Groesse des von den larus_*-Exporten erreichbaren Rust-Codes (gc-sections), gemessen im Endlink mit Newlib/libgcc der Firmware.
# Aufruf: zsh larus_fw/probe_size.sh target/larus_rs_full.o   (Ausgabe: Rust-Symbole in Bytes)
export PATH=/Volumes/Arbeit/bau/larus/tc/arm-gnu-toolchain-14.3.rel1-darwin-arm64-arm-none-eabi/bin:$PATH
O=$1
cat > /tmp/probe_stub.c <<'C'
float arm_sin_f32(float x){ return x; }
float arm_cos_f32(float x){ return x; }
int main(void){ return 0; }
C
U=(); for s in $(arm-none-eabi-nm -g --defined-only $O | awk '$3 ~ /^larus_/ && $2=="T" {print $3}'); do U+=(-Wl,-u,$s); done
CPU=(-mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb)
arm-none-eabi-gcc $CPU -Os -nostartfiles --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections -Wl,-Ttext=0x08000000 -Wl,-e,main -o /tmp/probe.elf /tmp/probe_stub.c $O $U -lm -lc -lgcc 2>&1 | grep -v "warning\|NOTE"
python3 - <<'PY'
import subprocess,re
out=subprocess.run(['arm-none-eabi-nm','-S','-C','/tmp/probe.elf'],capture_output=True,text=True).stdout
tot=0;n=0
for l in out.splitlines():
    m=re.match(r'([0-9a-f]+) ([0-9a-f]+) (\w) (.*)',l)
    if m and m.group(3) in 'TtRrWwDdBb' and re.search(r'^(larus|core::|libm|<|compiler)',m.group(4)):
        tot+=int(m.group(2),16); n+=1
print("Rust-Symbole im Endlink: %d Bytes in %d Symbolen"%(tot,n))
PY
