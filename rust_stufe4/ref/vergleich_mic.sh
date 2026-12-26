#!/bin/bash
# Mikrofon: ORIGINAL microphone_analysis.cpp auf dem PC (Linux/WSL, g++) erzeugt larus_mic/src/ref_records.txt;
# verglichen wird mit `cargo test --release -p larus_mic`. Ohne FMA; zur Einordnung auch einmal mit (so baut der
# ARM-Compiler das Original: -ffp-contract=fast ist bei GNU C++ Vorgabe).
cd "$(dirname "$0")/.." || exit 1
S=${LARUS_SW:-/mnt/c/larus/larus-sensor-privat/sw_stm32}
B=${MIC_BUILD:-ref/build}
mkdir -p "$B"
L=$S/lib/Generic_Algorithms
g++ -std=gnu++14 -O2 -Wl,--wrap=log10f -ffp-contract=off -I"$L" ref/mic_ref.cpp "$L/microphone_analysis.cpp" -o "$B/mic_ref" || exit 1
"$B/mic_ref" > larus_mic/src/ref_records.txt || exit 1
g++ -std=gnu++14 -O2 -Wl,--wrap=log10f -mfma -ffp-contract=fast -I"$L" ref/mic_ref.cpp "$L/microphone_analysis.cpp" -o "$B/mic_ref_fma" || exit 1
"$B/mic_ref_fma" > "$B/fma.txt" || exit 1
wc -c larus_mic/src/ref_records.txt
python3 - larus_mic/src/ref_records.txt "$B/fma.txt" <<'EOF'
import struct, sys
a, b = (open(p).read().split('\n') for p in sys.argv[1:3])
f = lambda h: struct.unpack('f', struct.pack('I', int(h, 16)))[0]
n = diff = enl = 0
db = dbq = 0.0
for x, y in zip(a, b):
    if not x.startswith('R'):
        continue
    x, y = x.split()[1:], y.split()[1:]
    n += 1
    diff += x != y
    enl += x[1] != y[1]
    for u, v in zip(x[3:], y[3:]):
        d = abs(f(u) - f(v))
        if max(f(u), f(v)) > -100:
            db = max(db, d)
        else:
            dbq = max(dbq, d)
print(f"mit FMA: {diff} von {n} Saetzen anders, ENL anders in {enl}, groesste Pegelabweichung {db:.6f} dB (ueber -100 dBFS), {dbq:.3f} dB darunter")
EOF
