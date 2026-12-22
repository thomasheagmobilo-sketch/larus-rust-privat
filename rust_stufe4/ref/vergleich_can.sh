#!/bin/zsh
# CAN-Rahmen: Rust (can_frames.rs) gegen ORIGINAL CAN_output.cpp
cd $(dirname $0)/..
export PATH=/opt/homebrew/bin:$HOME/.cargo/bin:/usr/bin:/bin:$PATH
N=${1:-3000}
ref/build_can.sh || { echo "FEHLER: Referenz baut nicht"; exit 1; }
python3 ref/can_gen.py $N > ref/build/can_cases.txt || exit 1
nice cargo build -j 2 --release -q -p host --bin can_cmp || exit 1
ref/build/can_ref ref/build/can_cases.txt > ref/build/can_cpp.txt || { echo "FEHLER: Referenz abgebrochen"; exit 1; }
target/release/can_cmp ref/build/can_cases.txt > ref/build/can_rs.txt || { echo "FEHLER: can_cmp abgebrochen"; exit 1; }
echo "Rahmen: $(grep -vc "^-" ref/build/can_cpp.txt)  Faelle: $(grep -c "^-" ref/build/can_cpp.txt)"
test -s ref/build/can_cpp.txt || { echo "FEHLER: keine Referenz-Rahmen"; exit 1; }
python3 ref/can_tol.py ref/build/can_cpp.txt ref/build/can_rs.txt && echo "OK  Rahmen gleich (0x126 hoechstens 4 ULP, Rest byteweise)" || exit 1
