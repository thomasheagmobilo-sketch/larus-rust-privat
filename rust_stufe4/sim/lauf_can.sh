#!/bin/zsh
# CAN: Firmware (cantest) sendet die feste Probe ueber CAN1 -> Renode-CAN-Hub -> CAN2; Vergleich mit dem Host-Bau
cd $(dirname $0)/..
export PATH=/opt/homebrew/bin:$HOME/.cargo/bin:/usr/bin:/bin:$PATH
(cd fw4 && nice cargo build -j 2 --release --features cantest -q 2>&1 | grep -E "^error" -A8)
nice cargo build -j 2 --release -q -p host --bin can_fix 2>&1 | grep -E "^error" -A8
cd sim
EXTRA="emulation CreateCANHub \"canHub\"
connector Connect sysbus.can1 canHub
connector Connect sysbus.can2 canHub" ./lauf_rust.sh can1 2
grep "^TX" laeufe/can1.usart6 | sed "s/^TX //" | tr -d "\r" > laeufe/can_tx.txt
grep "^RX" laeufe/can1.usart6 | sed "s/^RX //" | tr -d "\r" > laeufe/can_rx.txt
../target/release/can_fix > laeufe/can_host.txt
grep CANTEST laeufe/can1.usart6
cmp laeufe/can_tx.txt laeufe/can_host.txt && echo "OK  Firmware-Rahmen == Host-Rahmen ($(wc -l < laeufe/can_host.txt) Rahmen)"
cmp laeufe/can_tx.txt laeufe/can_rx.txt && echo "OK  ueber den Renode-CAN-Hub unveraendert empfangen"
