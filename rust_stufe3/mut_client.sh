#!/bin/bash
# Mutationspruefung Phase 1: jede Mutation der Rust-Quelle muss vom Differenzlauf erkannt werden.
cd "$(dirname "$0")"
export PATH=/opt/homebrew/bin:$HOME/.cargo/bin:$PATH
SRC=crates/wlan_proto/src/lib.rs
cp $SRC /tmp/lib.rs.orig
SEEDS=${1:-40}
n=0; killed=0; kaputt=0
./run_client_diff.sh 1 $SEEDS 250 > /dev/null 2>&1 || { echo "FEHLER: Differenzlauf ohne Mutation nicht sauber"; exit 2; }
while IFS= read -r line; do
  [ -z "$line" ] && continue
  old="${line%%|||*}"; new="${line##*|||}"
  python3 - "$old" "$new" <<'PY'
import sys
old, new = sys.argv[1], sys.argv[2]
for a in ("\\n",):
    old=old.replace(a,"\n"); new=new.replace(a,"\n")
old=old.replace("\\|","|"); new=new.replace("\\|","|")
s = open("crates/wlan_proto/src/lib.rs").read()
assert s.count(old) >= 1, "Muster nicht gefunden: " + old
s = s.replace(old, new, 1)
open("crates/wlan_proto/src/lib.rs", "w").write(s)
PY
  [ $? -ne 0 ] && { cp /tmp/lib.rs.orig $SRC; echo "MUSTER FEHLT: $old"; kaputt=$((kaputt+1)); continue; }
  n=$((n+1))
  nice cargo build --release -j 2 -q 2>/dev/null || { echo "M$n: Baufehler: $old"; kaputt=$((kaputt+1)); cp /tmp/lib.rs.orig $SRC; continue; }
  res=$(./run_client_diff.sh 1 $SEEDS 250 2>&1 | tail -1)
  if echo "$res" | grep -q "mit Abweichung: 0"; then echo "M$n UEBERLEBT: $old -> $new"; else killed=$((killed+1)); echo "M$n erkannt: $old -> $new"; fi
  cp /tmp/lib.rs.orig $SRC
done <<'MUTS'
(crc << 1) ^ 0x1021|||(crc << 1) ^ 0x1020
(crc << 1) ^ 0x04C1_1DB7|||(crc << 1) ^ 0x04C1_1DB6
pub const RETRY_COUNT: u32 = 3;|||pub const RETRY_COUNT: u32 = 2;
if rhdr.sequence_no != seq {|||if false {
if verify_crc32 && !check_trailer|||if false && !check_trailer
self.drain(capacity as u32);\n            self.hal.cs(false);\n            return None;\n        }\n        let rhdr|||self.drain(0);\n            self.hal.cs(false);\n            return None;\n        }\n        let rhdr
self.hal.delay_ms(20 * (attempt + 1));|||self.hal.delay_ms(10 * (attempt + 1));
pub const SPI_MAX_DMA_LEN: u32 = 4000;|||pub const SPI_MAX_DMA_LEN: u32 = 3000;
if computed != rhdr.header_crc16 {|||if false {
n >= STATUS_LEGACY_LEN && n <= STATUS_LEN|||n > STATUS_LEGACY_LEN && n <= STATUS_LEN
self.hal.reset_spi_bus();\n        None|||None
if crc32_padded(data) != trailer {|||if false {
n < MAX_FILENAME - 1 && name[n] != 0|||n < MAX_FILENAME && name[n] != 0
pub const FORMAT_RESPONSE_TIMEOUT_MS: u32 = 60000;|||pub const FORMAT_RESPONSE_TIMEOUT_MS: u32 = 3000;
if rhdr.payload_length as usize > capacity \|\| bytes_to_read as usize > capacity {|||if bytes_to_read as usize > capacity {
attempt + 1 >= RETRY_COUNT|||attempt >= RETRY_COUNT
if reason == nack::NOT_IMPLEMENTED {|||if false {
self.hal.delay_us(50);|||self.hal.delay_us(40);
if h.frame_type != ft::DATA || (h.payload_length as usize) < CAN_RESP_LEN|||if h.frame_type != ft::DATA
resp.frame_count as usize > CAN_MAX_CAPTURED \|\| h.payload_length|||h.payload_length
if ci != chunk_index \|\| h.payload_length != 8 + valid {|||if h.payload_length != 8 + valid {
if valid as usize > CHUNK_SIZE {|||if false {
let seq = self.take_seq();|||let seq = 0;
let crc = crc32_update(crc32_init(), &req[..req_len]);|||let crc = crc32_update(crc32_init(), &req[..req_len]) ^ 1;
b[8] = self.dlc;|||b[8] = self.dlc.min(8);
if !self.wait_for_link_ready(READY_TIMEOUT_MS) {\n                return None;\n            }\n            self.hal.cs(true);|||if false {\n                return None;\n            }\n            self.hal.cs(true);
MUTS
nice cargo build --release -j 2 -q
echo "Mutanten: $n, erkannt: $killed, nicht gebaut oder Muster fehlt: $kaputt"
[ $n -gt 0 ] && [ $kaputt -eq 0 ]
