#!/bin/bash
# Mutationspruefung Phase 2 (larus_web) - jede Mutation muss der Differenzlauf erkennen.
cd "$(dirname "$0")"
export PATH=/opt/homebrew/bin:$HOME/.cargo/bin:$PATH
SRC=crates/larus_web/src/lib.rs
cp $SRC /tmp/web.rs.orig
SEEDS=${1:-40}
n=0; killed=0; kaputt=0
./run_web_diff.sh 1 $SEEDS 120 > /dev/null 2>&1 || { echo "FEHLER: Differenzlauf ohne Mutation nicht sauber"; exit 2; }
while IFS= read -r line; do
  [ -z "$line" ] && continue
  old="${line%%|||*}"; new="${line##*|||}"
  python3 - "$old" "$new" <<'PY'
import sys
old, new = sys.argv[1], sys.argv[2]
old = old.replace("\\n", "\n").replace("\\|", "|"); new = new.replace("\\n", "\n").replace("\\|", "|")
s = open("crates/larus_web/src/lib.rs").read()
assert s.count(old) >= 1, "Muster nicht gefunden: " + old
s = s.replace(old, new, 1)
open("crates/larus_web/src/lib.rs", "w").write(s)
PY
  [ $? -ne 0 ] && { cp /tmp/web.rs.orig $SRC; echo "MUSTER FEHLT: $old"; kaputt=$((kaputt+1)); continue; }
  n=$((n+1))
  nice cargo build --release -j 2 -q 2>/dev/null || { echo "M$n: Baufehler: $old"; kaputt=$((kaputt+1)); cp /tmp/web.rs.orig $SRC; continue; }
  res=$(./run_web_diff.sh 1 $SEEDS 120 2>&1 | tail -1)
  if echo "$res" | grep -q "mit Abweichung: 0"; then echo "M$n UEBERLEBT: $old -> $new"; else killed=$((killed+1)); echo "M$n erkannt: $old -> $new"; fi
  cp /tmp/web.rs.orig $SRC
done <<'MUTS'
password.len() < 8 {|||password.len() < 7 {
ssid.len() >= WIFI_SSID_MAX_LEN|||ssid.len() > WIFI_SSID_MAX_LEN
password.len() >= WIFI_PASSWORD_MAX_LEN|||password.len() > WIFI_PASSWORD_MAX_LEN
if name.len() >= MAX_FILENAME { out.send(400, "text/plain", b"name too long"); return; }\n        let root = root_requested(req);|||if name.len() > MAX_FILENAME { out.send(400, "text/plain", b"name too long"); return; }\n        let root = root_requested(req);
if json.len() >= 1024 {|||if json.len() >= 1025 {
resyncs < DOWNLOAD_MAX_RESYNCS|||resyncs <= DOWNLOAD_MAX_RESYNCS
if valid == 0 { failed = true; break; }|||if false { failed = true; break; }
        if c >= 0x20 {|||        if c > 0x20 {
flag(if ok { status.logging_active() } else { true })|||flag(if ok { status.logging_active() } else { false })
ends(".home") \|\| ends|||ends(".hom") \|\| ends
acc > 255 { return false; }|||acc > 256 { return false; }
None => true,|||None => false,
self.up.fail_reason = nack::INTERNAL_ERROR;|||self.up.fail_reason = 0;
if total_size == 0 {|||if total_size == 1 {
out.send_header("Cache-Control", b"no-store");|||
if mic.state() == 0 && mic.available() { state = "present"; }|||if mic.available() { state = "present"; }
mic.status() >> 16|||mic.status() >> 15
if mic.state() < 4 {|||if mic.state() <= 4 {
b"refused: airborne"|||b"refused airborne"
self.link.hal.delay_ms(500);\n        self.plat.restart();|||self.link.hal.delay_ms(400);\n        self.plat.restart();
self.link.status_request(true)|||self.link.status_request(false)
if failed { out.client_stop(); }|||if failed { }
.filter(\|&c\| c != b'"' && c >= 0x20)|||.filter(|&c| c >= 0x20)
req.arg("root") == b"1"|||req.arg("root") != b"0"
if !out.client_connected() { break; }|||if false { break; }
if arg != b"0" && arg != b"1" {|||if arg != b"0" \|\| arg != b"1" {
if fresh != expected_size { return false; }|||if false { return false; }
if self.up.fill == CHUNK_SIZE {|||if self.up.fill >= CHUNK_SIZE - 1 {
self.up.started = false;|||self.up.started = true;
if self.up.fill > 0 {|||if self.up.fill > 1 {
if !self.plat.update_begin() {|||if self.plat.update_begin() {
j += &format!(",\"lostBlocks\":{}", mic.status() >> 16);|||j += &format!(",\"lostBlocks\":{}", mic.status() & 0xFFFF);
out.send_header("Connection", b"close");\n        out.send(200, "text/plain", b"ok");\n        self.link.hal.delay_ms(500);\n        self.plat.save_wifi_and_restart|||out.send(200, "text/plain", b"ok");\n        self.link.hal.delay_ms(500);\n        self.plat.save_wifi_and_restart
MUTS
nice cargo build --release -j 2 -q
echo "Mutanten: $n, erkannt: $killed, nicht gebaut oder Muster fehlt: $kaputt"
[ $n -gt 0 ] && [ $kaputt -eq 0 ]
