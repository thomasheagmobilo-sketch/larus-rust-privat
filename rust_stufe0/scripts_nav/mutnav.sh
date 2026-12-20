export PATH=/opt/homebrew/bin:$HOME/.cargo/bin:$PATH
cd /Volumes/Arbeit/bau/larus/rust_stufe0/algo
for m in ${=MUTS}; do
  h=$(nice -n 15 cargo run --release -j 2 -p harness --features cmsis,$m 2>&1 | grep -E "^nav\.|GESAMT" | awk '{printf "%s=%s ", $1,$3} END{print ""}')
  d=$(DEVMODE=cmp NAVONLY=1 nice -n 15 cargo run --release -j 2 -p harness --features cmsis,fma,$m 2>&1 | grep -E "^nav\.|GESAMT" | awk '{printf "%s=%s ", $1,$3} END{print ""}')
  echo "== $m host: $h"; echo "   geraet: $d"
done
