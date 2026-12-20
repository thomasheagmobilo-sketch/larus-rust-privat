export PATH=/opt/homebrew/bin:$HOME/.cargo/bin:$PATH
cd /Volumes/Arbeit/bau/larus/rust_stufe0/algo
# Host-Mutanten 1-3 (System-libm)
for m in mutant1 mutant2 mutant3; do
  echo "== $m"; nice -n 15 cargo run --release -j 2 -p harness --features $m 2>&1 | grep GESAMT
done
# Mutanten 4-7: CMSIS-Mathe (host, -ffp-contract=off) und Geraet (QEMU)
for m in mutant4 mutant5 mutant6 mutant7 mutant8 mutant9 mutant10 mutant11 mutant12 mutant13 mutant14 mutant15; do
  echo "== $m (cmsis)"; nice -n 15 cargo run --release -j 2 -p harness --features cmsis,$m 2>&1 | grep GESAMT
  echo "== $m (Geraet)"; DEVMODE=cmp nice -n 15 cargo run --release -j 2 -p harness --features cmsis,fma,$m 2>&1 | grep GESAMT
done
# NAV-Mutanten 16-22: Host (cmsis) und Geraet (cmsis,fma, braucht dev_nav-Ausgabe nav_out.bin)
for m in mutant16 mutant17 mutant18 mutant19 mutant20 mutant21 mutant22; do
  echo "== $m (cmsis)"; nice -n 15 cargo run --release -j 2 -p harness --features cmsis,$m 2>&1 | grep -E "^nav\.|GESAMT"
  echo "== $m (Geraet)"; DEVMODE=cmp NAVONLY=1 nice -n 15 cargo run --release -j 2 -p harness --features cmsis,fma,$m 2>&1 | grep -E "^nav\.|GESAMT"
done
# AHRS-Mutanten 23-28 (Host cmsis + Geraet)
for m in mutant23 mutant24 mutant25 mutant26 mutant27 mutant28; do
  echo "== $m (cmsis)"; nice -n 15 cargo run --release -j 2 -p harness --features cmsis,$m 2>&1 | grep -E "^nav\.ahrs|GESAMT"
  echo "== $m (Geraet)"; DEVMODE=cmp NAVONLY=1 nice -n 15 cargo run --release -j 2 -p harness --features cmsis,fma,$m 2>&1 | grep -E "^nav\.ahrs|GESAMT"
done
# Einheit 5 Mutanten 29-39 (Host cmsis; Geraet = faithful O0-Orakel, Ausgabe device/run/nav_out_o0.bin)
for m in mutant29 mutant30 mutant31 mutant32 mutant33 mutant34 mutant35 mutant36 mutant37 mutant38 mutant39; do
  echo "== $m (cmsis)"; nice -n 15 cargo run --release -j 2 -p harness --features cmsis,$m 2>&1 | grep -E "^nav\.|GESAMT"
  echo "== $m (Geraet O0)"; NAVOUT=nav_out_o0.bin DEVMODE=cmp NAVONLY=1 nice -n 15 cargo run --release -j 2 -p harness --features cmsis,fma,o0,$m 2>&1 | grep -E "^nav\.|GESAMT"
done
# Navigator-Mutanten 40-47 (Host cmsis; Geraet = O0-Orakel; Grundlinie Geraet: 2 Abweichungen durch powf-Befund, siehe ERGEBNIS Abschnitt 12)
for m in mutant40 mutant41 mutant42 mutant43 mutant44 mutant45 mutant46 mutant47; do
  echo "== $m (cmsis)"; nice -n 15 cargo run --release -j 2 -p harness --features cmsis,$m 2>&1 | grep -E "^nav\.navigator|GESAMT"
  echo "== $m (Geraet O0)"; NAVOUT=nav_out_o0.bin DEVMODE=cmp NAVONLY=1 nice -n 15 cargo run --release -j 2 -p harness --features cmsis,fma,o0,$m 2>&1 | grep -E "^nav\.navigator|GESAMT"
done
