# Gemeinsamer Teil von run_*_diff.sh (wird eingebunden).
export PATH=/opt/homebrew/bin:$HOME/.cargo/bin:$PATH
# diff_lauf C++-SPUR RUST-NACHSPIELER BAUSKRIPT VON BIS OPS
diff_lauf() {
  local s rc r f tot=0 bad=0
  mkdir -p out
  [ -x cpp/out/$1 ] || (cd cpp && ./$3) || { echo "FEHLER: C++-Referenz $1 baut nicht"; return 2; }
  nice cargo build --release -j 2 -q || { echo "FEHLER: Rust baut nicht"; return 2; }
  for s in $(seq $4 $5); do
    f=out/$1_$s.txt; tot=$((tot+1))
    nice ./cpp/out/$1 $s $6 > $f; rc=$?
    if [ $rc -ne 0 ] || [ "$(tail -n 1 $f)" != END ]; then
      bad=$((bad+1)); echo "Seed $s: C++-Spur unvollstaendig (Ausgang $rc)"; rm -f $f; continue
    fi
    # der Nachspieler meldet auch eine Spur ohne Aufrufe als Fehler
    r=$(nice ./target/release/$2 $f 2>&1) || { bad=$((bad+1)); echo "$r" | head -8; }
    rm -f $f
  done
  echo "Seeds: $tot, mit Abweichung: $bad"
  [ $tot -gt 0 ] && [ $bad -eq 0 ]
}
