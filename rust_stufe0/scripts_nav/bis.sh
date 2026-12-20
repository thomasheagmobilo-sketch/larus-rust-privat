export PATH=/opt/homebrew/bin:$HOME/.cargo/bin:$PATH
cd /Volumes/Arbeit/bau/larus/rust_stufe0/algo
export NAVBISECT=$1
DEVMODE=gen nice cargo run --release -j 2 -p harness --features cmsis 2>&1 | tail -1
(cd device && zsh build_nav.sh) >/dev/null || exit 1
(cd device/run && rm -f nav_out.bin && nice qemu-system-arm -M mps2-an386 -cpu cortex-m4 -nographic -semihosting-config enable=on,target=native -kernel ../dev_nav.elf) >/dev/null 2>&1
NAVDBG=1 DEVMODE=cmp NAVONLY=1 nice cargo run --release -j 2 -p harness --features cmsis,fma 2>&1 | grep -E "DBG nav.ahrs rec#11008|GESAMT" | cut -c1-300
