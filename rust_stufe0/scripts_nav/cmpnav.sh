export PATH=/opt/homebrew/bin:$HOME/.cargo/bin:$PATH
cd /Volumes/Arbeit/bau/larus/rust_stufe0/algo
NAVDBG=1 DEVMODE=cmp NAVONLY=1 nice cargo run --release -j 2 -p harness --features cmsis,fma 2>&1 | grep -E "DBG|^   \[|^nav\.|GESAMT|rror" | cut -c1-260 | head -${1:-30}
