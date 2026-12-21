export PATH=/opt/homebrew/bin:$HOME/.cargo/bin:$PATH
cd ${LARUS_BAU:-.}/larus/rust_stufe0/algo
nice -n 15 cargo run --release -j 2 -p harness --features cmsis 2>&1 | grep -E "warning: unused|DBG|   \[|   in=|error|Error|rror\[|GESAMT|Abdeckung|abweich|Funktion|nav\.|NAV|erstes" | cut -c1-400 | tail -${1:-60}
