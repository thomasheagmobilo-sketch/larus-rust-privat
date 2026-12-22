#!/usr/bin/env python3
"""Groesste Stack-Rahmen der eigenen ESP32-Funktionen aus dem Disassembler. Aufruf: esp_stack.py ELF GRENZE [OBJDUMP]
Ausgang 1, wenn eine Funktion aus larus_* oder wlan_proto mehr als GRENZE Byte auf einmal belegt. Anlass: `main` brauchte
52 KB bei 24 KB Stack (CONFIG_ESP_MAIN_TASK_STACK_SIZE) und waere auf dem Geraet beim Start abgestuerzt."""
import re, subprocess, sys
elf, grenze = sys.argv[1], int(sys.argv[2])
objdump = sys.argv[3] if len(sys.argv) > 3 else 'xtensa-esp32-elf-objdump'
p = subprocess.Popen([objdump, '-d', '-C', '--no-show-raw-insn', elf], stdout=subprocess.PIPE, text=True)
eigene = re.compile(r'larus_esp|larus_web|larus_core|wlan_proto')
f, n, rahmen = None, 0, {}
for z in p.stdout:
    m = re.match(r'[0-9a-f]+ <(.*)>:$', z)
    if m: f, n = (m.group(1) if eigene.search(m.group(1)) else None), 0; continue
    if f is None: continue
    n += 1
    m = re.search(r'\bentry\s+a1, (\w+)', z)
    if m: rahmen[f] = max(rahmen.get(f, 0), int(m.group(1), 0))
    # Rahmen ueber 32 KB: kleines entry, dann movsp mit berechneter Adresse
    elif n < 12 and re.search(r'\bmovsp\s+a1,', z): rahmen[f] = 1 << 20
if p.wait() != 0 or not any('larus_esp' in k for k in rahmen): sys.exit('FEHLER: keine Funktionen gefunden')
liste = sorted(rahmen.items(), key=lambda x: -x[1])
for k, v in liste[:12]: print(f"{'> 32 KB' if v == 1 << 20 else v:>8}  {k[:140]}")
zu_gross = [k for k, v in liste if v > grenze]
print(f'{len(rahmen)} Funktionen, {len(zu_gross)} ueber {grenze} Byte')
sys.exit(1 if zu_gross else 0)
