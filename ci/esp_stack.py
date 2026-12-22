#!/usr/bin/env python3
"""Groesste Stack-Rahmen der eigenen ESP32-Funktionen, direkt aus den Bytes der ELF-Datei. Aufruf: esp_stack.py ELF GRENZE
Ausgang 1, wenn eine Funktion aus larus_* oder wlan_proto mehr als GRENZE Byte auf einmal belegt. Anlass: `main` brauchte
52 KB bei 24 KB Stack (CONFIG_ESP_MAIN_TASK_STACK_SIZE) und stuerzte auf dem Geraet beim Start ab.
Ohne objdump: das zeigt die Rust-Abschnitte mangels Xtensa-Eigenschaftstabellen nicht als Befehle an."""
import re, struct, sys
d, grenze = open(sys.argv[1], 'rb').read(), int(sys.argv[2])
if d[:6] != b'\x7fELF\x01\x01' or struct.unpack_from('<H', d, 18)[0] != 94: sys.exit('FEHLER: keine Xtensa-ELF-Datei')
shoff, = struct.unpack_from('<I', d, 32); shsz, shnum = struct.unpack_from('<HH', d, 46)
# je Abschnitt: name, type, flags, addr, offset, size, link, info, align, entsize
ab = [struct.unpack_from('<10I', d, shoff + i * shsz) for i in range(shnum)]
symtab = next((a for a in ab if a[1] == 2), None)
if symtab is None: sys.exit('FEHLER: keine Symbole in der ELF-Datei')
strtab = ab[symtab[6]][4]
eigene = re.compile(r'larus_esp|larus_web|larus_core|wlan_proto')

def l32(adr):
    for a in ab:
        if a[1] == 1 and a[3] <= adr < a[3] + a[5]: return struct.unpack_from('<I', d, a[4] + adr - a[3])[0]

def rahmen(adr, c):
    """Rahmengroesse aus `entry a1, n`; ueber 32 KB folgt `l32r aX; sub; movsp a1, aY`."""
    if len(c) < 3 or c[0] != 0x36 or c[1] & 15 != 1: return None
    n = ((c[2] << 4) | (c[1] >> 4)) * 8
    i, reg = 3, {}
    for _ in range(12):
        if i + 3 > len(c): break
        b0, b1, b2 = c[i], c[i + 1], c[i + 2]
        if b0 & 15 == 1:                                    # l32r at, Adresse
            reg[b0 >> 4] = l32(((adr + i + 3) & ~3) + (((b1 | b2 << 8) - 0x10000) << 2))
        elif b0 == 0x10 and b1 >> 4 == 1 and b2 == 0:       # movsp a1, as
            return max([n] + [min(v, (1 << 32) - v) for v in reg.values() if v and min(v, (1 << 32) - v) < 1 << 20])
        i += 2 if b0 & 15 >= 8 else 3
    return n

erg, ohne = {}, 0
for o in range(symtab[4], symtab[4] + symtab[5], 16):
    nm, wert, gr, info, _, sec = struct.unpack_from('<IIIBBH', d, o)
    if info & 15 != 2 or not gr or not 0 < sec < shnum: continue
    p = strtab + nm; name = d[p:d.index(b'\0', p)].decode()
    if not eigene.search(name): continue
    q = ab[sec][4] + wert - ab[sec][3]
    r = rahmen(wert, d[q:q + min(gr, 64)])
    if r is None: ohne += 1
    else: erg[name] = r
if not any('larus_esp' in k for k in erg): sys.exit('FEHLER: keine Funktionen gefunden')
liste = sorted(erg.items(), key=lambda x: -x[1])
for k, v in liste[:12]: print(f'{v:>8}  {k[:140]}')
zu_gross = [k for k, v in liste if v > grenze]
print(f'{len(erg)} Funktionen ({ohne} ohne Rahmen), {len(zu_gross)} ueber {grenze} Byte')
sys.exit(1 if zu_gross or ohne > len(erg) // 10 else 0)
