#!/usr/bin/env python3
"""Feldweiser Vergleich zweier NMEA-Mitschnitte (USART1) aus Renode: je Satztyp und Feld Anzahl Abweichungen und groesste Differenz.
PLARF (Firmware-Kennung) und die Pruefsumme werden ausgenommen. Aufruf: nmea_cmp2.py A_dir B_dir"""
import sys, re, collections
def load(p): return [z for z in re.split(r'[\r\n]+', open(p, errors='replace').read()) if z.startswith('$')]
A = load(sys.argv[1] + '/usart1.txt'); B = load(sys.argv[2] + '/usart1.txt')
assert len(A) == len(B), (len(A), len(B))
cnt = collections.Counter(); mx = collections.defaultdict(float); n = collections.Counter(); textdiff = 0
for a, b in zip(A, B):
    t = a.split(',')[0]
    if t == '$PLARF': continue
    n[t] += 1
    fa = a.split('*')[0].split(','); fb = b.split('*')[0].split(',')
    if len(fa) != len(fb): textdiff += 1; continue
    for k, (p, q) in enumerate(zip(fa, fb)):
        if p != q:
            cnt[(t, k)] += 1
            try: mx[(t, k)] = max(mx[(t, k)], abs(float(p) - float(q)))
            except ValueError: mx[(t, k)] = float('nan')
tot = sum(n.values()); sdiff = sum(1 for a, b in zip(A, B) if a != b and not a.startswith('$PLARF'))
print(f'Saetze ohne PLARF: {tot}, davon abweichend: {sdiff} ({100*sdiff/tot:.1f} %), unterschiedliche Feldzahl: {textdiff}')
for (t, k), c in sorted(cnt.items()): print(f'  {t} Feld {k}: {c} von {n[t]} abweichend, groesste Differenz {mx[(t,k)]:.5g}')
