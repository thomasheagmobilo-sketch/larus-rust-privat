#!/usr/bin/env python3
"""Wie nmea_cmp2.py, aber mit unterschiedlicher Satzzahl: Saetze werden ueber die Typenfolge (difflib) ausgerichtet,
nur ausgerichtete Saetze werden verglichen. Aufruf: nmea_cmp3.py A_dir B_dir"""
import sys, re, collections, difflib
def load(p): return [z for z in re.split(r'[\r\n]+', open(p, errors='replace').read()) if z.startswith('$') and not z.startswith('$PLARF')]
A = load(sys.argv[1] + '/usart1.txt'); B = load(sys.argv[2] + '/usart1.txt')
ta = [a.split(',')[0] for a in A]; tb = [b.split(',')[0] for b in B]
sm = difflib.SequenceMatcher(None, ta, tb, autojunk=False)
pairs = []
for tag, i1, i2, j1, j2 in sm.get_opcodes():
    if tag == 'equal': pairs += list(zip(range(i1, i2), range(j1, j2)))
unmatched = (len(A) - len(pairs), len(B) - len(pairs))
cnt = collections.Counter(); mx = collections.defaultdict(float); n = collections.Counter(); sdiff = 0
for i, j in pairs:
    a, b = A[i], B[j]; t = ta[i]; n[t] += 1
    fa = a.split('*')[0].split(','); fb = b.split('*')[0].split(',')
    if a != b: sdiff += 1
    for k, (p, q) in enumerate(zip(fa, fb)):
        if p != q:
            cnt[(t, k)] += 1
            try: mx[(t, k)] = max(mx[(t, k)], abs(float(p) - float(q)))
            except ValueError: mx[(t, k)] = float('nan')
tot = len(pairs)
print(f'Saetze A {len(A)}, B {len(B)}, ausgerichtet {tot}, nicht zuordenbar A/B {unmatched}; davon abweichend: {sdiff} ({100*sdiff/tot:.1f} %)')
for (t, k), c in sorted(cnt.items()): print(f'  {t} Feld {k}: {c} von {n[t]} abweichend, groesste Differenz {mx[(t,k)]:.5g}')
