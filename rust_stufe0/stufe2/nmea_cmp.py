#!/usr/bin/env python3
"""Vergleicht die NMEA-Ausgaben (USART1/USART2) zweier Renode-Laeufe: Zahl der Saetze je Typ, Gleichheit, Abweichungen."""
import sys, re, collections
a_dir, b_dir = sys.argv[1], sys.argv[2]
def load(p):
    t = open(p, errors='replace').read()
    return [z for z in re.split(r'[\r\n]+', t) if z.startswith('$')]
for u in ('usart1.txt', 'usart2.txt'):
    A = load(f'{a_dir}/{u}'); B = load(f'{b_dir}/{u}')
    print(f'== {u}: Saetze {len(A)} (C++) / {len(B)} (gemischt), Bytes {sum(len(x)+2 for x in A)} / {sum(len(x)+2 for x in B)}')
    n = min(len(A), len(B)); same = sum(1 for i in range(n) if A[i] == B[i])
    print(f'   gleiche Saetze an gleicher Stelle: {same} von {n}')
    typ = collections.Counter(x.split(',')[0] for x in A); typb = collections.Counter(x.split(',')[0] for x in B)
    print('   je Typ C++:', dict(typ)); print('   je Typ gemischt:', dict(typb))
    diff = [(i, A[i], B[i]) for i in range(n) if A[i] != B[i]]
    print(f'   abweichende Saetze: {len(diff)}')
    for i, x, y in diff[:8]: print(f'     #{i}: {x}\n        {y}')
    # numerische Abweichung je Typ
    mx = collections.defaultdict(float)
    for i, x, y in diff:
        fx = x.split('*')[0].split(','); fy = y.split('*')[0].split(',')
        if len(fx) != len(fy): continue
        for p, q in zip(fx[1:], fy[1:]):
            try: mx[fx[0]] = max(mx[fx[0]], abs(float(p) - float(q)))
            except ValueError: pass
    print('   groesste Zahlenabweichung je Typ:', dict(mx))
