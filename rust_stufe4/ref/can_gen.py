#!/usr/bin/env python3
# erzeugt Testfaelle (Bitmuster hex) fuer CAN_output: python3 can_gen.py N > faelle.txt
import random, struct, sys
r = random.Random(4242)
def f(v): return "%08x" % struct.unpack("<I", struct.pack("<f", v))[0]
def d(v): return "%016x" % struct.unpack("<Q", struct.pack("<d", v))[0]
def rf(a, b): return r.uniform(a, b)
n = int(sys.argv[1]) if len(sys.argv) > 1 else 3000
for i in range(n):
    k = i % 6
    def w():
        if k == 0: return [0.0, 0.0, 0.0]
        if k == 1: return [rf(-1,1)*1e-3, 0.0, 0.0]
        return [rf(-40, 40), rf(-40, 40), rf(-3, 3)]
    ws, wa = w(), w()
    if k == 2: ws[1] = -0.0
    palt = rf(-500, 12000) if k != 3 else r.choice([-1e6, 1e6, 44330.77, 0.0, 50000.0, -100000.0])
    fl = [rf(-3.2, 3.2), rf(-1.6, 1.6), rf(-3.2, 3.2), rf(-1, 1), rf(0, 80), rf(0, 80), rf(-10, 10), rf(-10, 10)]
    row = ["1" if r.random() < 0.7 else "0"]
    row += [f(v) for v in fl]
    row += [f(v) for v in ws + wa]
    row += [f(palt), f(rf(0.4, 1.4)), f(rf(-40, 40)), f(rf(-10, 10)), f(rf(-0.5, 0.5)), f(rf(-0.5, 0.5)), f(rf(10, 15)),
            ]
    # flight_mode, magnetic disturbance, ground track (neg moeglich), gspeed, speed_acc, msl, rel N E D, rel heading
    row += [str(r.randrange(0, 4)), f(rf(0, 1)), f(rf(-3.2, 3.2)), f(rf(0, 80)), f(rf(0, 2)), f(rf(-100, 9000)),
            f(rf(-5, 5)), f(rf(-5, 5)), f(rf(-5, 5)), f(rf(0, 6.3))]
    row += ["%08x" % r.getrandbits(32)]
    row += [str(r.randrange(0, 40)), str(r.randrange(1, 13)), str(r.randrange(1, 29)), str(r.randrange(0, 24)), str(r.randrange(0, 60)), str(r.randrange(0, 60)),
            str(r.randrange(0, 40)), str(r.choice([0, 1, 2, 3, 4, 6, 7, 255])), str(r.randrange(-3000, 3000))]
    row += [d(rf(-90, 90)), d(rf(-180, 180))]
    print(" ".join(row))
