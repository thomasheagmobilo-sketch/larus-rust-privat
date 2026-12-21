#!/usr/bin/env python3
# erzeugt N Testdateien (ini) in einem Ordner: python3 ini_gen.py ORDNER N
import random, sys, os
d, n = sys.argv[1], int(sys.argv[2]); os.makedirs(d, exist_ok=True)
r = random.Random(77)
names = ["SensTilt_Roll","SensTilt_Pitch","SensTilt_Yaw","Pitot_Offset","Pitot_Span","QNH-delta","Mag_Auto_Calib","Vario_TC","Vario_Int_TC","Wind_TC","Mean_Wind_TC","HorizBlockUntil","Vario_P_TC","GNSS_CONFIG","ANT_BASELEN","ANT_SLAVE_DOWN","ANT_SLAVE_RIGHT"]
def num():
    k = r.randrange(12)
    if k == 0: return str(r.randrange(-50, 400))
    if k == 1: return "%.3f" % r.uniform(-400, 400)
    if k == 2: return "%.6g" % r.uniform(-1e5, 1e5)
    if k == 3: return "%de%d" % (r.randrange(1, 9), r.randrange(-5, 40))
    if k == 4: return "+%.2f" % r.uniform(0, 100)
    if k == 5: return "-%d.%d" % (r.randrange(0, 999), r.randrange(0, 999))
    if k == 6: return r.choice(["abc", "", "nan", "inf", ".5", "1e39", "-1e39", "--3", "0x10", "3,5"])
    if k == 7: return "%.2f" % r.uniform(-720, 720)
    if k == 8: return "%d.%d%s" % (r.randrange(0, 10), r.randrange(0, 99999999), r.choice(["", "E3", "e-2", "x"]))
    if k == 9: return "1e%d" % r.randrange(30, 45)
    return "%.5f" % r.uniform(-1, 1)
def date():
    return r.choice(["%d-%d-%d" % (r.randrange(1990, 2110), r.randrange(0, 15), r.randrange(0, 35)),
                     "%d-%02d-%02d" % (r.randrange(2000, 2101), r.randrange(1, 13), r.randrange(1, 32)),
                     "2027", "2027-05", "2027-5-", "-2027-05-07", "+2027-05-07", "2026-12-20 # Kommentar", "20270507", "2030-1-1", "2026-12-21"])
def line():
    nm = r.choice(names)
    k = r.randrange(14)
    if k == 0: nm = nm + r.choice(["x", "_old", "2", "-", "_"])
    elif k == 1: nm = nm[:r.randrange(1, len(nm))]
    elif k == 2: nm = nm.lower()
    sep = r.choice([" = ", "=", " =", "= ", "\t=\t", "  =  ", " ", ""])
    val = date() if nm == "HorizBlockUntil" else num()
    pre = r.choice(["", "", "", " ", "\t", "\xef\xbb\xbf" if r.random() < .2 else "", "# ", ";"])
    post = r.choice(["", "", " # Kommentar", "  ", "\t", " x"])
    if r.random() < .05: val = val + "\x00" + num()
    return pre + nm + sep + val + post
for i in range(n):
    L = [line() for _ in range(r.randrange(1, 18))]
    if r.random() < .1: L.insert(r.randrange(len(L)+1), "x" * r.randrange(100, 400))
    if r.random() < .1: L.insert(r.randrange(len(L)+1), "# " + "k" * r.randrange(100, 300) + "\nWind_TC = 9")
    if r.random() < .08: L.insert(r.randrange(len(L)+1), " " * r.randrange(110, 125) + "Vario_TC = 8")
    if r.random() < .1: L.insert(r.randrange(len(L)+1), "")
    eol = r.choice(["\n", "\r\n", "\n", "\n\r", "\r"])
    s = eol.join(L) + r.choice(["", eol, eol, "\r"])
    if i == 0: s = ""
    if i == 1: s = "\r"
    open(os.path.join(d, "f%04d.ini" % i), "wb").write(s.encode("latin-1"))
