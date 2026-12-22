# Laeuft in Renode (IronPython 2): speist NAV-PVT aus einer Flug-CSV in fw4 ein und vergleicht comm::coordinates mit den Sollwerten.
import os, sys, struct, math
GD = os.environ.get('GNSS_DIR', 'gnss')
if GD not in sys.path: sys.path.insert(0, GD)
os.environ['GNSS_DIR'] = GD
import gnss_feed

def sym():
    S = {}
    for z in open(os.environ['NM_FILE']).read().splitlines():
        t = z.split()
        if len(t) == 3: S[t[2]] = int(t[0], 16)
    return S

def lauf(monitor, csv, sekunden, vorlauf):
    S = sym()
    gnss_feed.init(monitor)
    N = gnss_feed.fahren(monitor, csv, 'm9n', sekunden, vorlauf, 0.0, warten=False,
                         ereignisse=gnss_feed.ereignisse_aus_text(os.environ.get('EREIGNISSE')))
    bus = monitor.Machine.SystemBus
    raw = bytearray(bus.ReadBytes(S['coordinates'], 72))
    lat, lon, alt = struct.unpack('<ddf', bytes(raw[0:20]))
    vel = struct.unpack('<3f', bytes(raw[20:32]))
    sacc = struct.unpack('<f', bytes(raw[32:36]))[0]
    yr, mo, dy, hh, mi, ss, sv, fix = struct.unpack('<8B', bytes(raw[36:44]))
    meta, rows = gnss_feed.csv_lesen(csv)
    idx = min(int(round(sekunden / 0.1)) - 1, len(rows) - 1)
    r = rows[idx]
    gs = r['gs_mps']; kurs = math.radians(r['track_deg'])
    exp = (round(r['lat_deg'] * 1e7) * 1e-7, round(r['lon_deg'] * 1e7) * 1e-7, round(r['alt_m'] * 1000) * 0.001,
           round(gs * math.cos(kurs) * 1000) * 0.001, round(gs * math.sin(kurs) * 1000) * 0.001, round(-r['vario_mps'] * 1000) * 0.001)
    got = (lat, lon, alt) + vel
    print('GNSS_RUST rahmen_gesendet=%d' % N)
    print('GNSS_RUST lat=%.7f lon=%.7f alt=%.3f vel=(%.3f,%.3f,%.3f) fix=%d sats=%d t=%02d:%02d:%02d' % (lat, lon, alt, vel[0], vel[1], vel[2], fix, sv, hh, mi, ss))
    print('GNSS_SOLL  lat=%.7f lon=%.7f alt=%.3f vel=(%.3f,%.3f,%.3f)' % exp)
    ok = all(abs(a - b) < tol for a, b, tol in zip(got, exp, (1e-6, 1e-6, 0.002, 0.002, 0.002, 0.002)))
    print('GNSS_VERGLEICH %s' % ('OK' if ok else 'ABWEICHUNG'))
    for n in ('GNSS_FRAMES', 'GNSS_ERRORS', 'GNSS_TIMEOUTS', 'CYCLES', 'system_state'):
        print('%s=%d' % (n, bus.ReadDoubleWord(S[n])))
