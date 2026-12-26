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

# Renodes DMA kennt kein Halbzeit-Merkbit: gnss_feed.py pulst nur die Interrupt-Leitung. Hier wird HTIF1 (DMA1 LISR Bit 10) nachgebildet:
# gesetzt, sobald die Haelfte der Uebertragung da ist, geloescht durch LIFCR, neu moeglich nach dem naechsten Laden von NDTR.
LISR, LIFCR, S1CR, S1NDTR, HTIF1 = 0x00, 0x08, 0x28, 0x2C, 1 << 10
def halbzeit_merker(monitor):
    from System import Func, UInt32, UInt64, Int64
    bus = monitor.Machine.SystemBus
    dma = monitor.Machine["sysbus.dma1"]
    # 'alt': Merker eines frueheren Auftrags, den die Firmware nicht geloescht hat; auf dem Chip bleibt er bis LIFCR stehen
    # 'cr': Renode liest TEIE, HTIE, PL und CHSEL nicht zurueck; auf dem Chip bleiben sie stehen (auch bei Lesen-Aendern-Schreiben)
    st = {'n': 0, 'geloescht': False, 'alt': False, 'cr': 0}
    def halb(): return bool(st['n']) and bus.ReadDoubleWord(0x40026000 + S1NDTR) * 2 <= st['n']
    # EN und HTIE: ohne sie loest der Chip nichts aus. gnss_feed.py pulst die Leitung trotzdem, dann darf hier nichts stehen.
    def scharf(): return bus.ReadDoubleWord(0x40026000 + S1CR) & 1 == 1 and st['cr'] & 8 == 8
    def lesen(wert, offset):
        if int(offset) == S1CR: return UInt32(int(wert) | (st['cr'] & 0x0E03000C))
        if int(offset) == LISR and (st['alt'] or (not st['geloescht'] and halb() and scharf())): return UInt32(int(wert) | HTIF1)
        return wert
    def schreiben(wert, offset):
        if int(offset) == S1CR: st['cr'] = int(wert)
        elif int(offset) == S1NDTR:
            if halb() and not st['geloescht']: st['alt'] = True
            st['n'] = int(wert); st['geloescht'] = False
        elif int(offset) == LIFCR and int(wert) & HTIF1:
            st['alt'] = False
            if halb(): st['geloescht'] = True
        return wert
    fehler = None
    for typ in (UInt64, Int64):     # je nach Renode-Fassung
        try:
            bus.SetHookAfterPeripheralRead[UInt32](dma, Func[UInt32, typ, UInt32](lesen))
            bus.SetHookBeforePeripheralWrite[UInt32](dma, Func[UInt32, typ, UInt32](schreiben))
            return
        except TypeError as e: fehler = e
    raise fehler

def lauf(monitor, csv, sekunden, vorlauf):
    S = sym()
    gnss_feed.init(monitor)
    halbzeit_merker(monitor)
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
