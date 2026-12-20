# Laeuft INNERHALB von Renode (IronPython, ueber "include @gnss_feed.py").
# Speist UBX-Rahmen aus einer Flug-CSV in die UART der Firmware ein, im Takt der VIRTUELLEN Zeit:
# je Schritt (Standard 0,1 s) Rahmen schreiben, dann "emulation RunFor". Auch von CPython importierbar (Testzwecke).
import os
import sys
import math
import datetime

_hier = os.environ.get("GNSS_DIR", "/Volumes/Arbeit/bau/renode_sim/larus_s2/gnss")
if _hier not in sys.path:
    sys.path.insert(0, _hier)
import gnss_ubx as ubx


PROBE_S = float(os.environ.get("GNSS_PROBE", "0") or 0)


def csv_lesen(pfad):
    meta = {}
    kopf = None
    rows = []
    for z in open(pfad):
        z = z.strip()
        if not z:
            continue
        if z.startswith("#"):
            if "=" in z:
                k, v = z[1:].strip().split("=", 1)
                meta[k.strip()] = v.strip()
            continue
        if kopf is None:
            kopf = z.split(",")
            continue
        w = z.split(",")
        r = {}
        for k, v in zip(kopf, w):
            r[k] = v if k == "phase" else float(v)
        rows.append(r)
    return meta, rows


def utc_start(meta):
    s = meta.get("start_utc", "2026-06-20T10:00:00Z")
    return datetime.datetime.strptime(s, "%Y-%m-%dT%H:%M:%SZ")


def frames_fuer(r, zeit, modus, num_sv=14, basis=1.44, fix=3, relpos_zuerst=False):
    """UBX-Bytes fuer eine CSV-Zeile. modus: m9n | f9p | x20d."""
    gs = r["gs_mps"]
    kurs = math.radians(r["track_deg"])
    vn, ve, vd = gs * math.cos(kurs), gs * math.sin(kurs), -r["vario_mps"]
    wd = (zeit.weekday() + 1) % 7  # Sonntag=0
    itow = ((wd * 24 + zeit.hour) * 3600 + zeit.minute * 60 + zeit.second) * 1000
    flags = 0x01 if fix == 3 else 0x00
    pvt = ubx.nav_pvt((zeit.year, zeit.month, zeit.day, zeit.hour, zeit.minute, zeit.second), 0,
                      r["lat_deg"], r["lon_deg"], r["alt_m"], r["alt_m"] + 47.0, vn, ve, vd, gs,
                      r["track_deg"], fix_type=fix, num_sv=num_sv, itow_ms=itow, flags=flags)
    if modus == "m9n":
        return pvt
    yaw = math.radians(r["yaw_deg"])
    n, e, d = basis * math.cos(yaw), basis * math.sin(yaw), 0.0
    if modus == "f9p":
        rel = ubx.nav_relposned(n, e, d, basis, r["yaw_deg"], itow)
    else:
        rel = ubx.nav_relposned_x20d(n, e, d, basis, r["yaw_deg"], itow)
    return (rel + pvt) if relpos_zuerst else (pvt + rel)


_maschine = None


def init(monitor):
    global _maschine
    _maschine = monitor.Machine


def symbole():
    """Liest symbole.resc (von symbole_holen.sh erzeugt) -> dict Name -> Adresse."""
    d = {}
    for z in open(os.path.join(_hier, "symbole.resc")):
        z = z.strip()
        if z.startswith("$") and "=" in z:
            k, v = z[1:].split("=", 1)
            d[k] = int(v, 16)
    return d


def dma_bereit(bus, n=None):
    """Firmware hat USART3-RX per DMA frisch scharf geschaltet: USART3 CR3.DMAR, DMA1 Stream1 EN und
    (wenn n gegeben) Restzaehler NDTR == n (Renode loescht EN nach Ende nicht, daher der Zaehler)."""
    ok = (bus.ReadDoubleWord(0x40004814) & 0x40) != 0 and (bus.ReadDoubleWord(0x40026028) & 1) != 0
    if ok and n is not None:
        ok = bus.ReadDoubleWord(0x4002602C) == n
    return ok


def warten_auf_gnss_task(monitor, max_s=60.0):
    """Laeuft in Schritten von 0,25 s, bis die Firmware USART3 initialisiert hat (huart3.Instance != 0)."""
    sym = symbole()
    bus = monitor.Machine.SystemBus
    t = 0.0
    while t < max_s:
        if bus.ReadDoubleWord(sym["ADR_HUART3"]) != 0 and dma_bereit(bus):
            return t
        monitor.Parse('emulation RunFor "0.25"')
        t += 0.25
    return -1.0


def empfangsgroesse(modus):
    # Groesse des DMA-Puffers der Firmware: PVT = 100 Byte, plus Heading-Satz bei f9p (72) / x20d (68)
    return {"m9n": 100, "f9p": 172, "x20d": 168}[modus]


def fahren(monitor, csv, modus="m9n", sekunden=20.0, vorlauf=3.0, start=0.0, uart="sysbus.usart3",
           schritt=0.1, fix_ab=0.0, fix_bis=1e9, log=None, warten=True, ereignisse=None):
    """Haupt-Schleife. Rueckgabe: Anzahl gesendeter Rahmen-Gruppen."""
    meta, rows = csv_lesen(csv)
    t0 = utc_start(meta)
    machine = monitor.Machine
    u = machine[uart]
    if vorlauf > 0:
        monitor.Parse('emulation RunFor "%f"' % vorlauf)
    if warten:
        w = warten_auf_gnss_task(monitor)
        print("GNSS-Task nach %.2f s (nach Vorlauf) bereit" % w)
        if w < 0:
            print("GNSS_FEHLER: USART3-Task startet nicht (huart3.Instance bleibt 0)")
    n = 0
    # Ereignisse: Liste (t_flug_s, "monitorbefehl" | "fixoff" | "fixon"), in Flugzeit
    ev = sorted(ereignisse or [], key=lambda x: x[0])
    ev_i = 0
    fix_aus = False
    anz = int(round(sekunden / schritt))
    i0 = int(round(start / 0.1))
    for k in range(anz):
        idx = min(i0 + k, len(rows) - 1)
        r = rows[idx]
        t = k * schritt
        while ev_i < len(ev) and ev[ev_i][0] <= t:
            befehl = ev[ev_i][1]
            ev_i += 1
            print("EREIGNIS t=%.1f: %s" % (t, befehl))
            if befehl == "fixoff":
                fix_aus = True
            elif befehl == "fixon":
                fix_aus = False
            else:
                monitor.Parse(befehl)
        if PROBE_S and (k % int(round(PROBE_S / schritt)) == 0):
            import auswertung
            auswertung.probe(monitor, t)
        fix = 3 if (fix_ab <= t < fix_bis and not fix_aus) else 0
        data = frames_fuer(r, t0 + datetime.timedelta(seconds=r["t_s"]), modus, fix=fix,
                           num_sv=14 if fix else 0)
        # Rahmen erst senden, wenn die Firmware den DMA-Empfang wieder scharf hat (sonst bleibt RXNE haengen)
        bus = machine.SystemBus
        extra = 0
        while not dma_bereit(bus, empfangsgroesse(modus)) and extra < 40:
            monitor.Parse('emulation RunFor "0.001"')
            extra += 1
        # Renodes DMA liefert nur den "Transfer fertig"-Interrupt, die Firmware wartet aber zuerst auf den
        # "Halbzeit"-Interrupt (zwei getrennte xTaskNotifyWait in GNSS_driver.cpp). Daher: erste Haelfte senden,
        # Interrupt (NVIC 12 = DMA1 Stream1) von Hand pulsen, zweite Haelfte senden.
        if os.environ.get('GNSS_DEBUG'):
            print('vor step %d ndtr %d m0ar %08x' % (k, bus.ReadDoubleWord(0x4002602C), bus.ReadDoubleWord(0x40026034)))
        halb = len(data) // 2
        for b in data[:halb]:
            u.WriteChar(b)
        monitor.Parse('emulation RunFor "%f"' % (halb * 10.0 / 115200.0 + 0.0005))
        nvic = machine["sysbus.nvic"]
        nvic.OnGPIO(12, True)
        monitor.Parse('emulation RunFor "0.0005"')
        nvic.OnGPIO(12, False)
        for b in data[halb:]:
            u.WriteChar(b)
        extra += int(round((halb * 10.0 / 115200.0 + 0.0010) * 1000.0))
        n += 1
        if os.environ.get('GNSS_DEBUG'):
            print('step %d extra %d ndtr %d m0ar %08x par %08x' % (k, extra, bus.ReadDoubleWord(0x4002602C), bus.ReadDoubleWord(0x40026034), bus.ReadDoubleWord(0x40026030)))
        monitor.Parse('emulation RunFor "%f"' % max(0.001, schritt - extra * 0.001))
        if log and (k % 50 == 0):
            monitor.Parse('echo "GNSS t=%.1f"' % t)
    return n


def ereignisse_aus_text(text):
    """'120:sdio RemoveCard;125:sdio InsertCard;300:fixoff' -> Liste"""
    out = []
    for teil in (text or "").split(";"):
        teil = teil.strip()
        if teil:
            t, _, b = teil.partition(":")
            out.append((float(t), b.strip()))
    return out
