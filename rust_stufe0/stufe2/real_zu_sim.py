#!/usr/bin/env python3
"""Echtflug-Ausschnitt (.f64 aus replay/extract.py, 56 Spalten, 100 Hz) -> Simulator-Eingaben:
   GNSS-Flug-CSV (10 Hz, Format gnss/README.md) und Sensor-CSV (100 Hz, wie flug_zu_sensoren.py, t0 = 12 s).
usage: real_zu_sim.py ein.f64 start_s dauer_s gnss_aus.csv sensor_aus.csv
Nur Lesen der Eingabe. Sensorwerte unveraendert (Vorzeichen FRD -> MTi: -x, y, -z; Magnetfeld a.u. * 48 uT)."""
import sys, math, datetime
import numpy as np
f, s0, dur, gout, sout = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), sys.argv[4], sys.argv[5]
m = np.fromfile(f, dtype='<f8').reshape(-1, 56)
a = int(s0 * 100); r = m[a:a + int(dur * 100)]
C = dict(ax=0, ay=1, az=2, gx=3, gy=4, gz=5, mx=6, my=7, mz=8, pitot=9, p=10, lat=14, lon=15, up=16, vn=17, ve=18, vd=19,
         hh=21, mm=22, ss=23, nano=25)
h, mi, se = int(r[0, C['hh']]), int(r[0, C['mm']]), int(r[0, C['ss']])
d0 = datetime.datetime(2026, 6, 13, h, mi, se)
T0 = 12.0
with open(gout, 'w') as g:
    g.write('# Echtflug-Ausschnitt 260613_080609, Start %.0f s, %.0f s (real_zu_sim.py)\n# start_utc=%s\n' % (s0, dur, d0.strftime('%Y-%m-%dT%H:%M:%SZ')))
    g.write('t_s,lat_deg,lon_deg,alt_m,gs_mps,track_deg,vario_mps,druck_hpa,temp_c,staudruck_pa,ax,ay,az,gx,gy,gz,roll_deg,pitch_deg,yaw_deg,phase\n')
    for i in range(0, len(r), 10):
        x = r[i]
        gs = math.hypot(x[C['vn']], x[C['ve']]); tr = math.degrees(math.atan2(x[C['ve']], x[C['vn']])) % 360
        palt = 44330.77 * (1 - (x[C['p']] / 101325.0) ** 0.1902632)
        g.write(','.join('%.8g' % v for v in (i / 100.0, x[C['lat']], x[C['lon']], x[C['up']], gs, tr, -x[C['vd']], x[C['p']] / 100.0,
                15 - 0.0065 * palt, max(x[C['pitot']], 0), x[0], x[1], x[2], x[3], x[4], x[5], x[43], x[44], x[45])) + ',real\n')
with open(sout, 'w') as g:
    g.write('t,StaticPressurePa,TemperatureC,DynamicPressurePa,AccX,AccY,AccZ,GyroX,GyroY,GyroZ,MagX,MagY,MagZ\n')
    for i, x in enumerate(r):
        palt = 44330.77 * (1 - (x[C['p']] / 101325.0) ** 0.1902632)
        g.write(','.join('%.8g' % v for v in (i / 100.0 + T0, x[C['p']], 15 - 0.0065 * palt, max(x[C['pitot']], 0),
                -x[0], x[1], -x[2], -x[3], x[4], -x[5], -48 * x[6], 48 * x[7], -48 * x[8])) + '\n')
print(len(r), 'Saetze', d0)
