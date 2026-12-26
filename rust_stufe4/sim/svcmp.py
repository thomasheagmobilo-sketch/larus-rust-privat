#!/usr/bin/env python3
"""Vergleich zweier Replay-Logs (Aufzeichnung/Wiedergabe) je 100-Hz-Zyklus: Eingaben und Ausgaben (state_vector, Ausgabe des Vorzyklus).
Aufruf: svcmp.py A.rec B.rec [--mindestens ZYKLEN] [--kreisflug]
Mit --mindestens: Rueckgabe 0 nur, wenn so viele Zyklen verglichen wurden, alle Eingaben gleich sind und hoechstens q0 im
allerersten Datensatz abweicht (Anfangswert vor der ersten Rechnung). --kreisflug: der Flug muss Kreise enthalten."""
import sys, struct, collections
SZ_I=0x34+0x48; SZ_C=0x34+0x48+12+1; SZ_V=0x88
NAMES=["IAS","TAS","ground_speed","ground_track","vario","vario_average","user_wind.n","user_wind.e","user_wind.d","user_wind_avg.n","user_wind_avg.e","user_wind_avg.d",
 "flight_mode","q0","q1","q2","q3","roll","pitch","yaw","effective_vertical_acceleration","turn_rate","slip_angle","pitch_angle","G_load","pressure_altitude",
 "air_density","magnetic_disturbance","nav_acc_gnss.n","nav_acc_gnss.e","nav_acc_gnss.d","nav_induction.n","nav_induction.e","nav_induction.d"]
def load(p):
    d=open(p,'rb').read(); i=0; I=[];C=[];V=[];S=[]
    while i<len(d):
        t=chr(d[i]); i+=1
        n={'I':SZ_I,'C':SZ_C,'V':SZ_V,'S':4}[t]
        {'I':I,'C':C,'V':V,'S':S}[t].append(d[i:i+n]); i+=n
    return I,C,V,S
soll=int(sys.argv[sys.argv.index("--mindestens")+1]) if "--mindestens" in sys.argv else None
A=load(sys.argv[1]); B=load(sys.argv[2])
print("Datensaetze A: I=%d C=%d V=%d S=%d   B: I=%d C=%d V=%d S=%d"%(len(A[0]),len(A[1]),len(A[2]),len(A[3]),len(B[0]),len(B[1]),len(B[2]),len(B[3])))
n=min(len(A[1]),len(B[1]))
ein=sum(1 for k in range(n) if A[1][k]==B[1][k]); ns=min(len(A[3]),len(B[3])); sys_ok=sum(1 for k in range(ns) if A[3][k]==B[3][k])
print("Eingaben gleich (Init %s, Zyklen: %d von %d, system_state-Arg %d von %d)"%(A[0][:1]==B[0][:1], sum(1 for k in range(n) if A[1][k]==B[1][k]), n, sum(1 for k in range(min(len(A[3]),len(B[3]))) if A[3][k]==B[3][k]), min(len(A[3]),len(B[3]))))
bad=collections.Counter(); mx=collections.defaultdict(float); first={}; wo=collections.defaultdict(list)
nv=min(len(A[2]),len(B[2]))
cyc_diff=0
for k in range(nv):
    fa=struct.unpack('<34f',A[2][k]); fb=struct.unpack('<34f',B[2][k]); d=False
    for j in range(34):
        if A[2][k][4*j:4*j+4]!=B[2][k][4*j:4*j+4] and not (fa[j]!=fa[j] and fb[j]!=fb[j]):
            bad[j]+=1; d=True; mx[j]=max(mx[j],abs(fa[j]-fb[j]) if fa[j]==fa[j] and fb[j]==fb[j] else float('nan')); first.setdefault(j,k); wo[j].append(k)
    cyc_diff+=d
print("Zyklen mit Abweichung in der Ausgabe: %d von %d"%(cyc_diff,nv))
for j in range(34):
    print("  %-34s %s  (abweichend in %d Zyklen, erste bei Zyklus %s, groesste Differenz %s)"%(NAMES[j],"BITGLEICH" if bad[j]==0 else "ABWEICHEND",bad[j],first.get(j,"-"),("%.6g"%mx[j]) if bad[j] else "-"))
kreis=sum(1 for v in A[2][:nv] if abs(struct.unpack('<34f',v)[21])>0.1)
print("Zyklen mit Drehrate > 0,1 rad/s: %d"%kreis)
if soll is not None:
    f=[]
    if nv<soll or n<soll or ns<soll: f.append("nur %d/%d/%d Zyklen verglichen, erwartet %d"%(nv,n,ns,soll))
    if A[0][:1]!=B[0][:1] or not A[0] or ein!=n or sys_ok!=ns: f.append("Eingaben ungleich")
    andere=["%s (%d Zyklen ab %s, max %.3g)"%(NAMES[j],bad[j],wo[j][:5],mx[j]) for j in bad if not (NAMES[j]=="q0" and bad[j]==1 and first[j]==0)]
    if andere: f.append("Abweichungen in "+", ".join(andere))
    if "--kreisflug" in sys.argv and kreis<1000: f.append("kein Kreisflug im verglichenen Abschnitt")
    print("SVCMP OK" if not f else "SVCMP FEHLER: "+"; ".join(f))
    sys.exit(1 if f else 0)
