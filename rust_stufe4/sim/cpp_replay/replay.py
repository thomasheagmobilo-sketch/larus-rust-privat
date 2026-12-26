# Zyklus-genaue Aufzeichnung / Wiedergabe der Navigator-Eingaben in Renode (IronPython)
# REPLAY_MODE=rec|play, REPLAY_FILE=Pfad. Aufzeichnung: pro 100-Hz-Zyklus observations, coordinates, external_magnetometer,
# GNSS-Flag, system_state-Argument; dazu der state_vector (Ausgabe des Vorzyklus). Wiedergabe: dieselben Eingaben, nicht nach Zeit.
import os, struct
import auswertung as A
import System
import clr
from Antmicro.Renode.Peripherals.CPU import RegisterValue

# Die Druckaufgabe (hoehere Prioritaet) kann observations mitten im Zyklus aendern. Damit die Aufzeichnung enthaelt, was wirklich
# gerechnet wurde: die Argumente von on_new_pressure_data festhalten und vor der Dichtemessung (10 Hz) denselben Wert einsetzen.
# Nicht observations am Funktionseingang lesen: der Aufrufer hat die Werte vorher in s0/s1 geladen, und Renode nimmt Interrupts genau
# an dieser Sprungstelle an. Gelesen wird deshalb vom Stack, sobald die Funktion s0/s1 dort abgelegt hat (cppR.elf, ohne Optimierung):
# push {r7,lr}; sub sp,#16; add r7,sp,#0; str r0,[r7,#12]; vstr s0,[r7,#8]; vstr s1,[r7,#4]
VORSPANN = '80b584b000aff86087ed020ac7ed010a'
P0, P1 = 36, 48   # pitot_pressure, static_pressure, static_sensor_temperature in measurement_data_t
SZ = {'obs': 0x34, 'coord': 0x48, 'xmag': 12, 'sv': 0x88}
def installieren(monitor):
    mode = os.environ.get('REPLAY_MODE'); path = os.environ.get('REPLAY_FILE')
    if not mode: return
    A.symbole(); S = A._sym
    cpu = monitor.Machine["sysbus.cpu"]; bus = monitor.Machine.SystemBus
    def rd(name, n): return bytearray(bus.ReadBytes(S[name], n))
    def wr(name, data):
        arr = System.Array[System.Byte](list(bytearray(data)))
        bus.WriteBytes(arr, S[name])
    upd = [k for k in S if 'update_at_100_Hz' in k][0]
    st = {'cyc': 0, 'init': 0, 'sys': 0, 'n_over': 0, 'rec': None, 'p': None, 'spaet': 0, 'zurueck': 0, 'arg': []}
    recs = {'I': [], 'C': [], 'S': [], 'V': []}
    if mode == 'play':
        data = open(path, 'rb').read(); i = 0
        while i < len(data):
            t = ord(data[i]); i += 1
            if t == 73: n = SZ['obs'] + SZ['coord']
            elif t == 67: n = SZ['obs'] + SZ['coord'] + SZ['xmag'] + 1
            elif t == 83: n = 4
            elif t == 86: n = SZ['sv']
            else: break
            recs[chr(t)].append(data[i:i + n]); i += n
        print("REPLAY geladen: I=%d C=%d S=%d" % (len(recs['I']), len(recs['C']), len(recs['S'])))
        out = open(path + '.' + os.path.basename(os.environ.get('UART_DIR', 'x')) + '.play', 'wb')
    else:
        out = open(path, 'wb')
    def f_init(pc, size):
        if mode == 'play' and st['init'] < len(recs['I']):
            r = recs['I'][st['init']]; wr('observations', r[:SZ['obs']]); wr('coordinates', r[SZ['obs']:])
        st['init'] += 1
        out.write(b'I' + bytes(rd('observations', SZ['obs'])) + bytes(rd('coordinates', SZ['coord']))); out.flush()
    def f_cyc(pc, size):
        sv = bytes(rd('state_vector', SZ['sv']))  # Ausgabe des vorigen Zyklus
        if mode == 'play':
            if st['cyc'] < len(recs['C']):
                r = recs['C'][st['cyc']]; o = SZ['obs']; c = o + SZ['coord']; x = c + SZ['xmag']
                wr('observations', r[:o]); wr('coordinates', r[o:c]); wr('external_magnetometer', r[c:x]); wr('GNSS_new_data_ready', r[x:x + 1])
            else: st['n_over'] += 1
        st['cyc'] += 1
        rec = bytes(rd('observations', SZ['obs'])) + bytes(rd('coordinates', SZ['coord'])) + bytes(rd('external_magnetometer', SZ['xmag'])) + bytes(rd('GNSS_new_data_ready', 1))
        if mode == 'play':
            st['p'] = rec[P0:P1]
            out.write(b'C' + rec); out.write(b'V' + sv); out.flush()
        else: st['rec'] = (rec, sv)   # geschrieben in f_druck
    def f_druck(pc, size):
        if st['rec'] is None: return
        rec, sv = st['rec']; st['rec'] = None
        r7 = int(cpu.GetRegister(7).RawValue) & 0xFFFFFFFF
        a = bytes(bytearray(bus.ReadBytes(r7 + 4, 8)))   # pitot_pressure, static_pressure
        m = bytes(rd('observations', SZ['obs']))[P0:P1]
        p = a + m[8:]
        if a != m[:8]: st['arg'].append(st['cyc'])   # Zaehlung wie in svcmp.py: Datensatz, der die Ausgabe dieses Zyklus enthaelt
        if p != rec[P0:P1]: st['spaet'] += 1
        st['p'] = p
        out.write(b'C' + rec[:P0] + p + rec[P1:]); out.write(b'V' + sv); out.flush()
    def f_dichte(pc, size):
        if st['p'] is None: return
        o = bytes(rd('observations', SZ['obs']))
        if o[P0:P1] != st['p']:
            st['zurueck'] += 1; wr('observations', o[:P0] + st['p'] + o[P1:])
    def f_upd(pc, size):
        if mode == 'play' and st['sys'] < len(recs['S']):
            cpu.SetRegister(2, RegisterValue.Create(struct.unpack('<I', bytes(recs['S'][st['sys']]))[0], 32))
        st['sys'] += 1
        v = int(cpu.GetRegister(2).RawValue)
        out.write(b'S' + struct.pack('<I', v & 0xFFFFFFFF)); out.flush()
    cpu.AddHook(S['larus_replay_init'] & ~1, f_init)
    cpu.AddHook(S['larus_replay_cycle'] & ~1, f_cyc)
    cpu.AddHook(S[upd] & ~1, f_upd)
    # get_speed_accuracy_bad_status laeuft in update_at_10Hz unmittelbar vor dem Lesen von m.static_pressure
    druck, dichte = [S[[k for k in S if teil in k][0]] & ~1 for teil in ('on_new_pressure_data', 'get_speed_accuracy_bad_status')]
    code = ''.join('%02x' % b for b in bytearray(bus.ReadBytes(druck, len(VORSPANN) // 2)))
    if code != VORSPANN: raise Exception('replay.py: on_new_pressure_data beginnt anders als erwartet: ' + code)
    cpu.AddHook(druck + len(VORSPANN) // 2, f_druck)
    cpu.AddHook(dichte, f_dichte)
    def ende():
        print("REPLAY zyklen=%d init=%d upd=%d ueberzaehlig=%d druck_im_zyklus_neu=%d vor_dichte_zurueckgesetzt=%d argument_aelter=%d %s" % (st['cyc'], st['init'], st['sys'], st['n_over'], st['spaet'], st['zurueck'], len(st['arg']), st['arg'][:10]))
    global _ende
    _ende = ende
def bericht():
    try: _ende()
    except NameError: pass
