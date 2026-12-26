# Kopie von rust_stufe0/stufe2/replay.py: Symbole aus NM_FILE (Rust-Firmware fw4 mit Feature replay)
# Zyklus-genaue Aufzeichnung / Wiedergabe der Navigator-Eingaben in Renode (IronPython)
# REPLAY_MODE=rec|play, REPLAY_FILE=Pfad. Aufzeichnung: pro 100-Hz-Zyklus observations, coordinates, external_magnetometer,
# GNSS-Flag, system_state-Argument; dazu der state_vector (Ausgabe des Vorzyklus). Wiedergabe: dieselben Eingaben, nicht nach Zeit.
import os, struct
import System
import clr
from Antmicro.Renode.Peripherals.CPU import RegisterValue

MS5611_STATIC_AVAILABLE = 0x80
SZ = {'obs': 0x34, 'coord': 0x48, 'xmag': 12, 'sv': 0x88}
def installieren(monitor):
    mode = os.environ.get('REPLAY_MODE'); path = os.environ.get('REPLAY_FILE')
    if not mode: return
    S = {}
    for z in open(os.environ["NM_FILE"]).read().splitlines():
        t = z.split()
        if len(t) == 3: S[t[2]] = int(t[0], 16)
    cpu = monitor.Machine["sysbus.cpu"]; bus = monitor.Machine.SystemBus
    def rd(name, n): return bytearray(bus.ReadBytes(S[name], n))
    def wr(name, data):
        arr = System.Array[System.Byte](list(bytearray(data)))
        bus.WriteBytes(arr, S[name])
    upd = [k for k in S if 'update_at_100_Hz' in k][0]
    st = {'cyc': 0, 'init': 0, 'sys': 0, 'n_over': 0}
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
        out.write(b'C' + rec); out.write(b'V' + sv); out.flush()
    def f_upd(pc, size):
        if mode == 'play' and st['sys'] < len(recs['S']):
            cpu.SetRegister(2, RegisterValue.Create(struct.unpack('<I', bytes(recs['S'][st['sys']]))[0], 32))
            # update_at_10hz liest die globale Variable, nicht das Argument. Ohne Sensoren setzt hier niemand das Bit des Drucksensors,
            # und die Luftdichte wuerde nie gemessen: aus der Aufzeichnung uebernehmen
            rec = struct.unpack('<I', bytes(recs['S'][st['sys']]))[0]
            own = struct.unpack('<I', bytes(rd('system_state', 4)))[0]
            wr('system_state', struct.pack('<I', (own & ~MS5611_STATIC_AVAILABLE & 0xFFFFFFFF) | (rec & MS5611_STATIC_AVAILABLE)))
        st['sys'] += 1
        v = int(cpu.GetRegister(2).RawValue)
        out.write(b'S' + struct.pack('<I', v & 0xFFFFFFFF)); out.flush()
    cpu.AddHook(S['larus_replay_init'] & ~1, f_init)
    cpu.AddHook(S['larus_replay_cycle'] & ~1, f_cyc)
    cpu.AddHook(S[upd] & ~1, f_upd)
    def ende():
        print("REPLAY zyklen=%d init=%d upd=%d ueberzaehlig=%d" % (st['cyc'], st['init'], st['sys'], st['n_over']))
    global _ende
    _ende = ende
def bericht():
    try: _ende()
    except NameError: pass
