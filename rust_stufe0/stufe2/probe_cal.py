# Zaehler fuer den Kalibrierungspfad und Stack-Hoechststand (IronPython in Renode). Aktiv mit PROBE_CAL=1
import os
import auswertung as A
_z = {}
_stacks = []
def installieren(monitor):
    if not os.environ.get('PROBE_CAL'): return
    A.symbole(); S = A._sym
    cpu = monitor.Machine["sysbus.cpu"]
    def hook(name):
        def f(pc, size): _z[name] = _z.get(name, 0) + 1
        return f
    for k in S:
        if k == 'trigger_compass_calibrator_3D_calculation' or k == 'larus_cal_calculate' or k == 'larus_cal_learn' or k.endswith('9calculateEv') and 'compass_calibrator' in k:
            _z[k] = 0; cpu.AddHook(S[k] & ~1, hook(k))
    st = os.environ.get('PROBE_STACKS')
    if st and os.path.exists(st):
        for z in open(st).read().splitlines():
            t = z.split()
            if len(t) >= 4: _stacks.append((int(t[0], 16), int(t[1], 16), t[3]))
def bericht(monitor):
    if not os.environ.get('PROBE_CAL'): return
    bus = monitor.Machine.SystemBus
    for k, v in sorted(_z.items()): print("PROBE_CAL aufrufe %s = %d" % (k, v))
    for adr, n, name in _stacks:
        d = bytearray(bus.ReadBytes(adr, n))
        free = 0
        while free < n and d[free] == 0xA5: free += 1
        print("PROBE_CAL stack %s @0x%X groesse=%d unbenutzt_unten=%d hoechststand=%d" % (name, adr, n, free, n - free))

# --- Zusatz: signal_debug_event-Histogramm (PROBE_DBG=1) und coordinates-Dump
_dbg = {}
def installieren_dbg(monitor):
    if not os.environ.get('PROBE_DBG'): return
    A.symbole(); S = A._sym
    cpu = monitor.Machine["sysbus.cpu"]
    names = [k for k in S if 'signal_debug_event' in k or 'signal_logger_event' in k]
    def f(pc, size):
        k = (int(cpu.GetRegister(0).RawValue), int(cpu.GetRegister(1).RawValue) & 0xFFFF)
        _dbg[k] = _dbg.get(k, 0) + 1
        if k[0] == 3 and _dbg.get('dump', 0) < 3 and 'USART_3_RX_buffer' in S:
            _dbg['dump'] = _dbg.get('dump', 0) + 1
            b = bytearray(monitor.Machine.SystemBus.ReadBytes(S['USART_3_RX_buffer'], 172))
            print("PROBE_DBG rxbuf " + "".join("%02x" % x for x in b))
    for n in names: cpu.AddHook(S[n] & ~1, f)
    print("PROBE_DBG haken: %s" % names)
def bericht_dbg(monitor):
    if not os.environ.get('PROBE_DBG'): return
    bus = monitor.Machine.SystemBus; S = A._sym
    for k, v in sorted((k, v) for k, v in _dbg.items() if k != 'dump'): print("PROBE_DBG event %d arg %d x %d" % (k[0], k[1], v))
    c = bytearray(bus.ReadBytes(S['coordinates'], 0x48))
    print("PROBE_DBG coordinates " + "".join("%02x" % b for b in c))


def gnss_rom_patch(monitor):
    """GNSS_ROM=<n>: Standardwert von GNSS_CONFIG in der Konfigurationstabelle (Flash) setzen. Noetig, weil der
    Communicator die Einstellung schon beim Start liest, die SD-ini aber erst spaeter eingelesen wird."""
    v = os.environ.get('GNSS_ROM')
    if not v: return
    import struct
    bus = monitor.Machine.SystemBus
    a0 = int(os.environ.get('PD_ADDR', '080469f4'), 16)
    for k in range(17):
        e = a0 + 28 * k
        nm = ''.join(chr(bus.ReadByte(e + 1 + j)) for j in range(11))
        if nm == 'GNSS_CONFIG':
            old = bus.ReadDoubleWord(e + 20)
            f = struct.unpack('<I', struct.pack('<f', float(v)))[0]
            bus.WriteDoubleWord(e + 20, f)
            print('PROBE_DBG GNSS_ROM %08x alt %08x neu %08x' % (e + 20, old, bus.ReadDoubleWord(e + 20)))
            return
    print('PROBE_DBG GNSS_ROM: Eintrag nicht gefunden')


def installieren_cfg(monitor):
    """PROBE_CFG=1: Konfigurationswerte ausgeben, die der Rust-Navigator beim Anlegen bekommt."""
    if not os.environ.get('PROBE_CFG'): return
    import struct
    A.symbole(); S = A._sym
    cpu = monitor.Machine["sysbus.cpu"]
    def f(pc, size):
        p = int(cpu.GetRegister(1).RawValue)
        b = bytearray(monitor.Machine.SystemBus.ReadBytes(p, 36))
        print("PROBE_CFG init cfg " + str(struct.unpack('<9f', bytes(b))))
        fg = os.environ.get('CFG_FORCE_GNSS')
        if fg:
            monitor.Machine.SystemBus.WriteDoubleWord(p + 12, struct.unpack('<I', struct.pack('<f', float(fg)))[0])
            print("PROBE_CFG gnss erzwungen %s" % fg)
    for n in S:
        if n == 'larus_navigator_init': cpu.AddHook(S[n] & ~1, f); print("PROBE_CFG haken")


def installieren_conf(monitor):
    try:
        _inst_conf(monitor)
    except Exception as e:
        import traceback
        print("PROBE_CONF setup-fehler %s" % traceback.format_exc())

def _inst_conf(monitor):
    """PROBE_CONF=1: configuration(40) = GNSS_CONFIG: Zeit, Aufrufer, Rueckgabewert (s0)."""
    if not os.environ.get('PROBE_CONF'): return
    import struct
    A.symbole(); S = A._sym
    cpu = monitor.Machine["sysbus.cpu"]
    names = [str(r) for r in cpu.GetAllRegisters()]
    s0 = names.index('S0')
    regs = list(cpu.GetRegisters())
    pend = {}
    def val():
        return struct.unpack('<f', struct.pack('<I', int(cpu.GetRegister(regs[s0]).RawValue) & 0xffffffff))[0]
    def rt(pc, size):
        if pend.get(pc):
            t = monitor.Machine.ElapsedVirtualTime.TimeElapsed.TotalMilliseconds
            try:
                print("PROBE_CONF t=%.1f ret=%.3f lr=%08x" % (t, val(), pc))
            except Exception as e:
                print("PROBE_CONF fehler2 %s" % e)
    hooked = set()
    def f(pc, size):
        try:
            if int(cpu.GetRegister(0).RawValue) != 40: return
            lr = int(cpu.GetRegister(14).RawValue) & ~1
            pend[lr] = True
            if lr not in hooked:
                hooked.add(lr); cpu.AddHook(lr, rt)
        except Exception as e:
            print("PROBE_CONF fehler %s" % e)
    ks = [k for k in S if k.startswith('_Z13configuration')]
    print('PROBE_CONF setup ok %s s0=%d' % (ks, s0))
    for a in os.environ.get('CONF_RET', '').split(','):
        if a: 
            ad = int(a, 16) & ~1
            pend[ad] = True; cpu.AddHook(ad, rt)
            def rt2(pc, size, ad=ad):
                pass


def installieren_dl(monitor):
    """PROBE_DL=1: set_used_length-Aufrufe der Verzoegerungsleitungen (C++-Firmware)."""
    if not os.environ.get('PROBE_DL'): return
    A.symbole(); S = A._sym
    cpu = monitor.Machine["sysbus.cpu"]
    def f(pc, size):
        print("PROBE_DL set_used_length pc=%08x this=%08x wert=%d" % (pc, int(cpu.GetRegister(0).RawValue), int(cpu.GetRegister(1).RawValue)))
    for k in S:
        if 'set_used_length' in k: cpu.AddHook(S[k] & ~1, f); print("PROBE_DL haken", k)


_ahrs = []
def installieren_ahrs(monitor):
    if not os.environ.get('PROBE_AHRS'): return
    A.symbole(); S = A._sym
    cpu = monitor.Machine["sysbus.cpu"]
    def f(pc, size):
        _ahrs.append(int(cpu.GetRegister(0).RawValue))
    k = [k for k in S if k.startswith('_ZN9AHRS_typeC1Ef')]
    for n in k: cpu.AddHook(S[n] & ~1, f)
    print("PROBE_AHRS haken", k)
def bericht_ahrs(monitor):
    if not os.environ.get('PROBE_AHRS'): return
    bus = monitor.Machine.SystemBus
    for a in _ahrs:
        print("PROBE_AHRS this=%08x used_gnss=%d used_heading=%d" % (a, bus.ReadDoubleWord(a + 760), bus.ReadDoubleWord(a + 888)))
