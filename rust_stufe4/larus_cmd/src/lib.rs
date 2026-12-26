//! Befehlsempfang der Larus-Sensorbox (Stufe 4): Befehle ueber CAN und NMEA (UART1) samt externem Magnetometer am CAN.
//! Nachbau von `Communication/CAN_listener.cpp` und `Communication/NMEA_listener.cpp` mit allen Eigenheiten und Grenzen.
//! Abgeleitet vom Code von Dr. Klaus Schaefer und Maximilian Betz (GPL-3.0); diese Bearbeitung GPL-3.0-or-later, nur lokal.
//!
//! Reine Logik ohne Hardware: Speicher und Flugzustand kommen ueber [`Params`], alles andere sind Rueckgabewerte.
//!
//! Zuordnung Rust -> C++:
//! * [`CanListener::on_frame`] = Rumpf der Schleife in `CAN_listener_task_runnable`
//! * [`CanListener::magnetometer_expired`] = die Pruefung `xTaskGetTickCount () - magnetometer_last_heard > 100`
//! * `CanListener::config_read_write` = `EEPROM_config_read_write`; [`PARAMETER_LIST`] = `parameter_list`
//! * [`usable_float`] = `usable_float`
//! * [`NmeaListener::push`] = Rumpf von `NMEA_listener_task_runnable` je Byte; [`NmeaListener::reset`] = Zweig ohne Byte
//! * [`nmea_checksum`] = `NMEA_checksum` (NMEA_format.cpp); [`my_atof`] = `my_atof` (ascii_support.cpp)
//! * [`Command`] = `communicator_command_t`, [`command_event`] = das Ereignis in `communicator_runnable`
//! * [`Fifo`] = die FreeRTOS-Queues `parameter_setting_queue` (8), `communicator_command_queue` (2), `calculation_request` (4)
//! * [`CalcRequests`] / [`calibration_event`] = `trigger_compass_calibrator_3D_calculation` / `magnetic_calculator_runnable`
#![cfg_attr(not(test), no_std)]

/// Klassischer CAN-Rahmen (`CANpacket`), Daten little endian
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CanFrame {
    pub id: u16,
    pub dlc: u16,
    pub data: [u8; 8],
}

impl CanFrame {
    fn h0(&self) -> u16 { u16::from_le_bytes([self.data[0], self.data[1]]) }
    fn w1(&self) -> u32 { u32::from_le_bytes([self.data[4], self.data[5], self.data[6], self.data[7]]) }
    fn sh(&self, k: usize) -> i16 { i16::from_le_bytes([self.data[2 * k], self.data[2 * k + 1]]) }
}

/// Zugriff auf EEPROM und Flugzustand
pub trait Params {
    /// `read_EEPROM_value`: None = Wert fehlt
    fn read(&mut self, id: u32) -> Option<f32>;
    /// `write_EEPROM_value`: true = gespeichert
    fn write(&mut self, id: u32, value: f32) -> bool;
    /// `is_airborne()`
    fn airborne(&mut self) -> bool;
}

/// `communicator_command_t` (NO_COMMAND = 0 wird nie gesendet)
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Command {
    MeasureCalibLeft = 1,
    MeasureCalibRight,
    MeasureCalibLevel,
    SetSensorRotation,
    FineTuneCalib,
    TimeConstantChanged,
    TunePressureGauges,
    GnssConfigChanged,
    HorizonLockChanged,
}

/// `parameter_type`
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SettingType {
    McReady = 0,
    Ballast,
    Bugs,
    Qnh,
    VarioMode,
}

/// `parameter_setting_message` (C++-Verbraucher: NMEA-Ausgabe, `format_PLARS`)
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Setting {
    pub kind: SettingType,
    pub value: f32,
}

/// Folge eines erfolgreich gespeicherten Werts
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Effect {
    /// in `communicator_command_queue` stellen
    Command(Command),
    /// `sensor_orientation_changed.set()`: der Communicator wendet es ausserhalb des Flugs an
    SensorOrientationChanged,
}

/// Was ein CAN-Rahmen ausloest (hoechstens eines je Rahmen)
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum CanAction {
    None,
    /// nach `external_magnetometer` (uT) kopieren und [`EXTERNAL_MAGNETOMETER_AVAILABLE`] setzen
    Magnetometer([f32; 3]),
    Setting(Setting),
    Command(Command),
    /// Antwort auf "Wert lesen": senden, ein volles Postfach ignorieren
    Answer(CanFrame),
    /// Neustart verlangt: `user_reset_reason` = [`RESET_REASON`], `user_initiated_reset` = true, dann Ausnahme ausloesen
    Reset,
    /// Schreibversuch: erst `signal_logger_event(event)`, dann `effect`
    Stored { event: u32, effect: Option<Effect> },
}

pub const RESET_REASON: &str = "CAN reset command";
/// Bit in `system_state`
pub const EXTERNAL_MAGNETOMETER_AVAILABLE: u32 = 0x800;
pub const EEPROM_CONFIGURATION_CHANGED: u32 = 4;
pub const CAN_COMMAND_RECEIVED: u32 = 5;
pub const MAG_CALIBRATION_DONE: u32 = 1;
pub const EXT_MAG_CALIBRATION_DONE: u32 = 2;

pub const CAN_ID_MAGNETOMETER: u16 = 0x070;
pub const CAN_ID_CONFIG_ANSWER: u16 = 0x12f;
/// Kennung der von der NMEA-Schnittstelle erzeugten Rahmen
pub const CAN_ID_NMEA_SETTING: u16 = 0x522;

pub const ITEM_MC: u16 = 0x01;
pub const ITEM_BUGS: u16 = 0x03;
pub const ITEM_QNH: u16 = 0x04;
pub const ITEM_VARIO_MODE: u16 = 0x09;
pub const ITEM_BALLAST_FRACTION: u16 = 0x0A;
pub const CMD_MEASURE_LEFT: u16 = 0x3000;
pub const CMD_MEASURE_RIGHT: u16 = 0x3001;
pub const CMD_MEASURE_LEVEL: u16 = 0x3002;
pub const CMD_CALCULATE: u16 = 0x3003;
pub const CMD_TUNE: u16 = 0x3004;
pub const CMD_RESET_SENSOR: u16 = 0x3005;

pub const PARAMETER_OFFSET: u16 = 0x2000;
/// CAN-Parameter 0x2000 + Index -> EEPROM-Kennung
pub const PARAMETER_LIST: [u32; 17] = [1, 2, 3, 4, 5, 6, 17, 30, 31, 32, 33, 40, 41, 42, 43, 35, 34];

/// NaN, unendlich und denormale Zahlen am Bitmuster abweisen (FPU-Ausnahme auf dem Geraet)
pub fn usable_float(bits: u32) -> bool {
    let exponent = (bits >> 23) & 0xff;
    exponent != 0xff && (exponent != 0 || (bits & 0x7f_ffff) == 0)
}

/// `CLIP` (embedded_math.h)
fn clip(x: f32, min: f32, max: f32) -> f32 {
    if x < min { min } else if x > max { max } else { x }
}

/// Zustand der Aufgabe CAN_RX. Sie abonniert `(id & 0x040F) == 0x0402` und `(id & 0x0FFF) == 0x070`;
/// andere Rahmen loesen hier ohnehin nichts aus.
#[derive(Debug, Clone, Copy, Default)]
pub struct CanListener {
    magnetometer_last_heard: u32,
}

impl CanListener {
    pub const fn new() -> Self { CanListener { magnetometer_last_heard: 0 } }

    /// Einen empfangenen Rahmen verarbeiten. `now_ms`: Millisekunden-Zaehler (FreeRTOS-Tick), darf ueberlaufen.
    pub fn on_frame(&mut self, p: &CanFrame, now_ms: u32, store: &mut impl Params) -> CanAction {
        if p.id == CAN_ID_MAGNETOMETER && p.dlc == 6 {
            self.magnetometer_last_heard = now_ms;
            let v = |k| p.sh(k) as f32 * 0.01333333f32; // 75 LSB / uTesla
            return CanAction::Magnetometer([v(0), v(1), v(2)]);
        }
        if !((p.id & 0x40F) == 0x402 && p.dlc >= 2) { return CanAction::None; }

        // Wert aus Byte 4..8, nur wenn er im Rahmen steht und brauchbar ist
        let value = if p.dlc >= 8 && usable_float(p.w1()) { Some(f32::from_bits(p.w1())) } else { None };
        let setting = |kind, v: Option<f32>| match v {
            Some(value) => CanAction::Setting(Setting { kind, value }),
            None => CanAction::None,
        };
        match p.h0() {
            ITEM_MC => setting(SettingType::McReady, value.map(|v| clip(v, 0.0, 5.0))),
            ITEM_BUGS => setting(SettingType::Bugs, value),
            ITEM_QNH => setting(SettingType::Qnh, value.map(|v| clip(v, 87000.0, 110000.0))),
            ITEM_VARIO_MODE => setting(SettingType::VarioMode, (p.dlc >= 3).then(|| p.data[2] as f32)),
            ITEM_BALLAST_FRACTION => setting(SettingType::Ballast, value),
            CMD_MEASURE_LEFT => CanAction::Command(Command::MeasureCalibLeft),
            CMD_MEASURE_RIGHT => CanAction::Command(Command::MeasureCalibRight),
            CMD_MEASURE_LEVEL => CanAction::Command(Command::MeasureCalibLevel),
            CMD_CALCULATE => CanAction::Command(Command::SetSensorRotation),
            CMD_TUNE => CanAction::Command(Command::FineTuneCalib),
            CMD_RESET_SENSOR => CanAction::Reset,
            _ => Self::config_read_write(p, store),
        }
    }

    /// true: seit mehr als 100 ms kein Magnetometer, [`EXTERNAL_MAGNETOMETER_AVAILABLE`] loeschen.
    /// Nach jedem Rahmen und spaetestens alle 100 ms aufrufen.
    pub fn magnetometer_expired(&self, now_ms: u32) -> bool {
        now_ms.wrapping_sub(self.magnetometer_last_heard) > 100
    }

    /// Lesen (Byte 2 = 0) oder Schreiben (Byte 2 = 1) eines EEPROM-Werts
    fn config_read_write(p: &CanFrame, store: &mut impl Params) -> CanAction {
        let command = p.h0();
        if command < PARAMETER_OFFSET { return CanAction::None; }
        let Some(&id) = PARAMETER_LIST.get((command - PARAMETER_OFFSET) as usize) else { return CanAction::None };
        if p.dlc < 3 { return CanAction::None; }
        match p.data[2] {
            0 => {
                let Some(value) = store.read(id) else { return CanAction::None };
                let mut data = [0u8; 8];
                data[..2].copy_from_slice(&command.to_le_bytes());
                data[4..].copy_from_slice(&value.to_bits().to_le_bytes());
                CanAction::Answer(CanFrame { id: CAN_ID_CONFIG_ANSWER, dlc: 8, data })
            }
            1 => {
                if p.dlc != 8 || !usable_float(p.w1()) { return CanAction::None; }
                let value = f32::from_bits(p.w1());
                let tilt = matches!(id, 1..=3);
                // im Flug werden neue Einbauwinkel nicht einmal gespeichert
                if tilt && store.airborne() { return CanAction::None; }
                let old = store.read(id);
                let success = store.write(id, value);
                let event = EEPROM_CONFIGURATION_CHANGED | ((id << 8) + if success { 0x10000 } else { 0 });
                let effect = if !success {
                    None
                } else {
                    match id {
                        // nur bei echter Aenderung: Wiederholung startet die Lagerechnung nicht neu
                        1..=3 => {
                            let changed = match old {
                                None => true,
                                Some(old) => match store.read(id) { None => true, Some(new) => new != old },
                            };
                            changed.then_some(Effect::SensorOrientationChanged)
                        }
                        30..=33 | 35 => Some(Effect::Command(Command::TimeConstantChanged)),
                        41..=43 => Some(Effect::Command(Command::GnssConfigChanged)),
                        4..=6 => Some(Effect::Command(Command::TunePressureGauges)),
                        34 => Some(Effect::Command(Command::HorizonLockChanged)),
                        _ => None,
                    }
                };
                CanAction::Stored { event, effect }
            }
            _ => CanAction::None,
        }
    }
}

/// Zeilenpuffer des Originals: laengstens 39 Zeichen je Satz (`$` bis zweite Pruefsummenziffer)
pub const MAX_LEN: usize = 40;

/// Zustand der Aufgabe NMEA_IN. Der CAN-Datenblock bleibt wie im Original zwischen den Saetzen stehen:
/// Vario-Mode-Rahmen tragen in Byte 3..8 den Rest des letzten Wert-Satzes.
#[derive(Debug, Clone, Copy)]
pub struct NmeaListener {
    buf: [u8; MAX_LEN],
    i: usize,
    len: usize,
    data: [u8; 8],
}

impl Default for NmeaListener {
    fn default() -> Self { Self::new() }
}

impl NmeaListener {
    pub const fn new() -> Self { NmeaListener { buf: [0; MAX_LEN], i: 0, len: 0, data: [0; 8] } }

    /// angefangenen Satz verwerfen (Empfang ohne Byte; das Original wartet danach 100 ms)
    pub fn reset(&mut self) {
        self.i = 0;
        self.len = 0;
    }

    /// Ein empfangenes Byte; Rueckgabe: auf den CAN-Bus zu sendender Rahmen
    pub fn push(&mut self, byte: u8) -> Option<CanFrame> {
        if byte == b'$' { self.reset(); }
        if self.i >= MAX_LEN - 1 {
            self.reset(); // ueberlang: dieses Byte geht verloren
            return None;
        }
        self.buf[self.i] = byte;
        self.i += 1;
        if byte == b'*' { self.len = self.i + 2; }
        if self.i != self.len { return None; }
        let frame = self.sentence();
        self.reset();
        frame
    }

    fn sentence(&mut self) -> Option<CanFrame> {
        if !nmea_checksum(&self.buf[..self.len]) { return None; }
        let cut = &self.buf[..self.len - 2]; // ohne die Pruefsumme
        let s = &cut[..cut.iter().position(|&c| c == 0).unwrap_or(cut.len())];
        let d = &mut self.data;
        let item = |d: &mut [u8; 8], item: u16| d[..2].copy_from_slice(&item.to_le_bytes());
        // data_h[0], data_h[1] = 0, data_f[1]
        let fill = |d: &mut [u8; 8], id: u16, v: f32| {
            item(d, id);
            d[2..4].fill(0);
            d[4..].copy_from_slice(&v.to_bits().to_le_bytes());
        };

        let send = if let Some(t) = s.strip_prefix(b"$PLARS,H,MC,") {
            let v = my_atof(t);
            fill(d, ITEM_MC, v);
            starts_number(t) && v.is_finite()
        } else if let Some(t) = s.strip_prefix(b"$PLARS,H,BAL,") {
            let v = my_atof(t);
            fill(d, ITEM_BALLAST_FRACTION, v);
            starts_number(t) && v.is_finite()
        } else if let Some(t) = s.strip_prefix(b"$PLARS,H,BUGS,") {
            let v = clip(my_atof(t), 0.0, 50.0) * 0.01 + 1.0; // 1.0 ... 1.5
            fill(d, ITEM_BUGS, v);
            starts_number(t) && v.is_finite()
        } else if let Some(t) = s.strip_prefix(b"$PLARS,H,QNH,") {
            let v = my_atof(t);
            item(d, ITEM_QNH);
            d[2..4].fill(0);
            let ok = starts_number(t) && v >= 870.0 && v <= 1100.0;
            if ok { d[4..].copy_from_slice(&(v * 100.0).to_bits().to_le_bytes()); } // hPa -> Pa
            ok
        } else {
            let mode = if s.starts_with(b"$PLARS,H,CIR,0") {
                1 // Sollfahrt
            } else if s.starts_with(b"$PLARS,H,CIR,1") {
                0 // Vario / Kreisen
            } else if s == b"$g,s0*" {
                0
            } else if s == b"$g,s1*" {
                1
            } else {
                return None;
            };
            item(d, ITEM_VARIO_MODE);
            d[2] = mode;
            true
        };
        send.then_some(CanFrame { id: CAN_ID_NMEA_SETTING, dlc: 8, data: self.data })
    }
}

/// Zeichen wie in einem C-String: hinter dem Ende steht 0
fn at(s: &[u8], k: usize) -> u8 {
    s.get(k).copied().unwrap_or(0)
}

fn starts_number(s: &[u8]) -> bool {
    let mut k = 0;
    if at(s, k) == b'-' || at(s, k) == b'+' { k += 1; }
    if at(s, k) == b'.' { k += 1; }
    at(s, k).is_ascii_digit()
}

/// `$` ... `*HH` (Grossbuchstaben) und danach Ende bzw. Nullbyte
pub fn nmea_checksum(line: &[u8]) -> bool {
    const HEX: &[u8; 16] = b"0123456789ABCDEF";
    if at(line, 0) != b'$' { return false; }
    let mut sum = 0u8;
    let mut p = 1;
    while at(line, p) != 0 && at(line, p) != b'*' {
        sum ^= at(line, p);
        p += 1;
    }
    at(line, p) == b'*'
        && HEX[(sum >> 4) as usize] == at(line, p + 1)
        && HEX[(sum & 0x0f) as usize] == at(line, p + 2)
        && at(line, p + 3) == 0
}

/// ASCII -> float wie im Original: in double gerechnet, zu gross = +-unendlich, kleiner als FLT_MIN
/// (auch jede negative Null) = +0, unlesbar = 0
pub fn my_atof(s: &[u8]) -> f32 {
    let mut k = 0;
    let mut sign = 1.0f32;
    if at(s, k) == b'+' || at(s, k) == b'-' {
        if at(s, k) == b'-' { sign = -1.0; }
        k += 1;
    }
    let mut v = 0.0f64;
    while at(s, k).is_ascii_digit() {
        v = v * 10.0 + (at(s, k) - b'0') as f64;
        k += 1;
    }
    if at(s, k) == b'.' {
        let mut p = 0.1f64;
        k += 1;
        while at(s, k).is_ascii_digit() {
            v += (at(s, k) - b'0') as f64 * p;
            p *= 0.1;
            k += 1;
        }
    }
    if at(s, k) == b'e' || at(s, k) == b'E' {
        k += 1;
        let mut es = 1i32;
        if at(s, k) == b'+' || at(s, k) == b'-' {
            if at(s, k) == b'-' { es = -1; }
            k += 1;
        }
        let mut e = 0i32;
        while at(s, k).is_ascii_digit() {
            if e < 100 { e = e * 10 + (at(s, k) - b'0') as i32; }
            k += 1;
        }
        let mut scale = 1.0f64;
        e *= es;
        while e > 0 { scale *= 10.0; e -= 1; }
        while e < 0 { scale *= 0.1; e += 1; }
        if v != 0.0 { v *= scale; }
    }
    if v > f32::MAX as f64 { return sign * f32::INFINITY; }
    if v < f32::MIN_POSITIVE as f64 { return 0.0; }
    sign * v as f32
}

/// Ereignis, das der Communicator je empfangenem Befehl meldet
pub fn command_event(command: Command) -> u32 {
    CAN_COMMAND_RECEIVED | ((command as u32) << 8)
}

/// Warteschlange fester Laenge; voll: der neue Eintrag wird verworfen (`send` blockiert hier nie)
#[derive(Debug, Clone, Copy)]
pub struct Fifo<T: Copy, const N: usize> {
    items: [Option<T>; N],
    head: usize,
    count: usize,
}

impl<T: Copy, const N: usize> Default for Fifo<T, N> {
    fn default() -> Self { Self::new() }
}

impl<T: Copy, const N: usize> Fifo<T, N> {
    pub const fn new() -> Self { Fifo { items: [None; N], head: 0, count: 0 } }
    pub fn send(&mut self, item: T) -> bool {
        if self.count >= N { return false; }
        self.items[(self.head + self.count) % N] = Some(item);
        self.count += 1;
        true
    }
    pub fn receive(&mut self) -> Option<T> {
        if self.count == 0 { return None; }
        let item = self.items[self.head].take();
        self.head = (self.head + 1) % N;
        self.count -= 1;
        item
    }
    pub fn len(&self) -> usize { self.count }
    pub fn is_empty(&self) -> bool { self.count == 0 }
}

/// Auftraege an die Kompass-Rechnung; `true` = externer Kompass
pub type CalcRequests = Fifo<bool, 4>;

/// Ereignis nach der Kompass-Rechnung
pub fn calibration_event(external: bool, success: bool) -> u32 {
    let event = if external { EXT_MAG_CALIBRATION_DONE } else { MAG_CALIBRATION_DONE };
    event | if success { 0x100 } else { 0 }
}

#[cfg(test)]
mod tests;
