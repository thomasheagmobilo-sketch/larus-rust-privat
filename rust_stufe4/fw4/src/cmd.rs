//! Anschluss von `larus_cmd` (CAN_listener.cpp, NMEA_listener.cpp). Laeuft ganz im Vordergrund (100-Hz-Schleife und
//! Warteschleifen): damit schreibt niemand aus einem Interrupt ins EEPROM, und das Magnetometer wird nie halb gelesen.
#![allow(static_mut_refs)]
use crate::{can_out, comm, config, crash, nmea_out};
use crate::hw::millis;
use larus_algo::nav_ahrs::FlightState;
use larus_cmd::{CanAction, CanFrame, CanListener, Command, Effect, Fifo, NmeaListener, Params, Setting, EXTERNAL_MAGNETOMETER_AVAILABLE};

static mut CAN: CanListener = CanListener::new();
static mut NMEA: NmeaListener = NmeaListener::new();
/// `parameter_setting_queue` (Verbraucher: NMEA-Ausgabe)
pub static mut SETTINGS: Fifo<Setting, 8> = Fifo::new();
/// `communicator_command_queue` (Verbraucher: comm::cycle)
pub static mut COMMANDS: Fifo<Command, 2> = Fifo::new();
/// `sensor_orientation_changed`
pub static mut ORIENTATION_CHANGED: bool = false;
/// NMEA_listener.cpp: `delay(5000)` am Anfang, 100 ms Pause ohne Empfang
static mut NMEA_NEXT: Option<u32> = Some(5000);

/// `is_airborne()` (communicator.h)
pub fn airborne() -> bool { unsafe { comm::state_vector[12] != FlightState::OnGround as u32 as f32 } }

struct Store;
impl Params for Store {
    fn read(&mut self, id: u32) -> Option<f32> { config::read(id) }
    fn write(&mut self, id: u32, value: f32) -> bool { config::write(id, value) }
    fn airborne(&mut self) -> bool { airborne() }
}

fn send(f: &CanFrame) { can_out::enqueue(f.id, f.dlc as u8, &f.data); }
fn command(c: Command) { unsafe { COMMANDS.send(c); } }

fn expire() {
    if unsafe { CAN.magnetometer_expired(millis()) } {
        unsafe { comm::system_state &= !EXTERNAL_MAGNETOMETER_AVAILABLE; }
    }
}

fn can_frame(f: &CanFrame) {
    match unsafe { CAN.on_frame(f, millis(), &mut Store) } {
        CanAction::None => {}
        CanAction::Magnetometer(v) => unsafe { comm::external_magnetometer = v; comm::system_state |= EXTERNAL_MAGNETOMETER_AVAILABLE; },
        CanAction::Setting(s) => unsafe { SETTINGS.send(s); },
        CanAction::Command(c) => command(c),
        CanAction::Answer(a) => send(&a),
        CanAction::Reset => crash::user_reset(file!(), line!()),
        CanAction::Stored { event, effect } => {
            comm::signal_event(event);
            match effect {
                Some(Effect::Command(c)) => command(c),
                Some(Effect::SensorOrientationChanged) => unsafe { ORIENTATION_CHANGED = true; },
                None => {}
            }
        }
    }
}

pub fn service() {
    for _ in 0..can_out::RX_QUEUE {
        let Some(f) = can_out::take() else { break };
        can_frame(&f);
        expire();
    }
    expire();
    unsafe {
        let now = millis();
        if let Some(t) = NMEA_NEXT { if (now.wrapping_sub(t) as i32) < 0 { return; } }
        NMEA_NEXT = None;
        if !nmea_out::rx_ready() { NMEA.reset(); NMEA_NEXT = Some(now.wrapping_add(100)); return; }
        while let Some(b) = nmea_out::rx_take() {
            if let Some(f) = NMEA.push(b) { send(&f); }
        }
    }
}
