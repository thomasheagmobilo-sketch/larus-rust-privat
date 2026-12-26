//! Zustandsautomaten der beiden Empfangsaufgaben und der GNSS-Teil der Communicator-Schleife.
//!
//! Regeln fuer den Aufrufer:
//! * Zuerst einmal `Event::Start`, danach je DMA-Interrupt genau ein Ereignis (auch wenn HT und TC zugleich stehen:
//!   C++ gibt je Interrupt eine Benachrichtigung) und regelmaessig `Event::Tick` (mindestens je 10 ms; kuerzer ist
//!   treuer, die Fristen 10/25 ms haengen daran).
//! * `now_ms` ist beim DMA-Ereignis der Zeitpunkt des Interrupts.
//! * Aktionen in der gelieferten Reihenfolge ausfuehren.
//! * UART-Fehler (ORE usw.) nicht melden; `Event::Error` ist nur der DMA-Fehlerinterrupt. Er zaehlt wie in C++ als
//!   Benachrichtigung.
use crate::config::{self, Receiver};
use crate::parse::{self, Coordinates};
use crate::{D_GNSS_AVAILABLE, GNSS_AVAILABLE};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event { Start, Half, Full, Error, Tick, ArmFailed }

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Action {
    SetBaud(u32),
    /// per Interrupt senden (`HAL_UART_Transmit_IT`)
    Transmit(&'static [u8]),
    /// DMA-Empfang mit n Byte ab Pufferanfang starten; ORE/DR vorher loeschen wie `HAL_UART_Receive_DMA`
    Arm(usize),
    Abort,
    /// `GNSS_new_data_ready.set()`
    DataReady,
    SetState(u32),
    ClearState(u32),
    /// `signal_logger_event`
    Log(u32),
    FatTime(u64),
}

/// hoechstens 6 Aktionen je Ereignis
#[derive(Clone, Copy, Debug)]
pub struct Actions { list: [Action; 6], len: usize }

impl Default for Actions { fn default() -> Self { Actions { list: [Action::Abort; 6], len: 0 } } }
impl Actions {
    fn push(&mut self, a: Action) { self.list[self.len] = a; self.len += 1; }
}
impl core::ops::Deref for Actions {
    type Target = [Action];
    fn deref(&self) -> &[Action] { &self.list[..self.len] }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum State { Idle, Config(usize), First, Second, Pause(u32) }

/// DEBUGGER_DATA (6) | Punkt << 8 | Wert << 16 (`signal_debug_event`)
const fn debug_event(point: u32, value: u32) -> u32 { 6 | point << 8 | value << 16 }
const TIMEOUT_HALF: u32 = debug_event(1, 0);
const TIMEOUT_FULL: u32 = debug_event(2, 0);
const DATA_ERROR: u32 = 3;

/// gemeinsamer Teil beider Aufgaben
#[derive(Clone, Copy)]
struct Link { cfg: config::LinkConfig, state: State, since: u32 }

enum Step { Nothing, Config(usize), Top, Timeout(u32), Frame }

impl Link {
    fn go(&mut self, state: State, now: u32) { self.state = state; self.since = now; }

    fn arm(&mut self, now: u32, a: &mut Actions) { a.push(Action::Arm(self.cfg.frame_len)); self.go(State::First, now); }

    /// Abgelaufene Fristen gehen vor; das Ereignis ist dann veraltet und wird verworfen.
    fn step(&mut self, event: Event, now: u32, a: &mut Actions) -> Step {
        let elapsed = now.wrapping_sub(self.since);
        match self.state {
            State::Config(n) if elapsed >= config::CONFIG_DELAY_MS => return Step::Config(n),
            State::Pause(ms) if elapsed >= ms => return Step::Top,
            State::First if elapsed >= self.cfg.first_timeout_ms => { a.push(Action::Abort); return Step::Timeout(TIMEOUT_HALF); }
            State::Second if elapsed >= self.cfg.second_timeout_ms => { a.push(Action::Abort); return Step::Timeout(TIMEOUT_FULL); }
            _ => {}
        }
        match (event, self.state) {
            (Event::Half | Event::Full | Event::Error, State::First) => self.go(State::Second, now),
            (Event::Half | Event::Full | Event::Error, State::Second) => { a.push(Action::Abort); return Step::Frame; }
            (Event::ArmFailed, State::First) => { a.push(Action::Abort); self.go(State::Pause(config::ARM_RETRY_MS), now); }
            _ => {}
        }
        Step::Nothing
    }
}

/// `USART_3_runnable`
pub struct PrimaryDriver { receiver: Receiver, link: Link }

impl PrimaryDriver {
    pub fn new(receiver: Receiver) -> Self {
        PrimaryDriver { receiver, link: Link { cfg: config::primary(receiver), state: State::Idle, since: 0 } }
    }

    fn send_config(&mut self, n: usize, now: u32, a: &mut Actions) {
        a.push(Action::Transmit(&config::F9P_CONFIG_MESSAGES[n]));
        self.link.go(State::Config(n + 1), now);
    }

    /// `buffer`: der DMA-Puffer (mindestens `config::primary(..).frame_len` Byte)
    pub fn handle(&mut self, event: Event, now_ms: u32, buffer: &[u8], c: &mut Coordinates) -> Actions {
        let mut a = Actions::default();
        if event == Event::Start {
            a.push(Action::SetBaud(self.link.cfg.baud));
            if self.receiver == Receiver::F9pF9p { self.send_config(0, now_ms, &mut a); } else { self.link.arm(now_ms, &mut a); }
            return a;
        }
        match self.link.step(event, now_ms, &mut a) {
            Step::Nothing => {}
            Step::Config(n) if n < config::F9P_CONFIG_MESSAGES.len() => self.send_config(n, now_ms, &mut a),
            Step::Config(_) | Step::Top => self.link.arm(now_ms, &mut a),
            Step::Timeout(log) => { a.push(Action::Log(log)); self.link.arm(now_ms, &mut a); }
            Step::Frame => {
                let buffer = &buffer[..self.link.cfg.frame_len];
                let d = match self.receiver {
                    Receiver::M9n | Receiver::F9pF9h => parse::update(c, buffer),
                    Receiver::F9pF9p | Receiver::X20d => parse::update_combined(c, buffer, self.receiver),
                };
                if let Some(t) = d.fat_time { a.push(Action::FatTime(t)); }
                if let Some(e) = d.log_event { a.push(Action::Log(e)); }
                if d.result.is_error() { a.push(Action::Log(debug_event(DATA_ERROR, d.result as u32))); }
                if parse::pvt_data_updated(d.result, self.receiver, buffer) { a.push(Action::DataReady); }
                // Abweichung vom Original (schaltet sofort wieder scharf): nach einem kaputten Datensatz erst die Leitung ruhig werden
                // lassen. Sonst faengt der neue DMA-Auftrag den Rest des verschobenen Datensatzes ein, und bei 10 Hz laeuft keine
                // Frist ab: ein einziges Stoerbyte verschiebt den Empfang fuer immer.
                if d.result.is_error() { self.link.go(State::Pause(config::RESYNC_PAUSE_MS), now_ms); } else { self.link.arm(now_ms, &mut a); }
            }
        }
        a
    }
}

/// `USART_4_runnable`: Heading-Empfaenger F9H, nur bei `Receiver::F9pF9h`
pub struct SecondDriver { link: Link, last_heading: u32 }

impl Default for SecondDriver { fn default() -> Self { Self::new() } }
impl SecondDriver {
    pub fn new() -> Self {
        let cfg = match config::secondary(Receiver::F9pF9h) { Some(c) => c, None => unreachable!() };
        SecondDriver { link: Link { cfg, state: State::Idle, since: 0 }, last_heading: 0 }
    }

    /// Anfang der C++-Schleife: verstummtes Heading zuruecknehmen, dann Empfang starten
    fn top(&mut self, now: u32, c: &mut Coordinates, a: &mut Actions) {
        if now.wrapping_sub(self.last_heading) > config::HEADING_TIMEOUT_MS {
            parse::clear_heading(c);
            a.push(Action::ClearState(D_GNSS_AVAILABLE));
            self.last_heading = now;
        }
        self.link.arm(now, a);
    }

    /// `buffer`: eigener DMA-Puffer (72 Byte); `c`: dasselbe Koordinatenfeld wie beim ersten Empfaenger
    pub fn handle(&mut self, event: Event, now_ms: u32, buffer: &[u8], c: &mut Coordinates) -> Actions {
        let mut a = Actions::default();
        if event == Event::Start {
            self.last_heading = now_ms;
            a.push(Action::SetBaud(self.link.cfg.baud));
            self.top(now_ms, c, &mut a);
            return a;
        }
        match self.link.step(event, now_ms, &mut a) {
            Step::Nothing | Step::Config(_) => {}
            Step::Top | Step::Timeout(_) => self.top(now_ms, c, &mut a),
            Step::Frame => {
                if parse::update_delta_f9x(c, buffer).result == parse::GnssResult::HaveFix {
                    a.push(Action::SetState(D_GNSS_AVAILABLE));
                    self.last_heading = now_ms;
                }
                self.link.go(State::Pause(config::SECOND_PAUSE_MS), now_ms);
            }
        }
        a
    }
}

/// GNSS-Teil der 100-Hz-Schleife (communicator.cpp:206-245)
#[derive(Default)]
pub struct Watchdog(u32);

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct WatchdogStep {
    pub set_state: u32,
    pub clear_state: u32,
    /// `coordinates.sat_fix_type = SAT_FIX_NONE`, vor dem Aufruf des Navigators ausfuehren
    pub clear_fix: bool,
    /// `organizer.update_GNSS_data (coordinates)`
    pub update_navigator: bool,
}

impl Watchdog {
    /// je 100-Hz-Zyklus; `new_data` = `GNSS_new_data_ready.test_and_reset()`
    pub fn cycle(&mut self, new_data: bool, receiver: Receiver) -> WatchdogStep {
        let mut s = WatchdogStep::default();
        if new_data {
            self.0 = 0;
            s.update_navigator = true;
            s.set_state = GNSS_AVAILABLE;
            // beim F9H setzt und loescht dessen eigene Aufgabe das Bit
            if matches!(receiver, Receiver::F9pF9p | Receiver::X20d) { s.set_state |= D_GNSS_AVAILABLE; }
        } else if self.0 < 20 {
            self.0 += 1;
        } else {
            s.clear_fix = true;
            s.clear_state = GNSS_AVAILABLE | D_GNSS_AVAILABLE;
            if self.0 < 100 {
                self.0 += 1;
                s.update_navigator = self.0 == 100;
            }
        }
        s
    }
}
