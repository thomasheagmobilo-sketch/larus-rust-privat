//! Werte je Empfaenger. Fundstellen relativ zu `sw_stm32/`.
//!
//! Hardware, die die Hauptsitzung einrichtet (hier nur zur Information):
//! USART3: PD8 TX, PD9 RX, ohne Pull, DMA1 Strom 1 Kanal 4, Prioritaet mittel, USART3-IRQ an (GNSS_driver.cpp:56-99).
//! UART4: PA0 TX, PA1 RX, Pull-up, DMA1 Strom 2 Kanal 4, Prioritaet hoch, kein UART-IRQ (D_GNSS_driver.cpp:46-83).
//! Beide 8N1, 16-faches Oversampling, DMA einmalig (nicht zirkular).

/// `GNSS_configration_t` (persistent_data.h:41)
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Receiver { M9n = 1, F9pF9p = 2, F9pF9h = 3, X20d = 4 }

impl Receiver {
    /// communicator.cpp:137-140: ausserhalb 1..4 (auch NaN) gilt M9N, sonst kaufmaennisch gerundet
    pub fn from_config(value: f32) -> Receiver {
        if !(value >= 1.0 && value <= 4.0) { return Receiver::M9n; }
        match (value + 0.5) as u32 { 2 => Receiver::F9pF9p, 3 => Receiver::F9pF9h, 4 => Receiver::X20d, _ => Receiver::M9n }
    }
    /// communicator.cpp:347: fuer die Fehler-LED muss auch D_GNSS_AVAILABLE gesetzt sein
    pub fn needs_dgnss(self) -> bool { self != Receiver::M9n }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Uart { Usart3, Uart4 }

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LinkConfig {
    pub uart: Uart,
    pub baud: u32,
    /// Laenge des DMA-Auftrags
    pub frame_len: usize,
    /// Frist ab Start des DMA bis zum ersten DMA-Interrupt
    pub first_timeout_ms: u32,
    /// Frist vom ersten bis zum zweiten DMA-Interrupt
    pub second_timeout_ms: u32,
}

pub const PVT_FRAME: usize = 92 + 8; // GNSS_driver.h:7
pub const RELPOS_FRAME: usize = 64 + 8; // GNSS_driver.h:8
pub const DAHEADING_FRAME: usize = 60 + 8; // GNSS_driver.h:9
/// groesster Empfangspuffer (GNSS_driver.h:10); 4-Byte-Ausrichtung ist in Rust nicht noetig
pub const BUFFER_LEN: usize = PVT_FRAME + RELPOS_FRAME;

pub const BAUD: u32 = 115_200; // GNSS_driver.cpp:82, D_GNSS_driver.cpp:72
pub const CONFIG_DELAY_MS: u32 = 10; // GNSS_driver.cpp:155
pub const ARM_RETRY_MS: u32 = 10; // GNSS_driver.cpp:178, D_GNSS_driver.cpp:128
/// nicht im Original: laenger als der halbe groesste Datensatz (86 Byte = 7,5 ms), kuerzer als die Sendepause
pub const RESYNC_PAUSE_MS: u32 = 10;
pub const SECOND_PAUSE_MS: u32 = 150; // D_GNSS_driver.cpp:154
pub const HEADING_TIMEOUT_MS: u32 = 1000; // D_GNSS_driver.cpp:100

/// Empfaenger an USART3 (GNSS_driver.cpp:127-143, Fristen :34-35)
pub const fn primary(receiver: Receiver) -> LinkConfig {
    let frame_len = match receiver {
        Receiver::M9n | Receiver::F9pF9h => PVT_FRAME,
        Receiver::F9pF9p => PVT_FRAME + RELPOS_FRAME,
        Receiver::X20d => PVT_FRAME + DAHEADING_FRAME,
    };
    LinkConfig { uart: Uart::Usart3, baud: BAUD, frame_len, first_timeout_ms: 250, second_timeout_ms: 25 }
}

/// Zweiter Empfaenger an UART4, nur F9P+F9H (communicator.cpp:157-168; Fristen D_GNSS_driver.cpp:132, 138)
pub const fn secondary(receiver: Receiver) -> Option<LinkConfig> {
    match receiver {
        Receiver::F9pF9h => Some(LinkConfig { uart: Uart::Uart4, baud: BAUD, frame_len: RELPOS_FRAME, first_timeout_ms: 100, second_timeout_ms: 10 }),
        _ => None,
    }
}

/// Schaltet bei alten F9P ueberfluessige Meldungen ab (GNSS_driver.cpp:42-44), nur F9P+F9P
pub static F9P_CONFIG_MESSAGES: [[u8; 26]; 3] = [
    [0xb5, 0x62, 0x06, 0x01, 0x08, 0x00, 0x01, 0x20, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x30, 0x8b, 0xb5, 0x62, 0x06, 0x01, 0x02, 0x00, 0x01, 0x20, 0x2a, 0x53], // timegps
    [0xb5, 0x62, 0x06, 0x01, 0x08, 0x00, 0x0a, 0x0b, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x24, 0x40, 0xb5, 0x62, 0x06, 0x01, 0x02, 0x00, 0x0a, 0x0b, 0x1e, 0x50], // hwmon2
    [0xb5, 0x62, 0x06, 0x01, 0x08, 0x00, 0x0a, 0x09, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x22, 0x32, 0xb5, 0x62, 0x06, 0x01, 0x02, 0x00, 0x0a, 0x09, 0x1c, 0x4e], // hwmon
];
