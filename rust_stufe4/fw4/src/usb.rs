//! USB-CDC (virtuelle serielle Schnittstelle) auf OTG_FS, PA11/PA12: spiegelt die NMEA-Ausgabe.
//! Treiber aus den Kisten synopsys-usb-otg / usb-device / usbd-serial. NUR UEBERSETZT, NICHT GETESTET
//! (Renode hat kein Modell des OTG_FS, keine Hardware).
#![allow(static_mut_refs)]
use crate::hw::{gpio_af, modify, GPIOA, RCC_AHB2ENR};
use stm32_metapac::{interrupt, Interrupt};
use synopsys_usb_otg::{UsbBus, UsbPeripheral};
use usb_device::bus::UsbBusAllocator;
use usb_device::prelude::*;
use usbd_serial::{SerialPort, USB_CLASS_CDC};

struct Otg;
unsafe impl UsbPeripheral for Otg {
    const REGISTERS: *const () = 0x5000_0000 as *const ();
    const HIGH_SPEED: bool = false;
    const FIFO_DEPTH_WORDS: usize = 320;
    const ENDPOINT_COUNT: usize = 4;
    fn enable() { modify(RCC_AHB2ENR, 0, 1 << 7); }
    fn ahb_frequency_hz(&self) -> u32 { 168_000_000 }
}

static mut EP_MEMORY: [u32; 256] = [0; 256];
static mut ALLOC: Option<UsbBusAllocator<UsbBus<Otg>>> = None;
static mut DEV: Option<(UsbDevice<'static, UsbBus<Otg>>, SerialPort<'static, UsbBus<Otg>>)> = None;

const N: usize = 1024;
struct Ring { b: [u8; N], head: usize, tail: usize }
static mut RING: Ring = Ring { b: [0; N], head: 0, tail: 0 };
#[no_mangle] pub static mut USB_DROPPED: u32 = 0;

/// Zeile in den Sendepuffer (ohne zu warten; voller Puffer: Rest verwerfen)
pub fn write(l: &[u8]) {
    cortex_m::interrupt::free(|_| unsafe {
        for &c in l {
            let next = (RING.head + 1) % N;
            if next == RING.tail { USB_DROPPED += 1; continue; }
            RING.b[RING.head] = c;
            RING.head = next;
        }
    });
}

/// bedient Aufzaehlung und Datenverkehr; aus dem OTG_FS-Interrupt und je 10-ms-Zyklus
fn service() {
    unsafe {
        let Some((dev, port)) = DEV.as_mut() else { return };
        if dev.poll(&mut [port]) {
            let mut sink = [0u8; 64];
            let _ = port.read(&mut sink);
        }
        if dev.state() != UsbDeviceState::Configured { RING.tail = RING.head; return; }
        while RING.tail != RING.head {
            let end = if RING.head > RING.tail { RING.head } else { N };
            match port.write(&RING.b[RING.tail..end]) {
                Ok(k) if k > 0 => RING.tail = (RING.tail + k) % N,
                _ => break,
            }
        }
    }
}
pub fn poll() { cortex_m::interrupt::free(|_| service()); }

#[interrupt]
fn OTG_FS() { service(); }

/// setzt 48 MHz aus PLL_Q voraus (hw::clock_init: 336 MHz / 7)
pub fn init() {
    gpio_af(GPIOA, 11, 10, false, false);
    gpio_af(GPIOA, 12, 10, false, false);
    unsafe {
        ALLOC = Some(UsbBus::new(Otg, &mut EP_MEMORY));
        let a = ALLOC.as_ref().unwrap();
        let port = SerialPort::new(a);
        // VID/PID: Test-Kennung aus den Beispielen von usb-device (pid.codes), nicht fuer Auslieferung
        let dev = UsbDeviceBuilder::new(a, UsbVidPid(0x16c0, 0x27dd)).device_class(USB_CLASS_CDC).build();
        DEV = Some((dev, port));
        cortex_m::peripheral::NVIC::unmask(Interrupt::OTG_FS);
    }
}
