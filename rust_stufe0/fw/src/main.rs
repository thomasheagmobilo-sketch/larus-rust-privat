#![no_std]
#![no_main]
#![allow(static_mut_refs)]

use core::ffi::c_void;
use embassy_executor::Spawner;
use embassy_futures::block_on;
use embassy_stm32::sdmmc::sd::{Addressable, CmdBlock, DataBlock, Card, StorageDevice};
use embassy_stm32::sdmmc::{self, Sdmmc};
use embassy_stm32::time::Hertz;
use embassy_stm32::{bind_interrupts, can, peripherals, usb, Config};
use embassy_usb::class::cdc_acm::{CdcAcmClass, State};
use embassy_usb::Builder;
use panic_halt as _;
use static_cell::StaticCell;

bind_interrupts!(struct Irqs {
    SDIO => sdmmc::InterruptHandler<peripherals::SDIO>;
    DMA2_STREAM3 => embassy_stm32::dma::InterruptHandler<peripherals::DMA2_CH3>;
    CAN1_RX0 => can::Rx0InterruptHandler<peripherals::CAN1>;
    CAN1_RX1 => can::Rx1InterruptHandler<peripherals::CAN1>;
    CAN1_SCE => can::SceInterruptHandler<peripherals::CAN1>;
    CAN1_TX => can::TxInterruptHandler<peripherals::CAN1>;
    OTG_FS => usb::InterruptHandler<peripherals::USB_OTG_FS>;
});

type Cd = StorageDevice<'static, 'static, Card>;
static mut CARD: Option<Cd> = None;
static SDMMC: StaticCell<Sdmmc<'static>> = StaticCell::new();

// --- diskio fuer FatFs (C) ---
#[no_mangle]
pub extern "C" fn disk_status(_p: u8) -> u8 {
    if unsafe { CARD.is_some() } { 0 } else { 1 }
}
#[no_mangle]
pub extern "C" fn disk_initialize(p: u8) -> u8 {
    disk_status(p)
}
#[no_mangle]
pub extern "C" fn get_fattime() -> u32 {
    (46 << 25) | (12 << 21) | (18 << 16)
}
#[no_mangle]
pub unsafe extern "C" fn disk_read(_p: u8, buf: *mut u8, sector: u32, count: u32) -> i32 {
    let Some(c) = CARD.as_mut() else { return 3 };
    for i in 0..count {
        let mut b = DataBlock([0; 128]);
        if block_on(c.read_block(sector + i, &mut b)).is_err() {
            return 1;
        }
        core::ptr::copy_nonoverlapping(b.0.as_ptr() as *const u8, buf.add(512 * i as usize), 512);
    }
    0
}
#[no_mangle]
pub unsafe extern "C" fn disk_write(_p: u8, buf: *const u8, sector: u32, count: u32) -> i32 {
    let Some(c) = CARD.as_mut() else { return 3 };
    for i in 0..count {
        let mut b = DataBlock([0; 128]);
        core::ptr::copy_nonoverlapping(buf.add(512 * i as usize), b.0.as_mut_ptr() as *mut u8, 512);
        if block_on(c.write_block(sector + i, &b)).is_err() {
            return 1;
        }
    }
    0
}
#[no_mangle]
pub unsafe extern "C" fn disk_ioctl(_p: u8, cmd: u8, buf: *mut c_void) -> i32 {
    match cmd {
        0 => 0,
        1 => {
            if let Some(c) = CARD.as_mut() {
                *(buf as *mut u32) = (c.card().size() / 512) as u32;
                0
            } else {
                3
            }
        }
        2 => {
            *(buf as *mut u16) = 512;
            0
        }
        3 => {
            *(buf as *mut u32) = 128;
            0
        }
        _ => 4,
    }
}

fn algo_probe(x: f32) -> u8 {
    use core::hint::black_box;
    use larus_algo::*;
    let mut q = Quaternion::default();
    q.from_euler(black_box(x), black_box(0.2), black_box(0.3));
    q.rotate(black_box(0.01), 0.02, 0.03);
    let mut v = Float3Vector::new([black_box(1.0), 2.0, 3.0]);
    v.normalize();
    let mut m = Matrix3::default();
    q.get_rotation_matrix(&mut m);
    let w = m.mul_vec(&v).vector_multiply(&v);
    let mut q2 = Quaternion::default();
    q2.from_rotation_matrix(&m);
    let mut q3 = Quaternion::default();
    q3.from_rotation_vector(&w);
    let e = (q2 * q3).inverse().to_euler();
    (e.roll + e.pitch + e.yaw + q.get_north() + q.get_east() + q.get_down() + q.get_heading() + w.abs()) as u8
}

extern "C" {
    fn larus_fs_test() -> i32;
}

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let mut config = Config::default();
    {
        use embassy_stm32::rcc::*;
        config.rcc.hse = Some(Hse { freq: Hertz(8_000_000), mode: HseMode::Oscillator });
        config.rcc.pll_src = PllSource::HSE;
        config.rcc.pll = Some(Pll {
            prediv: PllPreDiv::DIV4,
            mul: PllMul::MUL168,
            divp: Some(PllPDiv::DIV2),
            divq: Some(PllQDiv::DIV7),
            divr: None,
        });
        config.rcc.ahb_pre = AHBPrescaler::DIV1;
        config.rcc.apb1_pre = APBPrescaler::DIV4;
        config.rcc.apb2_pre = APBPrescaler::DIV2;
        config.rcc.sys = Sysclk::PLL1_P;
    }
    let p = embassy_stm32::init(config);

    // SD (SDIO 4 bit)
    let sd = SDMMC.init(Sdmmc::new_4bit(
        p.SDIO, p.DMA2_CH3, Irqs, p.PC12, p.PD2, p.PC8, p.PC9, p.PC10, p.PC11, Default::default(),
    ));
    let mut cmd = CmdBlock::new();
    let card = StorageDevice::new_sd_card(sd, &mut cmd, Hertz(24_000_000)).await.unwrap();
    unsafe {
        CARD = Some(card);
    }
    let n = unsafe { larus_fs_test() };

    // CAN
    let mut can = can::Can::new(p.CAN1, p.PD0, p.PD1, Irqs);
    can.modify_config().set_bitrate(1_000_000);
    can.enable().await;
    let frame = can::frame::Frame::new_data(can::StandardId::new(0x100).unwrap(), &[n as u8, algo_probe(n as f32), 2, 3]).unwrap();
    can.write(&frame).await;

    // USB CDC
    static EP: StaticCell<[u8; 256]> = StaticCell::new();
    static CFG: StaticCell<[u8; 256]> = StaticCell::new();
    static BOS: StaticCell<[u8; 256]> = StaticCell::new();
    static CTRL: StaticCell<[u8; 64]> = StaticCell::new();
    static ST: StaticCell<State> = StaticCell::new();
    let mut ucfg = usb::Config::default();
    ucfg.vbus_detection = false;
    let driver = usb::Driver::new_fs(p.USB_OTG_FS, Irqs, p.PA12, p.PA11, EP.init([0; 256]), ucfg);
    let mut uc = embassy_usb::Config::new(0x1209, 0x0001);
    uc.product = Some("sw_sensor");
    let mut b = Builder::new(driver, uc, CFG.init([0; 256]), BOS.init([0; 256]), &mut [], CTRL.init([0; 64]));
    let mut cls = CdcAcmClass::new(&mut b, ST.init(State::new()), 64);
    let mut dev = b.build();
    let usb_fut = dev.run();
    let echo = async {
        let mut buf = [0u8; 64];
        loop {
            cls.wait_connection().await;
            while let Ok(k) = cls.read_packet(&mut buf).await {
                let _ = cls.write_packet(&buf[..k]).await;
            }
        }
    };
    embassy_futures::join::join(usb_fut, echo).await;
}
