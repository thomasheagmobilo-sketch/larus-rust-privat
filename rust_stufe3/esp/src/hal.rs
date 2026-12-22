//! SPI-Link-Hardware (IO18/19/23, CS IO5, READY IO27, SPI3, 15 MHz, Modus 1) ueber ESP-IDF direkt.
use esp_idf_svc::sys::*;
use wlan_proto::Hal;

const PIN_SCK: i32 = 12;
const PIN_MISO: i32 = 13;
const PIN_MOSI: i32 = 11;
const PIN_CS: i32 = 10;
const PIN_READY: i32 = 9;
const MAX_DMA: usize = 4000;

pub struct EspHal {
    dev: spi_device_handle_t,
    // 4-Byte-ausgerichtete Zwischenpuffer im internen RAM (DMA-faehig)
    txb: Vec<u32>,
    rxb: Vec<u32>,
}

unsafe impl Send for EspHal {}

impl EspHal {
    pub fn new() -> EspHal {
        unsafe {
            gpio_reset_pin(PIN_CS);
            gpio_set_direction(PIN_CS, gpio_mode_t_GPIO_MODE_OUTPUT);
            gpio_set_level(PIN_CS, 1);
            gpio_reset_pin(PIN_READY);
            gpio_set_direction(PIN_READY, gpio_mode_t_GPIO_MODE_INPUT);
            gpio_set_pull_mode(PIN_READY, gpio_pull_mode_t_GPIO_PULLDOWN_ONLY);
        }
        let mut h = EspHal { dev: core::ptr::null_mut(), txb: vec![0; MAX_DMA / 4], rxb: vec![0; MAX_DMA / 4] };
        h.init_bus();
        h
    }

    fn init_bus(&mut self) {
        unsafe {
            let mut bus: spi_bus_config_t = core::mem::zeroed();
            bus.__bindgen_anon_1.mosi_io_num = PIN_MOSI;
            bus.__bindgen_anon_2.miso_io_num = PIN_MISO;
            bus.sclk_io_num = PIN_SCK;
            bus.__bindgen_anon_3.quadwp_io_num = -1;
            bus.__bindgen_anon_4.quadhd_io_num = -1;
            bus.max_transfer_sz = MAX_DMA as i32;
            esp_nofail(spi_bus_initialize(spi_host_device_t_SPI3_HOST, &bus, spi_common_dma_t_SPI_DMA_CH_AUTO));
            let mut dev: spi_device_interface_config_t = core::mem::zeroed();
            dev.clock_speed_hz = 15_000_000;
            dev.mode = 1;
            dev.spics_io_num = -1;
            dev.queue_size = 1;
            let mut handle: spi_device_handle_t = core::ptr::null_mut();
            esp_nofail(spi_bus_add_device(spi_host_device_t_SPI3_HOST, &dev, &mut handle));
            self.dev = handle;
        }
    }
}

fn esp_nofail(e: esp_err_t) { if e != ESP_OK as esp_err_t { panic!("ESP-IDF Fehler {}", e); } }

impl Hal for EspHal {
    fn ready(&mut self) -> bool { unsafe { gpio_get_level(PIN_READY) != 0 } }
    fn cs(&mut self, asserted: bool) { unsafe { gpio_set_level(PIN_CS, if asserted { 0 } else { 1 }); } }
    fn spi(&mut self, tx: Option<&[u8]>, rx: Option<&mut [u8]>, len: usize) -> bool {
        if len > MAX_DMA { return false; }
        unsafe {
            let txp = self.txb.as_mut_ptr() as *mut u8;
            let rxp = self.rxb.as_mut_ptr() as *mut u8;
            if let Some(t) = tx { core::ptr::copy_nonoverlapping(t.as_ptr(), txp, len); } else { core::ptr::write_bytes(txp, 0, len); }
            let mut t: spi_transaction_t = core::mem::zeroed();
            t.length = len * 8;
            t.__bindgen_anon_1.tx_buffer = txp as *const _;
            t.__bindgen_anon_2.rx_buffer = rxp as *mut _;
            if spi_device_transmit(self.dev, &mut t) != ESP_OK as esp_err_t { return false; }
            if let Some(r) = rx { core::ptr::copy_nonoverlapping(rxp, r.as_mut_ptr(), len); }
        }
        true
    }
    fn delay_us(&mut self, us: u32) { unsafe { esp_rom_delay_us(us) } }
    fn delay_ms(&mut self, ms: u32) { std::thread::sleep(std::time::Duration::from_millis(ms as u64)) }
    fn yield_now(&mut self) { unsafe { vPortYield() } }
    fn millis(&mut self) -> u32 { (unsafe { esp_timer_get_time() } / 1000) as u32 }
    fn reset_spi_bus(&mut self) {
        unsafe {
            esp_nofail(spi_bus_remove_device(self.dev));
            esp_nofail(spi_bus_free(spi_host_device_t_SPI3_HOST));
        }
        self.init_bus();
    }
    fn random(&mut self) -> u32 { unsafe { esp_random() } }
}
