//! I2C (STM32F4, "v1") im Abfragebetrieb, Ablauf wie die ST-HAL (HAL_I2C_Master_Transmit/Receive/Mem_Read).
use crate::hw::{gpio_af, gpio_out, gpio_read, gpio_write, millis, modify, rd, wr, GPIOB, RCC_APB1ENR};

pub const I2C1: u32 = 0x4000_5400;
pub const I2C2: u32 = 0x4000_5800;
const CR1: u32 = 0; const CR2: u32 = 4; const DR: u32 = 0x10; const SR1: u32 = 0x14; const SR2: u32 = 0x18; const CCR: u32 = 0x1C; const TRISE: u32 = 0x20;
const PE: u32 = 1 << 0; const START: u32 = 1 << 8; const STOP: u32 = 1 << 9; const ACK: u32 = 1 << 10; const POS: u32 = 1 << 11; const SWRST: u32 = 1 << 15;
const BUSY: u32 = 1 << 1; // SR2
const SB: u32 = 1 << 0; const ADDR: u32 = 1 << 1; const BTF: u32 = 1 << 2; const RXNE: u32 = 1 << 6; const TXE: u32 = 1 << 7; const AF: u32 = 1 << 10;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum I2cError { Timeout, Nack }

/// wie i2c.c:207 (2 ms); ein Zugriff dauert unter 0,3 ms. Laengeres Warten kostete IMU-Messungen, hier gibt es keine eigene Aufgabe.
const TIMEOUT_MS: u32 = 2;

/// I2Cx_ResolveStuckSlave (Drivers/Custom/i2c.c): haelt ein Sensor die Datenleitung auf 0, hoechstens 20 Takte von Hand geben
fn free_bus(scl: u32, sda: u32) {
    crate::hw::gpio_in_pullup(GPIOB, sda);
    gpio_out(GPIOB, scl, true, true);
    let mut level = true;
    for _ in 0..40 {
        if gpio_read(GPIOB, sda) { break; }
        level = !level;
        gpio_write(GPIOB, scl, level);
        cortex_m::asm::delay(168 * 10);
    }
    gpio_write(GPIOB, scl, true);
}

pub fn init(i2c: u32) {
    // I2C1: SCL = PB8, SDA = PB7 (main.h der C++-Firmware); I2C2: PB10/PB11
    if i2c == I2C1 { free_bus(8, 7); } else { free_bus(10, 11); }
    if i2c == I2C1 {
        modify(RCC_APB1ENR, 0, 1 << 21);
        gpio_af(GPIOB, 8, 4, true, true);
        gpio_af(GPIOB, 7, 4, true, true);
    } else {
        modify(RCC_APB1ENR, 0, 1 << 22);
        gpio_af(GPIOB, 10, 4, true, true);
        gpio_af(GPIOB, 11, 4, true, true);
    }
    modify(i2c + CR1, PE, 0);
    modify(i2c + CR1, 0, SWRST);
    modify(i2c + CR1, SWRST, 0);
    wr(i2c + CR2, 42);
    wr(i2c + CCR, (1 << 15) | 35);   // Fast mode, Duty 2, 400 kHz bei 42 MHz
    wr(i2c + TRISE, 13);
    modify(i2c + CR1, 0, PE | ACK);
}

fn wait_flag(i2c: u32, flag: u32) -> Result<(), I2cError> {
    let t = millis();
    while rd(i2c + SR1) & flag == 0 { if millis().wrapping_sub(t) > TIMEOUT_MS { return Err(I2cError::Timeout); } }
    Ok(())
}

/// Die STOP-Bedingung laeuft noch, wenn die Software schon weiter ist. Solange CR1.STOP steht, darf CR1 nicht geschrieben
/// werden (RM0090), und ein START auf dem belegten Bus ginge verloren (I2C_PrepareTransfer in i2c.c wartet auf BUSY = 0).
fn wait_stop_done(i2c: u32) -> Result<(), I2cError> {
    let t = millis();
    while rd(i2c + CR1) & STOP != 0 { if millis().wrapping_sub(t) > TIMEOUT_MS { return Err(I2cError::Timeout); } }
    Ok(())
}
fn wait_idle(i2c: u32) -> Result<(), I2cError> {
    wait_stop_done(i2c)?;
    let t = millis();
    while rd(i2c + SR2) & BUSY != 0 { if millis().wrapping_sub(t) > TIMEOUT_MS { return Err(I2cError::Timeout); } }
    Ok(())
}

/// Start auf freiem Bus
fn start(i2c: u32, addr: u8) -> Result<(), I2cError> { wait_idle(i2c)?; start_cond(i2c, addr) }
/// Start oder wiederholter Start (dann ist der Bus zu Recht belegt)
fn start_cond(i2c: u32, addr: u8) -> Result<(), I2cError> {
    modify(i2c + CR1, 0, START);
    wait_flag(i2c, SB)?;
    wr(i2c + DR, addr as u32);
    let t = millis();
    loop {
        let s = rd(i2c + SR1);
        if s & ADDR != 0 { break; }
        if s & AF != 0 { modify(i2c + SR1, AF, 0); modify(i2c + CR1, 0, STOP); return Err(I2cError::Nack); }
        if millis().wrapping_sub(t) > TIMEOUT_MS { return Err(I2cError::Timeout); }
    }
    Ok(())
}
fn clear_addr(i2c: u32) { let _ = rd(i2c + SR1); let _ = rd(i2c + SR2); }

pub fn write(i2c: u32, addr: u8, data: &[u8]) -> Result<(), I2cError> {
    start(i2c, addr & !1)?;
    clear_addr(i2c);
    for &b in data {
        wait_flag(i2c, TXE)?;
        wr(i2c + DR, b as u32);
    }
    wait_flag(i2c, BTF)?;
    modify(i2c + CR1, 0, STOP);
    Ok(())
}

fn receive_body(i2c: u32, buf: &mut [u8]) -> Result<(), I2cError> {
    let n = buf.len();
    modify(i2c + CR1, POS, ACK);
    match n {
        0 => {}
        1 => {
            modify(i2c + CR1, ACK, 0);
            clear_addr(i2c);
            modify(i2c + CR1, 0, STOP);
            wait_flag(i2c, RXNE)?;
            buf[0] = rd(i2c + DR) as u8;
        }
        2 => {
            modify(i2c + CR1, 0, POS);
            clear_addr(i2c);
            modify(i2c + CR1, ACK, 0);
            wait_flag(i2c, BTF)?;
            modify(i2c + CR1, 0, STOP);
            buf[0] = rd(i2c + DR) as u8;
            buf[1] = rd(i2c + DR) as u8;
        }
        _ => {
            clear_addr(i2c);
            let mut i = 0;
            while n - i > 3 {
                wait_flag(i2c, RXNE)?;
                buf[i] = rd(i2c + DR) as u8; i += 1;
            }
            wait_flag(i2c, BTF)?;
            modify(i2c + CR1, ACK, 0);
            buf[i] = rd(i2c + DR) as u8; i += 1;
            wait_flag(i2c, BTF)?;
            modify(i2c + CR1, 0, STOP);
            buf[i] = rd(i2c + DR) as u8; i += 1;
            buf[i] = rd(i2c + DR) as u8;
        }
    }
    wait_stop_done(i2c)?;
    modify(i2c + CR1, POS, ACK);
    Ok(())
}

pub fn read(i2c: u32, addr: u8, buf: &mut [u8]) -> Result<(), I2cError> {
    start(i2c, addr | 1)?;
    receive_body(i2c, buf)
}

/// Registerlesen: Adresse schreiben, wiederholter Start, lesen (HAL_I2C_Mem_Read mit 8-Bit-Speicheradresse)
pub fn read_register(i2c: u32, addr: u8, reg: u8, buf: &mut [u8]) -> Result<(), I2cError> {
    start(i2c, addr & !1)?;
    clear_addr(i2c);
    wait_flag(i2c, TXE)?;
    wr(i2c + DR, reg as u32);
    wait_flag(i2c, BTF)?;
    start_cond(i2c, addr | 1)?;
    receive_body(i2c, buf)
}
