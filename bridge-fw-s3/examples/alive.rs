//! StickS3 bring-up probe: sets M5PM1 power hold, disables its watchdog, blinks the LCD
//! backlight (visible sign of life) and prints a heartbeat on USB-Serial-JTAG.
#![no_std]
#![no_main]
use core::fmt::Write;
use esp_backtrace as _;
use esp_hal::delay::Delay;
use esp_hal::gpio::{Level, Output, OutputConfig};
use esp_hal::i2c::master::{Config as I2cConfig, I2c};
use esp_hal::main;
use esp_hal::usb::usb_serial_jtag::UsbSerialJtag;

esp_bootloader_esp_idf::esp_app_desc!();

const PM1: u8 = 0x6E;

#[main]
fn main() -> ! {
    let p = esp_hal::init(esp_hal::Config::default());
    let mut bl = Output::new(p.GPIO38, Level::High, OutputConfig::default());
    let mut i2c = I2c::new(p.I2C0, I2cConfig::default()).unwrap().with_sda(p.GPIO47).with_scl(p.GPIO48);
    let mut rd = |i2c: &mut I2c<'_, esp_hal::Blocking>, reg: u8| {
        let mut b = [0u8];
        i2c.write_read(PM1, &[reg], &mut b).map(|_| b[0])
    };
    let hold0 = rd(&mut i2c, 0x07);
    let wdt0 = rd(&mut i2c, 0x0A);
    let tim0 = rd(&mut i2c, 0x3C);
    let wake = rd(&mut i2c, 0x05);
    // LDO 3.3V power hold, watchdog off, timer action = stop
    let w1 = i2c.write(PM1, &[0x07, hold0.unwrap_or(0) | 0x20]);
    let w2 = i2c.write(PM1, &[0x0A, 0x00]);
    let w3 = i2c.write(PM1, &[0x3C, 0x00]);
    let mut usb = UsbSerialJtag::new(p.USB_DEVICE);
    let d = Delay::new();
    let mut n = 0u32;
    loop {
        let _ = writeln!(
            usb,
            "alive {n} reset={:?} pm1: hold={hold0:?} wdt={wdt0:?} tim={tim0:?} wake={wake:?} writes={:?}/{:?}/{:?} hold_now={:?}\r",
            esp_hal::system::reset_reason(),
            w1.is_ok(),
            w2.is_ok(),
            w3.is_ok(),
            rd(&mut i2c, 0x07)
        );
        bl.toggle();
        n += 1;
        d.delay_millis(300);
    }
}
