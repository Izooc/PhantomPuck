// SPDX-License-Identifier: GPL-3.0-or-later
// Origin: esp32-sdr-rs (https://github.com/offlabelsilicon/esp32-sdr-rs)
//! Bare-metal `ESP32-S3` hardware support library for `PhantomPuck` (`#![no_std]`, zero heap).
//!
//! This crate contains the minimal ESP32-S3 radio HAL, boot glue, flash-backed
//! puck state store, and the `phantom_puck` / `phantom_sniffer` binaries.
//!
//! ## Feature Flags
//! - `esp32s3`: `ESP32-S3` dual-bank RX/TX HAL + 128-bit PIE SIMD + HW AES-128.
//! - `tx`: explicit compile-time opt-in for RF transmission (off by default).

#![no_std]
#![no_main]

use core::fmt::{self, Write};
use core::panic::PanicInfo;

pub mod boot;
pub mod hal;

esp_bootloader_esp_idf::esp_app_desc!();

struct EmergencyUart;
impl Write for EmergencyUart {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        hal::uart_emergency_write_str(s);
        Ok(())
    }
}

#[panic_handler]
fn panic(info: &PanicInfo) -> ! {
    let mut u = EmergencyUart;
    let _ = writeln!(u, "\r\n[PANIC] {info}");
    loop {}
}
