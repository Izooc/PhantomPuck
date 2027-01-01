// SPDX-License-Identifier: GPL-3.0-or-later
// Origin: esp32-sdr-rs (https://github.com/offlabelsilicon/esp32-sdr-rs)
//! Bare-metal ESP32-S3 radio HAL, PIE SIMD kernels, and flash-backed puck store.
//!
//! All `unsafe` MMIO, ROM FFI, PIE SIMD assembly, and DMA bank aliasing invariants are
//! strictly isolated inside this module so the puck protocol crates and binary logic
//! remain safe Rust.
#![allow(unsafe_code)]

#[cfg(feature = "esp32s3")]
pub mod esp32s3;
#[cfg(feature = "esp32s3")]
pub mod pie;
#[cfg(feature = "esp32s3")]
pub mod puck_store;
pub mod spsc;

#[cfg(feature = "esp32s3")]
pub use esp32s3::{SocRadio, read_rssi_raw_now};

/// Returns `(_bss_end, hardware_dma_bank_base)` so boot code and [`SocRadio::new`] can
/// verify that statically allocated buffers never collide with hardware IQ DMA SRAM.
#[must_use]
pub fn bss_dma_bounds() -> (usize, usize) {
    unsafe extern "C" {
        static _bss_end: u8;
    }
    let bss_end = core::ptr::addr_of!(_bss_end) as usize;
    #[cfg(feature = "esp32s3")]
    let dma_base = esp32s3::BANK0;
    #[cfg(not(feature = "esp32s3"))]
    let dma_base = usize::MAX;
    (bss_end, dma_base)
}

/// Emergency lock-free UART0 FIFO writer for the panic handler (writes directly to
/// `UART0_FIFO` after waiting for TX FIFO space so panics are visible).
pub fn uart_emergency_write_str(s: &str) {
    #[cfg(feature = "esp32s3")]
    const UART0_BASE: usize = 0x6000_0000;
    #[cfg(not(feature = "esp32s3"))]
    const UART0_BASE: usize = 0;
    const UART0_FIFO: *mut u32 = UART0_BASE as *mut u32;
    const UART0_STATUS: *const u32 = (UART0_BASE + 0x1C) as *const u32;
    for &b in s.as_bytes() {
        // SAFETY: `UART0` was initialized in `init_app`; bits 23:16 hold TX FIFO byte count.
        unsafe {
            while ((core::ptr::read_volatile(UART0_STATUS) >> 16) & 0xFF) >= 120 {}
            core::ptr::write_volatile(UART0_FIFO, u32::from(b));
        }
    }
}
