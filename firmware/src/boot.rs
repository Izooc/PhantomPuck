// SPDX-License-Identifier: GPL-3.0-or-later
// Origin: esp32-sdr-rs (https://github.com/offlabelsilicon/esp32-sdr-rs)
//! Shared bare-metal boot helpers for `PhantomPuck`.
//!
//! Keeps UART0 initialization, `SocRadio` bring-up, HW AES initialization,
//! `.bss` vs hardware IQ DMA bank validation, and the `--features tx` regulatory
//! banner in one place.

use core::fmt::Write;

use esp_hal::clock::CpuClock;
use esp_hal::peripherals::Peripherals;
use esp_hal::uart::{Config as UartConfig, Uart};
use sdr_core::Radio;

use crate::hal::SocRadio;

/// Boot-time configuration passed to [`init_app`].
#[derive(Clone, Copy, Debug)]
pub struct BootConfig {
    /// Human-readable application name printed on boot.
    pub app_name: &'static str,
    /// Initial Local Oscillator frequency in kHz.
    pub freq_khz: u32,
    /// Initial RX gain percentage (`None` = hardware AGC).
    pub rx_gain_pct: Option<u8>,
    /// UART0 baud rate (`921_600` for the puck logs).
    pub uart_baud: u32,
    /// Whether to wire UART0 RX in addition to TX.
    pub enable_uart_rx: bool,
}

impl BootConfig {
    /// Standard telemetry-only boot configuration (TX-only UART0).
    #[must_use]
    pub const fn telemetry(app_name: &'static str, freq_khz: u32, rx_gain_pct: Option<u8>) -> Self {
        Self {
            app_name,
            freq_khz,
            rx_gain_pct,
            uart_baud: 115_200,
            enable_uart_rx: false,
        }
    }
}

/// Hardware handles returned by [`init_app`].
pub struct BootContext {
    /// Initialized and tuned bare-metal radio driver.
    pub radio: SocRadio,
    /// Configured blocking UART0 handle for logging.
    pub uart: Uart<'static, esp_hal::Blocking>,
    /// USB OTG (`USB_FS`) peripheral used by the puck USB device stack.
    pub usb_fs: esp_hal::peripherals::USB_FS<'static>,
    /// USB Serial/JTAG (`USB_DEVICE`) peripheral used by the sniffer's optional USB console.
    pub usb_device: esp_hal::peripherals::USB_DEVICE<'static>,
    /// Internal SPI flash peripheral used for bond/config persistence.
    pub flash: esp_hal::peripherals::FLASH<'static>,
    /// Native USB D+ pin (`GPIO20`) on ESP32-S3.
    pub gpio20: esp_hal::peripherals::GPIO20<'static>,
    /// Native USB D- pin (`GPIO19`) on ESP32-S3.
    pub gpio19: esp_hal::peripherals::GPIO19<'static>,
}

/// Initializes CPU clocks, UART0, ESP32-S3 HW AES-128, validates that static
/// `.bss` sits strictly below the hardware IQ DMA bank, and brings up [`SocRadio`].
///
/// # Panics
/// Panics if `UART0` initialization fails or if static `.bss` overlaps the hardware IQ DMA bank.
#[must_use]
pub fn init_app(cfg: BootConfig) -> BootContext {
    let peripherals: Peripherals =
        esp_hal::init(esp_hal::Config::default().with_cpu_clock(CpuClock::max()));

    let uart_base = Uart::new(
        peripherals.UART0,
        UartConfig::default().with_baudrate(cfg.uart_baud),
    )
    .expect("UART0 init");

    let mut uart = if cfg.enable_uart_rx {
        uart_base
            .with_tx(peripherals.GPIO43)
            .with_rx(peripherals.GPIO44)
    } else {
        uart_base.with_tx(peripherals.GPIO43)
    };

    let _ = writeln!(uart, "\r\n[phantom-puck] booting app={}...", cfg.app_name);

    let (bss_end, dma_base) = crate::hal::bss_dma_bounds();
    if bss_end > dma_base {
        let _ = writeln!(
            uart,
            "[FATAL] .bss end 0x{bss_end:08x} overlaps hardware IQ DMA bank at 0x{dma_base:08x}; reduce static buffer sizes."
        );
        panic!(".bss overlaps hardware IQ DMA bank");
    }
    let _ = writeln!(
        uart,
        "[phantom-puck] sram_bss_end=0x{bss_end:08x} dma_base=0x{dma_base:08x} headroom={}B",
        dma_base - bss_end
    );

    crate::hal::pie::init_hw_aes(peripherals.AES);

    let mut radio = SocRadio::new();
    let caps = radio.caps();
    let _ = writeln!(
        uart,
        "[phantom-puck] target={} rx={}Hz tx={}Hz tx_en={}",
        caps.target, caps.rx_rate_hz, caps.tx_rate_hz, caps.has_tx
    );

    #[cfg(feature = "tx")]
    let _ = writeln!(
        uart,
        "[WARN] RF TX enabled (--features tx): operator is responsible for complying with local RF regulations, band plans, and power limits."
    );

    let _ = radio.tune_khz(cfg.freq_khz);
    let _ = radio.set_rx_gain_pct(cfg.rx_gain_pct);
    let _ = writeln!(
        uart,
        "[phantom-puck] tuned {} kHz (gain={:?})",
        cfg.freq_khz, cfg.rx_gain_pct
    );

    BootContext {
        radio,
        uart,
        usb_fs: peripherals.USB_FS,
        usb_device: peripherals.USB_DEVICE,
        flash: peripherals.FLASH,
        gpio20: peripherals.GPIO20,
        gpio19: peripherals.GPIO19,
    }
}
