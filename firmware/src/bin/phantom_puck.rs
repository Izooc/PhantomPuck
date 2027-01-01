// SPDX-License-Identifier: AGPL-3.0-only
//! `ESP32-S3` Steam Controller 2 (SC2) puck emulator.
//!
//! Supports four USB presentations of the same SC2 RF link:
//! - Steam Controller Puck (`28DE:1304`, four HID slot interfaces on USB
//!   interfaces `2..=5` plus vendor/placeholder interfaces `0..=1`),
//! - Sony `DualSense` (`054C:0CE6`, single HID interface) with native
//!   gyro/accelerometer, sticks, triggers, buttons, and trackpad contacts,
//! - Microsoft Xbox 360 (`045E:028E`, `XInput` vendor interface), and
//! - Nintendo Switch Pro Controller (`057E:2009`, HID report `0x30` + gyro).
//!
//! Switch presentations with the controller chords:
//! - hold all four back paddles + `A` -> Steam Puck
//! - hold all four back paddles + `B` -> Switch Pro Controller
//! - hold all four back paddles + `X` -> Xbox 360 Controller
//! - hold all four back paddles + `Y` -> `DualSense`
//!
//! The selected mode is saved in the same flash sector as the bonds and the
//! device reboots into the new USB presentation.
//!
//! Requires `--features esp32s3,tx` (RF transmission is never compiled into the
//! default RX-only firmware build).

#![no_std]
#![no_main]

use core::cell::RefCell;
use core::fmt::Write;
use core::future::Future;
use core::task::{Context, Poll, Waker};

use embassy_usb::class::hid::device::{
    Config as HidConfig, HidReader, HidReaderWriter, HidWriter, RequestHandler, State as HidState,
};
use embassy_usb::class::hid::{HidBootProtocol, HidSubclass, ReportId};
use embassy_usb::control::OutResponse;
use embassy_usb::driver::{EndpointAddress, EndpointIn, EndpointOut};
use embassy_usb::{Builder, Config as UsbConfig, Handler, UsbVersion};
use esp_hal::flash::Flash;
use esp_hal::usb::otg::Usb;
use esp_hal::usb::otg::embassy_usb_device;
use phantom_puck_fw::boot::{BootConfig, init_app};
use phantom_puck_fw::hal::puck_store;
use puck_protocol::dualsense;
use puck_protocol::puck_core::{
    HID_BODY_MAX, MODE_DUALSENSE, MODE_STEAM, MODE_SWITCH_PRO, MODE_XBOX360, NSLOT, Puck,
    REMAP_DEFAULT,
};
use puck_protocol::{MAX_FRAME_BITS, PuckScratch, xinput};
use sdr_core::Radio;
use sdr_core::dsp::BurstExtractor;
use static_cell::StaticCell;

use crate::rf::{MAX_BURST_WORDS, RfContext, millis};

#[path = "phantom_puck/rf.rs"]
mod rf;

/// Shared boot radio frequency (session channel `18`).
const SESSION_FREQ_KHZ: u32 = 2_418_000;
/// embassy-usb polls per outer service iteration.
const USB_POLL_OUTER_ITERS: usize = 2;
/// embassy-usb polls per RX-wait idle callback (runs every 64 us at stride 4).
const USB_POLL_IDLE_ITERS: usize = 1;
/// Maximum size of a HID report including the report ID byte.
const HID_MAX_PACKET: usize = 64;
/// USB endpoint OUT staging buffer (control EP0 needs 64 bytes).
const EP_OUT_BUF_LEN: usize = 256;
/// Configuration descriptor buffer.
const CONFIG_DESC_LEN: usize = 1024;
/// BOS descriptor buffer.
const BOS_DESC_LEN: usize = 256;
/// Microsoft OS descriptor buffer.
const MSOS_DESC_LEN: usize = 256;
/// Control request buffer (feature reports are 63 bytes + report ID).
const CONTROL_BUF_LEN: usize = 256;

/// Fixed-buffer, non-blocking UART log sink.
///
/// Periodic status lines are formatted into `buf` and dribbled into the UART TX
/// FIFO only while `write_ready()` is true, so logging never busy-waits or
/// steals a poll slot from the RF loop.
const LOG_BUF_LEN: usize = 512;

struct LogSink {
    buf: [u8; LOG_BUF_LEN],
    len: usize,
    pos: usize,
}

impl LogSink {
    const fn new() -> Self {
        Self {
            buf: [0; LOG_BUF_LEN],
            len: 0,
            pos: 0,
        }
    }

    fn is_idle(&self) -> bool {
        self.pos >= self.len
    }

    fn drain(&mut self, uart: &mut esp_hal::uart::Uart<'static, esp_hal::Blocking>) {
        if self.pos < self.len
            && uart.write_ready()
            && let Ok(n) = uart.write(&self.buf[self.pos..self.len])
        {
            self.pos += n;
        }
        if self.pos >= self.len {
            self.len = 0;
            self.pos = 0;
        }
    }
}

impl core::fmt::Write for LogSink {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let bytes = s.as_bytes();
        let n = bytes.len().min(LOG_BUF_LEN - self.len);
        self.buf[self.len..self.len + n].copy_from_slice(&bytes[..n]);
        self.len += n;
        Ok(())
    }
}

/// Cloned puck HID report descriptor: mouse(`0x40`) + keyboard(`0x41`) + vendor
/// (`0x42`/`0x44`/`0x79`/`0x43`/`0x7B`/`0x45`/`0x47` inputs; `0x80..=0x89`
/// outputs; 63-byte `0x01`/`0x02` feature reports). Each of the four slot
/// interfaces uses this descriptor verbatim.
const PUCK_HID_DESC: [u8; 387] = [
    0x05, 0x01, 0x09, 0x02, 0xA1, 0x01, 0x85, 0x40, 0x09, 0x01, 0xA1, 0x00, 0x05, 0x09, 0x19, 0x01,
    0x29, 0x02, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x02, 0x81, 0x02, 0x75, 0x06, 0x95, 0x01,
    0x81, 0x01, 0x05, 0x01, 0x09, 0x30, 0x09, 0x31, 0x15, 0x81, 0x25, 0x7F, 0x75, 0x08, 0x95, 0x02,
    0x81, 0x06, 0x95, 0x01, 0x09, 0x38, 0x81, 0x06, 0x05, 0x0C, 0x0A, 0x38, 0x02, 0x95, 0x01, 0x81,
    0x06, 0xC0, 0xC0, 0x05, 0x01, 0x09, 0x06, 0xA1, 0x01, 0x85, 0x41, 0x05, 0x07, 0x19, 0xE0, 0x29,
    0xE7, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x08, 0x81, 0x02, 0x81, 0x01, 0x19, 0x00, 0x29,
    0x65, 0x15, 0x00, 0x25, 0x65, 0x75, 0x08, 0x95, 0x06, 0x81, 0x00, 0xC0, 0x06, 0x00, 0xFF, 0x09,
    0x01, 0xA1, 0x01, 0x85, 0x42, 0x15, 0x00, 0x26, 0xFF, 0x00, 0x75, 0x08, 0x95, 0x35, 0x09, 0x42,
    0x81, 0x02, 0x85, 0x44, 0x15, 0x00, 0x26, 0xFF, 0x00, 0x75, 0x08, 0x95, 0x05, 0x09, 0x44, 0x81,
    0x02, 0x85, 0x79, 0x15, 0x00, 0x26, 0xFF, 0x00, 0x75, 0x08, 0x95, 0x01, 0x09, 0x79, 0x81, 0x02,
    0x85, 0x43, 0x15, 0x00, 0x26, 0xFF, 0x00, 0x75, 0x08, 0x95, 0x0E, 0x09, 0x43, 0x81, 0x02, 0x85,
    0x7B, 0x15, 0x00, 0x26, 0xFF, 0x00, 0x75, 0x08, 0x95, 0x0C, 0x09, 0x7B, 0x81, 0x02, 0x85, 0x45,
    0x15, 0x00, 0x26, 0xFF, 0x00, 0x75, 0x08, 0x95, 0x2D, 0x09, 0x45, 0x81, 0x02, 0x85, 0x47, 0x15,
    0x00, 0x26, 0xFF, 0x00, 0x75, 0x08, 0x95, 0x2D, 0x09, 0x47, 0x81, 0x02, 0x85, 0x80, 0x15, 0x00,
    0x26, 0xFF, 0x00, 0x75, 0x08, 0x95, 0x09, 0x09, 0x80, 0x91, 0x02, 0x85, 0x81, 0x15, 0x00, 0x26,
    0xFF, 0x00, 0x75, 0x08, 0x95, 0x07, 0x09, 0x81, 0x91, 0x02, 0x85, 0x82, 0x15, 0x00, 0x26, 0xFF,
    0x00, 0x75, 0x08, 0x95, 0x03, 0x09, 0x82, 0x91, 0x02, 0x85, 0x83, 0x15, 0x00, 0x26, 0xFF, 0x00,
    0x75, 0x08, 0x95, 0x09, 0x09, 0x83, 0x91, 0x02, 0x85, 0x84, 0x15, 0x00, 0x26, 0xFF, 0x00, 0x75,
    0x08, 0x95, 0x08, 0x09, 0x84, 0x91, 0x02, 0x85, 0x85, 0x15, 0x00, 0x26, 0xFF, 0x00, 0x75, 0x08,
    0x95, 0x03, 0x09, 0x85, 0x91, 0x02, 0x85, 0x86, 0x15, 0x00, 0x26, 0xFF, 0x00, 0x75, 0x08, 0x95,
    0x03, 0x09, 0x86, 0x91, 0x02, 0x85, 0x87, 0x15, 0x00, 0x26, 0xFF, 0x00, 0x75, 0x08, 0x95, 0x3F,
    0x09, 0x87, 0x91, 0x02, 0x85, 0x89, 0x15, 0x00, 0x26, 0xFF, 0x00, 0x75, 0x08, 0x95, 0x3F, 0x09,
    0x89, 0x91, 0x02, 0x85, 0x88, 0x15, 0x00, 0x26, 0xFF, 0x00, 0x75, 0x08, 0x95, 0x3F, 0x09, 0x88,
    0x91, 0x02, 0x85, 0x01, 0x95, 0x3F, 0x09, 0x01, 0xB1, 0x02, 0x85, 0x02, 0x95, 0x3F, 0x09, 0x01,
    0xB1, 0x02, 0xC0,
];

/// `DualSense` HID report descriptor copied from `OpenPuck`'s `mode_ps5.cpp`.
const PS5_HID_DESC: [u8; 273] = [
    0x05, 0x01, 0x09, 0x05, 0xA1, 0x01, 0x85, 0x01, 0x09, 0x30, 0x09, 0x31, 0x09, 0x32, 0x09, 0x35,
    0x09, 0x33, 0x09, 0x34, 0x15, 0x00, 0x26, 0xFF, 0x00, 0x75, 0x08, 0x95, 0x06, 0x81, 0x02, 0x06,
    0x00, 0xFF, 0x09, 0x20, 0x95, 0x01, 0x81, 0x02, 0x05, 0x01, 0x09, 0x39, 0x15, 0x00, 0x25, 0x07,
    0x35, 0x00, 0x46, 0x3B, 0x01, 0x65, 0x14, 0x75, 0x04, 0x95, 0x01, 0x81, 0x42, 0x65, 0x00, 0x05,
    0x09, 0x19, 0x01, 0x29, 0x0F, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x0F, 0x81, 0x02, 0x06,
    0x00, 0xFF, 0x09, 0x21, 0x95, 0x0D, 0x81, 0x02, 0x06, 0x00, 0xFF, 0x09, 0x22, 0x15, 0x00, 0x26,
    0xFF, 0x00, 0x75, 0x08, 0x95, 0x34, 0x81, 0x02, 0x85, 0x02, 0x09, 0x23, 0x95, 0x2F, 0x91, 0x02,
    0x85, 0x05, 0x09, 0x33, 0x95, 0x28, 0xB1, 0x02, 0x85, 0x08, 0x09, 0x34, 0x95, 0x2F, 0xB1, 0x02,
    0x85, 0x09, 0x09, 0x24, 0x95, 0x13, 0xB1, 0x02, 0x85, 0x0A, 0x09, 0x25, 0x95, 0x1A, 0xB1, 0x02,
    0x85, 0x20, 0x09, 0x26, 0x95, 0x3F, 0xB1, 0x02, 0x85, 0x21, 0x09, 0x27, 0x95, 0x04, 0xB1, 0x02,
    0x85, 0x22, 0x09, 0x40, 0x95, 0x3F, 0xB1, 0x02, 0x85, 0x80, 0x09, 0x28, 0x95, 0x3F, 0xB1, 0x02,
    0x85, 0x81, 0x09, 0x29, 0x95, 0x3F, 0xB1, 0x02, 0x85, 0x82, 0x09, 0x2A, 0x95, 0x09, 0xB1, 0x02,
    0x85, 0x83, 0x09, 0x2B, 0x95, 0x3F, 0xB1, 0x02, 0x85, 0x84, 0x09, 0x2C, 0x95, 0x3F, 0xB1, 0x02,
    0x85, 0x85, 0x09, 0x2D, 0x95, 0x02, 0xB1, 0x02, 0x85, 0xA0, 0x09, 0x2E, 0x95, 0x01, 0xB1, 0x02,
    0x85, 0xE0, 0x09, 0x2F, 0x95, 0x3F, 0xB1, 0x02, 0x85, 0xF0, 0x09, 0x30, 0x95, 0x3F, 0xB1, 0x02,
    0x85, 0xF1, 0x09, 0x31, 0x95, 0x3F, 0xB1, 0x02, 0x85, 0xF2, 0x09, 0x32, 0x95, 0x0F, 0xB1, 0x02,
    0x85, 0xF4, 0x09, 0x35, 0x95, 0x3F, 0xB1, 0x02, 0x85, 0xF5, 0x09, 0x36, 0x95, 0x03, 0xB1, 0x02,
    0xC0,
];

/// Nintendo Switch Pro Controller HID report descriptor copied from `OpenPuck`'s
/// `mode_switch_pro.cpp`.
const SWPRO_HID_DESC: [u8; 203] = [
    0x05, 0x01, 0x15, 0x00, 0x09, 0x04, 0xA1, 0x01, 0x85, 0x30, 0x05, 0x01, 0x05, 0x09, 0x19, 0x01,
    0x29, 0x0A, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x0A, 0x55, 0x00, 0x65, 0x00, 0x81, 0x02,
    0x05, 0x09, 0x19, 0x0B, 0x29, 0x0E, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x04, 0x81, 0x02,
    0x75, 0x01, 0x95, 0x02, 0x81, 0x03, 0x0B, 0x01, 0x00, 0x01, 0x00, 0xA1, 0x00, 0x0B, 0x30, 0x00,
    0x01, 0x00, 0x0B, 0x31, 0x00, 0x01, 0x00, 0x0B, 0x32, 0x00, 0x01, 0x00, 0x0B, 0x35, 0x00, 0x01,
    0x00, 0x15, 0x00, 0x27, 0xFF, 0xFF, 0x00, 0x00, 0x75, 0x10, 0x95, 0x04, 0x81, 0x02, 0xC0, 0x0B,
    0x39, 0x00, 0x01, 0x00, 0x15, 0x00, 0x25, 0x07, 0x35, 0x00, 0x46, 0x3B, 0x01, 0x65, 0x14, 0x75,
    0x04, 0x95, 0x01, 0x81, 0x42, 0x05, 0x09, 0x19, 0x0F, 0x29, 0x12, 0x15, 0x00, 0x25, 0x01, 0x75,
    0x01, 0x95, 0x04, 0x81, 0x02, 0x75, 0x08, 0x95, 0x34, 0x81, 0x03, 0x06, 0x00, 0xFF, 0x85, 0x21,
    0x09, 0x01, 0x75, 0x08, 0x95, 0x3F, 0x81, 0x03, 0x85, 0x81, 0x09, 0x02, 0x75, 0x08, 0x95, 0x3F,
    0x81, 0x03, 0x85, 0x01, 0x09, 0x03, 0x75, 0x08, 0x95, 0x3F, 0x91, 0x83, 0x85, 0x10, 0x09, 0x04,
    0x75, 0x08, 0x95, 0x3F, 0x91, 0x83, 0x85, 0x80, 0x09, 0x05, 0x75, 0x08, 0x95, 0x3F, 0x91, 0x83,
    0x85, 0x82, 0x09, 0x06, 0x75, 0x08, 0x95, 0x3F, 0x91, 0x83, 0xC0,
];

/// Xbox 360 `XInput` class-specific descriptor body (17-byte descriptor without
/// its length/type prefix). Endpoint addresses match `0x81` IN / `0x01` OUT.
const XINPUT_DESC_21: [u8; 15] = [
    0x00, 0x01, 0x01, 0x25, 0x81, 0x14, 0x00, 0x00, 0x00, 0x00, 0x13, 0x01, 0x08, 0x00, 0x00,
];

/// Minimal `embassy-time` driver backed by the ESP32-S3 system timer.
///
/// The puck loop polls all futures cooperatively every iteration, so
/// `schedule_wake` does not need a hardware timer queue: `Timer` futures check
/// `Instant::now()` each poll.
struct MicrosTimeDriver;

impl embassy_time_driver::Driver for MicrosTimeDriver {
    fn now(&self) -> u64 {
        esp_hal::time::Instant::now()
            .duration_since_epoch()
            .as_micros()
    }

    fn schedule_wake(&self, _at: u64, _waker: &Waker) {}
}

mod time_driver_link {
    use super::MicrosTimeDriver;
    embassy_time_driver::time_driver_impl!(static TIME_DRIVER: MicrosTimeDriver = MicrosTimeDriver);
}

type UsbDriver = embassy_usb_device::Driver<'static>;
type SlotWriter = HidWriter<'static, UsbDriver, HID_MAX_PACKET>;
type DsReader = HidReader<'static, UsbDriver, HID_MAX_PACKET>;
type StaticFlash = Flash<'static, esp_hal::Blocking>;

static SHARED: StaticCell<RefCell<Puck>> = StaticCell::new();
static SERIAL_BUF: StaticCell<[u8; 16]> = StaticCell::new();
static EXTRACTOR: StaticCell<BurstExtractor<MAX_BURST_WORDS>> = StaticCell::new();
static SCRATCH: StaticCell<PuckScratch> = StaticCell::new();

// Steam puck USB objects.
static EP_OUT_BUF: StaticCell<[u8; EP_OUT_BUF_LEN]> = StaticCell::new();
static CONFIG_DESC_BUF: StaticCell<[u8; CONFIG_DESC_LEN]> = StaticCell::new();
static BOS_DESC_BUF: StaticCell<[u8; BOS_DESC_LEN]> = StaticCell::new();
static MSOS_DESC_BUF: StaticCell<[u8; MSOS_DESC_LEN]> = StaticCell::new();
static CONTROL_BUF: StaticCell<[u8; CONTROL_BUF_LEN]> = StaticCell::new();
static HID_STATE0: StaticCell<HidState<'static>> = StaticCell::new();
static HID_STATE1: StaticCell<HidState<'static>> = StaticCell::new();
static HID_STATE2: StaticCell<HidState<'static>> = StaticCell::new();
static HID_STATE3: StaticCell<HidState<'static>> = StaticCell::new();
static HANDLER0: StaticCell<SlotHandler> = StaticCell::new();
static HANDLER1: StaticCell<SlotHandler> = StaticCell::new();
static HANDLER2: StaticCell<SlotHandler> = StaticCell::new();
static HANDLER3: StaticCell<SlotHandler> = StaticCell::new();
static MONITOR: StaticCell<BusMonitor> = StaticCell::new();

// DualSense USB objects.
static DS_EP_OUT_BUF: StaticCell<[u8; EP_OUT_BUF_LEN]> = StaticCell::new();
static DS_CONFIG_DESC_BUF: StaticCell<[u8; CONFIG_DESC_LEN]> = StaticCell::new();
static DS_BOS_DESC_BUF: StaticCell<[u8; BOS_DESC_LEN]> = StaticCell::new();
static DS_MSOS_DESC_BUF: StaticCell<[u8; MSOS_DESC_LEN]> = StaticCell::new();
static DS_CONTROL_BUF: StaticCell<[u8; CONTROL_BUF_LEN]> = StaticCell::new();
static DS_HID_STATE: StaticCell<HidState<'static>> = StaticCell::new();
static DS_HANDLER: StaticCell<DsHandler> = StaticCell::new();
static DS_MONITOR: StaticCell<BusMonitor> = StaticCell::new();

// Xbox 360 XInput USB objects.
static XB_EP_OUT_BUF: StaticCell<[u8; EP_OUT_BUF_LEN]> = StaticCell::new();
static XB_CONFIG_DESC_BUF: StaticCell<[u8; CONFIG_DESC_LEN]> = StaticCell::new();
static XB_BOS_DESC_BUF: StaticCell<[u8; BOS_DESC_LEN]> = StaticCell::new();
static XB_MSOS_DESC_BUF: StaticCell<[u8; MSOS_DESC_LEN]> = StaticCell::new();
static XB_CONTROL_BUF: StaticCell<[u8; CONTROL_BUF_LEN]> = StaticCell::new();
static XB_MONITOR: StaticCell<BusMonitor> = StaticCell::new();

// Switch Pro Controller USB objects.
static SW_EP_OUT_BUF: StaticCell<[u8; EP_OUT_BUF_LEN]> = StaticCell::new();
static SW_CONFIG_DESC_BUF: StaticCell<[u8; CONFIG_DESC_LEN]> = StaticCell::new();
static SW_BOS_DESC_BUF: StaticCell<[u8; BOS_DESC_LEN]> = StaticCell::new();
static SW_MSOS_DESC_BUF: StaticCell<[u8; MSOS_DESC_LEN]> = StaticCell::new();
static SW_CONTROL_BUF: StaticCell<[u8; CONTROL_BUF_LEN]> = StaticCell::new();
static SW_HID_STATE: StaticCell<HidState<'static>> = StaticCell::new();
static SW_HANDLER: StaticCell<SwHandler> = StaticCell::new();
static SW_MONITOR: StaticCell<BusMonitor> = StaticCell::new();

/// Formats a 20-bit device id as `prefix + 5 uppercase hex digits`.
fn format_serial(prefix: &[u8; 8], id: u32) -> ([u8; 16], u8) {
    let mut out = [0u8; 16];
    out[..8].copy_from_slice(prefix);
    let digits = id & 0xF_FFFF;
    for k in 0..5u32 {
        let nibble = ((digits >> (4 * (4 - k))) & 0xF) as u8;
        out[8 + k as usize] = if nibble < 10 {
            b'0' + nibble
        } else {
            b'A' + (nibble - 10)
        };
    }
    (out, 13)
}

fn poll_once<F: Future>(mut fut: core::pin::Pin<&mut F>) -> Poll<F::Output> {
    let waker = Waker::noop();
    let mut cx = Context::from_waker(waker);
    fut.as_mut().poll(&mut cx)
}

/// Attempts to queue one report on a HID IN endpoint in a single poll.
///
/// Returns `true` when the future completed (sent or endpoint disabled), and
/// `false` when the endpoint was busy (the report must stay queued).
fn try_hid_write(writer: &mut SlotWriter, report: &[u8]) -> bool {
    let mut fut = core::pin::pin!(writer.write(report));
    matches!(poll_once(fut.as_mut()), Poll::Ready(_))
}

/// Drains queued HID reports for one slot while the endpoint accepts them.
fn drain_slot(slot: usize, writer: &mut SlotWriter, shared: &RefCell<Puck>) {
    const MAX_REPORTS_PER_PASS: usize = 8;
    /// Steady Steam-mode input cadence: 250 Hz, matching the controller/puck rate.
    /// Input reports are coalesced to the latest state in `hid_push`, so this
    /// smooths RF arrival jitter without building latency.
    const INPUT_PACE_US: u64 = 4_000;
    for _ in 0..MAX_REPORTS_PER_PASS {
        let Some(msg) = shared.borrow_mut().hid_peek(slot) else {
            break;
        };
        let is_input = matches!(msg.rid, 0x42 | 0x45 | 0x47);
        let now_us = rf::micros();
        if is_input {
            let last = shared.borrow().slots[slot].last_input_hid_us;
            if last != 0 && now_us.wrapping_sub(last) < INPUT_PACE_US {
                break;
            }
        }
        let mut report = [0u8; HID_MAX_PACKET];
        report[0] = msg.rid;
        let n = usize::from(msg.len).min(HID_BODY_MAX);
        report[1..=n].copy_from_slice(&msg.body[..n]);
        if try_hid_write(writer, &report[..=n]) {
            let mut p = shared.borrow_mut();
            let _ = p.hid_pop(slot);
            if is_input {
                p.slots[slot].last_input_hid_us = now_us;
            }
        } else {
            break;
        }
    }
}

/// Drains queued HID reports for all four Steam puck slots.
fn drain_hid(writers: &mut [&mut SlotWriter; NSLOT], shared: &RefCell<Puck>) {
    for (slot, writer) in writers.iter_mut().enumerate() {
        drain_slot(slot, writer, shared);
    }
}

/// Applies pending RX gain and TX amplitude settings to the radio and updates
/// the dynamic TX link boost.
///
/// TX amplitude changes only the DAC waveform amplitude; they never retune,
/// reset the USB device, or require controller renegotiation. When a live link
/// falls below [`DYNAMIC_TX_BOOST_ON_PCT`](puck_protocol::puck_core::DYNAMIC_TX_BOOST_ON_PCT)
/// reply rate (or while acquiring), the effective amplitude is raised to
/// [`MAX_PUCK_TX_AMP`](puck_protocol::puck_core::MAX_PUCK_TX_AMP). It returns to
/// the configured base once the link is live with at least
/// [`DYNAMIC_TX_BOOST_OFF_PCT`](puck_protocol::puck_core::DYNAMIC_TX_BOOST_OFF_PCT)
/// reply rate, providing hysteresis.
fn apply_radio_config(
    shared: &RefCell<Puck>,
    radio: &mut phantom_puck_fw::hal::SocRadio,
    rf_ctx: &mut RfContext,
) {
    let now = millis();
    let (dirty, gain, amp, agc, live, health, raw_rssi) = {
        let mut p = shared.borrow_mut();
        let dirty = p.radio_cfg_dirty;
        p.radio_cfg_dirty = false;
        let recent_rssi = p
            .slots
            .iter()
            .any(|s| s.used && s.has_reply && now.wrapping_sub(s.last_reply_ms) < 5_000);
        (
            dirty,
            p.rx_gain_pct,
            p.tx_amp,
            p.rx_agc && !p.auto_tune_active,
            p.any_link_up(now),
            p.link_health_pct,
            if recent_rssi && p.raw_rssi_seen {
                p.raw_rssi_avg_dbm
            } else {
                i16::MIN
            },
        )
    };

    // Too-close backoff and dynamic boosts. Debounce every state change over
    // two 500 ms evaluations with a 1 s minimum hold so register/DAC changes
    // cannot oscillate the link or the reported RSSI.
    if now.wrapping_sub(rf_ctx.link_eval_ms) >= 500 {
        rf_ctx.link_eval_ms = now;

        let desired_backoff = puck_protocol::puck_core::next_backoff(rf_ctx.backoff, raw_rssi);
        if desired_backoff == rf_ctx.backoff {
            rf_ctx.backoff_ticks = 0;
        } else {
            rf_ctx.backoff_ticks = rf_ctx.backoff_ticks.saturating_add(1);
            let hold_ok = !rf_ctx.backoff || now.wrapping_sub(rf_ctx.backoff_since_ms) >= 1_000;
            if rf_ctx.backoff_ticks >= 2 && hold_ok {
                rf_ctx.backoff = desired_backoff;
                rf_ctx.backoff_ticks = 0;
                if desired_backoff {
                    rf_ctx.backoff_since_ms = now;
                }
            }
        }
    }

    let backoff = rf_ctx.backoff;
    // Dynamic TX boost: raise to the maximum amplitude while acquiring or weak,
    // release once the live link is healthy again (hysteresis). Strong-signal
    // backoff always wins and reduces TX amplitude below the base value.
    let tx_boost =
        !backoff && puck_protocol::puck_core::next_tx_boost(rf_ctx.tx_boost, live, health);
    rf_ctx.tx_boost = tx_boost;
    rf_ctx.tx_amp = if backoff {
        i16::try_from(amp.min(puck_protocol::puck_core::DYNAMIC_TX_BACKOFF_AMP)).unwrap_or(160)
    } else if tx_boost {
        i16::try_from(puck_protocol::puck_core::MAX_PUCK_TX_AMP).unwrap_or(511)
    } else {
        i16::try_from(amp.clamp(1, 511)).unwrap_or(240)
    };

    let eff_gain = if agc { None } else { Some(gain.min(100)) };
    let eff_code = eff_gain.unwrap_or(u8::MAX);
    if dirty || rf_ctx.rx_gain_applied != eff_code {
        let _ = radio.set_rx_gain_pct(eff_gain);
        rf_ctx.rx_gain_applied = eff_code;
    }

    let mut p = shared.borrow_mut();
    p.tx_boost = tx_boost;
    p.link_backoff = backoff;
}

/// Tracks USB suspend/resume and configuration edges in the shared puck state.
struct BusMonitor {
    shared: &'static RefCell<Puck>,
}

impl Handler for BusMonitor {
    fn suspended(&mut self, suspended: bool) {
        let now = millis();
        let mut p = self.shared.borrow_mut();
        if p.suspended && !suspended {
            p.resume_ms = Some(now);
        }
        p.suspended = suspended;
    }

    fn configured(&mut self, configured: bool) {
        let mut p = self.shared.borrow_mut();
        p.configured = configured;
        if !configured {
            for s in &mut p.slots {
                s.usb_conn = false;
            }
            p.switch.reset_session();
        }
    }

    fn reset(&mut self) {
        let mut p = self.shared.borrow_mut();
        p.suspended = false;
        p.configured = false;
        for s in &mut p.slots {
            s.usb_conn = false;
        }
        p.switch.reset_session();
    }
}

/// HID request handler for one Steam puck slot interface.
struct SlotHandler {
    slot: usize,
    shared: &'static RefCell<Puck>,
}

impl RequestHandler for SlotHandler {
    fn get_report(&mut self, id: ReportId, buf: &mut [u8]) -> Option<usize> {
        match id {
            ReportId::Feature(rid) => {
                let p = self.shared.borrow();
                p.handle_feature_get(self.slot, rid, buf)
            }
            ReportId::In(_) | ReportId::Out(_) => None,
        }
    }

    fn set_report(&mut self, id: ReportId, data: &[u8]) -> OutResponse {
        let now = millis();
        let mut p = self.shared.borrow_mut();
        p.now_ms = now;
        let accepted = match id {
            ReportId::Feature(rid) => p.handle_feature_set(self.slot, rid, data, now),
            ReportId::Out(rid) => p.handle_output_set(self.slot, rid, data, now),
            ReportId::In(_) => false,
        };
        if accepted {
            OutResponse::Accepted
        } else {
            OutResponse::Rejected
        }
    }
}

/// HID request handler for the `DualSense` interface.
struct DsHandler {
    shared: &'static RefCell<Puck>,
    mac: [u8; 6],
}

impl RequestHandler for DsHandler {
    fn get_report(&mut self, id: ReportId, buf: &mut [u8]) -> Option<usize> {
        match id {
            ReportId::Feature(rid) => dualsense::write_feature_report(rid, &self.mac, buf),
            ReportId::In(_) | ReportId::Out(_) => None,
        }
    }

    fn set_report(&mut self, id: ReportId, data: &[u8]) -> OutResponse {
        let now = millis();
        let mut p = self.shared.borrow_mut();
        p.now_ms = now;
        match id {
            ReportId::Out(0x02) => {
                let slot = active_slot(&p, now);
                p.handle_dualsense_output(slot, data, now);
                OutResponse::Accepted
            }
            ReportId::Feature(_) => OutResponse::Accepted,
            _ => OutResponse::Rejected,
        }
    }
}

/// HID request handler for the Switch Pro interface.
struct SwHandler {
    shared: &'static RefCell<Puck>,
}

impl RequestHandler for SwHandler {
    fn get_report(&mut self, _id: ReportId, _buf: &mut [u8]) -> Option<usize> {
        None
    }

    fn set_report(&mut self, id: ReportId, data: &[u8]) -> OutResponse {
        let now = millis();
        let mut p = self.shared.borrow_mut();
        p.now_ms = now;
        match id {
            ReportId::Out(rid) => {
                let slot = active_slot(&p, now);
                let body = if data.len() > 63 && data[0] == rid {
                    &data[1..]
                } else {
                    data
                };
                p.handle_switch_output(slot, rid, body);
                OutResponse::Accepted
            }
            _ => OutResponse::Rejected,
        }
    }
}

fn active_slot(p: &Puck, now: u32) -> usize {
    p.active_slot(now)
}

fn hid_config(handler: &mut SlotHandler) -> HidConfig<'_> {
    HidConfig {
        report_descriptor: &PUCK_HID_DESC,
        request_handler: Some(handler),
        poll_ms: 1,
        max_packet_size: HID_MAX_PACKET as u16,
        hid_subclass: HidSubclass::No,
        hid_boot_protocol: HidBootProtocol::None,
        interface_name: None,
    }
}

fn ds_hid_config(handler: &mut DsHandler) -> HidConfig<'_> {
    HidConfig {
        report_descriptor: &PS5_HID_DESC,
        request_handler: Some(handler),
        poll_ms: 1,
        max_packet_size: HID_MAX_PACKET as u16,
        hid_subclass: HidSubclass::No,
        hid_boot_protocol: HidBootProtocol::None,
        interface_name: None,
    }
}

fn sw_hid_config(handler: &mut SwHandler) -> HidConfig<'_> {
    HidConfig {
        report_descriptor: &SWPRO_HID_DESC,
        request_handler: Some(handler),
        poll_ms: 1,
        max_packet_size: HID_MAX_PACKET as u16,
        hid_subclass: HidSubclass::No,
        hid_boot_protocol: HidBootProtocol::None,
        interface_name: None,
    }
}

/// Polls the `DualSense` interrupt-OUT endpoint once and forwards the output
/// report (rumble) to the active controller slot.
fn poll_dualsense_output(reader: &mut DsReader, shared: &RefCell<Puck>) {
    let mut buf = [0u8; HID_MAX_PACKET];
    let result = {
        let mut fut = core::pin::pin!(reader.read(&mut buf));
        poll_once(fut.as_mut())
    };
    if let Poll::Ready(Ok(len)) = result {
        let now = millis();
        let mut p = shared.borrow_mut();
        p.now_ms = now;
        let slot = active_slot(&p, now);
        p.handle_dualsense_output(slot, &buf[..len], now);
    }
}

/// Persists bond/mode changes and reboots when a controller chord requested a
/// different USB presentation.
fn mode_name(mode: u8) -> &'static str {
    match mode {
        MODE_DUALSENSE => "dualsense",
        MODE_XBOX360 => "xbox360",
        MODE_SWITCH_PRO => "switchpro",
        _ => "steam",
    }
}

fn persist_state(
    shared: &RefCell<Puck>,
    flash: &mut Option<StaticFlash>,
    flash_offset: Option<u32>,
    uart: &mut esp_hal::uart::Uart<'static, esp_hal::Blocking>,
) {
    let now = millis();
    let pending = {
        let p = shared.borrow_mut();
        let backed_off = p
            .save_backoff_ms
            .is_some_and(|t| now.wrapping_sub(t) >= 0x8000_0000);
        if !p.dirty || backed_off || p.auto_tune_active {
            None
        } else {
            let switch_to = p.mode_switch_to;
            let mode = switch_to.unwrap_or(p.mode);
            let mut recs = [[0u8; 24]; NSLOT];
            let mut gyro_bias = [[0i16; 3]; NSLOT];
            let mut gyro_calibrated = [false; NSLOT];
            for (i, rec) in recs.iter_mut().enumerate() {
                *rec = p.slots[i].rec;
                gyro_bias[i] = p.slots[i].gyro_cal.bias();
                gyro_calibrated[i] = p.slots[i].gyro_cal.is_calibrated();
            }
            let remap = p.remap;
            let switch_cal = p.switch.user_cal();
            Some(puck_store::Persisted {
                recs,
                mode,
                gyro_bias,
                gyro_calibrated,
                remap,
                switch_cal,
                rx_gain_pct: p.rx_gain_pct,
                tx_amp: p.tx_amp,
                auto_retune: p.auto_retune_enabled,
                rx_agc: p.rx_agc,
                session_channel: p.session_channel,
                poll_period_us: p.poll_period_us,
                rssi_offset_db: p.rssi_offset_db,
                adaptive_poll: p.adaptive_poll,
            })
        }
    };
    let Some(state) = pending else {
        return;
    };
    let switch_to = shared.borrow().mode_switch_to;
    let saved = if let (Some(f), Some(off)) = (flash.as_mut(), flash_offset) {
        let ok = puck_store::save(f, off, &state);
        if !ok {
            let _ = writeln!(uart, "[phantom-puck] bond flash save failed; retrying");
        }
        ok
    } else {
        true
    };
    {
        let mut p = shared.borrow_mut();
        if saved {
            p.dirty = false;
            p.mode_switch_to = None;
            p.save_backoff_ms = None;
        } else {
            p.save_backoff_ms = Some(now.wrapping_add(1000));
        }
    }
    if saved && let Some(new_mode) = switch_to {
        shared.borrow_mut().mode = new_mode;
        let _ = writeln!(
            uart,
            "[phantom-puck] switching USB mode -> {} (reboot)",
            mode_name(new_mode)
        );
        esp_hal::system::software_reset();
    }
}

fn log_status(
    shared: &RefCell<Puck>,
    rf_ctx: &RfContext,
    uart: &mut esp_hal::uart::Uart<'static, esp_hal::Blocking>,
    sink: &mut LogSink,
    last_log_ms: &mut u32,
) {
    sink.drain(uart);
    let now = millis();
    let p = shared.borrow();
    let mut live_mask = 0u8;
    let mut used_mask = 0u8;
    for (i, s) in p.slots.iter().enumerate() {
        if s.used {
            used_mask |= 1 << i;
        }
        if Puck::slot_live(s, now) {
            live_mask |= 1 << i;
        }
    }
    // Keep the UART log sparse while a controller is live; LogSink drains
    // without blocking regardless, but this also limits formatting overhead.
    let log_period = if live_mask != 0 { 5000 } else { 1000 };
    if now.wrapping_sub(*last_log_ms) < log_period {
        return;
    }
    *last_log_ms = now;
    let mode = mode_name(p.mode);
    let act = active_slot(&p, now);
    let act_input = p.slots[act].last_input;
    if !sink.is_idle() {
        return;
    }
    sink.len = 0;
    sink.pos = 0;
    let _ = writeln!(
        sink,
        "[phantom-puck] mode={} ch={} pp={} pp_eff={} usb_cfg={} sus={} used={:04b} live={:04b} steam={:?} polls={} replies={} relays={} up={} down={} bonds_dirty={} tx_ok={} tx_err={} tune_err={} rx_any={} e1s={} e1d={} last_rx={:02X}/{} gyro={:04X}:{:04X}:{:04X} gbias={:04X}:{:04X}:{:04X} gcal={} imu_w={} gain={} amp={} amp_eff={} agc={} rssi={} dbm={} raw_rssi={} sat={} hpct={} tunes={}",
        mode,
        p.session_channel,
        p.poll_period_us,
        p.effective_poll_period_us(now),
        p.configured,
        p.suspended,
        used_mask,
        live_mask,
        p.steam_alive_ms,
        p.poll_count,
        p.reply_count,
        p.relay_count,
        p.link_up_edges,
        p.link_down_edges,
        p.dirty,
        rf_ctx.tx_ok,
        rf_ctx.tx_err,
        rf_ctx.tune_err,
        rf_ctx.rx_any,
        rf_ctx.e1_sess,
        rf_ctx.e1_disc,
        rf_ctx.last_rx_op,
        rf_ctx.last_rx_len,
        act_input.gx as u16,
        act_input.gy as u16,
        act_input.gz as u16,
        p.slots[act].gyro_cal.bias()[0] as u16,
        p.slots[act].gyro_cal.bias()[1] as u16,
        p.slots[act].gyro_cal.bias()[2] as u16,
        p.slots[act].gyro_cal.is_calibrated(),
        p.slots[act].imu_writes,
        p.rx_gain_pct,
        p.tx_amp,
        rf_ctx.tx_amp,
        p.rx_agc && !p.auto_tune_active,
        p.slots[act].link_rssi,
        p.slot_reported_dbm(act),
        p.raw_rssi_dbm,
        p.slots[act].link_sat,
        rf_ctx.health_pct,
        p.auto_tune_runs
    );
}

/// Services the Steam puck presentation.
#[allow(clippy::too_many_arguments)]
fn service_steam(
    shared: &RefCell<Puck>,
    writers: &mut [&mut SlotWriter; NSLOT],
    radio: &mut phantom_puck_fw::hal::SocRadio,
    extractor: &mut BurstExtractor<MAX_BURST_WORDS>,
    scratch: &mut PuckScratch,
    bits: &mut [u8; MAX_FRAME_BITS],
    rf_ctx: &mut RfContext,
    flash: &mut Option<StaticFlash>,
    flash_offset: Option<u32>,
    uart: &mut esp_hal::uart::Uart<'static, esp_hal::Blocking>,
    log_sink: &mut LogSink,
    last_log_ms: &mut u32,
    usb_poll: &mut dyn FnMut(),
) {
    let now = millis();
    let (suspended, configured) = {
        let mut p = shared.borrow_mut();
        p.now_ms = now;
        (p.suspended, p.configured)
    };

    apply_radio_config(shared, radio, rf_ctx);

    if !suspended && configured {
        drain_hid(writers, shared);
    }

    {
        let mut idle = || {
            usb_poll();
            if !suspended && configured {
                drain_hid(writers, shared);
            }
        };
        rf::rf_step(radio, extractor, scratch, bits, rf_ctx, shared, &mut idle);
    }

    {
        let mut p = shared.borrow_mut();
        p.status_task(millis());
    }

    if !suspended && configured {
        drain_hid(writers, shared);
    }

    persist_state(shared, flash, flash_offset, uart);
    log_status(shared, rf_ctx, uart, log_sink, last_log_ms);
}

fn dualsense_task(shared: &RefCell<Puck>, now: u32) {
    let mut p = shared.borrow_mut();
    p.now_ms = now;
    if p.suspended || !p.configured {
        return;
    }
    let slot = active_slot(&p, now);
    let slot_live = Puck::slot_live(&p.slots[slot], now) && p.slots[slot].has_input;
    let remap = p.remap[usize::from(MODE_DUALSENSE)];
    let now_us = rf::micros();

    // Emit at most one DualSense report per 2 ms, preserving every fresh input
    // sample from multi-TLV F1 replies while pacing them evenly to the host.
    let sample_due = p.last_ds_report_us == 0 || now_us.wrapping_sub(p.last_ds_report_us) >= 2_000;
    if slot_live
        && sample_due
        && let Some(sample) = p.pop_input_sample(slot)
    {
        let gyro_bias = p.slots[slot].gyro_cal.bias();
        let mut input = sample.input;
        input.imu_timestamp_us = p.ds.next_timestamp(Some(sample.raw_ts), now_us as u32);
        let report = dualsense::build_input_report(&input, &mut p.ds, gyro_bias, remap);
        p.hid_enqueue(0, dualsense::DS_INPUT_REPORT_ID, &report);
        p.last_ds_report_ms = Some(now);
        p.last_ds_report_us = now_us;
        if !p.has_input_sample(slot) {
            p.input_pending = false;
        }
        return;
    }
    if slot_live && p.has_input_sample(slot) {
        return;
    }

    let periodic_due = p.last_ds_report_ms.is_none_or(|t| now.wrapping_sub(t) >= 4);
    // Link state gates the whole report, but only the gyro sample is expired
    // aggressively. Held buttons/triggers/sticks stay steady across a missed
    // RF poll instead of flashing off and on; stale spin is zeroed after 12 ms.
    let fresh_imu = p.slots[slot]
        .last_input_ms
        .is_some_and(|t| now.wrapping_sub(t) <= 12);
    if !p.input_pending && periodic_due && slot_live && fresh_imu {
        // A fresh sample was already emitted above and the stream is healthy;
        // do not inject a duplicate report that would reset the raw timestamp
        // anchor and make the host's gyro fusion judder.
        p.last_ds_report_ms = Some(now);
        p.last_ds_report_us = now_us;
        return;
    }
    if !p.input_pending && !periodic_due {
        return;
    }
    p.input_pending = false;
    p.last_ds_report_ms = Some(now);
    p.last_ds_report_us = now_us;

    // Hold the last sample across short RF gaps (up to 50 ms) with an
    // unchanged sensor timestamp so the host does not integrate stale spin,
    // while avoiding hard gyro zeroing on every brief missed reply.
    let input_age_ms = p.slots[slot]
        .last_input_ms
        .map_or(u32::MAX, |t| now.wrapping_sub(t));
    let gyro_ok = slot_live && input_age_ms <= 50;
    let mut input = if slot_live {
        p.slots[slot].last_input
    } else {
        puck_protocol::PuckInput::default()
    };
    if !gyro_ok {
        input.gx = 0;
        input.gy = 0;
        input.gz = 0;
    }
    let gyro_bias = if gyro_ok {
        p.slots[slot].gyro_cal.bias()
    } else {
        [0; 3]
    };
    input.imu_timestamp_us = if gyro_ok {
        p.ds.current_timestamp()
    } else {
        p.ds.next_timestamp(None, now_us as u32)
    };
    let report = dualsense::build_input_report(&input, &mut p.ds, gyro_bias, remap);
    p.hid_enqueue(0, dualsense::DS_INPUT_REPORT_ID, &report);
}

/// Services the `DualSense` presentation.
#[allow(clippy::too_many_arguments)]
fn service_dualsense(
    shared: &RefCell<Puck>,
    reader: &mut DsReader,
    writer: &mut SlotWriter,
    radio: &mut phantom_puck_fw::hal::SocRadio,
    extractor: &mut BurstExtractor<MAX_BURST_WORDS>,
    scratch: &mut PuckScratch,
    bits: &mut [u8; MAX_FRAME_BITS],
    rf_ctx: &mut RfContext,
    flash: &mut Option<StaticFlash>,
    flash_offset: Option<u32>,
    uart: &mut esp_hal::uart::Uart<'static, esp_hal::Blocking>,
    log_sink: &mut LogSink,
    last_log_ms: &mut u32,
    usb_poll: &mut dyn FnMut(),
) {
    let now = millis();
    let (suspended, configured) = {
        let mut p = shared.borrow_mut();
        p.now_ms = now;
        (p.suspended, p.configured)
    };

    apply_radio_config(shared, radio, rf_ctx);

    if !suspended && configured {
        drain_slot(0, writer, shared);
    }

    {
        let mut idle = || {
            usb_poll();
            if !suspended && configured {
                poll_dualsense_output(reader, shared);
                drain_slot(0, writer, shared);
            }
        };
        rf::rf_step(radio, extractor, scratch, bits, rf_ctx, shared, &mut idle);
    }

    poll_dualsense_output(reader, shared);
    {
        let mut p = shared.borrow_mut();
        let now = millis();
        p.force_imu_task(now);
        p.now_ms = now;
    }
    dualsense_task(shared, millis());

    if !suspended && configured {
        drain_slot(0, writer, shared);
    }

    persist_state(shared, flash, flash_offset, uart);
    log_status(shared, rf_ctx, uart, log_sink, last_log_ms);
}

/// Polls a USB interrupt-OUT endpoint once; returns the received byte count when ready.
fn try_endpoint_out_read<E: EndpointOut>(ep: &mut E, buf: &mut [u8]) -> Option<usize> {
    let result = {
        let mut fut = core::pin::pin!(ep.read_transfer(buf));
        poll_once(fut.as_mut())
    };
    match result {
        Poll::Ready(Ok(n)) => Some(n),
        Poll::Ready(Err(_)) | Poll::Pending => None,
    }
}

/// Attempts to queue one report on a USB interrupt-IN endpoint in a single poll.
fn try_endpoint_in_write<E: EndpointIn>(ep: &mut E, buf: &[u8]) -> bool {
    let mut fut = core::pin::pin!(ep.write_transfer(buf, false));
    matches!(poll_once(fut.as_mut()), Poll::Ready(_))
}

fn xbox_task(
    shared: &RefCell<Puck>,
    pending: &mut Option<[u8; xinput::XINPUT_REPORT_LEN]>,
    now: u32,
) {
    let mut p = shared.borrow_mut();
    p.now_ms = now;
    if p.suspended || !p.configured {
        return;
    }
    let periodic_due = p.last_ds_report_ms.is_none_or(|t| now.wrapping_sub(t) >= 4);
    if !p.input_pending && !periodic_due {
        return;
    }
    let slot = active_slot(&p, now);
    let slot_live = Puck::slot_live(&p.slots[slot], now) && p.slots[slot].has_input;
    let input = if slot_live {
        p.slots[slot].last_input
    } else {
        puck_protocol::PuckInput::default()
    };
    let remap = p.remap[usize::from(MODE_XBOX360)];
    *pending = Some(xinput::build_report(&input, remap));
    p.input_pending = false;
    p.last_ds_report_ms = Some(now);
}

#[allow(clippy::too_many_arguments)]
fn service_xinput<EIn: EndpointIn, EOut: EndpointOut>(
    shared: &RefCell<Puck>,
    ep_in: &mut EIn,
    ep_out: &mut EOut,
    pending: &mut Option<[u8; xinput::XINPUT_REPORT_LEN]>,
    radio: &mut phantom_puck_fw::hal::SocRadio,
    extractor: &mut BurstExtractor<MAX_BURST_WORDS>,
    scratch: &mut PuckScratch,
    bits: &mut [u8; MAX_FRAME_BITS],
    rf_ctx: &mut RfContext,
    flash: &mut Option<StaticFlash>,
    flash_offset: Option<u32>,
    uart: &mut esp_hal::uart::Uart<'static, esp_hal::Blocking>,
    log_sink: &mut LogSink,
    last_log_ms: &mut u32,
    usb_poll: &mut dyn FnMut(),
) {
    let now = millis();
    let (suspended, configured) = {
        let mut p = shared.borrow_mut();
        p.now_ms = now;
        (p.suspended, p.configured)
    };

    apply_radio_config(shared, radio, rf_ctx);
    if !suspended
        && configured
        && let Some(rep) = pending.as_ref().copied()
        && try_endpoint_in_write(ep_in, &rep)
    {
        *pending = None;
    }

    {
        let mut idle = || {
            usb_poll();
        };
        rf::rf_step(radio, extractor, scratch, bits, rf_ctx, shared, &mut idle);
    }

    {
        let mut p = shared.borrow_mut();
        let now = millis();
        p.pad_haptics_off_task(now);
        p.now_ms = now;
    }

    if !suspended && configured {
        let mut out_buf = [0u8; 32];
        if let Some(n) = try_endpoint_out_read(ep_out, &mut out_buf) {
            let now = millis();
            let mut p = shared.borrow_mut();
            p.now_ms = now;
            let slot = active_slot(&p, now);
            p.handle_xinput_rumble(slot, &out_buf[..n], now);
        }
    }

    xbox_task(shared, pending, millis());

    if !suspended
        && configured
        && let Some(rep) = pending.as_ref().copied()
        && try_endpoint_in_write(ep_in, &rep)
    {
        *pending = None;
    }

    persist_state(shared, flash, flash_offset, uart);
    log_status(shared, rf_ctx, uart, log_sink, last_log_ms);
}

fn poll_switch_output(reader: &mut DsReader, shared: &RefCell<Puck>) {
    let mut buf = [0u8; HID_MAX_PACKET];
    let result = {
        let mut fut = core::pin::pin!(reader.read(&mut buf));
        poll_once(fut.as_mut())
    };
    if let Poll::Ready(Ok(len)) = result
        && len >= 1
    {
        let now = millis();
        let mut p = shared.borrow_mut();
        p.now_ms = now;
        let slot = active_slot(&p, now);
        p.handle_switch_output(slot, buf[0], &buf[1..len]);
    }
}

fn switch_task(shared: &RefCell<Puck>, now: u32) {
    let mut p = shared.borrow_mut();
    p.now_ms = now;
    if p.suspended || !p.configured {
        return;
    }
    // Handshake/subcommand replies take priority over streamed input.
    if let Some(reply) = p.switch.peek_reply() {
        p.hid_enqueue(0, reply.rid, &reply.data);
        let _ = p.switch.pop_reply();
        return;
    }
    if !p.switch.report_mode_selected() {
        return;
    }
    let periodic_due = p
        .last_switch_report_ms
        .is_none_or(|t| now.wrapping_sub(t) >= 4);
    if !p.input_pending && !periodic_due {
        return;
    }
    let slot = active_slot(&p, now);
    let slot_live = Puck::slot_live(&p.slots[slot], now) && p.slots[slot].has_input;
    let fresh_imu = p.slots[slot]
        .last_input_ms
        .is_some_and(|t| now.wrapping_sub(t) <= 12);
    let mut input = if slot_live {
        p.slots[slot].last_input
    } else {
        puck_protocol::PuckInput::default()
    };
    if !slot_live || !fresh_imu {
        input.gx = 0;
        input.gy = 0;
        input.gz = 0;
    }
    let gyro_bias = if slot_live && fresh_imu {
        p.slots[slot].gyro_cal.bias()
    } else {
        [0; 3]
    };
    let remap = p.remap[usize::from(MODE_SWITCH_PRO)];
    let battery_pct = if p.slots[slot].battery == 0 {
        100
    } else {
        p.slots[slot].battery
    };
    let battery_state = p.slots[slot].battery_state;
    let report = p
        .switch
        .build_input_report(&input, remap, battery_pct, battery_state, gyro_bias);
    p.hid_enqueue(0, 0x30, &report);
    p.input_pending = false;
    p.last_switch_report_ms = Some(now);
}

#[allow(clippy::too_many_arguments)]
fn service_switch(
    shared: &RefCell<Puck>,
    reader: &mut DsReader,
    writer: &mut SlotWriter,
    radio: &mut phantom_puck_fw::hal::SocRadio,
    extractor: &mut BurstExtractor<MAX_BURST_WORDS>,
    scratch: &mut PuckScratch,
    bits: &mut [u8; MAX_FRAME_BITS],
    rf_ctx: &mut RfContext,
    flash: &mut Option<StaticFlash>,
    flash_offset: Option<u32>,
    uart: &mut esp_hal::uart::Uart<'static, esp_hal::Blocking>,
    log_sink: &mut LogSink,
    last_log_ms: &mut u32,
    usb_poll: &mut dyn FnMut(),
) {
    let now = millis();
    let (suspended, configured) = {
        let mut p = shared.borrow_mut();
        p.now_ms = now;
        (p.suspended, p.configured)
    };

    apply_radio_config(shared, radio, rf_ctx);
    if !suspended && configured {
        drain_slot(0, writer, shared);
    }
    {
        let mut idle = || {
            usb_poll();
            if !suspended && configured {
                poll_switch_output(reader, shared);
                drain_slot(0, writer, shared);
            }
        };
        rf::rf_step(radio, extractor, scratch, bits, rf_ctx, shared, &mut idle);
    }
    if !suspended && configured {
        poll_switch_output(reader, shared);
    }
    {
        let mut p = shared.borrow_mut();
        let now = millis();
        p.force_imu_task(now);
        p.pad_haptics_off_task(now);
        p.switch_cal_task(now);
        p.now_ms = now;
    }
    switch_task(shared, millis());
    if !suspended && configured {
        drain_slot(0, writer, shared);
    }
    persist_state(shared, flash, flash_offset, uart);
    log_status(shared, rf_ctx, uart, log_sink, last_log_ms);
}

#[allow(clippy::too_many_lines, clippy::too_many_arguments)]
fn run_steam(
    mut radio: phantom_puck_fw::hal::SocRadio,
    mut uart: esp_hal::uart::Uart<'static, esp_hal::Blocking>,
    usb_fs: esp_hal::peripherals::USB_FS<'static>,
    gpio20: esp_hal::peripherals::GPIO20<'static>,
    gpio19: esp_hal::peripherals::GPIO19<'static>,
    shared: &'static RefCell<Puck>,
    extractor: &'static mut BurstExtractor<MAX_BURST_WORDS>,
    scratch: &'static mut PuckScratch,
    mut flash: Option<StaticFlash>,
    flash_offset: Option<u32>,
    serial: &'static str,
) -> ! {
    let usb_peripheral = Usb::new_fs(usb_fs, gpio20, gpio19);
    let ep_out = EP_OUT_BUF.init([0u8; EP_OUT_BUF_LEN]);
    let driver = embassy_usb_device::Driver::new(
        usb_peripheral,
        ep_out,
        embassy_usb_device::Config::default(),
    );

    let mut usb_config = UsbConfig::new(0x28DE, 0x1304);
    usb_config.bcd_usb = UsbVersion::TwoOne;
    usb_config.device_release = 0x0200;
    usb_config.manufacturer = Some("Valve Software");
    usb_config.product = Some("Steam Controller Puck");
    usb_config.serial_number = Some(serial);
    usb_config.supports_remote_wakeup = true;
    usb_config.composite_with_iads = true;
    usb_config.max_power = 100;

    let config_desc = CONFIG_DESC_BUF.init([0u8; CONFIG_DESC_LEN]);
    let bos_desc = BOS_DESC_BUF.init([0u8; BOS_DESC_LEN]);
    let msos_desc = MSOS_DESC_BUF.init([0u8; MSOS_DESC_LEN]);
    let control_buf = CONTROL_BUF.init([0u8; CONTROL_BUF_LEN]);
    let mut builder = Builder::new(
        driver,
        usb_config,
        config_desc,
        bos_desc,
        msos_desc,
        control_buf,
    );

    // IF0: vendor/WebUSB placeholder (no endpoints on ESP32-S3's limited FIFOs).
    builder
        .function(0xFF, 0xFF, 0xFF)
        .interface()
        .alt_setting(0xFF, 0xFF, 0xFF, None);
    // IF1: control-only placeholder preserving slot interfaces on IF2..=IF5.
    builder
        .function(0xFF, 0xFF, 0xFF)
        .interface()
        .alt_setting(0xFF, 0xFF, 0xFF, None);

    let monitor = MONITOR.init(BusMonitor { shared });
    builder.handler(monitor);

    let handler0 = HANDLER0.init(SlotHandler { slot: 0, shared });
    let handler1 = HANDLER1.init(SlotHandler { slot: 1, shared });
    let handler2 = HANDLER2.init(SlotHandler { slot: 2, shared });
    let handler3 = HANDLER3.init(SlotHandler { slot: 3, shared });
    let state0 = HID_STATE0.init(HidState::new());
    let state1 = HID_STATE1.init(HidState::new());
    let state2 = HID_STATE2.init(HidState::new());
    let state3 = HID_STATE3.init(HidState::new());

    let mut hid0 = HidWriter::new(&mut builder, state0, hid_config(handler0));
    let mut hid1 = HidWriter::new(&mut builder, state1, hid_config(handler1));
    let mut hid2 = HidWriter::new(&mut builder, state2, hid_config(handler2));
    let mut hid3 = HidWriter::new(&mut builder, state3, hid_config(handler3));
    let mut writers = [&mut hid0, &mut hid1, &mut hid2, &mut hid3];

    let mut usb_dev = builder.build();
    let _ = writeln!(
        &mut uart,
        "[phantom-puck] USB built (steam): cfg_used={}",
        usb_dev.buffer_usage().config_descriptor_used
    );

    let mut rf_ctx = RfContext::new();
    rf_ctx.tx_amp = i16::try_from(shared.borrow().tx_amp.clamp(1, 511)).unwrap_or(240);
    let mut bits = [0u8; MAX_FRAME_BITS];
    let mut last_log_ms = millis();
    let mut log_sink = LogSink::new();

    loop {
        {
            let mut run_fut = core::pin::pin!(usb_dev.run_until_suspend());
            loop {
                let mut suspended = false;
                for _ in 0..USB_POLL_OUTER_ITERS {
                    if poll_once(run_fut.as_mut()).is_ready() {
                        suspended = true;
                        break;
                    }
                }
                if suspended {
                    break;
                }
                let mut usb_done = false;
                let mut usb_poll = || {
                    if usb_done {
                        return;
                    }
                    for _ in 0..USB_POLL_IDLE_ITERS {
                        if poll_once(run_fut.as_mut()).is_ready() {
                            usb_done = true;
                            break;
                        }
                    }
                };
                service_steam(
                    shared,
                    &mut writers,
                    &mut radio,
                    extractor,
                    scratch,
                    &mut bits,
                    &mut rf_ctx,
                    &mut flash,
                    flash_offset,
                    &mut uart,
                    &mut log_sink,
                    &mut last_log_ms,
                    &mut usb_poll,
                );
                if usb_done {
                    break;
                }
            }
        }

        // Bus suspended: keep servicing RF while polling for resume and
        // attempting remote wakeup whenever the puck has a wake request.
        let mut no_poll = || {};
        loop {
            let want_wake = {
                let mut p = shared.borrow_mut();
                let w = p.wake_requested;
                p.wake_requested = false;
                w
            };
            if want_wake {
                let mut wake_fut = core::pin::pin!(usb_dev.remote_wakeup());
                loop {
                    if poll_once(wake_fut.as_mut()).is_ready() {
                        break;
                    }
                    service_steam(
                        shared,
                        &mut writers,
                        &mut radio,
                        extractor,
                        scratch,
                        &mut bits,
                        &mut rf_ctx,
                        &mut flash,
                        flash_offset,
                        &mut uart,
                        &mut log_sink,
                        &mut last_log_ms,
                        &mut no_poll,
                    );
                }
                let _ = writeln!(&mut uart, "[phantom-puck] remote wakeup attempted");
                if !shared.borrow().suspended {
                    break;
                }
            }
            {
                let mut resume_fut = core::pin::pin!(usb_dev.wait_resume());
                if poll_once(resume_fut.as_mut()).is_ready() {
                    break;
                }
            }
            service_steam(
                shared,
                &mut writers,
                &mut radio,
                extractor,
                scratch,
                &mut bits,
                &mut rf_ctx,
                &mut flash,
                flash_offset,
                &mut uart,
                &mut log_sink,
                &mut last_log_ms,
                &mut no_poll,
            );
        }
        let _ = writeln!(&mut uart, "[phantom-puck] bus resumed");
    }
}

#[allow(clippy::too_many_lines, clippy::too_many_arguments)]
fn run_dualsense(
    mut radio: phantom_puck_fw::hal::SocRadio,
    mut uart: esp_hal::uart::Uart<'static, esp_hal::Blocking>,
    usb_fs: esp_hal::peripherals::USB_FS<'static>,
    gpio20: esp_hal::peripherals::GPIO20<'static>,
    gpio19: esp_hal::peripherals::GPIO19<'static>,
    shared: &'static RefCell<Puck>,
    extractor: &'static mut BurstExtractor<MAX_BURST_WORDS>,
    scratch: &'static mut PuckScratch,
    mut flash: Option<StaticFlash>,
    flash_offset: Option<u32>,
    serial: &'static str,
    mac: [u8; 6],
) -> ! {
    let usb_peripheral = Usb::new_fs(usb_fs, gpio20, gpio19);
    let ep_out = DS_EP_OUT_BUF.init([0u8; EP_OUT_BUF_LEN]);
    let driver = embassy_usb_device::Driver::new(
        usb_peripheral,
        ep_out,
        embassy_usb_device::Config::default(),
    );

    let mut usb_config = UsbConfig::new(0x054C, 0x0CE6);
    usb_config.bcd_usb = UsbVersion::Two;
    usb_config.device_release = 0x0110;
    usb_config.manufacturer = Some("Sony Interactive Entertainment");
    usb_config.product = Some("DualSense Wireless Controller");
    usb_config.serial_number = Some(serial);
    usb_config.supports_remote_wakeup = true;
    usb_config.composite_with_iads = false;
    usb_config.device_class = 0x00;
    usb_config.device_sub_class = 0x00;
    usb_config.device_protocol = 0x00;
    usb_config.max_power = 100;

    let config_desc = DS_CONFIG_DESC_BUF.init([0u8; CONFIG_DESC_LEN]);
    let bos_desc = DS_BOS_DESC_BUF.init([0u8; BOS_DESC_LEN]);
    let msos_desc = DS_MSOS_DESC_BUF.init([0u8; MSOS_DESC_LEN]);
    let control_buf = DS_CONTROL_BUF.init([0u8; CONTROL_BUF_LEN]);
    let mut builder = Builder::new(
        driver,
        usb_config,
        config_desc,
        bos_desc,
        msos_desc,
        control_buf,
    );

    let monitor = DS_MONITOR.init(BusMonitor { shared });
    builder.handler(monitor);

    let handler = DS_HANDLER.init(DsHandler { shared, mac });
    let state = DS_HID_STATE.init(HidState::new());
    let (mut reader, mut writer) =
        HidReaderWriter::new(&mut builder, state, ds_hid_config(handler)).split();

    let mut usb_dev = builder.build();
    let _ = writeln!(
        &mut uart,
        "[phantom-puck] USB built (dualsense): cfg_used={}",
        usb_dev.buffer_usage().config_descriptor_used
    );

    let mut rf_ctx = RfContext::new();
    rf_ctx.tx_amp = i16::try_from(shared.borrow().tx_amp.clamp(1, 511)).unwrap_or(240);
    let mut bits = [0u8; MAX_FRAME_BITS];
    let mut last_log_ms = millis();
    let mut log_sink = LogSink::new();

    loop {
        {
            let mut run_fut = core::pin::pin!(usb_dev.run_until_suspend());
            loop {
                let mut suspended = false;
                for _ in 0..USB_POLL_OUTER_ITERS {
                    if poll_once(run_fut.as_mut()).is_ready() {
                        suspended = true;
                        break;
                    }
                }
                if suspended {
                    break;
                }
                let mut usb_done = false;
                let mut usb_poll = || {
                    if usb_done {
                        return;
                    }
                    for _ in 0..USB_POLL_IDLE_ITERS {
                        if poll_once(run_fut.as_mut()).is_ready() {
                            usb_done = true;
                            break;
                        }
                    }
                };
                service_dualsense(
                    shared,
                    &mut reader,
                    &mut writer,
                    &mut radio,
                    extractor,
                    scratch,
                    &mut bits,
                    &mut rf_ctx,
                    &mut flash,
                    flash_offset,
                    &mut uart,
                    &mut log_sink,
                    &mut last_log_ms,
                    &mut usb_poll,
                );
                if usb_done {
                    break;
                }
            }
        }

        let mut no_poll = || {};
        loop {
            let want_wake = {
                let mut p = shared.borrow_mut();
                let w = p.wake_requested;
                p.wake_requested = false;
                w
            };
            if want_wake {
                let mut wake_fut = core::pin::pin!(usb_dev.remote_wakeup());
                loop {
                    if poll_once(wake_fut.as_mut()).is_ready() {
                        break;
                    }
                    service_dualsense(
                        shared,
                        &mut reader,
                        &mut writer,
                        &mut radio,
                        extractor,
                        scratch,
                        &mut bits,
                        &mut rf_ctx,
                        &mut flash,
                        flash_offset,
                        &mut uart,
                        &mut log_sink,
                        &mut last_log_ms,
                        &mut no_poll,
                    );
                }
                let _ = writeln!(&mut uart, "[phantom-puck] remote wakeup attempted");
                if !shared.borrow().suspended {
                    break;
                }
            }
            {
                let mut resume_fut = core::pin::pin!(usb_dev.wait_resume());
                if poll_once(resume_fut.as_mut()).is_ready() {
                    break;
                }
            }
            service_dualsense(
                shared,
                &mut reader,
                &mut writer,
                &mut radio,
                extractor,
                scratch,
                &mut bits,
                &mut rf_ctx,
                &mut flash,
                flash_offset,
                &mut uart,
                &mut log_sink,
                &mut last_log_ms,
                &mut no_poll,
            );
        }
        let _ = writeln!(&mut uart, "[phantom-puck] bus resumed");
    }
}

#[allow(clippy::too_many_lines, clippy::too_many_arguments)]
fn run_switch(
    mut radio: phantom_puck_fw::hal::SocRadio,
    mut uart: esp_hal::uart::Uart<'static, esp_hal::Blocking>,
    usb_fs: esp_hal::peripherals::USB_FS<'static>,
    gpio20: esp_hal::peripherals::GPIO20<'static>,
    gpio19: esp_hal::peripherals::GPIO19<'static>,
    shared: &'static RefCell<Puck>,
    extractor: &'static mut BurstExtractor<MAX_BURST_WORDS>,
    scratch: &'static mut PuckScratch,
    mut flash: Option<StaticFlash>,
    flash_offset: Option<u32>,
    serial: &'static str,
) -> ! {
    let usb_peripheral = Usb::new_fs(usb_fs, gpio20, gpio19);
    let ep_out = SW_EP_OUT_BUF.init([0u8; EP_OUT_BUF_LEN]);
    let driver = embassy_usb_device::Driver::new(
        usb_peripheral,
        ep_out,
        embassy_usb_device::Config::default(),
    );

    let mut usb_config = UsbConfig::new(0x057E, 0x2009);
    usb_config.bcd_usb = UsbVersion::Two;
    usb_config.device_release = 0x0220;
    usb_config.manufacturer = Some("Nintendo Co., Ltd.");
    usb_config.product = Some("Pro Controller");
    usb_config.serial_number = Some(serial);
    usb_config.supports_remote_wakeup = true;
    usb_config.composite_with_iads = false;
    usb_config.device_class = 0x00;
    usb_config.device_sub_class = 0x00;
    usb_config.device_protocol = 0x00;
    usb_config.max_power = 100;

    let config_desc = SW_CONFIG_DESC_BUF.init([0u8; CONFIG_DESC_LEN]);
    let bos_desc = SW_BOS_DESC_BUF.init([0u8; BOS_DESC_LEN]);
    let msos_desc = SW_MSOS_DESC_BUF.init([0u8; MSOS_DESC_LEN]);
    let control_buf = SW_CONTROL_BUF.init([0u8; CONTROL_BUF_LEN]);
    let mut builder = Builder::new(
        driver,
        usb_config,
        config_desc,
        bos_desc,
        msos_desc,
        control_buf,
    );

    let monitor = SW_MONITOR.init(BusMonitor { shared });
    builder.handler(monitor);

    let handler = SW_HANDLER.init(SwHandler { shared });
    let state = SW_HID_STATE.init(HidState::new());
    let (mut reader, mut writer) =
        HidReaderWriter::new(&mut builder, state, sw_hid_config(handler)).split();

    let mut usb_dev = builder.build();
    let _ = writeln!(
        &mut uart,
        "[phantom-puck] USB built (switch): cfg_used={}",
        usb_dev.buffer_usage().config_descriptor_used
    );

    let mut rf_ctx = RfContext::new();
    rf_ctx.tx_amp = i16::try_from(shared.borrow().tx_amp.clamp(1, 511)).unwrap_or(240);
    let mut bits = [0u8; MAX_FRAME_BITS];
    let mut last_log_ms = millis();
    let mut log_sink = LogSink::new();

    loop {
        {
            let mut run_fut = core::pin::pin!(usb_dev.run_until_suspend());
            loop {
                let mut suspended = false;
                for _ in 0..USB_POLL_OUTER_ITERS {
                    if poll_once(run_fut.as_mut()).is_ready() {
                        suspended = true;
                        break;
                    }
                }
                if suspended {
                    break;
                }
                let mut usb_done = false;
                let mut usb_poll = || {
                    if usb_done {
                        return;
                    }
                    for _ in 0..USB_POLL_IDLE_ITERS {
                        if poll_once(run_fut.as_mut()).is_ready() {
                            usb_done = true;
                            break;
                        }
                    }
                };
                service_switch(
                    shared,
                    &mut reader,
                    &mut writer,
                    &mut radio,
                    extractor,
                    scratch,
                    &mut bits,
                    &mut rf_ctx,
                    &mut flash,
                    flash_offset,
                    &mut uart,
                    &mut log_sink,
                    &mut last_log_ms,
                    &mut usb_poll,
                );
                if usb_done {
                    break;
                }
            }
        }

        let mut no_poll = || {};
        loop {
            let want_wake = {
                let mut p = shared.borrow_mut();
                let w = p.wake_requested;
                p.wake_requested = false;
                w
            };
            if want_wake {
                let mut wake_fut = core::pin::pin!(usb_dev.remote_wakeup());
                loop {
                    if poll_once(wake_fut.as_mut()).is_ready() {
                        break;
                    }
                    service_switch(
                        shared,
                        &mut reader,
                        &mut writer,
                        &mut radio,
                        extractor,
                        scratch,
                        &mut bits,
                        &mut rf_ctx,
                        &mut flash,
                        flash_offset,
                        &mut uart,
                        &mut log_sink,
                        &mut last_log_ms,
                        &mut no_poll,
                    );
                }
                let _ = writeln!(&mut uart, "[phantom-puck] remote wakeup attempted");
                if !shared.borrow().suspended {
                    break;
                }
            }
            {
                let mut resume_fut = core::pin::pin!(usb_dev.wait_resume());
                if poll_once(resume_fut.as_mut()).is_ready() {
                    break;
                }
            }
            service_switch(
                shared,
                &mut reader,
                &mut writer,
                &mut radio,
                extractor,
                scratch,
                &mut bits,
                &mut rf_ctx,
                &mut flash,
                flash_offset,
                &mut uart,
                &mut log_sink,
                &mut last_log_ms,
                &mut no_poll,
            );
        }
        let _ = writeln!(&mut uart, "[phantom-puck] bus resumed");
    }
}

#[allow(clippy::too_many_lines, clippy::too_many_arguments)]
fn run_xinput(
    mut radio: phantom_puck_fw::hal::SocRadio,
    mut uart: esp_hal::uart::Uart<'static, esp_hal::Blocking>,
    usb_fs: esp_hal::peripherals::USB_FS<'static>,
    gpio20: esp_hal::peripherals::GPIO20<'static>,
    gpio19: esp_hal::peripherals::GPIO19<'static>,
    shared: &'static RefCell<Puck>,
    extractor: &'static mut BurstExtractor<MAX_BURST_WORDS>,
    scratch: &'static mut PuckScratch,
    mut flash: Option<StaticFlash>,
    flash_offset: Option<u32>,
    serial: &'static str,
) -> ! {
    let usb_peripheral = Usb::new_fs(usb_fs, gpio20, gpio19);
    let ep_out = XB_EP_OUT_BUF.init([0u8; EP_OUT_BUF_LEN]);
    let driver = embassy_usb_device::Driver::new(
        usb_peripheral,
        ep_out,
        embassy_usb_device::Config::default(),
    );

    let mut usb_config = UsbConfig::new(0x045E, 0x028E);
    usb_config.bcd_usb = UsbVersion::Two;
    usb_config.device_release = 0x0114;
    usb_config.manufacturer = Some("©Microsoft Corporation");
    usb_config.product = Some("Controller");
    usb_config.serial_number = Some(serial);
    usb_config.supports_remote_wakeup = true;
    usb_config.composite_with_iads = false;
    usb_config.device_class = 0xFF;
    usb_config.device_sub_class = 0xFF;
    usb_config.device_protocol = 0xFF;
    usb_config.max_power = 500;

    let config_desc = XB_CONFIG_DESC_BUF.init([0u8; CONFIG_DESC_LEN]);
    let bos_desc = XB_BOS_DESC_BUF.init([0u8; BOS_DESC_LEN]);
    let msos_desc = XB_MSOS_DESC_BUF.init([0u8; MSOS_DESC_LEN]);
    let control_buf = XB_CONTROL_BUF.init([0u8; CONTROL_BUF_LEN]);
    let mut builder = Builder::new(
        driver,
        usb_config,
        config_desc,
        bos_desc,
        msos_desc,
        control_buf,
    );

    let (mut ep_in, mut ep_out) = {
        let mut func = builder.function(0xFF, 0x5D, 0x01);
        let mut iface = func.interface();
        let mut alt = iface.alt_setting(0xFF, 0x5D, 0x01, None);
        alt.descriptor(0x21, &XINPUT_DESC_21);
        let ep_in = alt.endpoint_interrupt_in(Some(EndpointAddress::from(0x81u8)), 32, 1);
        let ep_out = alt.endpoint_interrupt_out(Some(EndpointAddress::from(0x01u8)), 32, 8);
        (ep_in, ep_out)
    };

    let monitor = XB_MONITOR.init(BusMonitor { shared });
    builder.handler(monitor);

    let mut usb_dev = builder.build();
    let _ = writeln!(
        &mut uart,
        "[phantom-puck] USB built (xinput): cfg_used={}",
        usb_dev.buffer_usage().config_descriptor_used
    );

    let mut rf_ctx = RfContext::new();
    rf_ctx.tx_amp = i16::try_from(shared.borrow().tx_amp.clamp(1, 511)).unwrap_or(240);
    let mut bits = [0u8; MAX_FRAME_BITS];
    let mut last_log_ms = millis();
    let mut log_sink = LogSink::new();
    let mut xbox_pending: Option<[u8; xinput::XINPUT_REPORT_LEN]> = None;

    loop {
        {
            let mut run_fut = core::pin::pin!(usb_dev.run_until_suspend());
            loop {
                let mut suspended = false;
                for _ in 0..USB_POLL_OUTER_ITERS {
                    if poll_once(run_fut.as_mut()).is_ready() {
                        suspended = true;
                        break;
                    }
                }
                if suspended {
                    break;
                }
                let mut usb_done = false;
                let mut usb_poll = || {
                    if usb_done {
                        return;
                    }
                    for _ in 0..USB_POLL_IDLE_ITERS {
                        if poll_once(run_fut.as_mut()).is_ready() {
                            usb_done = true;
                            break;
                        }
                    }
                };
                service_xinput(
                    shared,
                    &mut ep_in,
                    &mut ep_out,
                    &mut xbox_pending,
                    &mut radio,
                    extractor,
                    scratch,
                    &mut bits,
                    &mut rf_ctx,
                    &mut flash,
                    flash_offset,
                    &mut uart,
                    &mut log_sink,
                    &mut last_log_ms,
                    &mut usb_poll,
                );
                if usb_done {
                    break;
                }
            }
        }

        let mut no_poll = || {};
        loop {
            let want_wake = {
                let mut p = shared.borrow_mut();
                let w = p.wake_requested;
                p.wake_requested = false;
                w
            };
            if want_wake {
                let mut wake_fut = core::pin::pin!(usb_dev.remote_wakeup());
                loop {
                    if poll_once(wake_fut.as_mut()).is_ready() {
                        break;
                    }
                    service_xinput(
                        shared,
                        &mut ep_in,
                        &mut ep_out,
                        &mut xbox_pending,
                        &mut radio,
                        extractor,
                        scratch,
                        &mut bits,
                        &mut rf_ctx,
                        &mut flash,
                        flash_offset,
                        &mut uart,
                        &mut log_sink,
                        &mut last_log_ms,
                        &mut no_poll,
                    );
                }
                let _ = writeln!(&mut uart, "[phantom-puck] remote wakeup attempted");
                if !shared.borrow().suspended {
                    break;
                }
            }
            {
                let mut resume_fut = core::pin::pin!(usb_dev.wait_resume());
                if poll_once(resume_fut.as_mut()).is_ready() {
                    break;
                }
            }
            service_xinput(
                shared,
                &mut ep_in,
                &mut ep_out,
                &mut xbox_pending,
                &mut radio,
                extractor,
                scratch,
                &mut bits,
                &mut rf_ctx,
                &mut flash,
                flash_offset,
                &mut uart,
                &mut log_sink,
                &mut last_log_ms,
                &mut no_poll,
            );
        }
        let _ = writeln!(&mut uart, "[phantom-puck] bus resumed");
    }
}

#[esp_hal::main]
#[allow(clippy::too_many_lines)]
fn main() -> ! {
    let mut ctx = init_app(BootConfig {
        app_name: "phantom-puck",
        freq_khz: SESSION_FREQ_KHZ,
        rx_gain_pct: Some(sdr_core::DEFAULT_RX_GAIN_PCT),
        uart_baud: 921_600,
        enable_uart_rx: false,
    });
    ctx.radio.set_tx_wideband(true);

    let extractor = EXTRACTOR.init(BurstExtractor::new());
    let scratch = SCRATCH.init(PuckScratch::new());

    // Board identity from the ESP32-S3 eFuse MAC.
    let mac = esp_hal::efuse::base_mac_address();
    let m = mac.as_bytes();
    let mac_bytes = [m[0], m[1], m[2], m[3], m[4], m[5]];
    let mut device_id = [0u8; 8];
    device_id[..6].copy_from_slice(m);
    device_id[6] = m[0] ^ m[5];
    device_id[7] = m[1] ^ m[4];
    let id20 = u32::from_le_bytes([m[2], m[3], m[4], 0]) ^ u32::from_le_bytes([m[0], m[1], 0, 0]);
    let (unit, unit_len) = format_serial(b"FXB99602", id20);
    let (board, board_len) = format_serial(b"MXB99602", id20);
    let shared = SHARED.init(RefCell::new(Puck::new(
        device_id, unit, unit_len, board, board_len,
    )));

    let _ = writeln!(
        &mut ctx.uart,
        "[phantom-puck] boot unit={} id20={:05X}",
        core::str::from_utf8(&unit[..usize::from(unit_len)]).unwrap_or("?"),
        id20 & 0xF_FFFF
    );

    // Bond, presentation mode, and gyro bias persistence in the last flash sector.
    let mut flash = Flash::new(ctx.flash, esp_hal::flash::Config::default()).ok();
    let flash_offset = flash
        .as_ref()
        .and_then(|f| puck_store::bond_sector_offset(f.capacity()));
    let (
        recs,
        loaded_mode,
        loaded_bias,
        loaded_cal,
        loaded_remap,
        loaded_switch_cal,
        loaded_gain,
        loaded_amp,
        loaded_auto_retune,
        loaded_agc,
        loaded_channel,
        loaded_poll_period,
        loaded_rssi_offset,
        loaded_adaptive_poll,
    ) = if let (Some(f), Some(off)) = (flash.as_mut(), flash_offset)
        && let Some(loaded) = puck_store::load(f, off)
    {
        (
            loaded.recs,
            loaded.mode,
            loaded.gyro_bias,
            loaded.gyro_calibrated,
            loaded.remap,
            loaded.switch_cal,
            loaded.rx_gain_pct,
            loaded.tx_amp,
            loaded.auto_retune,
            loaded.rx_agc,
            loaded.session_channel,
            loaded.poll_period_us,
            loaded.rssi_offset_db,
            loaded.adaptive_poll,
        )
    } else {
        (
            [[0u8; 24]; NSLOT],
            MODE_STEAM,
            [[0i16; 3]; NSLOT],
            [false; NSLOT],
            [REMAP_DEFAULT; NSLOT],
            [0xFFu8; 0x100],
            puck_protocol::puck_core::DEFAULT_PUCK_RX_GAIN_PCT,
            puck_protocol::puck_core::DEFAULT_PUCK_TX_AMP,
            true,
            puck_protocol::puck_core::DEFAULT_PUCK_RX_AGC,
            puck_protocol::DEFAULT_SESSION_CHANNEL,
            puck_protocol::puck_core::DEFAULT_POLL_PERIOD_US,
            puck_protocol::puck_core::DEFAULT_RSSI_OFFSET_DB,
            puck_protocol::puck_core::DEFAULT_ADAPTIVE_POLL,
        )
    };
    let mode = if loaded_mode <= MODE_SWITCH_PRO {
        loaded_mode
    } else {
        MODE_STEAM
    };
    {
        let mut p = shared.borrow_mut();
        p.mode = mode;
        p.steam_host = mode == MODE_STEAM;
        p.remap = loaded_remap;
        p.switch.set_user_cal(loaded_switch_cal);
        p.switch.set_mac(mac_bytes);
        p.rx_gain_pct = loaded_gain;
        p.tx_amp = loaded_amp;
        p.auto_retune_enabled = loaded_auto_retune;
        p.rx_agc = loaded_agc;
        p.session_channel = loaded_channel;
        p.poll_period_us = loaded_poll_period;
        p.rssi_offset_db = loaded_rssi_offset;
        p.adaptive_poll = loaded_adaptive_poll;
        for (i, rec) in recs.iter().enumerate() {
            if !Puck::rec_empty(rec) {
                p.set_bond(i, *rec);
                if loaded_cal[i] {
                    p.set_gyro_calibration(i, loaded_bias[i]);
                }
                let _ = writeln!(
                    &mut ctx.uart,
                    "[phantom-puck] bond slot {} loaded onair={:02X}:{:02X}:{:02X}:{:02X}:{:02X} gyro_cal={}",
                    i,
                    p.slots[i].session_onair[0],
                    p.slots[i].session_onair[1],
                    p.slots[i].session_onair[2],
                    p.slots[i].session_onair[3],
                    p.slots[i].session_onair[4],
                    p.slots[i].gyro_cal.is_calibrated()
                );
            }
        }
        p.dirty = false;
        let _ = writeln!(&mut ctx.uart, "[phantom-puck] usb mode={}", mode_name(mode));
    }

    // A USB serial number descriptor needs a `'static` string.
    let serial_buf: &'static mut [u8; 16] = SERIAL_BUF.init([0u8; 16]);
    serial_buf[..usize::from(unit_len)].copy_from_slice(&unit[..usize::from(unit_len)]);
    let serial: &'static str =
        core::str::from_utf8(&serial_buf[..usize::from(unit_len)]).unwrap_or("FXB9960200000");

    let (initial_gain, initial_agc) = {
        let p = shared.borrow();
        (p.rx_gain_pct, p.rx_agc)
    };
    let _ = ctx.radio.set_rx_gain_pct(if initial_agc {
        None
    } else {
        Some(initial_gain)
    });

    // Seed the burst extractor DC/noise baseline (~1 ms on the session channel).
    let mut warm = 0u32;
    let warm_profile = puck_protocol::PuckProfile::addr([0u8; 5]);
    ctx.radio.stream_gapless(256, |raw, _| {
        extractor.push_chunk(raw, warm_profile.gate, |_| {});
        warm += 1;
        warm < 64
    });

    match mode {
        MODE_DUALSENSE => run_dualsense(
            ctx.radio,
            ctx.uart,
            ctx.usb_fs,
            ctx.gpio20,
            ctx.gpio19,
            shared,
            extractor,
            scratch,
            flash,
            flash_offset,
            serial,
            mac_bytes,
        ),
        MODE_SWITCH_PRO => run_switch(
            ctx.radio,
            ctx.uart,
            ctx.usb_fs,
            ctx.gpio20,
            ctx.gpio19,
            shared,
            extractor,
            scratch,
            flash,
            flash_offset,
            serial,
        ),
        MODE_XBOX360 => run_xinput(
            ctx.radio,
            ctx.uart,
            ctx.usb_fs,
            ctx.gpio20,
            ctx.gpio19,
            shared,
            extractor,
            scratch,
            flash,
            flash_offset,
            serial,
        ),
        _ => run_steam(
            ctx.radio,
            ctx.uart,
            ctx.usb_fs,
            ctx.gpio20,
            ctx.gpio19,
            shared,
            extractor,
            scratch,
            flash,
            flash_offset,
            serial,
        ),
    }
}
