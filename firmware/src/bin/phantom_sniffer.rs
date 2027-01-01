// SPDX-License-Identifier: AGPL-3.0-only
//! `ESP32-S3` Steam Controller 2 (SC2) pass-through sniffer.
//!
//! Runs gapless `16 MS/s` circular-ring reception on either the persisted
//! session channel (default) or the discovery rendezvous channel (`--features
//! sniffer-discovery`) with a wildcard 2 Mbps / 11-bit-PCF profile. Every
//! CRC-16-CCITT-validated frame is logged with its 5-byte on-air address,
//! `PID`/`NO_ACK` bits, carrier offset, PHY RSSI estimate, and decoded
//! puck-protocol contents (`0xE1` host frames, `0xE3` polls, `0xF1` TLV replies
//! including parsed `0x42`/`0x45`/`0x47` controller input reports).
//!
//! Passive RX only; defaults to `921,600` baud on `UART0`. Build with the
//! `sniffer-usb` feature to log over the built-in USB Serial/JTAG console
//! instead (no external UART adapter needed).

#![no_std]
#![no_main]

use core::fmt::Write;

#[cfg(not(feature = "sniffer-discovery"))]
use esp_hal::flash::Flash;
use esp_hal::time::{Duration, Instant};
use phantom_puck_fw::boot::{BootConfig, init_app};
use phantom_puck_fw::hal::pie::Esp32S3Pie;
#[cfg(not(feature = "sniffer-discovery"))]
use phantom_puck_fw::hal::puck_store;
use phantom_puck_fw::hal::{SocRadio, read_rssi_raw_now};
#[cfg(not(feature = "sniffer-discovery"))]
use puck_protocol::DEFAULT_SESSION_CHANNEL;
use puck_protocol::{
    F1Event, PuckPacket, PuckProfile, PuckScratch, decode_f1, demod_iq10_window_with, onair_addr,
    parse_report,
};
use sdr_core::Radio;
use sdr_core::dsp::BurstExtractor;
use static_cell::ConstStaticCell;

/// Discovery rendezvous frequency (`channel 2`, matching `OpenPuck`'s `2400 + ch` MHz).
const DISCOVERY_FREQ_KHZ: u32 = 2_402_000;
/// Worst-case 96-byte frame is `454 us` on air; keep headroom for the gate pre/post-roll.
const MAX_BURST_WORDS: usize = 12_288;

static EXTRACTOR: ConstStaticCell<BurstExtractor<MAX_BURST_WORDS>> =
    ConstStaticCell::new(BurstExtractor::new());
static SCRATCH: ConstStaticCell<PuckScratch> = ConstStaticCell::new(PuckScratch::new());

fn write_hex<W: Write>(out: &mut W, bytes: &[u8]) {
    for &b in bytes {
        let _ = write!(out, "{b:02X}");
    }
}

fn write_payload_detail<W: Write>(out: &mut W, pkt: &PuckPacket) {
    let payload = pkt.payload_bytes();
    let Some(&op) = payload.first() else {
        let _ = writeln!(out, "empty");
        return;
    };
    match op {
        0xE1 if payload.len() >= 17 => {
            let base = [payload[13], payload[14], payload[15], payload[16]];
            let prefix = payload.get(17).copied().unwrap_or(0);
            let onair = onair_addr(base, prefix);
            let _ = write!(out, "E1 host-frame proteus=");
            write_hex(out, &payload[1..5]);
            let _ = write!(out, " ibex=");
            write_hex(out, &payload[5..9]);
            let _ = writeln!(
                out,
                " sess_ch={} sess_onair={:02X}:{:02X}:{:02X}:{:02X}:{:02X}",
                payload[9], onair[0], onair[1], onair[2], onair[3], onair[4]
            );
        }
        0xE3 => {
            let _ = write!(out, "E3 poll");
            if payload.len() > 1 {
                let _ = write!(out, " body=");
                write_hex(out, &payload[1..]);
            }
            let _ = writeln!(out);
        }
        0xF2 => {
            let _ = writeln!(out, "F2 power/status");
        }
        0xF1 => {
            let _ = writeln!(out, "F1 reply");
            let _ = decode_f1(payload, |event| match event {
                F1Event::Report(report) => {
                    if let Some(input) = parse_report(report) {
                        let _ = writeln!(
                            out,
                            "    report id=0x{:02X} seq={} btn=0x{:08X} lt={} rt={} L=({}, {}) R=({}, {}) TP=({}, {}, {}, {})",
                            input.report_id,
                            input.seq,
                            input.buttons,
                            input.lt,
                            input.rt,
                            input.lx,
                            input.ly,
                            input.rx,
                            input.ry,
                            input.lpx,
                            input.lpy,
                            input.rpx,
                            input.rpy
                        );
                    } else {
                        let _ = write!(out, "    report len={} data=", report.len());
                        write_hex(out, report);
                        let _ = writeln!(out);
                    }
                }
                F1Event::Control(value) => {
                    let _ = write!(out, "    control len={} data=", value.len());
                    write_hex(out, value);
                    let _ = writeln!(out);
                }
                F1Event::Bulk(value) => {
                    let _ = write!(out, "    bulk len={} data=", value.len());
                    write_hex(out, &value[..value.len().min(16)]);
                    let _ = writeln!(out);
                }
                F1Event::Other { tag, value } => {
                    let _ = write!(out, "    tlv tag={tag} len={} data=", value.len());
                    write_hex(out, &value[..value.len().min(16)]);
                    let _ = writeln!(out);
                }
            });
        }
        other => {
            let _ = write!(out, "op=0x{other:02X} data=");
            write_hex(out, &payload[1..payload.len().min(33)]);
            let _ = writeln!(out);
        }
    }
}

fn log_packet<W: Write>(out: &mut W, pkt: &PuckPacket, seq: u32, rssi_raw: i16) {
    let _ = write!(
        out,
        "[phantom-sniffer] #{seq} addr={:02X}:{:02X}:{:02X}:{:02X}:{:02X} pid={} na={} len={} cfo={:+}kHz rssi={:+}dBm ",
        pkt.addr[0],
        pkt.addr[1],
        pkt.addr[2],
        pkt.addr[3],
        pkt.addr[4],
        pkt.pid,
        u8::from(pkt.no_ack),
        pkt.len,
        pkt.cfo_khz,
        rssi_raw
    );
    write_payload_detail(out, pkt);
}

fn run<W: Write>(mut radio: SocRadio, mut out: W, channel: u8) -> ! {
    let extractor = EXTRACTOR.take();
    let scratch = SCRATCH.take();
    let profile = PuckProfile::wildcard();
    let freq_khz = 2_400_000 + u32::from(channel) * 1000;
    let _ = radio.tune_khz(freq_khz);
    let _ = writeln!(
        out,
        "[phantom-sniffer] wildcard 2 Mbps / 11-bit PCF RX on ch{} ({} MHz)",
        channel,
        freq_khz / 1000
    );

    let mut rx_total: u32 = 0;
    let mut rx_f1: u32 = 0;
    let mut rx_reports: u32 = 0;
    let mut overruns: u32 = 0;
    let mut last_stat = Instant::now();

    loop {
        let mut stat_due = false;
        radio.stream_gapless(256, |raw, ovr| {
            if ovr {
                overruns = overruns.wrapping_add(1);
            }
            extractor.push_chunk(raw, profile.gate, |burst| {
                let rssi_raw = read_rssi_raw_now();
                demod_iq10_window_with(Esp32S3Pie, burst, profile, scratch, |pkt| {
                    rx_total = rx_total.wrapping_add(1);
                    if pkt.payload_bytes().first() == Some(&0xF1) {
                        rx_f1 = rx_f1.wrapping_add(1);
                        let _ = decode_f1(pkt.payload_bytes(), |event| {
                            if let F1Event::Report(report) = event
                                && parse_report(report).is_some()
                            {
                                rx_reports = rx_reports.wrapping_add(1);
                            }
                        });
                    }
                    log_packet(&mut out, pkt, rx_total, rssi_raw);
                });
            });
            if last_stat.elapsed() >= Duration::from_secs(5) {
                stat_due = true;
            }
            !stat_due
        });

        let _ = writeln!(
            out,
            "[phantom-sniffer] 5s: crc_ok={rx_total} f1={rx_f1} reports={rx_reports} ovr={overruns}"
        );
        rx_total = 0;
        rx_f1 = 0;
        rx_reports = 0;
        overruns = 0;
        last_stat = Instant::now();
    }
}

#[esp_hal::main]
fn main() -> ! {
    let ctx = init_app(BootConfig {
        app_name: "phantom-sniffer",
        freq_khz: DISCOVERY_FREQ_KHZ,
        rx_gain_pct: Some(sdr_core::DEFAULT_RX_GAIN_PCT),
        uart_baud: 921_600,
        enable_uart_rx: false,
    });

    #[cfg(feature = "sniffer-discovery")]
    let channel = puck_protocol::DISCOVERY_CHANNEL;
    #[cfg(not(feature = "sniffer-discovery"))]
    let channel = {
        let loaded = {
            let mut flash = Flash::new(ctx.flash, esp_hal::flash::Config::default()).ok();
            flash.as_mut().and_then(|f| {
                let off = puck_store::bond_sector_offset(f.capacity())?;
                puck_store::load(f, off)
            })
        };
        loaded.map_or(DEFAULT_SESSION_CHANNEL, |s| s.session_channel)
    };

    #[cfg(feature = "sniffer-usb")]
    let console = esp_hal::usb::usb_serial_jtag::UsbSerialJtag::new(
        ctx.usb_device,
        ctx.gpio20,
        ctx.gpio19,
        esp_hal::usb::usb_serial_jtag::Config::default(),
    )
    .expect("USB Serial/JTAG init");
    #[cfg(not(feature = "sniffer-usb"))]
    let console = ctx.uart;

    run(ctx.radio, console, channel)
}
