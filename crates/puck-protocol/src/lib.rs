// SPDX-License-Identifier: AGPL-3.0-only
//! Valve Steam Controller 2 (SC2) puck radio link: 2 Mbps 2-GFSK PHY,
//! ESB-DPL-style framing (`PCNF0=0x00030008`, `PCNF1=0x01040060`), and the
//! small slice of the host/controller protocol needed to emulate a puck.
//!
//! The on-air format matches the nRF52840 RADIO configuration reverse-engineered
//! by the `OpenPuck` project from a real Valve puck:
//!
//! - `Ble_2Mbit` modulation (`2 Msym/s`, `±500 kHz` FSK, `h = 0.5`)
//! - 8-bit preamble (`0xAA`/`0x55`, selected by the first on-air address bit)
//! - 5-byte address (`"ibex"` + prefix `0x10` for discovery; per-bond session
//!   addresses are unique), serialized as stored base bytes in reverse order
//!   followed by the prefix (physical MSB-first bit order; see [`onair_addr`])
//! - 8-bit payload length (`LFLEN = 8`), 3-bit S1 (`PID << 1 | NO_ACK`),
//!   payload up to `96` bytes, then CRC-16-CCITT (`poly 0x1021`, `init 0xFFFF`,
//!   address + PCF + payload included, MSB-first)
//!
//! This crate is `#![no_std]`, zero-heap, integer-only, and does not contain
//! any USB or hardware access. See [`puck`] for the host frame, poll, and
//! controller-reply helpers.
#![no_std]
#![forbid(unsafe_code)]

#[cfg(test)]
extern crate std;

pub mod dualsense;
pub mod phy;
pub mod puck;
pub mod puck_core;
pub mod puck_store;
pub mod switch_pro;
pub mod xinput;

pub use phy::{
    DPHI_2M, MAX_FRAME_BITS, MAX_INPUT_SAMPLES, MAX_PAYLOAD, PuckModem, PuckPacket, PuckProfile,
    PuckScratch, bitrev8, build_frame_bits, demod_iq10_window, demod_iq10_window_with,
    modulate_40msps, modulate_40msps_dac_iq10, modulate_40msps_dac_iq10_with, onair_addr,
    stored_addr,
};
pub use puck::{
    BondRecord, CMD_BOND_STATUS, CMD_ENABLE_PAIRING, CMD_GET_ATTRIBUTES, CMD_GET_CHIP_ID,
    CMD_GET_DEVICE_INFO, CMD_GET_DIGITAL_MAPPINGS, CMD_GET_SETTINGS, CMD_GET_SETTINGS_DEFAULTS,
    CMD_GET_SETTINGS_MAXS, CMD_GET_STRING_ATTRIBUTE, CMD_GET_SYSTEM_INFO, CMD_GET_WIRELESS_STATE,
    CMD_LOCAL_A4, CMD_OBSERVED_PAIRING_RECORD, CMD_READ_SETTING, CMD_SET_SETTINGS, CMD_TURN_OFF,
    DEFAULT_SESSION_CHANNEL, DISCOVERY_BASE, DISCOVERY_CHANNEL, DISCOVERY_PREFIX, F1Event,
    HostFrame, OUT_CONFIG_88, OUT_CONFIG_89, OUT_HAPTIC_COMMAND, OUT_HAPTIC_LFO_TONE,
    OUT_HAPTIC_LOG_SWEEP, OUT_HAPTIC_PULSE, OUT_HAPTIC_RUMBLE, OUT_HAPTIC_SCRIPT,
    OUT_HAPTIC_UNNAMED, OUT_SETTINGS, PUCK_INPUT_REPORT_0X45_BODY_MIN, PUCK_SLOTS, Poll, PuckInput,
    RELAY_MAXP, RELAY_QUERY_TRAILER, RELAY_WIRE_MAX, Relay, SETTING_LIZARD_MODE, SessionAddr,
    TB_BACK4, TB_STEAM, build_host_frame, build_poll_bare, build_poll_get, decode_f1,
    derive_session_addr, parse_f1, parse_report,
};
