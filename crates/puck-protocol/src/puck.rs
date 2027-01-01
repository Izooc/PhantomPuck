// SPDX-License-Identifier: AGPL-3.0-only
//! Minimal Steam Controller 2 puck protocol codecs.
//!
//! Mirrors the behavior verified in `OpenPuck`'s `radio.cpp`, `rf_link.cpp`, and
//! `OpenPuck`'s controller header:
//!
//! - Discovery rendezvous: shared `"ibex"`/`0x10` address on channel `2` (`2,402 MHz`)
//! - Host frame (`0xE1`): 18-byte payload carrying the bond UUIDs plus the
//!   session channel and per-bond unique address
//! - Connected poll: bare `0xE3` payload with `S1 = (PID << 1) | 1` (`NO_ACK = 1`)
//! - Controller reply (`0xF1`): TLV container; type `6` wraps HID reports such as
//!   the 46-byte input report `0x45` (and `0x42`/`0x43`/`0x44`/`0x47`)

/// Number of controller bond slots exposed by a puck.
pub const PUCK_SLOTS: usize = 4;

/// Maximum relay payload length (`RELAY_MAXP` in `OpenPuck`).
pub const RELAY_MAXP: usize = 60;

/// Maximum on-air relay payload length: `E3` + length + `01` + id + inner length +
/// 60 bytes + the 3-byte query trailer.
pub const RELAY_WIRE_MAX: usize = 5 + RELAY_MAXP + 3;

/// Trailing TLV asking the controller to answer a relayed feature query.
pub const RELAY_QUERY_TRAILER: [u8; 3] = [0x01, 0x03, 0x00];

/// Feature command: get digital mappings.
pub const CMD_GET_DIGITAL_MAPPINGS: u8 = 0x82;
/// Feature command: get attributes.
pub const CMD_GET_ATTRIBUTES: u8 = 0x83;
/// Feature command: set settings values.
pub const CMD_SET_SETTINGS: u8 = 0x87;
/// Feature command: get settings values.
pub const CMD_GET_SETTINGS: u8 = 0x89;
/// Feature command: get settings maximums.
pub const CMD_GET_SETTINGS_MAXS: u8 = 0x8B;
/// Feature command: get settings defaults.
pub const CMD_GET_SETTINGS_DEFAULTS: u8 = 0x8C;
/// Feature command: turn the controller off.
pub const CMD_TURN_OFF: u8 = 0x9F;
/// Feature command: get device info.
pub const CMD_GET_DEVICE_INFO: u8 = 0xA1;
/// Feature command: write/clear a puck bond slot.
pub const CMD_OBSERVED_PAIRING_RECORD: u8 = 0xA2;
/// Feature command: read a puck bond slot.
pub const CMD_BOND_STATUS: u8 = 0xA3;
/// Feature command: local no-op/echo.
pub const CMD_LOCAL_A4: u8 = 0xA4;
/// Feature command: enable pairing.
pub const CMD_ENABLE_PAIRING: u8 = 0xAD;
/// Feature command: get string attribute.
pub const CMD_GET_STRING_ATTRIBUTE: u8 = 0xAE;
/// Feature command: dongle wireless state.
pub const CMD_GET_WIRELESS_STATE: u8 = 0xB4;
/// Feature command: get chip id.
pub const CMD_GET_CHIP_ID: u8 = 0xBA;
/// Feature command: read a setting.
pub const CMD_READ_SETTING: u8 = 0xED;
/// Feature command: get system info.
pub const CMD_GET_SYSTEM_INFO: u8 = 0xF2;

/// Setting key `SETTING_LIZARD_MODE`.
pub const SETTING_LIZARD_MODE: u8 = 9;

/// Output HID report: haptic rumble (`9` body bytes).
pub const OUT_HAPTIC_RUMBLE: u8 = 0x80;
/// Output HID report: haptic pulse (`7` body bytes).
pub const OUT_HAPTIC_PULSE: u8 = 0x81;
/// Output HID report: haptic command (`3` body bytes).
pub const OUT_HAPTIC_COMMAND: u8 = 0x82;
/// Output HID report: haptic LFO tone (`9` body bytes).
pub const OUT_HAPTIC_LFO_TONE: u8 = 0x83;
/// Output HID report: haptic log sweep (`8` body bytes).
pub const OUT_HAPTIC_LOG_SWEEP: u8 = 0x84;
/// Output HID report: haptic script (`3` body bytes).
pub const OUT_HAPTIC_SCRIPT: u8 = 0x85;
/// Output HID report: unnamed haptic (`3` body bytes).
pub const OUT_HAPTIC_UNNAMED: u8 = 0x86;
/// Output HID report: settings/config (`63` body bytes).
pub const OUT_SETTINGS: u8 = 0x87;
/// Output HID report: config (`63` body bytes).
pub const OUT_CONFIG_88: u8 = 0x88;
/// Output HID report: config (`63` body bytes).
pub const OUT_CONFIG_89: u8 = 0x89;

/// SC2 button mask for the Steam button.
pub const TB_STEAM: u32 = 0x0001_0000;
/// SC2 button mask for the four back paddles (`R4|L4|R5|L5`).
pub const TB_BACK4: u32 = 0x0006_0180;

/// Discovery base bytes (`"ibex"`).
pub const DISCOVERY_BASE: [u8; 4] = *b"ibex";
/// Discovery prefix byte (`0x10`).
pub const DISCOVERY_PREFIX: u8 = 0x10;
/// Discovery rendezvous RF channel (`2,402 MHz`).
pub const DISCOVERY_CHANNEL: u8 = 2;
/// Default connected-session channel (`2,418 MHz`).
pub const DEFAULT_SESSION_CHANNEL: u8 = 18;

/// Minimum `0x45`/`0x42` report length `OpenPuck` accepts for button/stick/pad decoding.
pub const PUCK_INPUT_REPORT_0X45_BODY_MIN: usize = 28;

/// 24-byte bond record: `[proteus_uuid 4][ibex_uuid 4][serial 16]`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct BondRecord {
    /// First UUID (stored little-endian as received over USB).
    pub proteus_uuid: [u8; 4],
    /// Second UUID (stored little-endian as received over USB).
    pub ibex_uuid: [u8; 4],
    /// Controller serial (ASCII, not necessarily NUL-terminated).
    pub serial: [u8; 16],
}

impl BondRecord {
    /// Parses a 24-byte raw bond record.
    #[must_use]
    pub const fn from_bytes(raw: &[u8; 24]) -> Self {
        Self {
            proteus_uuid: [raw[0], raw[1], raw[2], raw[3]],
            ibex_uuid: [raw[4], raw[5], raw[6], raw[7]],
            serial: [
                raw[8], raw[9], raw[10], raw[11], raw[12], raw[13], raw[14], raw[15], raw[16],
                raw[17], raw[18], raw[19], raw[20], raw[21], raw[22], raw[23],
            ],
        }
    }

    /// Serializes back to the 24-byte USB bond record.
    #[must_use]
    pub const fn to_bytes(&self) -> [u8; 24] {
        let mut raw = [0u8; 24];
        let mut i = 0;
        while i < 4 {
            raw[i] = self.proteus_uuid[i];
            raw[4 + i] = self.ibex_uuid[i];
            i += 1;
        }
        let mut j = 0;
        while j < 16 {
            raw[8 + j] = self.serial[j];
            j += 1;
        }
        raw
    }

    /// True if the record is all zeroes (empty slot).
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        let raw = self.to_bytes();
        let mut i = 0;
        while i < 24 {
            if raw[i] != 0 {
                return false;
            }
            i += 1;
        }
        true
    }
}

/// Connected-session address (stored base/prefix form, before on-air bit reversal).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SessionAddr {
    /// 4 base bytes.
    pub base: [u8; 4],
    /// Prefix byte.
    pub prefix: u8,
}

/// Derives a deterministic per-bond session address exactly like `OpenPuck`'s
/// `rfGenSessionAddr()`.
///
/// `device_id` is the puck's 8-byte unique identity; the first two `u32`
/// little-endian words stand in for nRF `FICR->DEVICEID[0]/[1]`.
#[must_use]
pub fn derive_session_addr(bond: &BondRecord, device_id: [u8; 8]) -> SessionAddr {
    let dev0 = u32::from_le_bytes([device_id[0], device_id[1], device_id[2], device_id[3]]);
    let dev1 = u32::from_le_bytes([device_id[4], device_id[5], device_id[6], device_id[7]]);
    let uuid = bond.to_bytes();
    let uuid_live = uuid[..8].iter().any(|&b| b != 0);
    let (h, h2) = if uuid_live {
        let u0 = u32::from(uuid[0]);
        let u1 = u32::from(uuid[1]);
        let u2 = u32::from(uuid[2]);
        let u3 = u32::from(uuid[3]);
        let u4 = u32::from(uuid[4]);
        let u5 = u32::from(uuid[5]);
        let u6 = u32::from(uuid[6]);
        let u7 = u32::from(uuid[7]);
        (
            u0.wrapping_mul(0x9E37_79B1)
                ^ u2.wrapping_mul(0x85EB_CA6B)
                ^ u4.wrapping_mul(0xC2B2_AE35)
                ^ u6
                ^ dev0,
            u1.wrapping_mul(0x27D4_EB2F)
                ^ u3.wrapping_mul(0x1656_67B1)
                ^ u5
                ^ u7.wrapping_mul(0x9E37_79B1)
                ^ dev1,
        )
    } else {
        (
            dev0.wrapping_mul(0x9E37_79B1) ^ dev1,
            dev1.wrapping_mul(0x85EB_CA6B) ^ dev0,
        )
    };

    let mut base = [0u8; 4];
    for (i, slot) in base.iter_mut().enumerate() {
        let mut b = (h >> (i * 8)) as u8;
        if b == 0x00 || b == 0xFF {
            b ^= 0x5A;
        }
        *slot = b;
    }
    let mut prefix = (h2 >> 16) as u8;
    if prefix == 0x00 || prefix == 0xFF {
        prefix = 0x5C;
    }
    if base == *b"ibex" {
        base[0] ^= 0x80;
    }
    SessionAddr { base, prefix }
}

/// Host frame (`0xE1`) ready to place in a dynamic-length ESB payload.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct HostFrame {
    /// 18-byte payload (starts with `0xE1`).
    pub payload: [u8; 18],
    /// S1 byte (`(pid & 3) << 1`, no-ack clear).
    pub s1: u8,
}

/// Builds the 18-byte `0xE1` host frame payload for a bond and session.
///
/// - `discovery = true`: transmit on the shared `"ibex"`/ch 2 rendezvous.
/// - `discovery = false`: keepalive on the per-bond session address.
///
/// The payload always advertises the session channel and session base/prefix.
#[must_use]
pub fn build_host_frame(
    bond: &BondRecord,
    session: SessionAddr,
    session_channel: u8,
    pid: u8,
) -> HostFrame {
    let raw = bond.to_bytes();
    let mut payload = [0u8; 18];
    payload[0] = 0xE1;
    payload[1..5].copy_from_slice(&raw[0..4]);
    payload[5..9].copy_from_slice(&raw[4..8]);
    payload[9] = session_channel;
    // payload[10..13] stay zero
    payload[13..17].copy_from_slice(&session.base);
    payload[17] = session.prefix;
    HostFrame {
        payload,
        s1: (pid & 3) << 1,
    }
}

/// Connected-session poll payload encoding.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Poll {
    /// Poll payload placed directly in the ESB payload (`[0xE3]` or `[0xE3, 0x02, 0x01, 0x45, param]`).
    pub payload: [u8; 5],
    /// Valid payload length.
    pub len: u8,
    /// S1 byte (`(pid & 3) << 1 | 1` for real-puck bare polls).
    pub s1: u8,
}

/// Builds the real-puck bare `0xE3` poll (`S1` cycles PID with `NO_ACK = 1`).
#[must_use]
pub fn build_poll_bare(pid: u8) -> Poll {
    Poll {
        payload: [0xE3, 0, 0, 0, 0],
        len: 1,
        s1: ((pid & 3) << 1) | 1,
    }
}

/// Builds the legacy `0xE3` GET-report-`0x45` poll used by `OpenPuck`'s optional path.
#[must_use]
pub fn build_poll_get(pid: u8, param: u8) -> Poll {
    Poll {
        payload: [0xE3, 0x02, 0x01, 0x45, param],
        len: 5,
        s1: ((pid & 3) << 1) | 1,
    }
}

/// Host-to-controller relay frame carried inside an `0xE3` payload.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Relay {
    /// Relay payload (starts with `0xE3`, up to [`RELAY_WIRE_MAX`] bytes).
    pub payload: [u8; RELAY_WIRE_MAX],
    /// Valid payload length.
    pub len: u8,
    /// S1 byte (`NO_ACK = 1`).
    pub s1: u8,
}

impl Relay {
    /// Builds a haptic relay `[E3][len=1+n][05][report_id][data...]`.
    #[must_use]
    pub fn haptic(pid: u8, report_id: u8, data: &[u8]) -> Option<Self> {
        let n = data.len();
        if n > RELAY_MAXP {
            return None;
        }
        let mut payload = [0u8; RELAY_WIRE_MAX];
        payload[0] = 0xE3;
        payload[1] = (1 + n) as u8;
        payload[2] = 0x05;
        payload[3] = report_id;
        payload[4..4 + n].copy_from_slice(data);
        Some(Self {
            payload,
            len: (4 + n) as u8,
            s1: ((pid & 3) << 1) | 1,
        })
    }

    /// Builds a normal feature relay `[E3][len=2+n][01][report_id][n][data...]`.
    #[must_use]
    pub fn feature(pid: u8, report_id: u8, data: &[u8]) -> Option<Self> {
        Self::feature_query(pid, report_id, data, false)
    }

    /// Builds a feature relay, optionally appending the `[01 03 00]` query trailer
    /// so the controller answers with a tag-4 TLV.
    #[must_use]
    pub fn feature_query(pid: u8, report_id: u8, data: &[u8], expect_reply: bool) -> Option<Self> {
        let n = data.len();
        if n > RELAY_MAXP {
            return None;
        }
        let extra = if expect_reply { 3 } else { 0 };
        let mut payload = [0u8; RELAY_WIRE_MAX];
        payload[0] = 0xE3;
        payload[1] = (2 + n) as u8;
        payload[2] = 0x01;
        payload[3] = report_id;
        payload[4] = n as u8;
        payload[5..5 + n].copy_from_slice(data);
        if expect_reply {
            payload[5 + n..5 + n + 3].copy_from_slice(&RELAY_QUERY_TRAILER);
        }
        Some(Self {
            payload,
            len: (5 + n + extra) as u8,
            s1: ((pid & 3) << 1) | 1,
        })
    }
}

/// One decoded TLV event from an `0xF1` controller reply.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum F1Event<'a> {
    /// TLV type 6: embedded HID report (`value[0]` is the report id).
    Report(&'a [u8]),
    /// TLV type 2: control/status field.
    Control(&'a [u8]),
    /// TLV type 4: bulk data blob (feature-query answer).
    Bulk(&'a [u8]),
    /// Any other TLV tag.
    Other {
        /// TLV type byte.
        tag: u8,
        /// TLV value bytes.
        value: &'a [u8],
    },
}

/// Walks the TLVs of a controller `0xF1` reply payload (which must start with `0xF1`).
///
/// Returns `false` if `payload` is not an `0xF1` container.
pub fn parse_f1<'a>(payload: &'a [u8], mut on_event: impl FnMut(F1Event<'a>)) -> bool {
    if payload.first().copied() != Some(0xF1) {
        return false;
    }
    let end = payload.len();
    let mut idx = 1usize; // TLV length byte follows the 0xF1 opcode
    while idx + 1 < end {
        let tlen = usize::from(payload[idx]);
        let ttype = payload[idx + 1];
        if tlen == 0 {
            break;
        }
        let value_start = idx + 2;
        let Some(value_end) = value_start.checked_add(tlen) else {
            break;
        };
        if value_end > end {
            break;
        }
        let value = &payload[value_start..value_end];
        match ttype {
            6 => on_event(F1Event::Report(value)),
            2 => on_event(F1Event::Control(value)),
            4 => on_event(F1Event::Bulk(value)),
            tag => on_event(F1Event::Other { tag, value }),
        }
        idx = value_end;
    }
    true
}

/// Decoded TLV event from an `0xF1` payload with a convenience cursor.
#[derive(Clone, Debug)]
pub struct F1Iter<'a> {
    payload: &'a [u8],
    idx: usize,
}

impl<'a> F1Iter<'a> {
    /// Creates a TLV iterator over an `0xF1` payload (including the opcode byte).
    #[must_use]
    pub fn new(payload: &'a [u8]) -> Option<Self> {
        (payload.first().copied() == Some(0xF1)).then_some(Self { payload, idx: 1 })
    }
}

impl<'a> Iterator for F1Iter<'a> {
    type Item = F1Event<'a>;

    fn next(&mut self) -> Option<Self::Item> {
        let end = self.payload.len();
        if self.idx + 1 >= end {
            return None;
        }
        let tlen = usize::from(self.payload[self.idx]);
        let ttype = self.payload[self.idx + 1];
        if tlen == 0 {
            return None;
        }
        let value_start = self.idx + 2;
        let value_end = value_start.checked_add(tlen)?;
        if value_end > end {
            return None;
        }
        let value = &self.payload[value_start..value_end];
        self.idx = value_end;
        Some(match ttype {
            6 => F1Event::Report(value),
            2 => F1Event::Control(value),
            4 => F1Event::Bulk(value),
            tag => F1Event::Other { tag, value },
        })
    }
}

/// Convenience wrapper around [`F1Iter`] that invokes `on_event` for each TLV.
pub fn decode_f1<'a>(payload: &'a [u8], mut on_event: impl FnMut(F1Event<'a>)) -> bool {
    let Some(iter) = F1Iter::new(payload) else {
        return false;
    };
    for event in iter {
        on_event(event);
    }
    true
}

/// Decoded controller input report (`0x45`, `0x42`, or `0x47`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct PuckInput {
    /// HID report id (`0x45`, `0x42`, or `0x47`).
    pub report_id: u8,
    /// Report sequence byte (`report[1]`).
    pub seq: u8,
    /// Raw SC2 button bitfield (`TB_*` masks, `rep[2..6]` little-endian).
    pub buttons: u32,
    /// Left trigger scaled `0..=255`.
    pub lt: u8,
    /// Right trigger scaled `0..=255`.
    pub rt: u8,
    /// Left stick X/Y, right stick X/Y (`i16`, centered at 0).
    pub lx: i16,
    /// Left stick Y.
    pub ly: i16,
    /// Right stick X.
    pub rx: i16,
    /// Right stick Y.
    pub ry: i16,
    /// Left trackpad X/Y.
    pub lpx: i16,
    /// Left trackpad Y.
    pub lpy: i16,
    /// Right trackpad X/Y.
    pub rpx: i16,
    /// Right trackpad Y.
    pub rpy: i16,
    /// Accelerometer X/Y/Z.
    pub ax: i16,
    /// Accelerometer Y.
    pub ay: i16,
    /// Accelerometer Z.
    pub az: i16,
    /// Gyroscope X/Y/Z.
    pub gx: i16,
    /// Gyroscope Y.
    pub gy: i16,
    /// Gyroscope Z.
    pub gz: i16,
    /// 32-bit microsecond IMU timestamp for `0x42`/`0x45`; `0` for `0x47`.
    pub imu_timestamp_us: u32,
    /// 16-bit wrapping 32-us IMU tick for `0x47`; `0` for `0x42`/`0x45`.
    pub imu_timestamp_32us: u16,
}

#[inline]
fn s16_at(report: &[u8], off: usize) -> Option<i16> {
    let lo = *report.get(off)?;
    let hi = *report.get(off + 1)?;
    Some(i16::from_le_bytes([lo, hi]))
}

#[inline]
fn u16_at(report: &[u8], off: usize) -> Option<u16> {
    let lo = *report.get(off)?;
    let hi = *report.get(off + 1)?;
    Some(u16::from_le_bytes([lo, hi]))
}

#[inline]
fn u32_at(report: &[u8], off: usize) -> Option<u32> {
    let lo = *report.get(off)?;
    let b1 = *report.get(off + 1)?;
    let b2 = *report.get(off + 2)?;
    let b3 = *report.get(off + 3)?;
    Some(u32::from_le_bytes([lo, b1, b2, b3]))
}

/// Parses a SC2 HID input report (`0x45`, `0x42`, or `0x47`).
///
/// `0x45`/`0x42` share the exact body layout (the `0x42` adds 8 trailing bytes
/// that this decoder ignores) and need at least
/// [`PUCK_INPUT_REPORT_0X45_BODY_MIN`] bytes; `0x47` inserts a 16-bit IMU clock
/// before the trackpad coordinates and is only accepted as a 46-byte report,
/// matching `OpenPuck`'s `rf_link.cpp` gates.
#[must_use]
pub fn parse_report(report: &[u8]) -> Option<PuckInput> {
    let report_id = *report.first()?;
    let accepted = match report_id {
        0x45 | 0x42 => report.len() >= PUCK_INPUT_REPORT_0X45_BODY_MIN,
        0x47 => report.len() == 46,
        _ => false,
    };
    if !accepted {
        return None;
    }
    let seq = *report.get(1)?;
    let buttons = u32_at(report, 2)?;
    let lt_raw = u16_at(report, 6)?;
    let rt_raw = u16_at(report, 8)?;
    let lx = s16_at(report, 10)?;
    let ly = s16_at(report, 12)?;
    let rx = s16_at(report, 14)?;
    let ry = s16_at(report, 16)?;
    let (lpx, lpy, rpx, rpy) = if report_id == 0x47 {
        (
            s16_at(report, 20)?,
            s16_at(report, 22)?,
            s16_at(report, 26)?,
            s16_at(report, 28)?,
        )
    } else {
        (
            s16_at(report, 18)?,
            s16_at(report, 20)?,
            s16_at(report, 24)?,
            s16_at(report, 26)?,
        )
    };
    let mut out = PuckInput {
        report_id,
        seq,
        buttons,
        lt: ((lt_raw >> 7).min(255)) as u8,
        rt: ((rt_raw >> 7).min(255)) as u8,
        lx,
        ly,
        rx,
        ry,
        lpx,
        lpy,
        rpx,
        rpy,
        ..PuckInput::default()
    };
    if report.len() >= 46 {
        out.ax = s16_at(report, 34)?;
        out.ay = s16_at(report, 36)?;
        out.az = s16_at(report, 38)?;
        out.gx = s16_at(report, 40)?;
        out.gy = s16_at(report, 42)?;
        out.gz = s16_at(report, 44)?;
        if report_id == 0x47 {
            out.imu_timestamp_32us = u16_at(report, 32)?;
        } else {
            out.imu_timestamp_us = u32_at(report, 30)?;
        }
    }
    Some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn host_frame_matches_openpuck_layout() {
        let raw = [
            0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, b'S', b'C', b'2', 0, 0, 0, 0, 0, 0, 0,
            0, 0, 0, 0, 0, 0,
        ];
        let bond = BondRecord::from_bytes(&raw);
        assert!(!bond.is_empty());
        assert_eq!(bond.to_bytes(), raw);
        let session = SessionAddr {
            base: [0x11, 0x22, 0x33, 0x44],
            prefix: 0x55,
        };
        let frame = build_host_frame(&bond, session, 18, 1);
        assert_eq!(
            frame.payload,
            [
                0xE1, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 18, 0x00, 0x00, 0x00, 0x11,
                0x22, 0x33, 0x44, 0x55
            ]
        );
        assert_eq!(frame.s1, 0x02);
    }

    #[test]
    fn session_addr_scrubs_and_avoids_ibex() {
        let bond = BondRecord::from_bytes(&[0u8; 24]);
        assert!(bond.is_empty());
        let s = derive_session_addr(&bond, [1, 2, 3, 4, 5, 6, 7, 8]);
        assert_ne!(s.base, *b"ibex");
        for &b in &s.base {
            assert!(b != 0 && b != 0xFF);
        }
        assert!(s.prefix != 0 && s.prefix != 0xFF);
        // Deterministic.
        assert_eq!(s, derive_session_addr(&bond, [1, 2, 3, 4, 5, 6, 7, 8]));
    }

    #[test]
    fn poll_and_relay_layouts() {
        let p = build_poll_bare(1);
        assert_eq!(p.payload[..p.len as usize], [0xE3]);
        assert_eq!(p.s1, 0x03);
        let p = build_poll_get(2, 0x2D);
        assert_eq!(p.payload[..p.len as usize], [0xE3, 0x02, 0x01, 0x45, 0x2D]);
        assert_eq!(p.s1, 0x05);

        let r = Relay::haptic(0, 0x82, &[0x01, 0x01, 0xF7]).unwrap();
        assert_eq!(
            r.payload[..r.len as usize],
            [0xE3, 0x04, 0x05, 0x82, 0x01, 0x01, 0xF7]
        );
        assert_eq!(r.s1, 0x01);

        let r = Relay::feature(1, 0x87, &[0x2D, 0x00]).unwrap();
        assert_eq!(
            r.payload[..r.len as usize],
            [0xE3, 0x04, 0x01, 0x87, 0x02, 0x2D, 0x00]
        );
        assert_eq!(r.s1, 0x03);

        // Query relay carries the [01 03 00] trailer and the full 60-byte payload.
        let data = [0x5Au8; RELAY_MAXP];
        let r = Relay::feature_query(2, 0x83, &data, true).unwrap();
        assert_eq!(usize::from(r.len), 5 + RELAY_MAXP + 3);
        assert_eq!(
            r.payload[5 + RELAY_MAXP..5 + RELAY_MAXP + 3],
            RELAY_QUERY_TRAILER
        );
        assert_eq!(r.s1, 0x05);
        assert!(Relay::haptic(0, 0x80, &[0; RELAY_MAXP + 1]).is_none());
    }

    #[test]
    fn f1_tlv_and_report_parse() {
        let mut report = [0u8; 46];
        report[0] = 0x45;
        report[1] = 7;
        report[2..6].copy_from_slice(&0x0008_0001u32.to_le_bytes());
        report[6..8].copy_from_slice(&0x8000u16.to_le_bytes()); // LT full
        report[8..10].copy_from_slice(&0x4000u16.to_le_bytes()); // RT half
        report[10..12].copy_from_slice(&(-1234i16).to_le_bytes());
        report[18..20].copy_from_slice(&(111i16).to_le_bytes());
        report[34..36].copy_from_slice(&(10i16).to_le_bytes());
        report[44..46].copy_from_slice(&(-20i16).to_le_bytes());

        let mut payload = [0u8; 3 + 46 + 2 + 4 + 2 + 3 + 5];
        let mut n = 0usize;
        payload[n] = 0xF1;
        n += 1;
        payload[n] = 46;
        payload[n + 1] = 6;
        payload[n + 2..n + 2 + 46].copy_from_slice(&report);
        n += 2 + 46;
        payload[n] = 4;
        payload[n + 1] = 2;
        payload[n + 2..n + 6].copy_from_slice(&[0, 0, 0, 0]);
        n += 6;
        payload[n] = 3;
        payload[n + 1] = 4;
        payload[n + 2..n + 5].copy_from_slice(&[0x83, 1, 0xAA]);
        n += 5;

        let mut events = std::vec::Vec::new();
        assert!(decode_f1(&payload[..n], |ev| events.push(ev)));
        assert_eq!(events.len(), 3);
        let F1Event::Report(rep) = events[0] else {
            panic!("expected report");
        };
        assert_eq!(rep, &report);
        let input = parse_report(rep).unwrap();
        assert_eq!(input.report_id, 0x45);
        assert_eq!(input.seq, 7);
        assert_eq!(input.buttons, 0x0008_0001);
        assert_eq!(input.lt, 255);
        assert_eq!(input.rt, 128);
        assert_eq!(input.lx, -1234);
        assert_eq!(input.lpx, 111);
        assert_eq!(input.ax, 10);
        assert_eq!(input.gz, -20);

        assert!(parse_f1(&payload[..n], |_| {}));
        assert!(!parse_f1(&[0xE3], |_| {}));
        assert_eq!(F1Iter::new(&payload[..n]).unwrap().count(), 3);

        let evs: std::vec::Vec<_> = F1Iter::new(&payload[..n]).unwrap().collect();
        assert_eq!(evs[1], F1Event::Control(&[0, 0, 0, 0]));
        assert_eq!(evs[2], F1Event::Bulk(&[0x83, 1, 0xAA]));
    }

    #[test]
    fn report47_pads_and_tick() {
        let mut r = [0u8; 46];
        r[0] = 0x47;
        r[10..12].copy_from_slice(&(5i16).to_le_bytes());
        r[20..22].copy_from_slice(&(300i16).to_le_bytes());
        r[22..24].copy_from_slice(&(-300i16).to_le_bytes());
        r[26..28].copy_from_slice(&(400i16).to_le_bytes());
        r[28..30].copy_from_slice(&(-400i16).to_le_bytes());
        r[32..34].copy_from_slice(&0x1234u16.to_le_bytes());
        let input = parse_report(&r).unwrap();
        assert_eq!(input.report_id, 0x47);
        assert_eq!(input.lx, 5);
        assert_eq!((input.lpx, input.lpy), (300, -300));
        assert_eq!((input.rpx, input.rpy), (400, -400));
        assert_eq!(input.imu_timestamp_32us, 0x1234);
        assert_eq!(input.imu_timestamp_us, 0);
    }

    #[test]
    fn short_or_unknown_reports_rejected() {
        assert!(parse_report(&[0x45; 10]).is_none());
        let mut r = [0u8; 46];
        r[0] = 0x99;
        assert!(parse_report(&r).is_none());
        // Buttons-only short 0x45 (28 bytes) still decodes main axes.
        let mut r = [0u8; 28];
        r[0] = 0x45;
        r[10..12].copy_from_slice(&(42i16).to_le_bytes());
        let input = parse_report(&r).unwrap();
        assert_eq!(input.lx, 42);
        assert_eq!(input.ax, 0);
    }
}
