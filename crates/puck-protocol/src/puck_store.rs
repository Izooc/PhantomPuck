// SPDX-License-Identifier: AGPL-3.0-only
//! Pure flash-record codec for persisted puck state.
//!
//! Stores the four 24-byte bond records, the selected USB presentation mode,
//! per-slot gyro calibration, per-mode remap tables, the Switch Pro user
//! calibration mirror, and the persisted radio settings in a single 4 KiB
//! sector layout protected by a magic word, version, and FNV-1a checksum.
//!
//! The ESP32-S3 firmware wraps this codec around its flash read/erase/write
//! calls in `firmware/src/hal/puck_store.rs`; keeping the word layout here makes
//! old-version migration and corruption handling host-testable.

use crate::puck_core::{
    DEFAULT_ADAPTIVE_POLL, DEFAULT_PUCK_RX_AGC, DEFAULT_PUCK_RX_GAIN_PCT, DEFAULT_PUCK_TX_AMP,
    DEFAULT_RSSI_OFFSET_DB, MAX_POLL_PERIOD_US, MAX_RSSI_OFFSET_DB, MIN_POLL_PERIOD_US, MODE_STEAM,
    MODE_SWITCH_PRO, REMAP_DEFAULT,
};
use crate::{DEFAULT_SESSION_CHANNEL, PUCK_SLOTS};

/// Magic identifying a written bond sector (`"PUCK"` little-endian).
pub const MAGIC: u32 = 0x5055_434B;
/// Storage layout version.
///
/// History: 1 = bonds, 2 = + mode, 3 = + gyro bias/calibration,
/// 4 = + remaps + Switch cal, 5 = + RX gain + TX amplitude (deprecated defaults),
/// 6 = RX gain + TX amplitude, 7 = + auto-retune toggle,
/// 8 = + hardware RX AGC toggle, 10 = manual radio defaults reset,
/// 11 = + session RF channel, 12 = automatic channel+gain tuning defaults,
/// 13 = + poll period, 14 = pre-14 radio settings discarded,
/// 15 = + RSSI calibration offset + adaptive polling.
pub const VERSION: u32 = 15;
/// Sector size erased/written by the flash driver.
pub const SECTOR_SIZE: u32 = 4096;
/// One record word per four bytes of a 24-byte bond.
const WORDS_PER_BOND: usize = 6;
/// Number of words holding all bond records.
const BOND_WORDS: usize = PUCK_SLOTS * WORDS_PER_BOND;
/// Word index of the persisted presentation mode.
const MODE_WORD: usize = 3 + BOND_WORDS;
/// Word index of the first per-slot gyro-bias axis (4 slots x 3 axes).
const GYRO_WORD: usize = MODE_WORD + 1;
/// Word index of the per-slot gyro-calibrated flags.
const GYRO_FLAG_WORD: usize = GYRO_WORD + PUCK_SLOTS * 3;
/// First word past the version-3 payload (gyro bias + calibration flags).
const GYRO_END_WORD: usize = GYRO_FLAG_WORD + PUCK_SLOTS;
/// Word index of the per-mode back-button remap tables (4 modes, 4 bytes each).
const REMAP_WORD: usize = GYRO_END_WORD;
/// Word index of the 256-byte Switch Pro user calibration mirror.
const SWITCH_CAL_WORD: usize = REMAP_WORD + 4;
/// Number of words in the Switch user calibration mirror (256 bytes).
const SWITCH_CAL_WORDS: usize = 0x100 / 4;
/// First word past the version-4 payload.
const V4_END_WORD: usize = SWITCH_CAL_WORD + SWITCH_CAL_WORDS;
/// Word index of the persisted RX gain percentage.
const RX_GAIN_WORD: usize = V4_END_WORD;
/// Word index of the persisted TX DAC amplitude.
const TX_AMP_WORD: usize = RX_GAIN_WORD + 1;
/// First word past the version-6 payload.
const V6_END_WORD: usize = TX_AMP_WORD + 1;
/// Word index of the persisted auto-retune enable byte.
const AUTO_RETUNE_WORD: usize = V6_END_WORD;
/// First word past the version-7 payload.
const V7_END_WORD: usize = AUTO_RETUNE_WORD + 1;
/// Word index of the persisted hardware RX AGC toggle.
const RX_AGC_WORD: usize = V7_END_WORD;
/// First word past the version-8 payload.
const V8_END_WORD: usize = RX_AGC_WORD + 1;
/// Word index of the persisted session RF channel.
const SESSION_CHANNEL_WORD: usize = V8_END_WORD;
/// First word past the version-12 payload.
const V12_END_WORD: usize = SESSION_CHANNEL_WORD + 1;
/// Word index of the persisted poll period in microseconds.
const POLL_PERIOD_WORD: usize = V12_END_WORD;
/// First word past the version-14 payload.
const V14_END_WORD: usize = POLL_PERIOD_WORD + 1;
/// Word index of the persisted RSSI calibration offset in dB.
const RSSI_OFFSET_WORD: usize = V14_END_WORD;
/// Word index of the persisted adaptive-polling toggle.
const ADAPTIVE_POLL_WORD: usize = RSSI_OFFSET_WORD + 1;
/// Total words stored.
pub const TOTAL_WORDS: usize = ADAPTIVE_POLL_WORD + 1;

/// Data restored from the persistent puck sector.
#[derive(Clone)]
pub struct Persisted {
    /// Stored 24-byte bond records (empty slots are all zero).
    pub recs: [[u8; 24]; PUCK_SLOTS],
    /// Stored USB presentation mode.
    pub mode: u8,
    /// Learned raw gyro bias per slot.
    pub gyro_bias: [[i16; 3]; PUCK_SLOTS],
    /// Whether each slot's gyro bias has been calibrated.
    pub gyro_calibrated: [bool; PUCK_SLOTS],
    /// Per-mode back-paddle remap targets (`[mode][L4,R4,L5,R5]`).
    pub remap: [[u8; 4]; PUCK_SLOTS],
    /// Switch Pro 0x8000 SPI user-calibration mirror.
    pub switch_cal: [u8; 0x100],
    /// Persisted RX gain percentage (`0..=100`).
    pub rx_gain_pct: u8,
    /// Persisted TX DAC amplitude (`1..=511`).
    pub tx_amp: u16,
    /// Whether automatic radio-default recovery on link loss is enabled.
    pub auto_retune: bool,
    /// Whether hardware RX AGC is used instead of manual gain.
    pub rx_agc: bool,
    /// Session RF channel (`2..=80`, default 18 = 2418 MHz).
    pub session_channel: u8,
    /// Poll period in microseconds (`1000..=5000`, default 2000).
    pub poll_period_us: u16,
    /// dB subtracted from the RSSI magnitude in the Steam `0x7B` report.
    pub rssi_offset_db: u8,
    /// Whether the poll period is doubled while the link is healthy.
    pub adaptive_poll: bool,
}

fn checksum(words: &[u32]) -> u32 {
    let mut h: u32 = 2_166_136_261;
    for &w in words {
        for b in w.to_le_bytes() {
            h ^= u32::from(b);
            h = h.wrapping_mul(16_777_619);
        }
    }
    h
}

/// Computes the sector offset used for persistent storage.
#[must_use]
pub fn sector_offset(capacity: usize) -> Option<u32> {
    let cap = u32::try_from(capacity).ok()?;
    let used = cap.checked_sub(SECTOR_SIZE)?;
    (used >= 0x1_0000).then_some(used)
}

/// Decodes a persisted record from one flash sector's words.
///
/// Returns `None` when the record is erased, corrupt, or has an unknown
/// version. Older layout versions (1-14) remain readable with defaults for
/// fields introduced later; radio settings are only restored from version 14+.
#[allow(clippy::too_many_lines)]
#[must_use]
pub fn decode(words: &[u32; TOTAL_WORDS]) -> Option<Persisted> {
    if words[0] != MAGIC {
        return None;
    }
    let crc_end = match words[1] {
        1 => 3 + BOND_WORDS,
        2 => MODE_WORD + 1,
        3 => GYRO_END_WORD,
        4 => V4_END_WORD,
        5 | 6 => V6_END_WORD,
        7 => V7_END_WORD,
        8..=10 => V8_END_WORD,
        11 | 12 => V12_END_WORD,
        13 | 14 => V14_END_WORD,
        15 => TOTAL_WORDS,
        _ => return None,
    };
    if words[2] != checksum(&words[3..crc_end]) {
        return None;
    }
    let mode = if words[1] >= 2 {
        let raw = words[MODE_WORD] & 0xFF;
        if raw <= u32::from(MODE_SWITCH_PRO) {
            raw as u8
        } else {
            MODE_STEAM
        }
    } else {
        MODE_STEAM
    };
    let mut recs = [[0u8; 24]; PUCK_SLOTS];
    for (slot, rec) in recs.iter_mut().enumerate() {
        for w in 0..WORDS_PER_BOND {
            let bytes = words[3 + slot * WORDS_PER_BOND + w].to_le_bytes();
            rec[w * 4..w * 4 + 4].copy_from_slice(&bytes);
        }
    }
    let mut gyro_bias = [[0i16; 3]; PUCK_SLOTS];
    let mut gyro_calibrated = [false; PUCK_SLOTS];
    let mut remap = [REMAP_DEFAULT; PUCK_SLOTS];
    let mut switch_cal = [0xFFu8; 0x100];
    let mut rx_gain_pct = DEFAULT_PUCK_RX_GAIN_PCT;
    let mut tx_amp = DEFAULT_PUCK_TX_AMP;
    let mut auto_retune = true;
    let mut rx_agc = DEFAULT_PUCK_RX_AGC;
    let mut session_channel = DEFAULT_SESSION_CHANNEL;
    let mut poll_period_us = crate::puck_core::DEFAULT_POLL_PERIOD_US;
    let mut rssi_offset_db = DEFAULT_RSSI_OFFSET_DB;
    let mut adaptive_poll = DEFAULT_ADAPTIVE_POLL;
    if words[1] >= 3 {
        for slot in 0..PUCK_SLOTS {
            for axis in 0..3 {
                gyro_bias[slot][axis] = (words[GYRO_WORD + slot * 3 + axis] & 0xFFFF) as u16 as i16;
            }
            gyro_calibrated[slot] = (words[GYRO_FLAG_WORD + slot] & 0xFF) != 0;
            if !gyro_calibrated[slot] {
                gyro_bias[slot] = [0; 3];
            }
        }
    }
    if words[1] >= 4 {
        for (mode, entry) in remap.iter_mut().enumerate() {
            let bytes = words[REMAP_WORD + mode].to_le_bytes();
            *entry = [bytes[0], bytes[1], bytes[2], bytes[3]];
        }
        for w in 0..SWITCH_CAL_WORDS {
            let bytes = words[SWITCH_CAL_WORD + w].to_le_bytes();
            switch_cal[w * 4..w * 4 + 4].copy_from_slice(&bytes);
        }
    }
    if words[1] >= 14 {
        let gain = (words[RX_GAIN_WORD] & 0xFF) as u8;
        rx_gain_pct = if gain <= 100 {
            gain
        } else {
            DEFAULT_PUCK_RX_GAIN_PCT
        };
        let amp = (words[TX_AMP_WORD] & 0xFFFF) as u16;
        tx_amp = if (1..=511).contains(&amp) {
            amp
        } else {
            DEFAULT_PUCK_TX_AMP
        };
        auto_retune = (words[AUTO_RETUNE_WORD] & 0xFF) != 0;
        rx_agc = (words[RX_AGC_WORD] & 0xFF) != 0;
        let ch = (words[SESSION_CHANNEL_WORD] & 0xFF) as u8;
        session_channel = if (2..=80).contains(&ch) {
            ch
        } else {
            DEFAULT_SESSION_CHANNEL
        };
        let pp = (words[POLL_PERIOD_WORD] & 0xFFFF) as u16;
        poll_period_us = if (MIN_POLL_PERIOD_US..=MAX_POLL_PERIOD_US).contains(&pp) {
            pp
        } else {
            crate::puck_core::DEFAULT_POLL_PERIOD_US
        };
    }
    if words[1] >= 15 {
        let offset = (words[RSSI_OFFSET_WORD] & 0xFF) as u8;
        rssi_offset_db = if offset <= MAX_RSSI_OFFSET_DB {
            offset
        } else {
            DEFAULT_RSSI_OFFSET_DB
        };
        adaptive_poll = (words[ADAPTIVE_POLL_WORD] & 0xFF) != 0;
    }
    Some(Persisted {
        recs,
        mode,
        gyro_bias,
        gyro_calibrated,
        remap,
        switch_cal,
        rx_gain_pct,
        tx_amp,
        auto_retune,
        rx_agc,
        session_channel,
        poll_period_us,
        rssi_offset_db,
        adaptive_poll,
    })
}

/// Encodes a persisted state into the current layout, including magic, version,
/// and checksum.
#[must_use]
pub fn encode(state: &Persisted) -> [u32; TOTAL_WORDS] {
    let mut words = [0u32; TOTAL_WORDS];
    words[0] = MAGIC;
    words[1] = VERSION;
    for (slot, rec) in state.recs.iter().enumerate() {
        for w in 0..WORDS_PER_BOND {
            words[3 + slot * WORDS_PER_BOND + w] =
                u32::from_le_bytes([rec[w * 4], rec[w * 4 + 1], rec[w * 4 + 2], rec[w * 4 + 3]]);
        }
    }
    words[MODE_WORD] = u32::from(state.mode);
    for slot in 0..PUCK_SLOTS {
        for axis in 0..3 {
            words[GYRO_WORD + slot * 3 + axis] = u32::from(state.gyro_bias[slot][axis] as u16);
        }
        words[GYRO_FLAG_WORD + slot] = u32::from(state.gyro_calibrated[slot]);
        let r = state.remap[slot];
        words[REMAP_WORD + slot] = u32::from_le_bytes([r[0], r[1], r[2], r[3]]);
    }
    for w in 0..SWITCH_CAL_WORDS {
        words[SWITCH_CAL_WORD + w] = u32::from_le_bytes([
            state.switch_cal[w * 4],
            state.switch_cal[w * 4 + 1],
            state.switch_cal[w * 4 + 2],
            state.switch_cal[w * 4 + 3],
        ]);
    }
    words[RX_GAIN_WORD] = u32::from(state.rx_gain_pct);
    words[TX_AMP_WORD] = u32::from(state.tx_amp);
    words[AUTO_RETUNE_WORD] = u32::from(state.auto_retune);
    words[RX_AGC_WORD] = u32::from(state.rx_agc);
    words[SESSION_CHANNEL_WORD] = u32::from(state.session_channel);
    words[POLL_PERIOD_WORD] = u32::from(state.poll_period_us);
    words[RSSI_OFFSET_WORD] = u32::from(state.rssi_offset_db);
    words[ADAPTIVE_POLL_WORD] = u32::from(state.adaptive_poll);
    words[2] = checksum(&words[3..]);
    words
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> Persisted {
        let mut recs = [[0u8; 24]; PUCK_SLOTS];
        recs[1] = [0xA5; 24];
        Persisted {
            recs,
            mode: 3,
            gyro_bias: [[1, -2, 3], [0; 3], [0; 3], [0; 3]],
            gyro_calibrated: [true, false, false, false],
            remap: [
                [1, 2, 3, 4],
                [5, 6, 7, 8],
                [9, 10, 11, 12],
                [13, 14, 15, 16],
            ],
            switch_cal: [0x5A; 0x100],
            rx_gain_pct: 55,
            tx_amp: 333,
            auto_retune: false,
            rx_agc: true,
            session_channel: 52,
            poll_period_us: 2_500,
            rssi_offset_db: 35,
            adaptive_poll: false,
        }
    }

    #[test]
    fn roundtrip_v15() {
        let state = sample();
        let words = encode(&state);
        assert_eq!(words[0], MAGIC);
        assert_eq!(words[1], VERSION);
        let decoded = decode(&words).expect("decodes");
        assert_eq!(decoded.recs, state.recs);
        assert_eq!(decoded.mode, state.mode);
        assert_eq!(decoded.gyro_bias, state.gyro_bias);
        assert_eq!(decoded.gyro_calibrated, state.gyro_calibrated);
        assert_eq!(decoded.remap, state.remap);
        assert_eq!(decoded.switch_cal, state.switch_cal);
        assert_eq!(decoded.rx_gain_pct, state.rx_gain_pct);
        assert_eq!(decoded.tx_amp, state.tx_amp);
        assert_eq!(decoded.auto_retune, state.auto_retune);
        assert_eq!(decoded.rx_agc, state.rx_agc);
        assert_eq!(decoded.session_channel, state.session_channel);
        assert_eq!(decoded.poll_period_us, state.poll_period_us);
        assert_eq!(decoded.rssi_offset_db, state.rssi_offset_db);
        assert_eq!(decoded.adaptive_poll, state.adaptive_poll);
    }

    #[test]
    fn decode_arbitrary_words_does_not_panic() {
        let mut state = 0x9E37_79B9u32;
        for _ in 0..512 {
            let mut words = [0u32; TOTAL_WORDS];
            for w in &mut words {
                state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                *w = state;
            }
            let _ = decode(&words);
        }
    }

    #[test]
    fn rejects_corrupt_and_unknown_records() {
        let mut words = encode(&sample());
        words[2] ^= 1;
        assert!(decode(&words).is_none());
        let mut words = encode(&sample());
        words[0] ^= 1;
        assert!(decode(&words).is_none());
        let mut words = encode(&sample());
        words[1] = 99;
        assert!(decode(&words).is_none());
    }

    #[test]
    fn reads_older_versions_with_field_defaults() {
        let state = sample();
        let full = encode(&state);
        let crc_end = |version: u32| match version {
            1 => 3 + BOND_WORDS,
            2 => MODE_WORD + 1,
            3 => GYRO_END_WORD,
            4 => V4_END_WORD,
            5 | 6 => V6_END_WORD,
            7 => V7_END_WORD,
            8..=10 => V8_END_WORD,
            11 | 12 => V12_END_WORD,
            13 | 14 => V14_END_WORD,
            _ => TOTAL_WORDS,
        };
        let decode_as = |version: u32| {
            let mut words = full;
            words[1] = version;
            let end = crc_end(version);
            words[2] = checksum(&words[3..end]);
            decode(&words)
        };

        let v1 = decode_as(1).expect("v1");
        assert_eq!(v1.recs, state.recs);
        assert_eq!(v1.mode, MODE_STEAM);
        assert_eq!(v1.rx_gain_pct, DEFAULT_PUCK_RX_GAIN_PCT);
        assert!(!v1.rx_agc);
        assert_eq!(v1.rssi_offset_db, DEFAULT_RSSI_OFFSET_DB);
        assert!(v1.adaptive_poll);

        let v2 = decode_as(2).expect("v2");
        assert_eq!(v2.mode, state.mode);
        assert_eq!(v2.gyro_calibrated, [false; PUCK_SLOTS]);

        let v3 = decode_as(3).expect("v3");
        assert_eq!(v3.gyro_calibrated, state.gyro_calibrated);
        assert_eq!(v3.remap, [REMAP_DEFAULT; PUCK_SLOTS]);

        let v4 = decode_as(4).expect("v4");
        assert_eq!(v4.remap, state.remap);
        assert_eq!(v4.switch_cal, state.switch_cal);

        let v6 = decode_as(6).expect("v6");
        assert_eq!(v6.rx_gain_pct, DEFAULT_PUCK_RX_GAIN_PCT);
        assert_eq!(v6.tx_amp, DEFAULT_PUCK_TX_AMP);

        // Pre-v14 radio settings are deliberately discarded.
        let v13 = decode_as(13).expect("v13");
        assert_eq!(v13.rx_gain_pct, DEFAULT_PUCK_RX_GAIN_PCT);
        assert_eq!(v13.tx_amp, DEFAULT_PUCK_TX_AMP);
        assert_eq!(v13.session_channel, DEFAULT_SESSION_CHANNEL);
        assert_eq!(v13.poll_period_us, crate::puck_core::DEFAULT_POLL_PERIOD_US);
        assert_eq!(v13.rssi_offset_db, DEFAULT_RSSI_OFFSET_DB);
        assert!(v13.adaptive_poll);

        let v14 = decode_as(14).expect("v14");
        assert_eq!(v14.rx_gain_pct, state.rx_gain_pct);
        assert_eq!(v14.tx_amp, state.tx_amp);
        assert_eq!(v14.session_channel, state.session_channel);
        assert_eq!(v14.poll_period_us, state.poll_period_us);
        assert_eq!(v14.rssi_offset_db, DEFAULT_RSSI_OFFSET_DB);
        assert!(v14.adaptive_poll);
    }
}
