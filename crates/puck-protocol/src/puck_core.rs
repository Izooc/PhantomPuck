// SPDX-License-Identifier: AGPL-3.0-only
//! Steam Controller 2 puck state machine for the ESP32-S3 firmware.
//!
//! Handles USB feature/output commands, controller reply decoding, relay
//! queues, device-to-host HID report queues, and per-slot connection
//! presentation.
#![allow(missing_docs)]

use crate::dualsense::{DsState, GyroCalibration};
use crate::phy::onair_addr;
use crate::puck::{
    BondRecord, CMD_BOND_STATUS, CMD_ENABLE_PAIRING, CMD_GET_ATTRIBUTES, CMD_GET_CHIP_ID,
    CMD_GET_DEVICE_INFO, CMD_GET_DIGITAL_MAPPINGS, CMD_GET_SETTINGS, CMD_GET_SETTINGS_DEFAULTS,
    CMD_GET_SETTINGS_MAXS, CMD_GET_STRING_ATTRIBUTE, CMD_GET_SYSTEM_INFO, CMD_GET_WIRELESS_STATE,
    CMD_LOCAL_A4, CMD_OBSERVED_PAIRING_RECORD, CMD_READ_SETTING, CMD_SET_SETTINGS, CMD_TURN_OFF,
    DEFAULT_SESSION_CHANNEL, OUT_CONFIG_88, OUT_CONFIG_89, OUT_HAPTIC_COMMAND, OUT_HAPTIC_LFO_TONE,
    OUT_HAPTIC_LOG_SWEEP, OUT_HAPTIC_PULSE, OUT_HAPTIC_RUMBLE, OUT_HAPTIC_SCRIPT,
    OUT_HAPTIC_UNNAMED, OUT_SETTINGS, PUCK_SLOTS, PuckInput, RELAY_MAXP, SETTING_LIZARD_MODE,
    SessionAddr, TB_BACK4, TB_STEAM, derive_session_addr, parse_report,
};
use crate::switch_pro::SwitchState;

/// Number of bond/HID slots exposed by the puck.
pub const NSLOT: usize = PUCK_SLOTS;
/// USB presentation: Steam Controller Puck (feature-based host protocol).
pub const MODE_STEAM: u8 = 0;
/// USB presentation: Sony `DualSense` (single HID interface, gyro + buttons).
pub const MODE_DUALSENSE: u8 = 1;
/// USB presentation: Microsoft Xbox 360 wired controller (`XInput`, 045E:028E).
pub const MODE_XBOX360: u8 = 2;
/// USB presentation: Nintendo Switch Pro Controller (057E:2009, report 0x30 + gyro).
pub const MODE_SWITCH_PRO: u8 = 3;
/// Default back-paddle remap targets (L4/R4/L5/R5 -> LB/RB/L3/R3).
pub const REMAP_DEFAULT: [u8; 4] = [5, 6, 7, 8];
/// Default RX gain percentage used by the puck (ESP32-S3 gain index ≈ 41/82 at 50%).
///
/// Silicon/live testing showed 50% outperforms 37%, while values above ~65% can
/// overload the receiver chain at close/medium range.
pub const DEFAULT_PUCK_RX_GAIN_PCT: u8 = 50;
/// Default state of the optional hardware RX AGC (off; manual gain is more stable).
pub const DEFAULT_PUCK_RX_AGC: bool = false;
/// Default TX DAC amplitude (maximum supported by the SC2 modulator is 511).
pub const DEFAULT_PUCK_TX_AMP: u16 = 240;
/// Maximum TX DAC amplitude used by dynamic link boost.
pub const MAX_PUCK_TX_AMP: u16 = 511;
/// Rolling reply rate below which dynamic link boost raises TX amplitude.
pub const DYNAMIC_TX_BOOST_ON_PCT: u8 = 55;
/// Rolling reply rate at/above which dynamic link boost returns to the base amplitude.
pub const DYNAMIC_TX_BOOST_OFF_PCT: u8 = 70;
/// Strong raw RSSI (dBm) at/above which too-close backoff engages.
pub const DYNAMIC_BACKOFF_ON_RAW_DBM: i16 = -45;
/// Raw RSSI (dBm) at/below which too-close backoff releases.
pub const DYNAMIC_BACKOFF_OFF_RAW_DBM: i16 = -50;
/// TX DAC amplitude used while too-close backoff is active.
pub const DYNAMIC_TX_BACKOFF_AMP: u16 = 160;
/// Number of reply samples in the reported RSSI EWMA.
pub const RSSI_EWMA_SAMPLES: u32 = 256;
/// Number of samples in the smoothed raw-RSSI estimate used for link decisions.
pub const RAW_RSSI_EWMA_SAMPLES: i32 = 64;
/// Candidate `(RX gain %, TX amplitude)` points swept by on-demand link auto-tuning.
///
/// Excludes the 80-100% gain region that live testing showed can collapse reception;
/// covers the useful 37/50/65% gain and 240/320/400/511 amplitude range.
pub const AUTO_TUNE_CANDIDATES: [(u8, u16); 12] = [
    (50, 240),
    (50, 320),
    (50, 400),
    (50, 511),
    (37, 240),
    (37, 320),
    (37, 400),
    (37, 511),
    (65, 240),
    (65, 320),
    (65, 400),
    (65, 511),
];
/// Dwell time per auto-tune candidate.
pub const AUTO_TUNE_DWELL_MS: u32 = 400;
/// Fallback session channels scanned only if the current channel is silent.
pub const AUTO_TUNE_CHANNELS: [u8; 4] = [18, 52, 80, 2];
/// Settle time after changing session channel before counting replies.
pub const AUTO_TUNE_CHANNEL_SETTLE_MS: u32 = 500;
/// Minimum spacing between automatic radio recovery resets.
pub const AUTO_RETUNE_BACKOFF_MS: u32 = 15_000;
/// Default base-`0xE3` poll period in microseconds (`500 Hz`).
///
/// Twice the real puck cadence: when per-poll RF success is ~40-50%, two
/// polls per 4 ms window roughly double the delivered sample rate.
pub const DEFAULT_POLL_PERIOD_US: u16 = 2_000;
/// Minimum allowed poll period (`1000 Hz` ceiling).
pub const MIN_POLL_PERIOD_US: u16 = 1_000;
/// Maximum allowed poll period (`200 Hz` floor).
pub const MAX_POLL_PERIOD_US: u16 = 5_000;
/// Firmware major version reported by diagnostics.
pub const FIRMWARE_VERSION_MAJOR: u8 = 0;
/// Firmware minor version reported by diagnostics.
pub const FIRMWARE_VERSION_MINOR: u8 = 1;
/// Firmware patch version reported by diagnostics.
pub const FIRMWARE_VERSION_PATCH: u8 = 1;
/// Default dB subtracted from the raw PHY RSSI magnitude before reporting to
/// Steam (same compensation as `OpenPuck`).
pub const DEFAULT_RSSI_OFFSET_DB: u8 = 20;
/// Maximum configurable dB offset for the Steam `0x7B` RSSI report.
pub const MAX_RSSI_OFFSET_DB: u8 = 60;
/// Whether adaptive polling is enabled by default.
pub const DEFAULT_ADAPTIVE_POLL: bool = true;
/// Reply rate at or above which adaptive polling doubles the poll period.
/// Below this rate a live link uses half the configured period (clamped to
/// [`MIN_POLL_PERIOD_US`]) to maximize receive attempts.
pub const ADAPTIVE_POLL_HEALTHY_PCT: u8 = 75;
/// Length of the live-status data returned by `TCFG` op `0x16`.
pub const STATUS_DATA_LEN: usize = 55;
/// Length of the bond-slot data returned by `TCFG` op `0x17`.
pub const BOND_INFO_LEN: usize = 30;
/// Depth of each slot's relay queue.
pub const RELAY_QLEN: usize = 32;
/// Depth of each slot's device-to-host HID report queue.
pub const HID_QLEN: usize = 8;
/// Depth of each slot's queued fresh input samples.
pub const INPUT_QLEN: usize = 8;
/// Maximum body length of an outbound HID report (`64` minus the report ID byte).
pub const HID_BODY_MAX: usize = 63;
/// Length of the staged feature response (command, length, payload).
pub const FEATURE_BODY_LEN: usize = 63;
/// Re-assert raw IMU mode at most this often while presenting as `DualSense`.
const IMU_KEEP_MS: u32 = 500;

/// Post-power-off hold during which a slot is presented as disconnected.
const POWEROFF_HOLD_MS: u32 = 2000;
/// Window during which a slot is considered live after a reply.
///
/// 1000 ms tolerates brief obstructions or a short burst of lost polls without
/// presenting a disconnect edge to the host.
pub const LINK_LIVE_MS: u32 = 1_000;
/// Fresh-reply window used while confirming a new host connect edge (ms).
///
/// A disconnected slot must see continuous fresh replies within this window for
/// [`CONNECT_CONFIRM_MS`] before Steam is told it is connected. This prevents a
/// sleeping controller's brief wake-up replies from causing connect/disconnect
/// flapping.
const PRESENT_LIVE_MS: u32 = 400;
/// Continuous reply duration required before presenting a connect edge (ms).
const CONNECT_CONFIRM_MS: u32 = 1_000;
/// A short post-reply gap beyond which a reply is treated as a reconnect.
const RECONNECT_GAP_MS: u32 = 1500;
/// Mute input/aux forwarding for this long after USB resume.
const POST_RESUME_MUTE_MS: u32 = 1500;
/// Phrase repeated every 750 ms for a fresh connect/disconnect edge.
const STATUS_EDGE_RESEND_MS: u32 = 750;
/// Bound for re-asserting the disconnect edge after a link drops.
const DISC_RESEND_MS: u32 = 6000;
/// Periodic link-status report (`0x7B`) cadence, matching the real puck's
/// `~2 Hz` status cadence so Steam's `QoS` indication stays fresh.
const STATUS_7B_PERIOD_MS: u32 = 500;
/// Periodic synthesized battery report (`0x43`) cadence.
const STATUS_43_PERIOD_MS: u32 = 2000;
/// Number of relay copies queued for a rumble start transition (NO-ACK RF).
const RUMBLE_ON_REPS: u8 = 5;
/// Number of relay copies queued for a rumble stop transition (NO-ACK RF).
const RUMBLE_STOP_REPS: u8 = 5;
/// Refresh interval for an unchanged active rumble while the host keeps streaming it.
const RUMBLE_REFRESH_MS: u32 = 100;
/// Stop a latched rumble after this long without a host refresh.
const RUMBLE_WATCHDOG_MS: u32 = 2500;
/// Strongest dBm magnitude reported in `0x7B` byte 8.
const RSSI_REPORT_MIN_DB: u8 = 25;
/// Weakest dBm magnitude reported in `0x7B` byte 8.
const RSSI_REPORT_MAX_DB: u8 = 95;

/// Returns the next dynamic TX-amplitude-boost state with hysteresis.
///
/// While acquiring (`!live`) or below [`DYNAMIC_TX_BOOST_ON_PCT`] the boost
/// engages; once engaged it stays on until live and at least
/// [`DYNAMIC_TX_BOOST_OFF_PCT`].
#[must_use]
pub const fn next_tx_boost(prev: bool, live: bool, health_pct: u8) -> bool {
    if prev {
        !(live && health_pct >= DYNAMIC_TX_BOOST_OFF_PCT)
    } else {
        !live || health_pct < DYNAMIC_TX_BOOST_ON_PCT
    }
}

/// Returns the next too-close backoff state with hysteresis.
///
/// Engages when recent RSSI is very strong and releases only after the reading
/// falls below the release threshold. It deliberately does not require the
/// link to be live: if the puck was connected and then loses replies because
/// the controller was moved right on top of it, the last recent strong reading
/// keeps the backoff engaged instead of blasting maximum TX power into the
/// nearby controller's receiver.
#[must_use]
pub const fn next_backoff(prev: bool, raw_rssi_dbm: i16) -> bool {
    if raw_rssi_dbm == i16::MIN {
        return false;
    }
    if prev {
        raw_rssi_dbm >= DYNAMIC_BACKOFF_OFF_RAW_DBM
    } else {
        raw_rssi_dbm >= DYNAMIC_BACKOFF_ON_RAW_DBM
    }
}

/// Converts a smoothed PHY RSSI magnitude (`35` = `-35 dBm`, `0` = no sample)
/// into the signed dBm byte placed in `0x7B` byte 8.
///
/// Zero keeps the live-captured default of `-35 dBm`. Non-zero values are
/// compensated by `offset_db` and clamped to `-95..=-25 dBm`.
#[must_use]
pub const fn reported_rssi_dbm(rssi_mag: u8, offset_db: u8) -> i8 {
    if rssi_mag == 0 {
        return -35;
    }
    let mag = rssi_mag.saturating_sub(offset_db);
    let mag = if mag < RSSI_REPORT_MIN_DB {
        RSSI_REPORT_MIN_DB
    } else if mag > RSSI_REPORT_MAX_DB {
        RSSI_REPORT_MAX_DB
    } else {
        mag
    };
    -(mag as i8)
}

/// Packed attribute answer for feature command `0x83` (puck identity).
const ATTR83_PUCK: [u8; 25] = [
    0x01, 0x04, 0x13, 0x00, 0x00, // product_id = 0x1304
    0x02, 0x00, 0x00, 0x00, 0x00, // capabilities = 0
    0x0A, 0xF2, 0xF9, 0xD2, 0x68, // boot_build_timestamp
    0x04, 0x59, 0x83, 0x62, 0x6A, // build_timestamp
    0x09, 0x47, 0x00, 0x00, 0x00, // hw_id
];

/// String answered for `0xAE` index `3`.
const IDENTITY_STRING: &[u8] = concat!("PhantomPuck ", env!("CARGO_PKG_VERSION")).as_bytes();

/// One queued relay frame (host -> controller).
#[derive(Clone, Copy)]
pub struct RelayMsg {
    /// Feature/report id forwarded inside the relay.
    pub rid: u8,
    /// Valid bytes in [`Self::data`].
    pub len: u8,
    /// Use the type-`05` haptic framing instead of type-`01`.
    pub is_haptic: bool,
    /// Append the `[01 03 00]` query trailer.
    pub expect_reply: bool,
    /// Payload bytes (`<= RELAY_MAXP`).
    pub data: [u8; RELAY_MAXP],
}

impl RelayMsg {
    const fn empty() -> Self {
        Self {
            rid: 0,
            len: 0,
            is_haptic: false,
            expect_reply: false,
            data: [0; RELAY_MAXP],
        }
    }
}

/// One queued fresh input sample for the `DualSense` presentation.
#[derive(Clone, Copy)]
pub struct InputSample {
    /// Decoded controller input.
    pub input: PuckInput,
    /// Controller-side IMU timestamp (microseconds) used to preserve sample spacing.
    pub raw_ts: u32,
}

/// One queued device-to-host HID report.
#[derive(Clone, Copy)]
pub struct HidMsg {
    /// HID report id.
    pub rid: u8,
    /// Valid bytes in [`Self::body`].
    pub len: u8,
    /// Report body (without the report ID byte).
    pub body: [u8; HID_BODY_MAX],
}

impl HidMsg {
    const fn empty() -> Self {
        Self {
            rid: 0,
            len: 0,
            body: [0; HID_BODY_MAX],
        }
    }
}

/// Per-slot bond, staging, link, and queue state.
#[allow(clippy::struct_excessive_bools)]
pub struct Slot {
    pub rec: [u8; 24],
    pub used: bool,
    pub session: SessionAddr,
    pub session_onair: [u8; 5],
    pub resp: [u8; FEATURE_BODY_LEN],
    pub resp_len: u8,
    pub pending_query_cmd: u8,
    pub has_reply: bool,
    pub last_reply_ms: u32,
    /// Start of the current continuous-fresh-reply window used to confirm a
    /// new host connect edge.
    pub link_confirm_ms: Option<u32>,
    pub last_attempt_ms: Option<u32>,
    pub link_rssi: u8,
    /// Fixed-point (`Q16` dBm) accumulator for [`Self::link_rssi`].
    pub link_rssi_q16: i32,
    pub link_sat: u8,
    /// Last relayed translated-rumble state (`0x80`).
    pub rumble_on: bool,
    pub rumble_low: u16,
    pub rumble_high: u16,
    pub rumble_last_ms: u32,
    pub powered_off: bool,
    pub battery_state: u8,
    pub battery: u8,
    pub power_off_ms: Option<u32>,
    pub po_handled: Option<u32>,
    pub usb_conn: bool,
    pub last79_ms: Option<u32>,
    pub conn_edge_ms: u32,
    pub disc_edge_ms: Option<u32>,
    pub last7b_ms: Option<u32>,
    pub last43_ms: Option<u32>,
    pub last_input_rid: u8,
    pub last_seq: u8,
    pub last_body: [u8; 53],
    pub last_body_len: u8,
    pub poll_pid: u8,
    pub steam_was_down: bool,
    pub steam_down_ms: u32,
    pub chord_want: u8,
    pub chord_count: u8,
    pub has_input: bool,
    pub last_input: PuckInput,
    pub last_input_ms: Option<u32>,
    /// Microsecond timestamp of the last streamed Steam input HID report
    /// (4 ms steady cadence in firmware).
    pub last_input_hid_us: u64,
    pub input_q: [InputSample; INPUT_QLEN],
    pub input_q_head: u8,
    pub input_q_tail: u8,
    pub ts47_tick: u16,
    pub ts47_us: u32,
    pub ts47_valid: bool,
    pub gyro_cal: GyroCalibration,
    pub last_imu_ms: Option<u32>,
    pub last_pad_off_ms: Option<u32>,
    pub imu_writes: u32,
    pub nudge_step: u8,
    pub nudge_ms: u32,
    pub rq: [RelayMsg; RELAY_QLEN],
    pub rq_head: u8,
    pub rq_tail: u8,
    pub hidq: [HidMsg; HID_QLEN],
    pub hidq_head: u8,
    pub hidq_tail: u8,
}

impl Slot {
    fn new() -> Self {
        Self {
            rec: [0; 24],
            used: false,
            session: SessionAddr {
                base: [0; 4],
                prefix: 0,
            },
            session_onair: [0; 5],
            resp: [0; FEATURE_BODY_LEN],
            resp_len: 0,
            pending_query_cmd: 0,
            has_reply: false,
            last_reply_ms: 0,
            link_confirm_ms: None,
            last_attempt_ms: None,
            link_rssi: 0,
            link_rssi_q16: 0,
            link_sat: 0,
            rumble_on: false,
            rumble_low: 0,
            rumble_high: 0,
            rumble_last_ms: 0,
            powered_off: false,
            battery_state: 0,
            battery: 0,
            power_off_ms: None,
            po_handled: None,
            usb_conn: false,
            last79_ms: None,
            conn_edge_ms: 0,
            disc_edge_ms: None,
            last7b_ms: None,
            last43_ms: None,
            last_input_rid: 0,
            last_seq: 0,
            last_body: [0; 53],
            last_body_len: 0,
            poll_pid: 0,
            steam_was_down: false,
            steam_down_ms: 0,
            chord_want: 0xFF,
            chord_count: 0,
            has_input: false,
            last_input: PuckInput::default(),
            last_input_ms: None,
            last_input_hid_us: 0,
            input_q: [InputSample {
                input: PuckInput::default(),
                raw_ts: 0,
            }; INPUT_QLEN],
            input_q_head: 0,
            input_q_tail: 0,
            ts47_tick: 0,
            ts47_us: 0,
            ts47_valid: false,
            gyro_cal: GyroCalibration::new(),
            last_imu_ms: None,
            last_pad_off_ms: None,
            imu_writes: 0,
            nudge_step: 0,
            nudge_ms: 0,
            rq: [RelayMsg::empty(); RELAY_QLEN],
            rq_head: 0,
            rq_tail: 0,
            hidq: [HidMsg::empty(); HID_QLEN],
            hidq_head: 0,
            hidq_tail: 0,
        }
    }
}

/// Shared puck state accessed by `phantom_puck`'s USB callbacks and RF/service loop.
#[allow(clippy::struct_excessive_bools)]
pub struct Puck {
    pub slots: [Slot; NSLOT],
    pub now_ms: u32,
    pub steam_alive_ms: Option<u32>,
    pub resume_ms: Option<u32>,
    pub suspended: bool,
    pub configured: bool,
    pub pairing: bool,
    pub conn_cooldown_ms: Option<u32>,
    pub last_sess_beacon_ms: Option<u32>,
    pub last_disc_beacon_ms: Option<u32>,
    pub device_id: [u8; 8],
    pub unit: [u8; 16],
    pub unit_len: u8,
    pub board: [u8; 16],
    pub board_len: u8,
    pub dirty: bool,
    pub wake_requested: bool,
    pub was_rf_conn: bool,
    pub was_up: [bool; NSLOT],
    pub host_pid: u8,
    pub poll_count: u32,
    pub reply_count: u32,
    pub relay_count: u32,
    /// Count of per-slot link-up edges (diagnostics).
    pub link_up_edges: u32,
    /// Count of per-slot link-down edges (diagnostics).
    pub link_down_edges: u32,
    /// Current USB presentation mode (`MODE_STEAM`, `MODE_DUALSENSE`, etc.).
    pub mode: u8,
    /// RF session channel advertised in `0xE1` (2400 + channel MHz).
    pub session_channel: u8,
    /// Base-`0xE3` poll period in microseconds.
    pub poll_period_us: u16,
    /// dB subtracted from the RSSI magnitude in the Steam `0x7B` report.
    pub rssi_offset_db: u8,
    /// Whether the poll period is doubled while the link is healthy.
    pub adaptive_poll: bool,
    /// Last raw ESP32-S3 PHY RSSI estimate (dBm) from a decoded reply.
    pub raw_rssi_dbm: i16,
    /// Smoothed raw PHY RSSI (dBm) used by the dynamic link controller.
    pub raw_rssi_avg_dbm: i16,
    /// Fixed-point (`Q16` dBm) accumulator backing [`Self::raw_rssi_avg_dbm`].
    pub raw_rssi_avg_q16: i32,
    /// True once `raw_rssi_avg_dbm` holds a valid sample.
    pub raw_rssi_seen: bool,
    /// Rolling 1 s reply-success percentage (`0..=100`).
    pub link_health_pct: u8,
    /// True while the firmware's dynamic link boost is raising TX amplitude.
    pub tx_boost: bool,
    /// True while too-close backoff is lowering TX amplitude/RX gain.
    pub link_backoff: bool,
    /// Requested mode change from a controller chord (applied after persistence).
    pub mode_switch_to: Option<u8>,
    /// Whether to forward raw SC2 reports through the Steam HID slot path.
    pub steam_host: bool,
    /// `DualSense` report state (sequence + touchpad contacts).
    pub ds: DsState,
    /// Timestamp of the last `DualSense` input report enqueued.
    pub last_ds_report_ms: Option<u32>,
    /// Microsecond timestamp of the last `DualSense` input report (2 ms pacing).
    pub last_ds_report_us: u64,
    /// A fresh decoded input sample is ready for the `DualSense` report task.
    pub input_pending: bool,

    /// Earliest time to retry a failed flash persistence write.
    pub save_backoff_ms: Option<u32>,
    /// Persisted RX gain percentage (`0..=100`).
    pub rx_gain_pct: u8,
    /// Persisted TX DAC amplitude (`1..=511`).
    pub tx_amp: u16,
    /// True when a new RX gain / TX amplitude must be pushed to the radio.
    pub radio_cfg_dirty: bool,
    /// Use the ESP32-S3 hardware RX AGC instead of the manual gain index.
    pub rx_agc: bool,
    /// Mark that the one automatic recovery sweep for this outage has run.
    pub auto_retune_done_for_outage: bool,
    /// On-demand auto-tune state.
    pub auto_tune_active: bool,
    pub auto_tune_done: bool,
    pub auto_tune_idx: u8,
    pub auto_tune_phase_start_ms: u32,
    pub auto_tune_best_idx: u8,
    pub auto_tune_best_replies: u16,
    pub auto_tune_replies: u16,
    /// Auto-tune phase (0 = channel scan, 1 = gain/amplitude sweep).
    pub auto_tune_phase: u8,
    /// Channels being scanned in the current sweep.
    pub auto_tune_channels: [u8; AUTO_TUNE_CHANNELS.len()],
    /// Best channel found in phase 0.
    pub auto_tune_best_channel: u8,
    /// Reply count measured on the starting channel in phase 0.
    pub auto_tune_base_ch_replies: u16,
    /// Total auto-tune sweeps started since boot (diagnostics).
    pub auto_tune_runs: u32,
    /// Remember pre-sweep radio settings in case no candidate gets a reply.
    pub auto_tune_orig_gain: u8,
    pub auto_tune_orig_amp: u16,
    pub auto_tune_orig_agc: bool,
    pub auto_tune_orig_channel: u8,
    /// Automatically sweep when a previously live link stays down.
    pub auto_retune_enabled: bool,
    /// Set once any controller reply has been received since boot, so automatic
    /// re-tuning never runs during initial cold-boot acquisition.
    pub link_was_live: bool,
    pub link_down_since_ms: Option<u32>,
    pub last_auto_tune_ms: Option<u32>,
    /// Per-mode back-paddle remap targets (`[mode][L4,R4,L5,R5]`).
    pub remap: [[u8; 4]; 4],
    /// Switch Pro handshake/SPI/rumble state.
    pub switch: SwitchState,
    /// Timestamp of the last Switch input report enqueued.
    pub last_switch_report_ms: Option<u32>,
    /// Pending debounced save of the Switch 0x8000 user-calibration mirror.
    pub switch_cal_dirty_ms: Option<u32>,
}

impl Puck {
    /// Creates a fresh puck state.
    #[allow(clippy::too_many_arguments)]
    #[must_use]
    pub fn new(
        device_id: [u8; 8],
        unit: [u8; 16],
        unit_len: u8,
        board: [u8; 16],
        board_len: u8,
    ) -> Self {
        Self {
            slots: [Slot::new(), Slot::new(), Slot::new(), Slot::new()],
            now_ms: 0,
            steam_alive_ms: None,
            resume_ms: None,
            suspended: false,
            configured: false,
            pairing: false,
            conn_cooldown_ms: None,
            last_sess_beacon_ms: None,
            last_disc_beacon_ms: None,
            device_id,
            unit,
            unit_len,
            board,
            board_len,
            dirty: false,
            wake_requested: false,
            was_rf_conn: false,
            was_up: [false; NSLOT],
            host_pid: 0,
            poll_count: 0,
            reply_count: 0,
            relay_count: 0,
            link_up_edges: 0,
            link_down_edges: 0,
            mode: MODE_STEAM,
            session_channel: DEFAULT_SESSION_CHANNEL,
            poll_period_us: DEFAULT_POLL_PERIOD_US,
            rssi_offset_db: DEFAULT_RSSI_OFFSET_DB,
            adaptive_poll: DEFAULT_ADAPTIVE_POLL,
            raw_rssi_dbm: 0,
            raw_rssi_avg_dbm: 0,
            raw_rssi_avg_q16: 0,
            raw_rssi_seen: false,
            link_health_pct: 0,
            tx_boost: false,
            link_backoff: false,
            mode_switch_to: None,
            steam_host: true,
            ds: DsState::new(),
            last_ds_report_ms: None,
            last_ds_report_us: 0,
            input_pending: false,
            save_backoff_ms: None,
            rx_gain_pct: DEFAULT_PUCK_RX_GAIN_PCT,
            tx_amp: DEFAULT_PUCK_TX_AMP,
            radio_cfg_dirty: false,
            rx_agc: DEFAULT_PUCK_RX_AGC,
            auto_retune_done_for_outage: false,
            auto_tune_active: false,
            auto_tune_done: false,
            auto_tune_idx: 0,
            auto_tune_phase_start_ms: 0,
            auto_tune_best_idx: 0,
            auto_tune_best_replies: 0,
            auto_tune_replies: 0,
            auto_tune_phase: 0,
            auto_tune_channels: AUTO_TUNE_CHANNELS,
            auto_tune_best_channel: DEFAULT_SESSION_CHANNEL,
            auto_tune_base_ch_replies: 0,
            auto_tune_runs: 0,
            auto_tune_orig_gain: DEFAULT_PUCK_RX_GAIN_PCT,
            auto_tune_orig_amp: DEFAULT_PUCK_TX_AMP,
            auto_tune_orig_agc: false,
            auto_tune_orig_channel: DEFAULT_SESSION_CHANNEL,
            auto_retune_enabled: true,
            link_was_live: false,
            link_down_since_ms: None,
            last_auto_tune_ms: None,
            remap: [REMAP_DEFAULT; 4],
            switch: SwitchState::new(),
            last_switch_report_ms: None,
            switch_cal_dirty_ms: None,
        }
    }

    /// Returns true if a 24-byte bond record is all zeroes.
    #[must_use]
    pub fn rec_empty(rec: &[u8; 24]) -> bool {
        rec.iter().all(|&b| b == 0)
    }

    /// Returns true while the post-power-off hold is active for `slot`.
    #[must_use]
    pub fn slot_powering_off(slot: &Slot, now: u32) -> bool {
        slot.power_off_ms
            .is_some_and(|t| now.wrapping_sub(t) < POWEROFF_HOLD_MS)
    }

    /// Returns true if `slot` is bonded and replied within [`LINK_LIVE_MS`].
    #[must_use]
    pub fn slot_live(slot: &Slot, now: u32) -> bool {
        slot.used && slot.has_reply && now.wrapping_sub(slot.last_reply_ms) < LINK_LIVE_MS
    }

    /// Returns true if any bonded slot is currently live.
    #[must_use]
    pub fn any_link_up(&self, now: u32) -> bool {
        self.slots.iter().any(|slot| Self::slot_live(slot, now))
    }

    /// Returns the active slot: the first live slot, else the first used slot,
    /// else slot `0`.
    #[must_use]
    pub fn active_slot(&self, now: u32) -> usize {
        (0..NSLOT)
            .find(|&i| Self::slot_live(&self.slots[i], now))
            .or_else(|| (0..NSLOT).find(|&i| self.slots[i].used))
            .unwrap_or(0)
    }

    /// Returns the signed dBm value placed in `0x7B` byte 8 for `slot`.
    #[must_use]
    pub fn slot_reported_dbm(&self, slot: usize) -> i8 {
        let mag = if slot < NSLOT {
            self.slots[slot].link_rssi
        } else {
            0
        };
        reported_rssi_dbm(mag, self.rssi_offset_db)
    }

    /// Returns the poll period in microseconds used for the next poll.
    ///
    /// With adaptive polling enabled on a live link:
    /// - rolling reply rate `>= ADAPTIVE_POLL_HEALTHY_PCT` doubles the configured
    ///   period (capped at [`MAX_POLL_PERIOD_US`]) to reduce airtime;
    /// - any lower live reply rate halves it (floored at [`MIN_POLL_PERIOD_US`])
    ///   to maximize receive attempts without a mid-range threshold cliff.
    ///
    /// When not live or adaptive polling is disabled, the configured period is
    /// used.
    #[must_use]
    pub fn effective_poll_period_us(&self, now: u32) -> u16 {
        let base = self
            .poll_period_us
            .clamp(MIN_POLL_PERIOD_US, MAX_POLL_PERIOD_US);
        if !self.adaptive_poll || !self.any_link_up(now) {
            return base;
        }
        if self.link_health_pct >= ADAPTIVE_POLL_HEALTHY_PCT {
            base.saturating_mul(2).min(MAX_POLL_PERIOD_US)
        } else {
            (base / 2).max(MIN_POLL_PERIOD_US)
        }
    }

    /// Builds the fixed-layout live diagnostics payload for `TCFG` op `0x16`.
    #[must_use]
    pub fn status_data(&self, now: u32) -> [u8; STATUS_DATA_LEN] {
        let mut d = [0u8; STATUS_DATA_LEN];
        d[0] = FIRMWARE_VERSION_MAJOR;
        d[1] = FIRMWARE_VERSION_MINOR;
        d[2] = FIRMWARE_VERSION_PATCH;
        d[3] = self.mode;
        let mut used = 0u8;
        let mut live = 0u8;
        for (i, s) in self.slots.iter().enumerate() {
            if s.used {
                used |= 1 << i;
            }
            if Self::slot_live(s, now) {
                live |= 1 << i;
            }
        }
        d[4] = used;
        d[5] = live;
        let act = self.active_slot(now);
        d[6] = act as u8;
        d[7] = self.slot_reported_dbm(act) as u8;
        d[8..10].copy_from_slice(&self.raw_rssi_dbm.to_le_bytes());
        d[10] = self.link_health_pct;
        d[11] = self.rssi_offset_db;
        d[12..16].copy_from_slice(&self.poll_count.to_le_bytes());
        d[16..20].copy_from_slice(&self.reply_count.to_le_bytes());
        d[20..24].copy_from_slice(&self.relay_count.to_le_bytes());
        d[24] = self.rx_gain_pct;
        d[25..27].copy_from_slice(&self.tx_amp.to_le_bytes());
        d[27] = u8::from(self.rx_agc);
        d[28] = self.session_channel;
        d[29..31].copy_from_slice(&self.poll_period_us.to_le_bytes());
        d[31] = u8::from(self.auto_retune_enabled)
            | (u8::from(self.adaptive_poll) << 1)
            | (u8::from(self.tx_boost) << 2)
            | (u8::from(self.link_backoff) << 3);
        d[32] = u8::from(self.auto_tune_active) | (u8::from(self.auto_tune_done) << 1);
        d[33] = self.auto_tune_phase;
        d[34] = self.auto_tune_idx;
        d[35] = self.auto_tune_best_idx;
        d[36..38].copy_from_slice(&self.auto_tune_best_replies.to_le_bytes());
        d[38] = self.auto_tune_best_channel;
        for (i, s) in self.slots.iter().enumerate() {
            let o = 39 + i * 4;
            let mut flags = 0u8;
            if s.used {
                flags |= 1;
            }
            if s.has_reply {
                flags |= 2;
            }
            if Self::slot_live(s, now) {
                flags |= 4;
            }
            if s.powered_off {
                flags |= 8;
            }
            d[o] = flags;
            d[o + 1] = s.battery_state;
            d[o + 2] = s.battery;
            d[o + 3] = s.link_rssi;
        }
        d
    }

    /// True when input forwarding must be muted just after USB resume.
    #[must_use]
    pub fn post_resume_muted(&self, now: u32) -> bool {
        self.resume_ms
            .is_some_and(|t| now.wrapping_sub(t) < POST_RESUME_MUTE_MS)
    }

    /// Stamps the "Steam is driving" timestamp used for status acks.
    pub fn stamp_steam(&mut self, now: u32) {
        self.steam_alive_ms = Some(now);
    }

    /// Writes or clears a bond slot and derives its session address.
    pub fn set_bond(&mut self, slot: usize, rec: [u8; 24]) {
        if slot >= NSLOT {
            return;
        }
        let empty = Self::rec_empty(&rec);
        self.raw_rssi_dbm = 0;
        self.raw_rssi_avg_dbm = 0;
        self.raw_rssi_avg_q16 = 0;
        self.raw_rssi_seen = false;
        let s = &mut self.slots[slot];
        clear_relay_slot(s);
        s.has_reply = false;
        s.last_reply_ms = 0;
        s.link_confirm_ms = None;
        s.last_attempt_ms = None;
        s.link_rssi = 0;
        s.link_rssi_q16 = 0;
        s.link_sat = 0;
        s.rumble_on = false;
        s.rumble_low = 0;
        s.rumble_high = 0;
        s.rumble_last_ms = 0;
        s.powered_off = false;
        s.power_off_ms = None;
        s.po_handled = None;
        s.pending_query_cmd = 0;
        s.usb_conn = false;
        s.last79_ms = None;
        s.conn_edge_ms = 0;
        s.disc_edge_ms = None;
        s.last7b_ms = None;
        s.last43_ms = None;
        s.last_input_rid = 0;
        s.last_seq = 0;
        s.last_body_len = 0;
        s.poll_pid = 0;
        s.steam_was_down = false;
        s.chord_want = 0xFF;
        s.chord_count = 0;
        s.has_input = false;
        s.last_input = PuckInput::default();
        s.last_input_ms = None;
        s.last_input_hid_us = 0;
        s.input_q_head = 0;
        s.input_q_tail = 0;
        s.ts47_tick = 0;
        s.ts47_us = 0;
        s.ts47_valid = false;
        s.gyro_cal = GyroCalibration::new();
        s.last_imu_ms = None;
        s.last_pad_off_ms = None;
        s.battery = 0;
        s.battery_state = 0;
        s.hidq_head = 0;
        s.hidq_tail = 0;
        if empty {
            s.used = false;
            s.rec = [0; 24];
            s.session = SessionAddr {
                base: [0; 4],
                prefix: 0,
            };
            s.session_onair = [0; 5];
        } else {
            s.rec = rec;
            s.used = true;
            let bond = BondRecord::from_bytes(&rec);
            let session = derive_session_addr(&bond, self.device_id);
            s.session = session;
            s.session_onair = onair_addr(session.base, session.prefix);
        }
        self.dirty = true;
    }

    /// Pops the oldest queued fresh input sample for `slot`.
    pub fn pop_input_sample(&mut self, slot: usize) -> Option<InputSample> {
        if slot >= NSLOT {
            return None;
        }
        let s = &mut self.slots[slot];
        if s.input_q_head == s.input_q_tail {
            return None;
        }
        let sample = s.input_q[usize::from(s.input_q_tail)];
        s.input_q_tail = ((usize::from(s.input_q_tail) + 1) % INPUT_QLEN) as u8;
        Some(sample)
    }

    /// Returns true when `slot` has a queued fresh input sample.
    #[must_use]
    pub fn has_input_sample(&self, slot: usize) -> bool {
        slot < NSLOT && self.slots[slot].input_q_head != self.slots[slot].input_q_tail
    }

    /// Enqueues one outbound HID report for `slot` (drop-oldest when full).
    pub fn hid_enqueue(&mut self, slot: usize, rid: u8, body: &[u8]) {
        if slot < NSLOT {
            hid_push(&mut self.slots[slot], rid, body);
        }
    }

    /// Restores a persisted gyro bias for `slot` and marks it calibrated.
    pub fn set_gyro_calibration(&mut self, slot: usize, bias: [i16; 3]) {
        if slot < NSLOT {
            self.slots[slot].gyro_cal.set_calibration(bias);
        }
    }

    /// Peeks the oldest outbound HID report for `slot`.
    pub fn hid_peek(&mut self, slot: usize) -> Option<HidMsg> {
        if slot >= NSLOT {
            return None;
        }
        let s = &self.slots[slot];
        if s.hidq_head == s.hidq_tail {
            None
        } else {
            Some(s.hidq[usize::from(s.hidq_tail)])
        }
    }

    /// Pops the oldest outbound HID report for `slot`.
    pub fn hid_pop(&mut self, slot: usize) -> Option<HidMsg> {
        if slot >= NSLOT {
            return None;
        }
        hid_pop(&mut self.slots[slot])
    }

    /// Enqueues one relay frame for `slot` (drop-oldest when full).
    pub fn relay_enqueue(&mut self, slot: usize, msg: RelayMsg) {
        if slot >= NSLOT {
            return;
        }
        relay_push(&mut self.slots[slot], msg);
    }

    /// Pops the oldest non-voided relay frame for `slot`.
    pub fn relay_pop(&mut self, slot: usize) -> Option<RelayMsg> {
        if slot >= NSLOT {
            return None;
        }
        relay_pop(&mut self.slots[slot])
    }

    /// Marks a slot as powering off (presents it disconnected for `2000 ms`).
    pub fn note_power_off(&mut self, slot: usize, now: u32) {
        if slot < NSLOT {
            self.slots[slot].power_off_ms = Some(now);
        }
    }

    /// Starts an on-demand auto-tune sweep (gain/amplitude sweep on the current
    /// channel, then fallback channel scan only if all gain candidates are silent).
    pub fn start_auto_tune(&mut self, now: u32) -> bool {
        let any_used = self.slots.iter().any(|s| s.used);
        if self.auto_tune_active || !any_used {
            return false;
        }
        self.auto_tune_runs = self.auto_tune_runs.wrapping_add(1);
        self.auto_tune_orig_gain = self.rx_gain_pct;
        self.auto_tune_orig_amp = self.tx_amp;
        self.auto_tune_orig_agc = self.rx_agc;
        self.auto_tune_orig_channel = self.session_channel;

        // Scan the current channel first, then the known-good alternatives.
        let mut channels = [self.session_channel; AUTO_TUNE_CHANNELS.len()];
        let mut n = 1usize;
        for &ch in &AUTO_TUNE_CHANNELS {
            if ch != self.session_channel && n < channels.len() {
                channels[n] = ch;
                n += 1;
            }
        }
        self.auto_tune_channels = channels;

        for s in &mut self.slots {
            clear_relay_slot(s);
        }
        self.rx_agc = false;
        // First sweep gain/amplitude on the current channel (no channel churn);
        // only fall back to scanning other channels if every candidate is silent.
        self.auto_tune_phase = 1;
        self.auto_tune_idx = 0;
        self.auto_tune_best_idx = 0;
        self.auto_tune_best_replies = 0;
        self.auto_tune_best_channel = channels[0];
        self.auto_tune_base_ch_replies = 0;
        self.auto_tune_replies = 0;
        self.auto_tune_active = true;
        self.auto_tune_done = false;
        self.auto_tune_phase_start_ms = now;
        self.session_channel = channels[0];
        self.rx_gain_pct = DEFAULT_PUCK_RX_GAIN_PCT;
        self.tx_amp = DEFAULT_PUCK_TX_AMP;
        self.radio_cfg_dirty = true;
        true
    }

    /// Restores known-good local radio defaults once after a previously-live
    /// link has been down for 1.5 s, with a 15 s backoff.
    ///
    /// This deliberately does not scan channels or run a sweep: changing
    /// settings while the controller reconnects makes the link flap between
    /// connect and disconnect. Use [`Self::start_auto_tune`] for a full sweep.
    pub fn auto_retune_task(&mut self, now: u32) {
        if self.any_link_up(now) {
            self.link_down_since_ms = None;
            self.auto_retune_done_for_outage = false;
            self.link_was_live = true;
            return;
        }
        // Never sweep during initial cold-boot acquisition: only react after a
        // controller has actually replied since boot.
        if !self.link_was_live {
            return;
        }
        if !self.auto_retune_enabled || self.auto_tune_active || self.auto_retune_done_for_outage {
            return;
        }
        // Only react if at least one bond slot is populated.
        if !self.slots.iter().any(|s| s.used) {
            return;
        }
        let Some(since) = self.link_down_since_ms else {
            self.link_down_since_ms = Some(now);
            return;
        };
        if now.wrapping_sub(since) < 1_500 {
            return;
        }
        if self
            .last_auto_tune_ms
            .is_some_and(|t| now.wrapping_sub(t) < AUTO_RETUNE_BACKOFF_MS)
        {
            return;
        }
        self.auto_retune_done_for_outage = true;
        self.link_down_since_ms = None;
        self.last_auto_tune_ms = Some(now);
        // Non-disruptive recovery: restore the known-good local radio settings
        // on the current channel. Never scan channels or sweep gain/amplitude
        // automatically while recovering, because changing the session during
        // a reconnect makes the controller flap between connect and disconnect.
        if self.rx_gain_pct != DEFAULT_PUCK_RX_GAIN_PCT
            || self.tx_amp != DEFAULT_PUCK_TX_AMP
            || self.rx_agc != DEFAULT_PUCK_RX_AGC
        {
            self.rx_gain_pct = DEFAULT_PUCK_RX_GAIN_PCT;
            self.tx_amp = DEFAULT_PUCK_TX_AMP;
            self.rx_agc = DEFAULT_PUCK_RX_AGC;
            self.radio_cfg_dirty = true;
            self.dirty = true;
        }
    }

    /// Restores the radio settings saved before an auto-tune sweep.
    fn restore_auto_tune_orig(&mut self) {
        self.session_channel = self.auto_tune_orig_channel;
        self.rx_gain_pct = self.auto_tune_orig_gain;
        self.tx_amp = self.auto_tune_orig_amp;
        self.rx_agc = self.auto_tune_orig_agc;
        self.radio_cfg_dirty = true;
    }

    /// Marks the active sweep finished and keeps the best reply count for display.
    fn finish_auto_tune(&mut self) {
        self.auto_tune_replies = self.auto_tune_best_replies;
        self.auto_tune_active = false;
        self.auto_tune_done = true;
        self.auto_tune_idx = AUTO_TUNE_CANDIDATES.len() as u8;
    }

    /// Records the reply count for the current auto-tune dwell and advances to
    /// the next candidate, falls back to the channel scan, or finishes the sweep.
    ///
    /// Returns `true` while the sweep remains active afterwards.
    pub fn auto_tune_advance(&mut self, replies: u16, now: u32) -> bool {
        let phase = self.auto_tune_phase;
        let idx = self.auto_tune_idx;
        let total = if phase == 1 {
            AUTO_TUNE_CANDIDATES.len()
        } else {
            AUTO_TUNE_CHANNELS.len()
        };
        let next = usize::from(idx) + 1;
        self.auto_tune_replies = replies;
        if replies > self.auto_tune_best_replies {
            self.auto_tune_best_replies = replies;
            self.auto_tune_best_idx = idx;
            if phase == 0 {
                self.auto_tune_best_channel = self.auto_tune_channels[usize::from(idx)];
            }
        }
        if phase == 0 && idx == 1 {
            self.auto_tune_base_ch_replies = replies;
        }
        if next >= total {
            if phase == 1 {
                if self.auto_tune_best_replies > 0 {
                    // Current channel works: keep it and apply the winning gain/amp.
                    let best = AUTO_TUNE_CANDIDATES[usize::from(self.auto_tune_best_idx)];
                    self.rx_gain_pct = best.0;
                    self.tx_amp = best.1;
                    self.radio_cfg_dirty = true;
                    self.dirty = true;
                    self.finish_auto_tune();
                } else {
                    // No candidate answered on this channel: scan the alternative
                    // channels at the known-good 50% / 240 baseline.
                    self.auto_tune_phase = 0;
                    self.auto_tune_idx = 1;
                    self.auto_tune_best_idx = 0;
                    self.auto_tune_best_replies = 0;
                    self.auto_tune_replies = 0;
                    self.auto_tune_phase_start_ms = now;
                    self.session_channel = self.auto_tune_channels[1];
                    self.rx_gain_pct = DEFAULT_PUCK_RX_GAIN_PCT;
                    self.tx_amp = DEFAULT_PUCK_TX_AMP;
                    self.radio_cfg_dirty = true;
                }
            } else if self.auto_tune_best_replies == 0 {
                self.restore_auto_tune_orig();
                self.finish_auto_tune();
            } else {
                self.session_channel = self.auto_tune_best_channel;
                self.rx_gain_pct = DEFAULT_PUCK_RX_GAIN_PCT;
                self.tx_amp = DEFAULT_PUCK_TX_AMP;
                self.radio_cfg_dirty = true;
                self.dirty = true;
                self.finish_auto_tune();
            }
        } else {
            self.auto_tune_idx = next as u8;
            if phase == 1 {
                let cand = AUTO_TUNE_CANDIDATES[next];
                self.rx_gain_pct = cand.0;
                self.tx_amp = cand.1;
            } else {
                self.session_channel = self.auto_tune_channels[next];
                self.rx_gain_pct = DEFAULT_PUCK_RX_GAIN_PCT;
                self.tx_amp = DEFAULT_PUCK_TX_AMP;
            }
            self.radio_cfg_dirty = true;
            self.auto_tune_phase_start_ms = now;
        }
        self.auto_tune_active
    }

    /// Keeps raw accel + gyro enabled on live controllers while presenting as a `DualSense`.
    ///
    /// Steam can leave the controller's persisted IMU mode off, and it survives across pucks.
    /// The emulated `DualSense` path needs the raw RF IMU samples on connect and periodically
    /// thereafter by writing setting `48` (`SETTING_IMU_MODE`) to `0x18` (raw accel | raw gyro),
    /// matching `OpenPuck`'s `imuForceRaw` keepalive. The controller change-guards repeated
    /// same-value writes, so a 1 s keepalive is silent and robust against an initial missed frame.
    pub fn force_imu_task(&mut self, now: u32) {
        if self.auto_tune_active {
            return;
        }
        if self.mode != MODE_DUALSENSE && self.mode != MODE_SWITCH_PRO {
            return;
        }
        for slot in &mut self.slots {
            if !Self::slot_live(slot, now) {
                continue;
            }
            let due = slot
                .last_imu_ms
                .is_none_or(|t| now.wrapping_sub(t) >= IMU_KEEP_MS);
            if !due {
                continue;
            }
            slot.last_imu_ms = Some(now);
            Self::enqueue_raw_imu(slot);
        }
    }

    /// Disables the controller's autonomous trackpad keyboard/mouse and haptic layer in
    /// Xbox 360 and Switch Pro modes by holding setting `9` (`SETTING_LIZARD_MODE`) at 0.
    /// `OpenPuck` does this for Switch by default (`padHaptics = 0`) and documents that id9
    /// gates the whole autonomous pad layer, including trackpad ticks.
    pub fn pad_haptics_off_task(&mut self, now: u32) {
        if self.auto_tune_active {
            return;
        }
        if self.mode != MODE_XBOX360 && self.mode != MODE_SWITCH_PRO {
            return;
        }
        for slot in &mut self.slots {
            if !Self::slot_live(slot, now) {
                continue;
            }
            let due = slot
                .last_pad_off_ms
                .is_none_or(|t| now.wrapping_sub(t) >= 2_000);
            if !due {
                continue;
            }
            slot.last_pad_off_ms = Some(now);
            let mut msg = RelayMsg::empty();
            msg.rid = CMD_SET_SETTINGS;
            msg.len = 3;
            msg.data[0] = SETTING_LIZARD_MODE;
            msg.data[1] = 0x00;
            msg.data[2] = 0x00;
            relay_push(slot, msg);
        }
    }

    /// Arms the post-wake HID nudge on every bonded slot.
    pub fn wake_event(&mut self, now: u32) {
        for slot in &mut self.slots {
            if slot.used {
                slot.nudge_step = 1;
                slot.nudge_ms = now;
            }
        }
    }

    /// Handles a HID feature SET on `slot` (`rid == ReportId::Feature`).
    #[allow(clippy::too_many_lines)]
    pub fn handle_feature_set(&mut self, slot: usize, rid: u8, data: &[u8], now: u32) -> bool {
        if slot >= NSLOT {
            return false;
        }
        // Tolerate hosts/stack layers that include the report ID in the data stage.
        let d = if data.len() > 1 && data[0] == rid && (rid == 1 || rid == 2) {
            &data[1..]
        } else {
            data
        };
        if d.is_empty() {
            return true;
        }
        let cmd = d[0];
        let len = if d.len() > 1 { d[1] } else { 0 };
        let pl = if d.len() > 2 { &d[2..] } else { &[] };
        let pln = pl.len();

        // Lizard-mode setting write is treated as a Steam-presence heartbeat.
        if cmd == CMD_SET_SETTINGS {
            let mut off = 0usize;
            while off + 2 < pln && off <= usize::from(len) {
                let key = pl[off];
                let val = u16::from(pl[off + 1]) | (u16::from(pl[off + 2]) << 8);
                if key == SETTING_LIZARD_MODE && val == 0 {
                    self.stamp_steam(now);
                    break;
                }
                off += 3;
            }
        }

        // Power-off command: burst the "off!" feature frame for NO-ACK reliability.
        if rid == 1 && cmd == CMD_TURN_OFF {
            const OFF: [u8; 4] = [0x6f, 0x66, 0x66, 0x21];
            let mut msg = RelayMsg::empty();
            msg.rid = CMD_TURN_OFF;
            msg.len = 4;
            msg.data[..4].copy_from_slice(&OFF);
            for _ in 0..3 {
                self.relay_enqueue(slot, msg);
            }
            self.note_power_off(slot, now);
        }

        if rid == 1 && d.len() >= 2 {
            let relay_query = matches!(
                cmd,
                CMD_GET_DIGITAL_MAPPINGS
                    | CMD_GET_ATTRIBUTES
                    | CMD_GET_SETTINGS
                    | CMD_GET_SETTINGS_MAXS
                    | CMD_GET_SETTINGS_DEFAULTS
                    | CMD_GET_DEVICE_INFO
                    | CMD_GET_STRING_ATTRIBUTE
                    | CMD_GET_CHIP_ID
                    | CMD_READ_SETTING
                    | CMD_GET_SYSTEM_INFO
            );
            let local_answer = matches!(
                cmd,
                CMD_OBSERVED_PAIRING_RECORD
                    | CMD_BOND_STATUS
                    | CMD_ENABLE_PAIRING
                    | CMD_GET_WIRELESS_STATE
                    | CMD_LOCAL_A4
            );
            let mut query_armed = false;
            let relay_ok = Self::slot_live(&self.slots[slot], now) && !local_answer;
            if relay_ok {
                let rl = usize::from(len).min(pln).min(RELAY_MAXP);
                let mut msg = RelayMsg::empty();
                msg.rid = cmd;
                msg.len = rl as u8;
                msg.expect_reply = relay_query;
                msg.data[..rl].copy_from_slice(&pl[..rl]);
                self.relay_enqueue(slot, msg);
                if relay_query {
                    self.slots[slot].pending_query_cmd = cmd;
                    query_armed = true;
                }
            }
            if !query_armed {
                let s = &mut self.slots[slot];
                s.resp = [0; FEATURE_BODY_LEN];
                s.resp[0] = cmd;
                s.resp[1] = len;
                let n = pln.min(60);
                s.resp[2..2 + n].copy_from_slice(&pl[..n]);
                s.resp_len = FEATURE_BODY_LEN as u8;
            }
        }

        // Report ID 1 is relayed to the controller and does not run the local switch.
        if rid != 2 {
            return true;
        }

        // Custom remap configuration channel: [0xA4][len]["TCFG"][op]...
        if cmd == CMD_LOCAL_A4 && pln >= 5 && &pl[..4] == b"TCFG" {
            self.handle_remap_config(slot, pl, now);
            return true;
        }

        let device_id = self.device_id;
        let s = &mut self.slots[slot];
        s.resp = [0; FEATURE_BODY_LEN];
        s.resp_len = 0;
        match cmd {
            CMD_GET_ATTRIBUTES => {
                s.resp[0] = CMD_GET_ATTRIBUTES;
                s.resp[1] = ATTR83_PUCK.len() as u8;
                s.resp[2..2 + ATTR83_PUCK.len()].copy_from_slice(&ATTR83_PUCK);
                s.resp_len = FEATURE_BODY_LEN as u8;
            }
            CMD_GET_STRING_ATTRIBUTE => {
                let idx = if pln > 0 { pl[0] } else { 1 };
                s.resp[0] = CMD_GET_STRING_ATTRIBUTE;
                s.resp[1] = 0x14;
                s.resp[2] = idx;
                let (src, src_len): (&[u8], usize) = if idx == 0 || idx == 4 {
                    (&self.board, usize::from(self.board_len))
                } else if idx == 1 {
                    (&self.unit, usize::from(self.unit_len))
                } else if idx == 3 {
                    (IDENTITY_STRING, IDENTITY_STRING.len())
                } else {
                    (b"NA", 2)
                };
                let n = src_len.min(60);
                s.resp[3..3 + n].copy_from_slice(&src[..n]);
                s.resp_len = FEATURE_BODY_LEN as u8;
            }
            CMD_GET_WIRELESS_STATE => {
                let powered_off = Self::slot_powering_off(s, now);
                let connected = !powered_off && Self::slot_live(s, now);
                s.resp[0] = CMD_GET_WIRELESS_STATE;
                s.resp[1] = 0x01;
                s.resp[2] = if connected { 0x02 } else { 0x01 };
                s.resp_len = FEATURE_BODY_LEN as u8;
                self.stamp_steam(now);
            }
            CMD_ENABLE_PAIRING => {
                self.pairing = pln > 0 && pl[0] != 0;
                s.resp[0] = CMD_ENABLE_PAIRING;
                s.resp[1] = 0;
                s.resp_len = FEATURE_BODY_LEN as u8;
            }
            CMD_OBSERVED_PAIRING_RECORD => {
                if len >= 24 && pln >= 24 {
                    let mut rec = [0u8; 24];
                    rec.copy_from_slice(&pl[..24]);
                    s.hidq_head = 0;
                    s.hidq_tail = 0;
                    clear_relay_slot(s);
                    s.link_confirm_ms = None;
                    s.last_attempt_ms = None;
                    s.link_rssi_q16 = 0;
                    s.link_sat = 0;
                    s.rumble_on = false;
                    s.rumble_low = 0;
                    s.rumble_high = 0;
                    s.rumble_last_ms = 0;
                    s.last79_ms = None;
                    s.conn_edge_ms = 0;
                    s.disc_edge_ms = None;
                    s.last7b_ms = None;
                    s.last43_ms = None;
                    s.poll_pid = 0;
                    if Self::rec_empty(&rec) {
                        let was_used = s.used;
                        s.used = false;
                        s.rec = [0; 24];
                        s.session = SessionAddr {
                            base: [0; 4],
                            prefix: 0,
                        };
                        s.session_onair = [0; 5];
                        s.has_reply = false;
                        s.last_reply_ms = 0;
                        s.powered_off = false;
                        s.power_off_ms = None;
                        s.po_handled = None;
                        s.pending_query_cmd = 0;
                        s.usb_conn = false;
                        s.battery = 0;
                        s.battery_state = 0;
                        s.has_input = false;
                        s.last_input = PuckInput::default();
                        s.last_input_ms = None;
                        s.last_input_hid_us = 0;
                        s.input_q_head = 0;
                        s.input_q_tail = 0;
                        s.ts47_valid = false;
                        s.gyro_cal = GyroCalibration::new();
                        s.last_imu_ms = None;
                        s.last_pad_off_ms = None;
                        s.chord_want = 0xFF;
                        s.chord_count = 0;
                        if was_used {
                            clear_relay_slot(s);
                        }
                    } else {
                        let was_used = s.used;
                        let bond = BondRecord::from_bytes(&rec);
                        let session = derive_session_addr(&bond, device_id);
                        s.rec = rec;
                        s.used = true;
                        s.session = session;
                        s.session_onair = onair_addr(session.base, session.prefix);
                        s.has_reply = false;
                        s.last_reply_ms = 0;
                        s.powered_off = false;
                        s.power_off_ms = None;
                        s.po_handled = None;
                        s.pending_query_cmd = 0;
                        s.usb_conn = false;
                        s.last_input_rid = 0;
                        s.last_seq = 0;
                        s.last_body_len = 0;
                        s.steam_was_down = false;
                        s.chord_want = 0xFF;
                        s.chord_count = 0;
                        s.has_input = false;
                        s.last_input = PuckInput::default();
                        s.last_input_ms = None;
                        s.last_input_hid_us = 0;
                        s.input_q_head = 0;
                        s.input_q_tail = 0;
                        s.ts47_tick = 0;
                        s.ts47_us = 0;
                        s.ts47_valid = false;
                        s.gyro_cal = GyroCalibration::new();
                        s.last_imu_ms = None;
                        s.last_pad_off_ms = None;
                        s.battery = 0;
                        s.battery_state = 0;
                        s.link_rssi = 0;
                        if !was_used {
                            clear_relay_slot(s);
                        }
                    }
                    self.dirty = true;
                }
                s.resp[0] = CMD_OBSERVED_PAIRING_RECORD;
                s.resp[1] = 0;
                s.resp_len = FEATURE_BODY_LEN as u8;
            }
            CMD_BOND_STATUS => {
                s.resp[0] = CMD_BOND_STATUS;
                s.resp[1] = 0x18;
                if s.used {
                    s.resp[2..26].copy_from_slice(&s.rec);
                }
                s.resp_len = FEATURE_BODY_LEN as u8;
            }
            _ => {
                s.resp[0] = cmd;
                s.resp[1] = len;
                let n = pln.min(60);
                s.resp[2..2 + n].copy_from_slice(&pl[..n]);
                s.resp_len = FEATURE_BODY_LEN as u8;
            }
        }
        true
    }

    #[allow(clippy::too_many_lines)]
    fn handle_remap_config(&mut self, slot: usize, payload: &[u8], now: u32) {
        let op = payload[4];
        let mut resp = [0u8; FEATURE_BODY_LEN];
        resp[0] = CMD_LOCAL_A4;
        resp[2..6].copy_from_slice(b"TCFG");
        resp[6] = op;
        let mut status = 0u8;
        let mut plen = 6usize;
        match op {
            // SET ONE: [mode][back][target]
            0x01 => {
                if payload.len() >= 8 {
                    let mode = usize::from(payload[5]);
                    let back = usize::from(payload[6]);
                    let target = payload[7];
                    if mode < 4 && back < 4 && target <= 20 {
                        self.remap[mode][back] = target;
                        self.dirty = true;
                    } else {
                        status = 1;
                    }
                } else {
                    status = 1;
                }
                resp[7] = status;
            }
            // GET ALL: 4 modes x 4 back buttons
            0x02 => {
                resp[7] = 0;
                let mut k = 0usize;
                for mode in &self.remap {
                    for &t in mode {
                        resp[8 + k] = t;
                        k += 1;
                    }
                }
                plen = 4 + 1 + 1 + 16;
            }
            // RESET ALL to defaults
            0x03 => {
                self.remap = [REMAP_DEFAULT; 4];
                self.dirty = true;
                resp[7] = 0;
            }
            // SET ALL: 16 mapping bytes
            0x04 => {
                if payload.len() >= 21 && payload[5..21].iter().all(|&t| t <= 20) {
                    for (i, &t) in payload[5..21].iter().enumerate() {
                        self.remap[i / 4][i % 4] = t;
                    }
                    self.dirty = true;
                } else {
                    status = 1;
                }
                resp[7] = status;
            }
            // SET RX gain percentage
            0x05 => {
                if payload.len() >= 6 {
                    let pct = payload[5].min(100);
                    self.rx_gain_pct = pct;
                    self.radio_cfg_dirty = true;
                    self.dirty = true;
                } else {
                    status = 1;
                }
                resp[7] = status;
                resp[8] = self.rx_gain_pct;
                plen = 7;
            }
            // GET RX gain percentage
            0x06 => {
                resp[7] = 0;
                resp[8] = self.rx_gain_pct;
                plen = 7;
            }
            // SET TX DAC amplitude (1..=511)
            0x07 => {
                if payload.len() >= 7 {
                    let raw = u16::from_le_bytes([payload[5], payload[6]]);
                    if (1..=511).contains(&raw) {
                        self.tx_amp = raw;
                        self.radio_cfg_dirty = true;
                        self.dirty = true;
                    } else {
                        status = 1;
                    }
                } else {
                    status = 1;
                }
                resp[7] = status;
                resp[8..10].copy_from_slice(&self.tx_amp.to_le_bytes());
                plen = 9;
            }
            // GET TX DAC amplitude
            0x08 => {
                resp[7] = 0;
                resp[8..10].copy_from_slice(&self.tx_amp.to_le_bytes());
                plen = 9;
            }
            // START auto-tune sweep
            0x09 => {
                if !self.start_auto_tune(now) {
                    status = 1;
                }
                resp[7] = status;
                resp[8] = u8::from(self.auto_tune_active);
                plen = 7;
            }
            // GET auto-tune status/progress
            0x0A => {
                resp[7] = 0;
                resp[8] = if self.auto_tune_active {
                    1
                } else if self.auto_tune_done {
                    2
                } else {
                    0
                };
                let total = AUTO_TUNE_CANDIDATES.len() + AUTO_TUNE_CHANNELS.len() - 1;
                let progress = if self.auto_tune_phase == 1 {
                    usize::from(self.auto_tune_idx)
                } else {
                    AUTO_TUNE_CANDIDATES.len() + usize::from(self.auto_tune_idx.saturating_sub(1))
                };
                resp[9] = progress.min(total.saturating_sub(1)) as u8;
                resp[10] = total as u8;
                resp[11] = self.rx_gain_pct;
                resp[12..14].copy_from_slice(&self.tx_amp.to_le_bytes());
                resp[14..16].copy_from_slice(&self.auto_tune_replies.to_le_bytes());
                plen = 14;
            }
            // SET automatic re-tune on link loss
            0x0B => {
                if payload.len() >= 6 {
                    self.auto_retune_enabled = payload[5] != 0;
                    self.dirty = true;
                } else {
                    status = 1;
                }
                resp[7] = status;
                resp[8] = u8::from(self.auto_retune_enabled);
                plen = 8;
            }
            // GET automatic re-tune setting
            0x0C => {
                resp[7] = 0;
                resp[8] = u8::from(self.auto_retune_enabled);
                plen = 8;
            }
            // SET hardware RX AGC
            0x0D => {
                if payload.len() >= 6 {
                    self.rx_agc = payload[5] != 0;
                    self.radio_cfg_dirty = true;
                    self.dirty = true;
                } else {
                    status = 1;
                }
                resp[7] = status;
                resp[8] = u8::from(self.rx_agc);
                plen = 8;
            }
            // GET hardware RX AGC
            0x0E => {
                resp[7] = 0;
                resp[8] = u8::from(self.rx_agc);
                plen = 8;
            }
            // SET session RF channel (2..=80 maps to 2402..=2480 MHz)
            0x0F => {
                if payload.len() >= 6 && (2..=80).contains(&payload[5]) {
                    self.session_channel = payload[5];
                    self.dirty = true;
                } else {
                    status = 1;
                }
                resp[7] = status;
                resp[8] = self.session_channel;
                plen = 8;
            }
            // GET session RF channel
            0x10 => {
                resp[7] = 0;
                resp[8] = self.session_channel;
                plen = 8;
            }
            // SET poll period in microseconds (1000..=5000)
            0x11 => {
                if payload.len() >= 7 {
                    let raw = u16::from_le_bytes([payload[5], payload[6]]);
                    if (MIN_POLL_PERIOD_US..=MAX_POLL_PERIOD_US).contains(&raw) {
                        self.poll_period_us = raw;
                        self.dirty = true;
                    } else {
                        status = 1;
                    }
                } else {
                    status = 1;
                }
                resp[7] = status;
                resp[8..10].copy_from_slice(&self.poll_period_us.to_le_bytes());
                plen = 10;
            }
            // GET poll period
            0x12 => {
                resp[7] = 0;
                resp[8..10].copy_from_slice(&self.poll_period_us.to_le_bytes());
                plen = 10;
            }
            // SET USB presentation mode (reboots to apply)
            0x13 => {
                if payload.len() >= 6 && payload[5] <= MODE_SWITCH_PRO {
                    if payload[5] != self.mode {
                        self.mode_switch_to = Some(payload[5]);
                        self.dirty = true;
                    }
                } else {
                    status = 1;
                }
                resp[7] = status;
                resp[8] = self.mode_switch_to.unwrap_or(self.mode);
                plen = 8;
            }
            // GET selected USB presentation mode
            0x14 => {
                resp[7] = 0;
                resp[8] = self.mode_switch_to.unwrap_or(self.mode);
                plen = 8;
            }
            // RESET radio settings to safe defaults
            0x15 => {
                self.rx_gain_pct = DEFAULT_PUCK_RX_GAIN_PCT;
                self.tx_amp = DEFAULT_PUCK_TX_AMP;
                self.rx_agc = DEFAULT_PUCK_RX_AGC;
                self.session_channel = DEFAULT_SESSION_CHANNEL;
                self.poll_period_us = DEFAULT_POLL_PERIOD_US;
                self.auto_retune_enabled = true;
                self.rssi_offset_db = DEFAULT_RSSI_OFFSET_DB;
                self.adaptive_poll = DEFAULT_ADAPTIVE_POLL;
                self.radio_cfg_dirty = true;
                self.dirty = true;
                resp[7] = 0;
                resp[8] = 1;
                plen = 8;
            }
            // GET live diagnostics/status (fixed 55-byte record)
            0x16 => {
                resp[7] = 0;
                let data = self.status_data(now);
                resp[8..8 + STATUS_DATA_LEN].copy_from_slice(&data);
                plen = 6 + STATUS_DATA_LEN;
            }
            // GET bond slot info: [TCFG][0x17][slot]
            0x17 => {
                if payload.len() >= 6 {
                    let idx = usize::from(payload[5]);
                    if idx < NSLOT {
                        let s = &self.slots[idx];
                        let mut flags = 0u8;
                        if s.used {
                            flags |= 1;
                        }
                        if s.has_reply {
                            flags |= 2;
                        }
                        if Self::slot_live(s, now) {
                            flags |= 4;
                        }
                        if s.powered_off {
                            flags |= 8;
                        }
                        resp[7] = 0;
                        resp[8] = idx as u8;
                        resp[9] = flags;
                        resp[10] = s.battery_state;
                        resp[11] = s.battery;
                        resp[12] = s.link_rssi;
                        resp[13] = self.slot_reported_dbm(idx) as u8;
                        resp[14..14 + 24].copy_from_slice(&s.rec);
                        plen = 6 + BOND_INFO_LEN;
                    } else {
                        status = 1;
                        resp[7] = status;
                    }
                } else {
                    status = 1;
                    resp[7] = status;
                }
            }
            // CLEAR one bond slot: [TCFG][0x18][slot]
            0x18 => {
                if payload.len() >= 6 {
                    let idx = usize::from(payload[5]);
                    if idx < NSLOT {
                        self.set_bond(idx, [0; 24]);
                        let mut used = 0u8;
                        for (i, s) in self.slots.iter().enumerate() {
                            if s.used {
                                used |= 1 << i;
                            }
                        }
                        resp[7] = 0;
                        resp[8] = used;
                        plen = 7;
                    } else {
                        status = 1;
                        resp[7] = status;
                    }
                } else {
                    status = 1;
                    resp[7] = status;
                }
            }
            // CLEAR all bond slots
            0x19 => {
                for i in 0..NSLOT {
                    self.set_bond(i, [0; 24]);
                }
                resp[7] = 0;
                resp[8] = 0;
                plen = 7;
            }
            // SET RSSI calibration offset in dB (0..=60)
            0x1A => {
                if payload.len() >= 6 && payload[5] <= MAX_RSSI_OFFSET_DB {
                    self.rssi_offset_db = payload[5];
                    self.dirty = true;
                    resp[7] = 0;
                    resp[8] = self.rssi_offset_db;
                    plen = 7;
                } else {
                    status = 1;
                    resp[7] = status;
                }
            }
            // GET RSSI calibration offset in dB
            0x1B => {
                resp[7] = 0;
                resp[8] = self.rssi_offset_db;
                plen = 7;
            }
            // SET adaptive polling (0/1)
            0x1C => {
                if payload.len() >= 6 {
                    self.adaptive_poll = payload[5] != 0;
                    self.dirty = true;
                    resp[7] = 0;
                    resp[8] = u8::from(self.adaptive_poll);
                    plen = 7;
                } else {
                    status = 1;
                    resp[7] = status;
                }
            }
            // GET adaptive polling (0/1)
            0x1D => {
                resp[7] = 0;
                resp[8] = u8::from(self.adaptive_poll);
                plen = 7;
            }
            // GET extended link diagnostics (16 bytes)
            0x1E => {
                resp[7] = 0;
                let act = self.active_slot(now);
                let mut d = [0u8; 16];
                d[0..2].copy_from_slice(&self.raw_rssi_dbm.to_le_bytes());
                d[2..4].copy_from_slice(&self.raw_rssi_avg_dbm.to_le_bytes());
                d[4] = u8::from(self.raw_rssi_seen);
                d[5] = 0;
                d[6] = u8::from(self.tx_boost);
                d[7] = u8::from(self.link_backoff);
                d[8] = self.link_health_pct;
                d[9] = self.rx_gain_pct;
                d[10..12].copy_from_slice(&self.tx_amp.to_le_bytes());
                d[12] = self.slots[act].link_rssi;
                d[13] = self.slots[act].link_sat;
                resp[8..8 + 16].copy_from_slice(&d);
                plen = 6 + 16;
            }
            _ => {
                status = 2;
                resp[7] = status;
            }
        }
        resp[1] = plen as u8;
        let s = &mut self.slots[slot];
        s.resp = resp;
        s.resp_len = FEATURE_BODY_LEN as u8;
    }

    /// Handles a HID feature GET, writing `[report_id][body...]` into `buf`.
    pub fn handle_feature_get(&self, slot: usize, rid: u8, buf: &mut [u8]) -> Option<usize> {
        if slot >= NSLOT || buf.is_empty() {
            return None;
        }
        let s = &self.slots[slot];
        // Stall while a relayed query is waiting for the controller's tag-4 answer.
        if rid == 1 && s.pending_query_cmd != 0 && buf.len() > 1 {
            return None;
        }
        let body_len = if s.resp_len != 0 {
            usize::from(s.resp_len)
        } else {
            FEATURE_BODY_LEN
        };
        let max_body = buf.len().saturating_sub(1);
        let n = body_len.min(max_body);
        buf[0] = rid;
        buf[1..=n].copy_from_slice(&s.resp[..n]);
        Some(1 + n)
    }

    /// Handles a HID OUTPUT report (`0x80..=0x89`).
    pub fn handle_output_set(&mut self, slot: usize, rid: u8, data: &[u8], now: u32) -> bool {
        if slot >= NSLOT {
            return false;
        }
        let declared = output_body_len(rid);
        let d = if declared != 0 && data.len() == declared + 1 && data[0] == rid {
            &data[1..]
        } else {
            data
        };
        if (OUT_HAPTIC_RUMBLE..=OUT_CONFIG_89).contains(&rid) {
            self.stamp_steam(now);
        }
        if (OUT_HAPTIC_RUMBLE..=OUT_HAPTIC_UNNAMED).contains(&rid)
            && !d.is_empty()
            && Self::slot_live(&self.slots[slot], now)
            && !self.post_resume_muted(now)
        {
            let n = d.len().min(RELAY_MAXP);
            let mut msg = RelayMsg::empty();
            msg.rid = rid;
            msg.len = n as u8;
            msg.is_haptic = true;
            msg.data[..n].copy_from_slice(&d[..n]);
            self.relay_enqueue(slot, msg);
        }
        true
    }

    /// Builds one translated-rumble `0x80` payload.
    fn rumble_payload(on: bool, low: u16, high: u16) -> [u8; 9] {
        let intensity = low.max(high);
        let mut p = [0u8; 9];
        p[0] = if on { 0x04 } else { 0x00 };
        p[1..3].copy_from_slice(&intensity.to_le_bytes());
        p[3..5].copy_from_slice(&low.to_le_bytes());
        p[6..8].copy_from_slice(&high.to_le_bytes());
        p
    }

    /// Enqueues a short stop burst for `slot`'s `0x80` haptic relay.
    fn queue_rumble_stop(&mut self, slot: usize) {
        let p = Self::rumble_payload(false, 0, 0);
        for _ in 0..RUMBLE_STOP_REPS {
            let mut msg = RelayMsg::empty();
            msg.rid = OUT_HAPTIC_RUMBLE;
            msg.len = 9;
            msg.is_haptic = true;
            msg.data[..9].copy_from_slice(&p);
            self.relay_enqueue(slot, msg);
        }
    }

    /// Relays a host rumble request to the active controller's `0x80` haptic path.
    ///
    /// The RF relay is NO-ACK, and a short host pulse (Steam's "identify
    /// controller" ping) has no follow-up stream to repair a lost frame. Every
    /// off→on and on→off transition is therefore queued as a short burst of
    /// identical frames over successive poll cycles; an unchanged active stream
    /// is throttled to one refresh per [`RUMBLE_REFRESH_MS`].
    fn relay_rumble_levels(&mut self, slot: usize, low: u16, high: u16, now: u32) {
        if slot >= NSLOT || self.post_resume_muted(now) {
            return;
        }
        {
            let s = &self.slots[slot];
            if !s.used || !s.has_reply || s.powered_off {
                return;
            }
        }
        let low = (u32::from(low) * 2).min(0xFFFF) as u16;
        let high = (u32::from(high) * 2).min(0xFFFF) as u16;
        let on = low != 0 || high != 0;
        let reps = {
            let s = &self.slots[slot];
            if on {
                if !s.rumble_on {
                    RUMBLE_ON_REPS
                } else if low != s.rumble_low || high != s.rumble_high {
                    2
                } else {
                    u8::from(now.wrapping_sub(s.rumble_last_ms) >= RUMBLE_REFRESH_MS)
                }
            } else if s.rumble_on {
                RUMBLE_STOP_REPS
            } else {
                0
            }
        };
        if reps == 0 {
            return;
        }
        let p = Self::rumble_payload(on, low, high);
        for _ in 0..reps {
            let mut msg = RelayMsg::empty();
            msg.rid = OUT_HAPTIC_RUMBLE;
            msg.len = 9;
            msg.is_haptic = true;
            msg.data[..9].copy_from_slice(&p);
            self.relay_enqueue(slot, msg);
        }
        let s = &mut self.slots[slot];
        s.rumble_on = on;
        s.rumble_low = if on { low } else { 0 };
        s.rumble_high = if on { high } else { 0 };
        s.rumble_last_ms = now;
    }

    /// Stops a latched translated rumble after the host stops refreshing it.
    pub fn rumble_watchdog_task(&mut self, now: u32) {
        for slot in 0..NSLOT {
            let stale = self.slots[slot].rumble_on
                && now.wrapping_sub(self.slots[slot].rumble_last_ms) > RUMBLE_WATCHDOG_MS;
            if stale {
                self.slots[slot].rumble_on = false;
                self.slots[slot].rumble_low = 0;
                self.slots[slot].rumble_high = 0;
                self.slots[slot].rumble_last_ms = now;
                self.switch.reset_rumble();
                self.queue_rumble_stop(slot);
            }
        }
    }

    /// Handles a `DualSense` output report (`0x02`) by mapping rumble to the
    /// Steam Controller haptic relay (`0x80`).
    pub fn handle_dualsense_output(&mut self, slot: usize, data: &[u8], now: u32) {
        let data = if data.len() > 47 && data[0] == 0x02 {
            &data[1..]
        } else {
            data
        };
        if slot >= NSLOT || data.len() < 4 || !self.slots[slot].used {
            return;
        }
        let low = u32::from(data[3]) * 257;
        let high = u32::from(data[2]) * 257;
        self.relay_rumble_levels(slot, low as u16, high as u16, now);
    }

    /// Handles an 8-byte Xbox 360 `XInput` rumble report.
    pub fn handle_xinput_rumble(&mut self, slot: usize, data: &[u8], now: u32) {
        if let Some((left, right)) = crate::xinput::decode_rumble(data) {
            let low = u16::from(left) * 257;
            let high = u16::from(right) * 257;
            self.relay_rumble_levels(slot, low, high, now);
        }
    }

    /// Handles a Switch Pro output report (`0x80`/`0x01`/`0x10`).
    pub fn handle_switch_output(&mut self, slot: usize, rid: u8, body: &[u8]) {
        if slot >= NSLOT {
            return;
        }
        let input = self.slots[slot].last_input;
        let battery_pct = if self.slots[slot].battery == 0 {
            100
        } else {
            self.slots[slot].battery
        };
        let battery_state = self.slots[slot].battery_state;
        let remap = self.remap[usize::from(MODE_SWITCH_PRO)];
        let now = self.now_ms;
        let (rumble, cal_dirty) =
            self.switch
                .handle_output(rid, body, &input, remap, battery_pct, battery_state);
        if let Some((lo, hi)) = rumble {
            self.relay_rumble_levels(slot, lo, hi, now);
        }
        if cal_dirty {
            self.switch_cal_dirty_ms = Some(now);
        }
    }

    /// Debounces Switch SPI calibration writes before marking the flash state dirty.
    pub fn switch_cal_task(&mut self, now: u32) {
        if let Some(t) = self.switch_cal_dirty_ms
            && now.wrapping_sub(t) >= 300
        {
            self.switch_cal_dirty_ms = None;
            self.dirty = true;
        }
    }

    /// Forwards a fresh input report (`0x42`/`0x45`/`0x47`) to the host.
    pub fn on_report45(&mut self, slot: usize, report: &[u8], fresh: bool) {
        if !self.steam_host
            || slot >= NSLOT
            || self.suspended
            || self.post_resume_muted(self.now_ms)
        {
            return;
        }
        if !self.slots[slot].used || report.len() < 2 || !fresh {
            return;
        }
        let rid = report[0];
        let maxb = if rid == 0x42 { 53 } else { 45 };
        let blen = (report.len() - 1).min(maxb);
        if blen < 1 {
            return;
        }
        let s = &mut self.slots[slot];
        // Content dedup: compare the report body after the sequence byte.
        if blen >= 2 {
            let clen = blen - 1;
            let same =
                usize::from(s.last_body_len) == clen && s.last_body[..clen] == report[2..2 + clen];
            if same {
                return;
            }
            s.last_body[..clen].copy_from_slice(&report[2..2 + clen]);
            s.last_body_len = clen as u8;
        }
        hid_push(s, rid, &report[1..=blen]);
    }

    /// Forwards a controller status report (`0x43`/`0x44`) verbatim.
    pub fn on_aux_report(&mut self, slot: usize, rid: u8, body: &[u8]) {
        if !self.steam_host
            || slot >= NSLOT
            || self.suspended
            || self.post_resume_muted(self.now_ms)
            || !self.slots[slot].used
            || !self.configured
        {
            return;
        }
        hid_push(&mut self.slots[slot], rid, body);
    }

    /// Handles a decoded controller reply payload (`0xF1`/`0xF2`/`0xF3`).
    pub fn process_reply(
        &mut self,
        slot: usize,
        payload: &[u8],
        now: u32,
        rssi_mag: Option<u8>,
    ) -> bool {
        if slot >= NSLOT {
            return false;
        }
        self.now_ms = now;
        let Some(&rtype) = payload.first() else {
            return false;
        };
        if rtype < 0xF0 {
            return false;
        }
        let first = {
            let s = &mut self.slots[slot];
            let first = !s.has_reply || now.wrapping_sub(s.last_reply_ms) > RECONNECT_GAP_MS;
            s.powered_off = rtype == 0xF2;
            s.last_reply_ms = now;
            s.has_reply = true;
            if let Some(rs) = rssi_mag
                && rs != 0
            {
                let w = RSSI_EWMA_SAMPLES as i32;
                let target = i32::from(rs) << 16;
                if s.link_rssi == 0 {
                    s.link_rssi_q16 = target;
                } else {
                    s.link_rssi_q16 += (target - s.link_rssi_q16) / w;
                }
                s.link_rssi = ((s.link_rssi_q16 + (1 << 15)) >> 16).clamp(0, 127) as u8;
            }
            first
        };
        self.link_was_live = true;
        if rtype == 0xF2 {
            let mut others = false;
            for (i, other) in self.slots.iter().enumerate() {
                if i != slot && Self::slot_live(other, now) {
                    others = true;
                }
            }
            if !others {
                self.conn_cooldown_ms = Some(now);
            }
        }
        if first {
            self.haptic_on_reconnect(slot, now);
        }
        if rtype == 0xF1 {
            self.walk_f1(slot, payload, now);
        }
        true
    }

    /// Queues the raw-IMU setting write (`0x87` setting `48` = `0x18`) for `slot`.
    fn enqueue_raw_imu(slot: &mut Slot) {
        slot.imu_writes = slot.imu_writes.wrapping_add(1);
        let mut msg = RelayMsg::empty();
        msg.rid = CMD_SET_SETTINGS;
        msg.len = 3;
        msg.data[0] = 48; // SETTING_IMU_MODE
        msg.data[1] = 0x18; // SEND_RAW_ACCEL | SEND_RAW_GYRO
        msg.data[2] = 0x00;
        relay_push(slot, msg);
    }

    /// Scrubs queued haptic ON frames after a controller reconnects and stops
    /// any translated rumble that may have been latched before the reconnect.
    fn haptic_on_reconnect(&mut self, slot: usize, now: u32) {
        if self.mode == MODE_DUALSENSE || self.mode == MODE_SWITCH_PRO {
            Self::enqueue_raw_imu(&mut self.slots[slot]);
            self.slots[slot].last_imu_ms = Some(now);
        }
        let was_rumble_on = self.slots[slot].rumble_on;
        if was_rumble_on {
            self.switch.reset_rumble();
        }
        let s = &mut self.slots[slot];
        let mut i = s.rq_tail;
        let mut guard = 0usize;
        while i != s.rq_head && guard < RELAY_QLEN {
            let m = &mut s.rq[usize::from(i)];
            if m.rid == 0x82 {
                let n = usize::from(m.len);
                let on = n > 2 && m.data[2..n].iter().any(|&b| b != 0);
                if on {
                    m.rid = 0;
                }
            }
            if m.rid == OUT_HAPTIC_RUMBLE {
                let n = usize::from(m.len);
                if m.data[..n].iter().any(|&b| b != 0) {
                    m.rid = 0;
                }
            }
            i = ((usize::from(i) + 1) % RELAY_QLEN) as u8;
            guard += 1;
        }
        self.slots[slot].rumble_on = false;
        self.slots[slot].rumble_low = 0;
        self.slots[slot].rumble_high = 0;
        if was_rumble_on {
            self.queue_rumble_stop(slot);
        }
    }

    /// Walks the TLVs of an `0xF1` reply payload.
    fn walk_f1(&mut self, slot: usize, payload: &[u8], now: u32) {
        let end = payload.len();
        let mut idx = 1usize;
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
                6 => {
                    if let Some(&rid) = value.first() {
                        let is_input = ((rid == 0x45 || rid == 0x42) && value.len() >= 28)
                            || (rid == 0x47 && value.len() == 46);
                        if is_input {
                            self.handle_input_report(slot, value, now);
                        } else if (rid == 0x43 || rid == 0x44) && value.len() >= 2 {
                            if slot < NSLOT && rid == 0x43 && value.len() >= 3 {
                                let s = &mut self.slots[slot];
                                s.battery_state = value[1];
                                s.battery = value[2];
                            }
                            self.on_aux_report(slot, rid, &value[1..]);
                        }
                    }
                }
                4 => {
                    self.handle_bulk_answer(slot, value);
                }
                _ => {}
            }
            idx = value_end;
        }
    }

    /// Handles a controller tag-4 query answer `[echoed cmd][len][payload...]`.
    fn handle_bulk_answer(&mut self, slot: usize, rec: &[u8]) {
        if slot >= NSLOT || rec.len() < 2 {
            return;
        }
        let cmd = rec[0];
        let len = usize::from(rec[1]);
        let s = &mut self.slots[slot];
        if cmd == 0 || 2 + len > rec.len() || len > 61 || s.pending_query_cmd != cmd {
            return;
        }
        s.resp[0] = cmd;
        s.resp[1] = rec[1];
        s.resp[2..2 + len].copy_from_slice(&rec[2..2 + len]);
        s.resp_len = FEATURE_BODY_LEN as u8;
        s.pending_query_cmd = 0;
    }

    /// Handles a decoded input report and its sequence/freshness/Steam-button edge.
    #[allow(clippy::too_many_lines)]
    fn handle_input_report(&mut self, slot: usize, report: &[u8], now: u32) {
        if slot >= NSLOT {
            return;
        }
        let fresh = {
            let s = &mut self.slots[slot];
            let fresh = report[0] != s.last_input_rid || report[1] != s.last_seq;
            if fresh {
                s.last_input_rid = report[0];
                s.last_seq = report[1];
            }
            fresh
        };
        let Some(mut input) = parse_report(report) else {
            return;
        };

        // Keep the latest full input sample for the DualSense presentation.
        if report.len() >= 46 {
            if report[0] == 0x47 {
                let tick = u16::from_le_bytes([report[32], report[33]]);
                let s = &mut self.slots[slot];
                if s.ts47_valid {
                    let delta = tick.wrapping_sub(s.ts47_tick);
                    s.ts47_us = s.ts47_us.wrapping_add(u32::from(delta) * 32);
                } else {
                    s.ts47_valid = true;
                    s.ts47_us = u32::from(tick) * 32;
                }
                s.ts47_tick = tick;
                input.imu_timestamp_us = s.ts47_us;
            } else {
                let s = &mut self.slots[slot];
                s.ts47_valid = false;
                s.ts47_tick = 0;
                s.ts47_us = 0;
            }
        } else {
            // Preserve the last good IMU sample when a short report omits the tail.
            let s = &self.slots[slot];
            input.ax = s.last_input.ax;
            input.ay = s.last_input.ay;
            input.az = s.last_input.az;
            input.gx = s.last_input.gx;
            input.gy = s.last_input.gy;
            input.gz = s.last_input.gz;
            input.imu_timestamp_us = s.last_input.imu_timestamp_us;
        }

        let buttons = input.buttons;
        let mut just_calibrated = false;
        {
            let s = &mut self.slots[slot];
            if fresh && (self.mode == MODE_DUALSENSE || self.mode == MODE_SWITCH_PRO) {
                just_calibrated = s.gyro_cal.observe(&input);
            }
            s.last_input = input;
            s.last_input_ms = Some(now);
            s.has_input = true;
            if fresh && self.mode == MODE_DUALSENSE {
                let head = usize::from(s.input_q_head);
                let next = (head + 1) % INPUT_QLEN;
                if next == usize::from(s.input_q_tail) {
                    s.input_q_tail = ((usize::from(s.input_q_tail) + 1) % INPUT_QLEN) as u8;
                }
                s.input_q[head] = InputSample {
                    input,
                    raw_ts: input.imu_timestamp_us,
                };
                s.input_q_head = next as u8;
            }
        }
        if just_calibrated {
            self.dirty = true;
        }
        if fresh {
            self.input_pending = true;
        }

        if fresh {
            // Mode-switch chords: back-4 + A = Steam puck, back-4 + B = Switch Pro,
            // back-4 + X = Xbox 360, back-4 + Y = DualSense.
            // Require 12 fresh reports (~48 ms at 250 Hz) to debounce.
            let want = if (buttons & TB_BACK4) == TB_BACK4 {
                if buttons & 0x1 != 0 {
                    Some(MODE_STEAM)
                } else if buttons & 0x2 != 0 {
                    Some(MODE_SWITCH_PRO)
                } else if buttons & 0x4 != 0 {
                    Some(MODE_XBOX360)
                } else if buttons & 0x8 != 0 {
                    Some(MODE_DUALSENSE)
                } else {
                    None
                }
            } else {
                None
            };
            let current_mode = self.mode;
            let mut switch_to = None;
            {
                let s = &mut self.slots[slot];
                match want {
                    Some(w) if w != current_mode => {
                        if s.chord_want == w {
                            s.chord_count = s.chord_count.saturating_add(1);
                        } else {
                            s.chord_want = w;
                            s.chord_count = 1;
                        }
                        if s.chord_count >= 12 {
                            s.chord_count = 0;
                            switch_to = Some(w);
                        }
                    }
                    _ => {
                        s.chord_want = 0xFF;
                        s.chord_count = 0;
                    }
                }
            }
            if let Some(w) = switch_to {
                self.mode_switch_to = Some(w);
                self.dirty = true;
            }

            // Remote wakeup on Steam button short press while USB is suspended.
            let steam_now = (buttons & TB_STEAM) != 0;
            let suspended = self.suspended;
            let wake = {
                let s = &mut self.slots[slot];
                if steam_now && !s.steam_was_down {
                    s.steam_down_ms = now;
                }
                let wake = !steam_now
                    && s.steam_was_down
                    && now.wrapping_sub(s.steam_down_ms) < 1000
                    && suspended;
                s.steam_was_down = steam_now;
                wake
            };
            if wake {
                self.wake_requested = true;
                self.wake_event(now);
            }
        }
        self.on_report45(slot, report, fresh);
    }

    /// Updates link-liveness edges, wake requests, and neutral input on link drop.
    pub fn update_link_edges(&mut self, now: u32) {
        self.now_ms = now;
        let rf_conn = self.any_link_up(now);
        if rf_conn && !self.was_rf_conn && self.suspended {
            self.wake_requested = true;
            self.wake_event(now);
        }
        self.was_rf_conn = rf_conn;

        for s in 0..NSLOT {
            let up = Self::slot_live(&self.slots[s], now);
            if up && !self.was_up[s] {
                self.link_up_edges = self.link_up_edges.wrapping_add(1);
            }
            if self.was_up[s] && !up {
                self.link_down_edges = self.link_down_edges.wrapping_add(1);
                self.slots[s].last_input_rid = 0;
                self.slots[s].last_seq = 0;
                self.slots[s].has_input = false;
                self.slots[s].last_input = PuckInput::default();
                self.slots[s].last_input_ms = None;
                self.slots[s].input_q_head = 0;
                self.slots[s].input_q_tail = 0;
                self.slots[s].ts47_valid = false;
                self.input_pending = true;
                let mut neutral = [0u8; 46];
                neutral[0] = 0x45;
                self.on_report45(s, &neutral, true);
            }
            self.was_up[s] = up;
        }
    }

    /// Presents connection edges, periodic link status, and battery reports to the host.
    #[allow(clippy::too_many_lines)]
    pub fn status_task(&mut self, now: u32) {
        self.now_ms = now;
        self.wake_nudge_task(now);

        if self.suspended {
            return;
        }
        if !self.configured {
            for s in &mut self.slots {
                s.usb_conn = false;
            }
            return;
        }

        let steam_alive = self.steam_alive_ms;
        let rssi_offset = self.rssi_offset_db;
        for s in &mut self.slots {
            if !s.used {
                s.usb_conn = false;
                continue;
            }
            let po = s.power_off_ms;
            if po.is_some() && po != s.po_handled {
                s.po_handled = po;
                hid_push(s, 0x79, &[0x01]);
                s.usb_conn = false;
                s.disc_edge_ms = Some(now);
                s.last79_ms = Some(now);
            }

            let raw_conn = !Self::slot_powering_off(s, now)
                && s.has_reply
                && now.wrapping_sub(s.last_reply_ms) < LINK_LIVE_MS;
            // Disconnects keep the 1000 ms liveness tolerance. A new connect
            // edge requires continuous fresh replies first, so a sleeping
            // controller's intermittent wake-up replies cannot flap the host.
            let conn = if s.usb_conn {
                raw_conn
            } else {
                let fresh = !Self::slot_powering_off(s, now)
                    && s.has_reply
                    && now.wrapping_sub(s.last_reply_ms) < PRESENT_LIVE_MS;
                if fresh {
                    let start = if let Some(t) = s.link_confirm_ms {
                        t
                    } else {
                        s.link_confirm_ms = Some(now);
                        now
                    };
                    now.wrapping_sub(start) >= CONNECT_CONFIRM_MS
                } else {
                    s.link_confirm_ms = None;
                    false
                }
            };
            // During a manual auto-tune sweep, do not present connect/disconnect
            // edges while the radio is hopping/changing gain. If the host was
            // already connected when the sweep started, keep presenting that
            // state until the link actually changes; a disconnected slot stays
            // disconnected until the sweep completes.
            let present_conn = if self.auto_tune_active && !s.usb_conn {
                false
            } else {
                conn
            };
            let steam_acked =
                steam_alive.is_some_and(|t| t.wrapping_sub(s.conn_edge_ms) < 0x8000_0000);
            let disc_resend = !present_conn
                && s.disc_edge_ms
                    .is_some_and(|t| now.wrapping_sub(t) < DISC_RESEND_MS);
            let last79_due = s
                .last79_ms
                .is_none_or(|t| now.wrapping_sub(t) >= STATUS_EDGE_RESEND_MS);

            if present_conn != s.usb_conn
                || (present_conn && !steam_acked && last79_due)
                || (disc_resend && last79_due)
            {
                if present_conn && !s.usb_conn {
                    s.conn_edge_ms = now;
                }
                if !present_conn && s.usb_conn {
                    s.disc_edge_ms = Some(now);
                }
                hid_push(s, 0x79, &[if present_conn { 0x02 } else { 0x01 }]);
                s.usb_conn = present_conn;
                s.last79_ms = Some(now);
            } else if present_conn
                && s.last7b_ms
                    .is_none_or(|t| now.wrapping_sub(t) >= STATUS_7B_PERIOD_MS)
            {
                let mut s7b = [
                    0xF7, 0x01, 0x89, 0x00, 0x00, 0x00, 0x03, 0x00, 0xDD, 0x00, 0x3A, 0x02,
                ];
                s7b[8] = reported_rssi_dbm(s.link_rssi, rssi_offset) as u8;
                hid_push(s, 0x7B, &s7b);
                s.last7b_ms = Some(now);
            }

            if present_conn
                && s.battery != 0
                && s.last43_ms
                    .is_none_or(|t| now.wrapping_sub(t) >= STATUS_43_PERIOD_MS)
            {
                let mut b43 = [0u8; 14];
                let mut st = s.battery_state;
                if st != 1 && st != 2 && st != 4 {
                    st = 1;
                }
                b43[0] = st;
                b43[1] = s.battery;
                hid_push(s, 0x43, &b43);
                s.last43_ms = Some(now);
            }
        }
    }

    /// Sends the harmless +10/-10 px mouse jiggle on slot HID `0x40` after a wake.
    fn wake_nudge_task(&mut self, now: u32) {
        if self.suspended || !self.configured {
            return;
        }
        for s in &mut self.slots {
            let step = s.nudge_step;
            if step == 0 {
                continue;
            }
            if now.wrapping_sub(s.nudge_ms) > 5000 {
                s.nudge_step = 0;
                continue;
            }
            if now.wrapping_sub(s.nudge_ms) < 15 {
                continue;
            }
            s.nudge_ms = now;
            let dx: u8 = if step == 1 { 10 } else { 0u8.wrapping_sub(10) };
            hid_push(s, 0x40, &[0, dx, 0, 0, 0]);
            s.nudge_step = if step >= 2 { 0 } else { step + 1 };
        }
    }
}

/// Returns the declared HID body length for an OUTPUT report id.
fn output_body_len(rid: u8) -> usize {
    match rid {
        OUT_HAPTIC_RUMBLE | OUT_HAPTIC_LFO_TONE => 9,
        OUT_HAPTIC_PULSE => 7,
        OUT_HAPTIC_COMMAND | OUT_HAPTIC_SCRIPT | OUT_HAPTIC_UNNAMED => 3,
        OUT_HAPTIC_LOG_SWEEP => 8,
        OUT_SETTINGS | OUT_CONFIG_88 | OUT_CONFIG_89 => 63,
        _ => 0,
    }
}

/// Pushes an outbound HID report into a slot ring, evicting the oldest when full.
///
/// Steam-mode input reports (`0x42`/`0x45`/`0x47`) are coalesced: if an input
/// report is already queued for this slot it is replaced in place with the
/// newest state. The firmware drains the single pending input at a steady
/// cadence, so bursts do not overflow the queue and stale inputs are never
/// forwarded ahead of newer ones.
fn hid_push(slot: &mut Slot, rid: u8, body: &[u8]) {
    let n = body.len().min(HID_BODY_MAX);
    if matches!(rid, 0x42 | 0x45 | 0x47) {
        let head = usize::from(slot.hidq_head);
        let mut i = usize::from(slot.hidq_tail);
        while i != head {
            if matches!(slot.hidq[i].rid, 0x42 | 0x45 | 0x47) {
                let msg = &mut slot.hidq[i];
                msg.rid = rid;
                msg.len = n as u8;
                msg.body[..n].copy_from_slice(&body[..n]);
                return;
            }
            i = (i + 1) % HID_QLEN;
        }
    }
    let head = usize::from(slot.hidq_head);
    let next = (head + 1) % HID_QLEN;
    if next == usize::from(slot.hidq_tail) {
        slot.hidq_tail = ((usize::from(slot.hidq_tail) + 1) % HID_QLEN) as u8;
    }
    let msg = &mut slot.hidq[head];
    msg.rid = rid;
    msg.len = n as u8;
    msg.body[..n].copy_from_slice(&body[..n]);
    slot.hidq_head = next as u8;
}

/// Pops the oldest queued outbound HID report.
fn hid_pop(slot: &mut Slot) -> Option<HidMsg> {
    let head = usize::from(slot.hidq_head);
    let tail = usize::from(slot.hidq_tail);
    if head == tail {
        return None;
    }
    let msg = slot.hidq[tail];
    slot.hidq_tail = ((tail + 1) % HID_QLEN) as u8;
    Some(msg)
}

/// Pushes a relay frame into a slot ring, evicting the oldest when full.
fn relay_push(slot: &mut Slot, mut msg: RelayMsg) {
    let len = usize::from(msg.len).min(RELAY_MAXP);
    msg.len = len as u8;
    let head = usize::from(slot.rq_head);
    let next = (head + 1) % RELAY_QLEN;
    if next == usize::from(slot.rq_tail) {
        slot.rq_tail = ((usize::from(slot.rq_tail) + 1) % RELAY_QLEN) as u8;
    }
    slot.rq[head] = msg;
    slot.rq_head = next as u8;
}

/// Pops the oldest relay frame, skipping entries voided by reconnect scrubbing.
fn relay_pop(slot: &mut Slot) -> Option<RelayMsg> {
    loop {
        let head = usize::from(slot.rq_head);
        let tail = usize::from(slot.rq_tail);
        if head == tail {
            return None;
        }
        let msg = slot.rq[tail];
        slot.rq_tail = ((tail + 1) % RELAY_QLEN) as u8;
        if msg.rid != 0 {
            return Some(msg);
        }
    }
}

/// Clears a slot's relay ring.
fn clear_relay_slot(slot: &mut Slot) {
    slot.rq_head = 0;
    slot.rq_tail = 0;
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mk() -> Puck {
        Puck::new(
            [1, 2, 3, 4, 5, 6, 7, 8],
            *b"FXB9960200001\0\0\0",
            13,
            *b"MXB9960200001\0\0\0",
            13,
        )
    }

    #[test]
    fn fuzz_host_inputs_do_not_panic() {
        let mut p = mk();
        let mut state = 0x1234_5678u32;
        for len in 0..96usize {
            for _ in 0..64 {
                let mut buf = [0u8; 96];
                for b in &mut buf[..len] {
                    state = state.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                    *b = (state >> 24) as u8;
                }
                let _ = crate::puck::parse_report(&buf[..len]);
                let _ = crate::puck::parse_f1(&buf[..len], |_| {});
                let _ = crate::puck::F1Iter::new(&buf[..len]).map(Iterator::count);
                let n = len.min(64);
                let _ = p.handle_feature_set(0, 2, &buf[..n], 1000);
                let mut out = [0u8; 64];
                let _ = p.handle_feature_get(0, 2, &mut out);
                let _ = p.handle_feature_set(0, 1, &buf[..n], 1000);
                if len > 1 {
                    let _ = p.handle_output_set(0, buf[0], &buf[1..n], 1000);
                    p.handle_switch_output(0, buf[0], &buf[1..n]);
                }
                p.handle_dualsense_output(0, &buf[..n], 1000);
                p.handle_xinput_rumble(0, &buf[..n], 1000);
                let _ = p.status_data(1000);
                p.status_task(1000);
                p.rumble_watchdog_task(1000);
                p.update_link_edges(1000);
            }
        }
    }

    #[test]
    fn fresh_defaults_match_documentation() {
        let p = mk();
        assert_eq!(p.rx_gain_pct, DEFAULT_PUCK_RX_GAIN_PCT);
        assert_eq!(p.tx_amp, DEFAULT_PUCK_TX_AMP);
        assert!(!p.rx_agc);
        assert_eq!(p.session_channel, DEFAULT_SESSION_CHANNEL);
        assert_eq!(p.poll_period_us, DEFAULT_POLL_PERIOD_US);
        assert_eq!(p.rssi_offset_db, DEFAULT_RSSI_OFFSET_DB);
        assert!(p.adaptive_poll);
        assert!(p.auto_retune_enabled);
    }

    #[test]
    fn dynamic_link_boost_hysteresis() {
        // TX boost while acquiring, stays until healthy, engages below 55%.
        assert!(next_tx_boost(false, false, 100));
        assert!(!next_tx_boost(false, true, 75));
        assert!(next_tx_boost(false, true, 54));
        assert!(next_tx_boost(true, true, 69));
        assert!(!next_tx_boost(true, true, 70));
        // Too-close backoff with hysteresis (also applies while disconnected
        // if the last recent reading was strong).
        assert!(!next_backoff(false, i16::MIN));
        assert!(next_backoff(false, 0));
        assert!(next_backoff(false, -30));
        assert!(!next_backoff(false, -46));
        assert!(next_backoff(false, -45));
        assert!(next_backoff(true, -50));
        assert!(!next_backoff(true, -51));
    }

    #[test]
    fn reported_rssi_mapping() {
        assert_eq!(reported_rssi_dbm(0, DEFAULT_RSSI_OFFSET_DB), -35);
        assert_eq!(reported_rssi_dbm(20, DEFAULT_RSSI_OFFSET_DB), -25);
        assert_eq!(reported_rssi_dbm(44, DEFAULT_RSSI_OFFSET_DB), -25);
        assert_eq!(reported_rssi_dbm(60, DEFAULT_RSSI_OFFSET_DB), -40);
        assert_eq!(reported_rssi_dbm(80, DEFAULT_RSSI_OFFSET_DB), -60);
        assert_eq!(reported_rssi_dbm(127, DEFAULT_RSSI_OFFSET_DB), -95);
        assert_eq!(reported_rssi_dbm(60, 30), -30);
        assert_eq!(reported_rssi_dbm(127, 0), -95);
    }

    #[test]
    fn rssi_ewma_converges_without_integer_stalling() {
        let mut p = mk();
        let mut rec = [0u8; 24];
        rec[0] = 1;
        p.set_bond(0, rec);
        p.process_reply(0, &[0xF1], 10, Some(40));
        assert_eq!(p.slots[0].link_rssi, 40);
        for i in 0..3000 {
            p.process_reply(0, &[0xF1], 20 + i, Some(80));
        }
        assert_eq!(p.slots[0].link_rssi, 80);
        for i in 0..4000 {
            p.process_reply(0, &[0xF1], 4_000 + i, Some(20));
        }
        assert_eq!(p.slots[0].link_rssi, 20);
    }

    #[test]
    fn adaptive_poll_doubles_period_when_healthy() {
        let mut p = mk();
        let mut rec = [0u8; 24];
        rec[0] = 1;
        p.set_bond(0, rec);
        p.process_reply(0, &[0xF1], 100, None);
        p.poll_period_us = 2000;
        p.adaptive_poll = true;
        p.link_health_pct = 74;
        assert_eq!(p.effective_poll_period_us(150), 1000);
        p.link_health_pct = 50;
        assert_eq!(p.effective_poll_period_us(150), 1000);
        p.link_health_pct = 49;
        assert_eq!(p.effective_poll_period_us(150), 1000);
        p.link_health_pct = 75;
        assert_eq!(p.effective_poll_period_us(150), 4000);
        p.adaptive_poll = false;
        assert_eq!(p.effective_poll_period_us(150), 2000);
        p.adaptive_poll = true;
        assert_eq!(p.effective_poll_period_us(1_100), 2000);
        p.process_reply(0, &[0xF1], 1_200, None);
        p.poll_period_us = 4000;
        p.link_health_pct = 75;
        assert_eq!(p.effective_poll_period_us(1_250), 5000);
        p.link_health_pct = 49;
        assert_eq!(p.effective_poll_period_us(1_250), 2000);
    }

    #[test]
    fn status_and_bond_config_ops() {
        let mut p = mk();
        let mut rec = [0u8; 24];
        rec[0] = 0xAB;
        rec[8..12].copy_from_slice(b"SN01");
        p.set_bond(1, rec);
        p.process_reply(1, &[0xF1], 1000, Some(48));
        p.raw_rssi_dbm = -45;
        p.link_health_pct = 42;
        p.rssi_offset_db = 20;

        let mut buf = [0u8; 64];
        let status_req = [0xA4u8, 5, b'T', b'C', b'F', b'G', 0x16];
        assert!(p.handle_feature_set(1, 2, &status_req, 1000));
        assert_eq!(p.handle_feature_get(1, 2, &mut buf), Some(64));
        assert_eq!(buf[7], 0x16);
        assert_eq!(buf[8], 0);
        let d = &buf[9..];
        assert_eq!(
            &d[0..3],
            &[
                FIRMWARE_VERSION_MAJOR,
                FIRMWARE_VERSION_MINOR,
                FIRMWARE_VERSION_PATCH
            ]
        );
        assert_eq!(d[3], MODE_STEAM);
        assert_eq!(d[4], 0b0010);
        assert_eq!(d[5], 0b0010);
        assert_eq!(d[6], 1);
        assert_eq!(d[7] as i8, -28);
        assert_eq!(&d[8..10], &(-45i16).to_le_bytes());
        assert_eq!(d[10], 42);
        assert_eq!(d[11], 20);
        assert_eq!(d[24], DEFAULT_PUCK_RX_GAIN_PCT);
        assert_eq!(&d[29..31], &DEFAULT_POLL_PERIOD_US.to_le_bytes());
        assert_eq!(d[31], 0b11);
        let slot1 = &d[39 + 4..39 + 8];
        assert_eq!(slot1[0], 0b0111);
        assert_eq!(slot1[3], 48);

        // Bond slot read
        let bond_req = [0xA4u8, 6, b'T', b'C', b'F', b'G', 0x17, 1];
        assert!(p.handle_feature_set(1, 2, &bond_req, 1000));
        assert_eq!(p.handle_feature_get(1, 2, &mut buf), Some(64));
        let d = &buf[9..];
        assert_eq!(d[0], 1);
        assert_eq!(d[1], 0b0111);
        assert_eq!(d[5] as i8, -28);
        assert_eq!(&d[6..30], &rec);

        // RSSI offset set/get and validation
        let off_req = [0xA4u8, 6, b'T', b'C', b'F', b'G', 0x1A, 35];
        assert!(p.handle_feature_set(1, 2, &off_req, 1000));
        assert_eq!(p.rssi_offset_db, 35);
        assert_eq!(p.slot_reported_dbm(1), -25);
        let off_get = [0xA4u8, 5, b'T', b'C', b'F', b'G', 0x1B];
        assert!(p.handle_feature_set(1, 2, &off_get, 1000));
        assert_eq!(p.handle_feature_get(1, 2, &mut buf), Some(64));
        assert_eq!(buf[9], 35);
        let off_bad = [0xA4u8, 6, b'T', b'C', b'F', b'G', 0x1A, 61];
        assert!(p.handle_feature_set(1, 2, &off_bad, 1000));
        assert_eq!(p.rssi_offset_db, 35);

        // Adaptive polling set/get
        let adp_off = [0xA4u8, 6, b'T', b'C', b'F', b'G', 0x1C, 0];
        assert!(p.handle_feature_set(1, 2, &adp_off, 1000));
        assert!(!p.adaptive_poll);
        let adp_get = [0xA4u8, 5, b'T', b'C', b'F', b'G', 0x1D];
        assert!(p.handle_feature_set(1, 2, &adp_get, 1000));
        assert_eq!(p.handle_feature_get(1, 2, &mut buf), Some(64));
        assert_eq!(buf[9], 0);

        // Clear one slot, then clear all
        let clear1 = [0xA4u8, 6, b'T', b'C', b'F', b'G', 0x18, 1];
        assert!(p.handle_feature_set(1, 2, &clear1, 1000));
        assert!(!p.slots[1].used);
        assert_eq!(p.handle_feature_get(1, 2, &mut buf), Some(64));
        assert_eq!(buf[9], 0);
        p.set_bond(0, rec);
        p.set_bond(1, rec);
        let clear_all = [0xA4u8, 5, b'T', b'C', b'F', b'G', 0x19];
        assert!(p.handle_feature_set(1, 2, &clear_all, 1000));
        assert!(!p.slots[0].used && !p.slots[1].used);
    }

    #[test]
    fn identity_string_uses_project_name() {
        let mut p = mk();
        assert!(p.handle_feature_set(0, 2, &[0xAE, 1, 3], 10));
        let mut buf = [0u8; 64];
        assert_eq!(p.handle_feature_get(0, 2, &mut buf), Some(64));
        let text = core::str::from_utf8(&buf[4..4 + 17]).unwrap_or("");
        assert_eq!(text, "PhantomPuck 0.1.1");
    }

    #[test]
    fn auto_tune_advance_applies_best_candidate() {
        let mut p = mk();
        let mut rec = [0u8; 24];
        rec[0] = 1;
        p.set_bond(0, rec);
        assert!(p.start_auto_tune(0));
        let replies = [0u16, 0, 5, 0, 0, 0, 0, 0, 0, 0, 0, 0];
        for (i, &r) in replies.iter().enumerate() {
            let active = p.auto_tune_advance(r, (i as u32 + 1) * AUTO_TUNE_DWELL_MS);
            assert_eq!(active, i + 1 < replies.len());
        }
        assert_eq!(p.rx_gain_pct, AUTO_TUNE_CANDIDATES[2].0);
        assert_eq!(p.tx_amp, AUTO_TUNE_CANDIDATES[2].1);
        assert!(p.auto_tune_done);
        assert!(p.radio_cfg_dirty);
    }

    #[test]
    fn auto_tune_falls_back_to_channel_scan() {
        let mut p = mk();
        let mut rec = [0u8; 24];
        rec[0] = 1;
        p.set_bond(0, rec);
        assert!(p.start_auto_tune(0));
        for i in 0..AUTO_TUNE_CANDIDATES.len() {
            assert!(p.auto_tune_advance(0, (i as u32 + 1) * AUTO_TUNE_DWELL_MS));
        }
        assert_eq!(p.auto_tune_phase, 0);
        assert_eq!(p.auto_tune_idx, 1);
        assert_eq!(p.session_channel, p.auto_tune_channels[1]);
        assert_eq!(p.rx_gain_pct, DEFAULT_PUCK_RX_GAIN_PCT);
        // Channel index 1 silent, index 2 has replies, index 3 silent.
        assert!(p.auto_tune_advance(0, 600));
        assert!(p.auto_tune_advance(12, 1_000));
        assert!(!p.auto_tune_advance(0, 1_400));
        assert_eq!(p.session_channel, p.auto_tune_channels[2]);
        assert_eq!(p.rx_gain_pct, DEFAULT_PUCK_RX_GAIN_PCT);
        assert_eq!(p.tx_amp, DEFAULT_PUCK_TX_AMP);
        assert!(p.auto_tune_done);
    }

    #[test]
    fn auto_tune_restores_original_when_silent() {
        let mut p = mk();
        let mut rec = [0u8; 24];
        rec[0] = 1;
        p.set_bond(0, rec);
        p.session_channel = 18;
        p.rx_gain_pct = 55;
        p.tx_amp = 333;
        p.rx_agc = true;
        assert!(p.start_auto_tune(0));
        for i in 0..AUTO_TUNE_CANDIDATES.len() {
            assert!(p.auto_tune_advance(0, (i as u32 + 1) * AUTO_TUNE_DWELL_MS));
        }
        for i in 0..(AUTO_TUNE_CHANNELS.len() - 1) {
            let active = p.auto_tune_advance(0, 5_000 + (i as u32 + 1) * AUTO_TUNE_DWELL_MS);
            assert_eq!(active, i + 2 < AUTO_TUNE_CHANNELS.len());
        }
        assert!(!p.auto_tune_active);
        assert!(p.auto_tune_done);
        assert_eq!(p.session_channel, 18);
        assert_eq!(p.rx_gain_pct, 55);
        assert_eq!(p.tx_amp, 333);
        assert!(p.rx_agc);
    }

    #[test]
    fn feature_get_attr() {
        let mut p = mk();
        assert!(p.handle_feature_set(0, 2, &[0x83], 10));
        let mut buf = [0u8; 64];
        let n = p.handle_feature_get(0, 2, &mut buf).unwrap();
        assert_eq!(n, 64);
        assert_eq!(buf[0], 2);
        assert_eq!(&buf[1..4], &[0x83, 25, 0x01]);
        assert_eq!(&buf[4..8], &[0x04, 0x13, 0x00, 0x00]);
    }

    #[test]
    fn feature_get_with_report_id_in_set() {
        let mut p = mk();
        let mut data = [0u8; 64];
        data[0] = 2;
        data[1] = 0xAE;
        data[2] = 0;
        data[3] = 1;
        assert!(p.handle_feature_set(0, 2, &data[..4], 10));
        let mut buf = [0u8; 64];
        assert_eq!(p.handle_feature_get(0, 2, &mut buf), Some(64));
        assert_eq!(buf[0], 2);
        assert_eq!(&buf[1..4], &[0xAE, 0x14, 1]);
        assert_eq!(&buf[4..17], b"FXB9960200001");
    }

    #[test]
    fn bond_a2_a3() {
        let mut p = mk();
        let mut rec = [0u8; 24];
        rec[..8].copy_from_slice(&[1, 2, 3, 4, 5, 6, 7, 8]);
        let mut data = [0u8; 26];
        data[0] = 0xA2;
        data[1] = 24;
        data[2..26].copy_from_slice(&rec);
        assert!(p.handle_feature_set(0, 2, &data, 20));
        assert!(p.slots[0].used);
        assert!(p.dirty);
        // A3 read
        let mut buf = [0u8; 64];
        assert!(p.handle_feature_set(0, 2, &[0xA3], 30));
        assert_eq!(p.handle_feature_get(0, 2, &mut buf), Some(64));
        assert_eq!(&buf[1..4], &[0xA3, 0x18, 0x01]);
        assert_eq!(&buf[3..27], &rec);
        // B4 disconnected
        assert!(p.handle_feature_set(0, 2, &[0xB4], 40));
        assert_eq!(p.handle_feature_get(0, 2, &mut buf), Some(64));
        assert_eq!(&buf[1..4], &[0xB4, 0x01, 0x01]);
    }

    #[test]
    fn relay_query_and_bulk_reply() {
        let mut p = mk();
        let mut rec = [0u8; 24];
        rec[..8].copy_from_slice(&[1, 2, 3, 4, 5, 6, 7, 8]);
        p.set_bond(0, rec);
        p.dirty = false;
        // make slot live
        let reply = [0xF1u8];
        assert!(p.process_reply(0, &reply, 100, None));
        assert!(Puck::slot_live(&p.slots[0], 110));
        // B4 connected
        let mut buf = [0u8; 64];
        assert!(p.handle_feature_set(0, 2, &[0xB4], 120));
        assert_eq!(p.handle_feature_get(0, 2, &mut buf), Some(64));
        assert_eq!(&buf[1..4], &[0xB4, 1, 2]);
        // rid1 query 0x83 with requested len 1
        // data: [0x83, 1, 0xAA]
        assert!(p.handle_feature_set(0, 1, &[0x83, 1, 0xAA], 130));
        assert_eq!(p.slots[0].pending_query_cmd, 0x83);
        assert_eq!(p.relay_pop(0).unwrap().rid, 0x83);
        // GET stalls while pending
        assert_eq!(p.handle_feature_get(0, 1, &mut buf), None);
        // tag 4 answer
        let payload = [0xF1, 4, 4, 0x83, 2, 0x55, 0x66];
        assert!(p.process_reply(0, &payload, 200, None));
        assert_eq!(p.slots[0].pending_query_cmd, 0);
        assert_eq!(p.handle_feature_get(0, 1, &mut buf), Some(64));
        assert_eq!(buf[0], 1);
        assert_eq!(&buf[1..5], &[0x83, 2, 0x55, 0x66]);
        // checker: ensure expect_reply true
        // enqueue another query and inspect relay msg expect_reply
        assert!(p.handle_feature_set(0, 1, &[0xAE, 1, 3], 210));
        let m = p.relay_pop(0).unwrap();
        assert!(m.expect_reply);
        assert_eq!(m.rid, 0xAE);
    }

    #[test]
    fn input_forward_and_aux() {
        let mut p = mk();
        let mut rec = [0u8; 24];
        rec[0] = 1;
        p.set_bond(0, rec);
        p.configured = true;
        let mut report = [0u8; 46];
        report[0] = 0x45;
        report[1] = 1;
        report[2] = 0x34;
        let mut payload = [0u8; 1 + 2 + 46];
        payload[0] = 0xF1;
        payload[1] = 46;
        payload[2] = 6;
        payload[3..49].copy_from_slice(&report);
        assert!(p.process_reply(0, &payload, 100, None));
        let h = p.hid_peek(0).unwrap();
        assert_eq!(h.rid, 0x45);
        assert_eq!(h.len, 45);
        assert_eq!(h.body[0], 1);
        assert_eq!(h.body[1], 0x34);
        p.hid_pop(0);
        // duplicate same seq+content suppressed (last_input_rid/seq)
        assert!(p.process_reply(0, &payload, 110, None));
        assert!(p.hid_peek(0).is_none());
        // same seq but different content also suppressed by fresh gate; bump seq with same content
        report[1] = 2;
        payload[3..49].copy_from_slice(&report);
        assert!(p.process_reply(0, &payload, 120, None));
        assert!(p.hid_peek(0).is_none()); // content dedup
        // change content
        report[1] = 3;
        report[10] = 0x77;
        payload[3..49].copy_from_slice(&report);
        assert!(p.process_reply(0, &payload, 130, None));
        assert!(p.hid_peek(0).is_some());
        p.hid_pop(0);
        // aux 0x43 sets battery and forwards
        let aux = [0x43, 2, 55];
        let mut ap = [0u8; 1 + 2 + 3];
        ap[0] = 0xF1;
        ap[1] = 3;
        ap[2] = 6;
        ap[3..6].copy_from_slice(&aux);
        assert!(p.process_reply(0, &ap, 140, None));
        assert_eq!(p.slots[0].battery, 55);
        assert_eq!(p.slots[0].battery_state, 2);
        let h = p.hid_peek(0).unwrap();
        assert_eq!(h.rid, 0x43);
        assert_eq!(h.body[..2], [2, 55]);
    }

    #[test]
    fn steam_input_reports_coalesce_to_latest() {
        let mut p = mk();
        let mut rec = [0u8; 24];
        rec[0] = 1;
        p.set_bond(0, rec);
        p.configured = true;
        let mut report = [0u8; 46];
        report[0] = 0x45;
        report[1] = 1;
        report[2] = 0x11;
        let mut payload = [0u8; 1 + 2 + 46];
        payload[0] = 0xF1;
        payload[1] = 46;
        payload[2] = 6;
        payload[3..49].copy_from_slice(&report);
        assert!(p.process_reply(0, &payload, 100, None));
        report[1] = 2;
        report[2] = 0x22;
        payload[3..49].copy_from_slice(&report);
        assert!(p.process_reply(0, &payload, 110, None));
        let h = p.hid_peek(0).unwrap();
        assert_eq!(h.rid, 0x45);
        assert_eq!(h.body[0], 2);
        assert_eq!(h.body[1], 0x22);
        p.hid_pop(0);
        assert!(p.hid_peek(0).is_none());
    }

    #[test]
    fn poweroff_burst_and_hold() {
        let mut p = mk();
        let mut rec = [0u8; 24];
        rec[0] = 1;
        p.set_bond(0, rec);
        p.configured = true;
        p.process_reply(0, &[0xF1], 100, None);
        assert!(p.handle_feature_set(0, 1, &[0x9F, 4, 0x6f, 0x66, 0x66, 0x21], 110));
        assert!(Puck::slot_powering_off(&p.slots[0], 200));
        assert!(!Puck::slot_powering_off(&p.slots[0], 2111));
        // 3 burst + 1 normal relay
        for _ in 0..4 {
            let m = p.relay_pop(0).unwrap();
            assert_eq!(m.rid, 0x9F);
            assert_eq!(m.len, 4);
            assert!(!m.is_haptic);
            assert!(!m.expect_reply);
        }
        assert!(p.relay_pop(0).is_none());
        // B4 says disconnected during hold
        let mut buf = [0u8; 64];
        assert!(p.handle_feature_set(0, 2, &[0xB4], 120));
        assert_eq!(p.handle_feature_get(0, 2, &mut buf), Some(64));
        assert_eq!(buf[3], 1);
    }

    #[test]
    fn output_relay_live_and_resume_mute() {
        let mut p = mk();
        let mut rec = [0u8; 24];
        rec[0] = 1;
        p.set_bond(0, rec);
        let out = [1, 2, 3, 4, 5, 6, 7, 8, 9];
        // not live yet -> no relay
        assert!(p.handle_output_set(0, 0x80, &out, 100));
        assert!(p.relay_pop(0).is_none());
        p.process_reply(0, &[0xF1], 100, None);
        assert!(p.handle_output_set(0, 0x80, &out, 110));
        let m = p.relay_pop(0).unwrap();
        assert_eq!(m.rid, 0x80);
        assert!(m.is_haptic);
        assert_eq!(m.len, 9);
        assert_eq!(&m.data[..9], &out);
        // post resume mute
        p.resume_ms = Some(120);
        assert!(p.handle_output_set(0, 0x80, &out, 130));
        assert!(p.relay_pop(0).is_none());
        // 0x87 output only stamps alive, not relayed
        assert!(p.handle_output_set(0, 0x87, &[0; 63], 140));
        assert!(p.relay_pop(0).is_none());
    }

    #[test]
    fn status_edges_and_status_reports() {
        let mut p = mk();
        let mut rec = [0u8; 24];
        rec[0] = 1;
        p.set_bond(0, rec);
        p.configured = true;
        p.process_reply(0, &[0xF1], 100, None);
        let mut now = 100;
        p.status_task(now);
        // A new connect edge is confirmed only after 1000 ms of fresh replies.
        assert!(p.hid_peek(0).is_none());
        now = 1_100;
        p.process_reply(0, &[0xF1], now, None);
        p.status_task(now);
        let h = p.hid_peek(0).unwrap();
        assert_eq!(h.rid, 0x79);
        assert_eq!(h.body[0], 2);
        p.hid_pop(0);
        // before ack, resend after 750ms
        now = 1_850;
        p.process_reply(0, &[0xF1], now, None);
        p.status_task(now);
        let h = p.hid_peek(0).unwrap();
        assert_eq!(h.rid, 0x79);
        assert_eq!(h.body[0], 2);
        p.hid_pop(0);
        // host ack stops 0x79, periodic 0x7B every 500ms
        p.steam_alive_ms = Some(now);
        p.process_reply(0, &[0xF1], now, None);
        p.status_task(now); // no 0x79; periodic 0x7B due immediately
        let h = p.hid_peek(0).unwrap();
        assert_eq!(h.rid, 0x7B);
        assert_eq!(h.len, 12);
        p.hid_pop(0);
        now = 1_850 + STATUS_7B_PERIOD_MS - 1;
        p.process_reply(0, &[0xF1], now, None);
        p.status_task(now);
        assert!(p.hid_peek(0).is_none());
        now = 1850 + STATUS_7B_PERIOD_MS;
        p.process_reply(0, &[0xF1], now, None);
        p.status_task(now);
        assert_eq!(p.hid_peek(0).unwrap().rid, 0x7B);
        p.hid_pop(0);
        // link drop -> neutral 0x45 and disconnect 0x79
        p.configured = true;
        p.process_reply(0, &[0xF1], now + 100, None);
        p.update_link_edges(now + 100);
        // no reply for longer than LINK_LIVE_MS
        now += 1_200;
        p.update_link_edges(now);
        p.status_task(now);
        // last input was none? neutral queued because was_up true -> on_report45
        let h = p.hid_peek(0).unwrap();
        assert_eq!(h.rid, 0x45);
        p.hid_pop(0);
        // 0x79 disconnect maybe also queued
        let h = p.hid_peek(0).unwrap();
        assert_eq!(h.rid, 0x79);
        assert_eq!(h.body[0], 1);
        p.hid_pop(0);
    }

    #[test]
    fn dualsense_forces_raw_imu() {
        let mut p = mk();
        p.mode = MODE_DUALSENSE;
        p.steam_host = false;
        let mut rec = [0u8; 24];
        rec[0] = 1;
        p.set_bond(0, rec);
        assert!(p.process_reply(0, &[0xF1], 100, None));
        let m = p.relay_pop(0).unwrap();
        assert_eq!(m.rid, CMD_SET_SETTINGS);
        assert_eq!(m.len, 3);
        assert_eq!(&m.data[..3], &[48, 0x18, 0x00]);
        assert!(!m.is_haptic);
        assert!(!m.expect_reply);
        assert_eq!(p.slots[0].imu_writes, 1);
        // Periodic keepalive after IMU_KEEP_MS.
        p.force_imu_task(99 + IMU_KEEP_MS - 1);
        assert!(p.relay_pop(0).is_none());
        p.slots[0].last_reply_ms = 100 + IMU_KEEP_MS;
        p.force_imu_task(100 + IMU_KEEP_MS);
        assert_eq!(p.slots[0].imu_writes, 2);
        assert_eq!(p.relay_pop(0).unwrap().rid, CMD_SET_SETTINGS);
    }

    #[test]
    fn multiple_input_tlvs_are_queued_for_dualsense() {
        let mut p = mk();
        p.mode = MODE_DUALSENSE;
        p.steam_host = false;
        let mut rec = [0u8; 24];
        rec[0] = 1;
        p.set_bond(0, rec);

        let mut payload = [0u8; 1 + 2 * (2 + 46)];
        payload[0] = 0xF1;
        let mut off = 1usize;
        for (seq, gx) in [(1u8, 0x11u8), (2u8, 0x22u8)] {
            let mut rep = [0u8; 46];
            rep[0] = 0x45;
            rep[1] = seq;
            rep[40] = gx;
            payload[off] = 46;
            payload[off + 1] = 6;
            payload[off + 2..off + 48].copy_from_slice(&rep);
            off += 48;
        }
        assert!(p.process_reply(0, &payload[..off], 100, None));
        let s1 = p.pop_input_sample(0).unwrap();
        let s2 = p.pop_input_sample(0).unwrap();
        assert_eq!(s1.input.gx, 0x11);
        assert_eq!(s2.input.gx, 0x22);
        assert!(p.pop_input_sample(0).is_none());
    }

    #[test]
    fn remap_config_channel() {
        let mut p = mk();
        let mut rec = [0u8; 24];
        rec[0] = 1;
        p.set_bond(0, rec);
        p.dirty = false;
        let mut buf = [0u8; 64];

        // GET defaults
        let req = [0xA4u8, 5, b'T', b'C', b'F', b'G', 0x02];
        assert!(p.handle_feature_set(0, 2, &req, 10));
        assert_eq!(p.handle_feature_get(0, 2, &mut buf), Some(64));
        assert_eq!(buf[0], 2);
        assert_eq!(buf[1], 0xA4);
        assert_eq!(buf[2], 22);
        assert_eq!(&buf[3..7], b"TCFG");
        assert_eq!(buf[7], 0x02);
        assert_eq!(buf[8], 0);
        assert_eq!(
            &buf[9..25],
            &[5, 6, 7, 8, 5, 6, 7, 8, 5, 6, 7, 8, 5, 6, 7, 8]
        );

        // SET DualSense (mode 1) L4 (back 0) -> A (target 1)
        p.dirty = false;
        let req = [0xA4u8, 8, b'T', b'C', b'F', b'G', 0x01, 1, 0, 1];
        assert!(p.handle_feature_set(0, 2, &req, 20));
        assert_eq!(p.remap[1][0], 1);
        assert!(p.dirty);
        // A GET operation stages the current table, then the host reads it.
        let get = [0xA4u8, 5, b'T', b'C', b'F', b'G', 0x02];
        assert!(p.handle_feature_set(0, 2, &get, 25));
        assert_eq!(p.handle_feature_get(0, 2, &mut buf), Some(64));
        assert_eq!(buf[8], 0);
        assert_eq!(buf[9], 5);
        assert_eq!(buf[13], 1);

        // Invalid target is rejected
        let req = [0xA4u8, 8, b'T', b'C', b'F', b'G', 0x01, 1, 0, 99];
        assert!(p.handle_feature_set(0, 2, &req, 30));
        assert_eq!(p.remap[1][0], 1);
        assert_eq!(p.handle_feature_get(0, 2, &mut buf), Some(64));
        assert_eq!(buf[8], 1);

        // RX gain SET/GET
        p.radio_cfg_dirty = false;
        let req = [0xA4u8, 6, b'T', b'C', b'F', b'G', 0x05, 55];
        assert!(p.handle_feature_set(0, 2, &req, 35));
        assert_eq!(p.rx_gain_pct, 55);
        assert!(p.radio_cfg_dirty);
        assert!(p.dirty);
        assert_eq!(p.handle_feature_get(0, 2, &mut buf), Some(64));
        assert_eq!(buf[8], 0);
        assert_eq!(buf[9], 55);

        // TX amplitude SET/GET (little-endian u16)
        let req = [0xA4u8, 7, b'T', b'C', b'F', b'G', 0x07, 0x2C, 0x01];
        assert!(p.handle_feature_set(0, 2, &req, 36));
        assert_eq!(p.tx_amp, 300);
        assert_eq!(p.handle_feature_get(0, 2, &mut buf), Some(64));
        assert_eq!(buf[8], 0);
        assert_eq!(&buf[9..11], &300u16.to_le_bytes());

        // Out-of-range TX amplitude rejected
        let req = [0xA4u8, 7, b'T', b'C', b'F', b'G', 0x07, 0x00, 0x02];
        assert!(p.handle_feature_set(0, 2, &req, 37));
        assert_eq!(p.tx_amp, 300);

        // Poll period SET/GET (7-byte payload including TCFG+op+u16)
        let req = [0xA4u8, 7, b'T', b'C', b'F', b'G', 0x11, 0xC4, 0x09];
        assert!(p.handle_feature_set(0, 2, &req, 38));
        assert_eq!(p.poll_period_us, 2500);
        assert_eq!(p.handle_feature_get(0, 2, &mut buf), Some(64));
        assert_eq!(buf[8], 0);
        assert_eq!(&buf[9..11], &2500u16.to_le_bytes());

        // Mode selection is staged for reboot
        let req = [0xA4u8, 6, b'T', b'C', b'F', b'G', 0x13, 3];
        assert!(p.handle_feature_set(0, 2, &req, 39));
        assert_eq!(p.mode_switch_to, Some(3));
        let get_mode = [0xA4u8, 5, b'T', b'C', b'F', b'G', 0x14];
        assert!(p.handle_feature_set(0, 2, &get_mode, 40));
        assert_eq!(p.handle_feature_get(0, 2, &mut buf), Some(64));
        assert_eq!(buf[9], 3);

        // RESET restores remap defaults (radio settings unchanged)
        let req = [0xA4u8, 5, b'T', b'C', b'F', b'G', 0x03];
        assert!(p.handle_feature_set(0, 2, &req, 40));
        assert_eq!(p.remap, [[5, 6, 7, 8]; 4]);
        assert_eq!(p.rx_gain_pct, 55);
        assert_eq!(p.tx_amp, 300);
        assert_eq!(p.poll_period_us, 2500);

        // RESET radio restores safe defaults
        let req = [0xA4u8, 5, b'T', b'C', b'F', b'G', 0x15];
        assert!(p.handle_feature_set(0, 2, &req, 41));
        assert_eq!(p.rx_gain_pct, DEFAULT_PUCK_RX_GAIN_PCT);
        assert_eq!(p.tx_amp, DEFAULT_PUCK_TX_AMP);
        assert_eq!(p.session_channel, DEFAULT_SESSION_CHANNEL);
        assert_eq!(p.poll_period_us, DEFAULT_POLL_PERIOD_US);
        assert!(p.auto_retune_enabled);
        assert!(!p.rx_agc);

        // Auto-tune start/status (requires a live slot)
        p.slots[0].has_reply = true;
        p.slots[0].last_reply_ms = 50;
        let req = [0xA4u8, 5, b'T', b'C', b'F', b'G', 0x09];
        assert!(p.handle_feature_set(0, 2, &req, 50));
        assert!(p.auto_tune_active);
        assert_eq!(p.rx_gain_pct, AUTO_TUNE_CANDIDATES[0].0);
        assert_eq!(p.tx_amp, AUTO_TUNE_CANDIDATES[0].1);
        let status_req = [0xA4u8, 5, b'T', b'C', b'F', b'G', 0x0A];
        assert!(p.handle_feature_set(0, 2, &status_req, 51));
        assert_eq!(p.handle_feature_get(0, 2, &mut buf), Some(64));
        assert_eq!(buf[8], 0);
        assert_eq!(buf[9], 1);
        assert_eq!(buf[10], 0);
        assert_eq!(
            buf[11],
            (AUTO_TUNE_CANDIDATES.len() + AUTO_TUNE_CHANNELS.len() - 1) as u8
        );
        assert_eq!(buf[12], AUTO_TUNE_CANDIDATES[0].0);
        assert_eq!(&buf[13..15], &AUTO_TUNE_CANDIDATES[0].1.to_le_bytes());
        assert_eq!(&buf[15..17], &0u16.to_le_bytes());
    }

    #[test]
    fn auto_retune_requires_a_previously_live_link_and_only_restores_defaults() {
        let mut p = mk();
        let mut rec = [0u8; 24];
        rec[0] = 1;
        p.set_bond(0, rec);
        p.auto_retune_enabled = true;
        p.rx_gain_pct = 55;
        p.tx_amp = 333;
        p.rx_agc = true;
        for now in [0u32, 1_000, 2_500, 10_000] {
            p.auto_retune_task(now);
            assert!(!p.auto_tune_active);
            assert_eq!(p.rx_gain_pct, 55);
        }
        // A real reply marks the link as previously live.
        assert!(p.process_reply(0, &[0xF1], 11_000, None));
        p.auto_retune_task(13_000);
        assert_eq!(p.rx_gain_pct, 55);
        p.auto_retune_task(14_500);
        assert!(!p.auto_tune_active);
        assert_eq!(p.rx_gain_pct, DEFAULT_PUCK_RX_GAIN_PCT);
        assert_eq!(p.tx_amp, DEFAULT_PUCK_TX_AMP);
        assert!(!p.rx_agc);
        assert!(p.radio_cfg_dirty);
        assert_eq!(p.session_channel, DEFAULT_SESSION_CHANNEL);
    }

    #[test]
    fn auto_retune_does_not_dirty_flash_when_defaults_already_active() {
        let mut p = mk();
        let mut rec = [0u8; 24];
        rec[0] = 1;
        p.set_bond(0, rec);
        p.dirty = false;
        p.radio_cfg_dirty = false;
        assert!(p.process_reply(0, &[0xF1], 100, None));
        p.auto_retune_task(1_100);
        assert!(!p.dirty);
        p.auto_retune_task(2_600);
        assert!(!p.dirty);
        assert!(!p.radio_cfg_dirty);
    }

    #[test]
    fn auto_retune_after_outage_is_one_shot_and_does_not_scan() {
        let mut p = mk();
        p.mode = MODE_DUALSENSE;
        let mut rec = [0u8; 24];
        rec[0] = 1;
        p.set_bond(0, rec);
        p.auto_retune_enabled = true;
        p.rx_gain_pct = 55;
        p.tx_amp = 333;
        p.rx_agc = true;
        assert!(p.process_reply(0, &[0xF1], 100, None));
        // Link expires after LINK_LIVE_MS (1000 ms), then auto-retune waits 1.5 s.
        p.auto_retune_task(1_000);
        assert_eq!(p.rx_gain_pct, 55);
        p.auto_retune_task(1_200);
        assert_eq!(p.rx_gain_pct, 55);
        p.auto_retune_task(2_699);
        assert_eq!(p.rx_gain_pct, 55);
        p.auto_retune_task(2_700);
        assert_eq!(p.rx_gain_pct, DEFAULT_PUCK_RX_GAIN_PCT);
        assert_eq!(p.tx_amp, DEFAULT_PUCK_TX_AMP);
        assert!(!p.rx_agc);
        assert!(!p.auto_tune_active);
        // A second outage tick does not restore again until the link comes back.
        p.rx_gain_pct = 55;
        p.radio_cfg_dirty = false;
        p.auto_retune_task(3_000);
        assert_eq!(p.rx_gain_pct, 55);
        assert!(!p.radio_cfg_dirty);
        // Link returning clears the outage latch.
        p.process_reply(0, &[0xF1], 5_000, None);
        p.auto_retune_task(5_100);
        assert_eq!(p.rx_gain_pct, 55);
    }

    #[test]
    fn rx_agc_config() {
        let mut p = mk();
        let mut buf = [0u8; 64];
        let req = [0xA4u8, 6, b'T', b'C', b'F', b'G', 0x0D, 0];
        assert!(p.handle_feature_set(0, 2, &req, 10));
        assert!(!p.rx_agc);
        assert!(p.radio_cfg_dirty);
        assert_eq!(p.handle_feature_get(0, 2, &mut buf), Some(64));
        assert_eq!(buf[9], 0);
        let req = [0xA4u8, 6, b'T', b'C', b'F', b'G', 0x0D, 1];
        assert!(p.handle_feature_set(0, 2, &req, 11));
        assert!(p.rx_agc);
    }

    #[test]
    fn dualsense_rumble_bursts_dedupes_and_stops() {
        let mut p = mk();
        let mut rec = [0u8; 24];
        rec[0] = 1;
        p.set_bond(0, rec);
        assert!(p.process_reply(0, &[0xF1], 1_000, None));

        let mut out = [0u8; 48];
        out[0] = 0x02;
        out[3] = 0x40; // high
        out[4] = 0x80; // low
        p.handle_dualsense_output(0, &out, 1_000);
        assert!(p.slots[0].rumble_on);
        let mut count = 0;
        while let Some(m) = p.relay_pop(0) {
            assert_eq!(m.rid, OUT_HAPTIC_RUMBLE);
            assert!(m.is_haptic);
            assert_eq!(m.len, 9);
            assert_eq!(m.data[0], 0x04);
            assert_eq!(u16::from_le_bytes([m.data[1], m.data[2]]), 0xFFFF);
            assert_eq!(u16::from_le_bytes([m.data[3], m.data[4]]), 0xFFFF);
            assert_eq!(u16::from_le_bytes([m.data[6], m.data[7]]), 0x8080);
            count += 1;
        }
        assert_eq!(count, u32::from(RUMBLE_ON_REPS));

        // Repeated identical ON within the refresh interval is throttled.
        p.handle_dualsense_output(0, &out, 1_050);
        assert!(p.relay_pop(0).is_none());
        // After the refresh interval, one self-healing copy is queued.
        p.handle_dualsense_output(0, &out, 1_100);
        let m = p.relay_pop(0).unwrap();
        assert_eq!(m.data[0], 0x04);
        assert!(p.relay_pop(0).is_none());

        // A zero report queues the stop burst.
        let mut zero = [0u8; 48];
        zero[0] = 0x02;
        p.handle_dualsense_output(0, &zero, 1_150);
        assert!(!p.slots[0].rumble_on);
        let mut stops = 0;
        while let Some(m) = p.relay_pop(0) {
            assert_eq!(m.rid, OUT_HAPTIC_RUMBLE);
            assert_eq!(m.data[0], 0);
            stops += 1;
        }
        assert_eq!(stops, u32::from(RUMBLE_STOP_REPS));
    }

    #[test]
    fn switch_rumble_relays_on_change() {
        let mut p = mk();
        let mut rec = [0u8; 24];
        rec[0] = 1;
        p.set_bond(0, rec);
        assert!(p.process_reply(0, &[0xF1], 1_000, None));

        // Switch output 0x10: [timer][left rumble x4][right rumble x4].
        let word = (1u32 << 30) | (96u32 << 23) | (96u32 << 9);
        let mut body = [0u8; 9];
        body[1..5].copy_from_slice(&word.to_le_bytes());
        body[5..9].copy_from_slice(&word.to_le_bytes());
        p.handle_switch_output(0, 0x10, &body);
        assert!(p.slots[0].rumble_on);
        let mut count = 0;
        while let Some(m) = p.relay_pop(0) {
            assert_eq!(m.rid, OUT_HAPTIC_RUMBLE);
            assert_eq!(m.data[0], 0x04);
            count += 1;
        }
        assert_eq!(count, u32::from(RUMBLE_ON_REPS));

        // Same amplitude is deduplicated by the Switch decoder.
        p.handle_switch_output(0, 0x10, &body);
        assert!(p.relay_pop(0).is_none());

        // A 7-bit absolute zero update stops the rumble.
        let zero = (1u32 << 30) | (1u32 << 2);
        body[1..5].copy_from_slice(&zero.to_le_bytes());
        body[5..9].copy_from_slice(&zero.to_le_bytes());
        p.handle_switch_output(0, 0x10, &body);
        assert!(!p.slots[0].rumble_on);
        let mut stops = 0;
        while let Some(m) = p.relay_pop(0) {
            assert_eq!(m.rid, OUT_HAPTIC_RUMBLE);
            assert_eq!(m.data[0], 0);
            stops += 1;
        }
        assert_eq!(stops, u32::from(RUMBLE_STOP_REPS));
    }

    #[test]
    fn rumble_watchdog_and_reconnect_stop_latched_rumble() {
        let mut p = mk();
        let mut rec = [0u8; 24];
        rec[0] = 1;
        p.set_bond(0, rec);
        assert!(p.process_reply(0, &[0xF1], 1_000, None));
        let mut out = [0u8; 48];
        out[0] = 0x02;
        out[3] = 0x40;
        out[4] = 0x80;
        p.handle_dualsense_output(0, &out, 2_000);
        while p.relay_pop(0).is_some() {}
        p.rumble_watchdog_task(2_000 + RUMBLE_WATCHDOG_MS);
        assert!(p.relay_pop(0).is_none());
        p.rumble_watchdog_task(2_000 + RUMBLE_WATCHDOG_MS + 1);
        assert!(!p.slots[0].rumble_on);
        let mut stops = 0;
        while let Some(m) = p.relay_pop(0) {
            assert_eq!(m.rid, OUT_HAPTIC_RUMBLE);
            assert_eq!(m.data[0], 0);
            stops += 1;
        }
        assert_eq!(stops, u32::from(RUMBLE_STOP_REPS));

        // Latched rumble is also stopped when a controller reconnects after a gap.
        p.handle_dualsense_output(0, &out, 5_000);
        while p.relay_pop(0).is_some() {}
        assert!(p.process_reply(0, &[0xF1], 8_000, None));
        assert!(!p.slots[0].rumble_on);
        let mut stops = 0;
        while let Some(m) = p.relay_pop(0) {
            assert_eq!(m.rid, OUT_HAPTIC_RUMBLE);
            assert_eq!(m.data[0], 0);
            stops += 1;
        }
        assert_eq!(stops, u32::from(RUMBLE_STOP_REPS));
    }

    #[test]
    fn auto_tune_suppresses_connect_edges_while_scanning() {
        let mut p = mk();
        let mut rec = [0u8; 24];
        rec[0] = 1;
        p.set_bond(0, rec);
        p.configured = true;
        assert!(p.start_auto_tune(100));
        assert!(p.process_reply(0, &[0xF1], 200, None));
        p.status_task(200);
        while let Some(h) = p.hid_peek(0) {
            assert!(
                !(h.rid == 0x79 && h.body[0] == 0x02),
                "connect edge must be suppressed during auto-tune"
            );
            p.hid_pop(0);
        }
        p.auto_tune_active = false;
        p.process_reply(0, &[0xF1], 1_300, None);
        p.status_task(1_300);
        let h = p.hid_peek(0).unwrap();
        assert_eq!(h.rid, 0x79);
        assert_eq!(h.body[0], 0x02);
    }

    #[test]
    fn reconnect_scrubs_haptic_on() {
        let mut p = mk();
        let mut rec = [0u8; 24];
        rec[0] = 1;
        p.set_bond(0, rec);
        // enqueue haptic ON and haptic OFF via handle_output requires live; fake push via relay_enqueue
        let mut on = RelayMsg {
            rid: 0x82,
            len: 3,
            is_haptic: true,
            expect_reply: false,
            data: [0; 60],
        };
        on.data[..3].copy_from_slice(&[1, 1, 0xF7]);
        let mut off = on;
        off.data[2] = 0;
        let mut rumble = RelayMsg {
            rid: 0x80,
            len: 9,
            is_haptic: true,
            expect_reply: false,
            data: [0; 60],
        };
        rumble.data[0] = 5;
        let mut rumble_off = rumble;
        rumble_off.data = [0; 60];
        p.relay_enqueue(0, on);
        p.relay_enqueue(0, off);
        p.relay_enqueue(0, rumble);
        p.relay_enqueue(0, rumble_off);
        assert!(p.process_reply(0, &[0xF1], 100, None)); // first reply triggers reconnect scrub
        // on and rumble voided; off and rumble_off remain
        let m1 = p.relay_pop(0).unwrap();
        assert_eq!(m1.rid, 0x82);
        assert_eq!(m1.data[2], 0);
        let m2 = p.relay_pop(0).unwrap();
        assert_eq!(m2.rid, 0x80);
        assert!(m2.data.iter().all(|&b| b == 0));
        assert!(p.relay_pop(0).is_none());
    }
}
