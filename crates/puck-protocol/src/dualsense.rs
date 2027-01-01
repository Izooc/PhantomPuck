// SPDX-License-Identifier: AGPL-3.0-only
//! Sony `DualSense` USB report mapping for the Steam Controller 2 (SC2).
//!
//! The USB layer (in `firmware/src/bin/phantom_puck.rs`) exposes a single
//! `DualSense` HID interface (`054C:0CE6`) and calls this module to:
//!
//! - pack the 63-byte body of input report `0x01` (sticks, triggers, buttons,
//!   gyro/accel, timestamp, touchpad, battery status), and
//! - answer the feature reports required by `hid-playstation` / SDL
//!   (`0x03` capabilities, `0x05` motion calibration, `0x09` pairing/MAC,
//!   `0x20` firmware info).
//!
//! The layout and coordinate/motion transforms mirror `OpenPuck`'s
//! `mode_ps5.cpp` / `gamepad_util.cpp`.
#![allow(missing_docs)]

use crate::puck::{PuckInput, TB_BACK4, TB_STEAM};

/// `DualSense` input report id.
pub const DS_INPUT_REPORT_ID: u8 = 0x01;
/// `DualSense` input report body length (excluding the report id byte).
pub const DS_INPUT_BODY_LEN: usize = 63;
/// Touch surface width used by `OpenPuck`'s trackpad mapping.
pub const TOUCH_PAD_W: u16 = 1920;
/// Touch surface height used by `OpenPuck`'s trackpad mapping.
pub const TOUCH_PAD_H: u16 = 1080;

/// Trigger threshold for the digital L2/R2 buttons.
const SW_TRIG_ON: u8 = 40;

// SC2 button masks (mirrors `OpenPuck`'s controller header).
const TB_A: u32 = 0x1;
const TB_B: u32 = 0x2;
const TB_X: u32 = 0x4;
const TB_Y: u32 = 0x8;
const TB_R3: u32 = 0x20;
const TB_VIEW: u32 = 0x40;
const TB_R4: u32 = 0x80;
const TB_R5: u32 = 0x100;
const TB_RB: u32 = 0x200;
const TB_DDN: u32 = 0x400;
const TB_DRT: u32 = 0x800;
const TB_DLF: u32 = 0x1000;
const TB_DUP: u32 = 0x2000;
const TB_MENU: u32 = 0x4000;
const TB_L3: u32 = 0x8000;
const TB_L4: u32 = 0x20_000;
const TB_L5: u32 = 0x40_000;
const TB_LB: u32 = 0x80_000;
const TB_RPADT: u32 = 0x20_0000;
const TB_RPADC: u32 = 0x40_0000;
const TB_R2: u32 = 0x80_0000;
const TB_LPADT: u32 = 0x200_0000;
const TB_LPADC: u32 = 0x400_0000;
const TB_L2: u32 = 0x800_0000;
const TB_TOUCH: u32 = 0x4000_0000;
const TB_MUTE: u32 = 0x8000_0000;

/// `DualSense` firmware-information payload returned for feature report `0x20`
/// (excluding the report id byte).
pub const PS5_FIRMWARE_INFO: [u8; 63] = [
    0x4A, 0x75, 0x6C, 0x20, 0x20, 0x34, 0x20, 0x32, 0x30, 0x32, 0x35, 0x31, 0x30, 0x3A, 0x31, 0x30,
    0x3A, 0x33, 0x32, 0x02, 0x00, 0x04, 0x00, 0x13, 0x04, 0x00, 0x00, 0x2A, 0x00, 0x10, 0x01, 0x50,
    0x38, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x30, 0x06, 0x00, 0x00, 0x2A,
    0x00, 0x01, 0x00, 0x0A, 0x00, 0x02, 0x00, 0x06, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
];

/// Per-finger touchpad contact state (keeps contact IDs stable across reports).
#[derive(Clone, Copy)]
struct TouchContact {
    down: bool,
    id: u8,
    source: u8,
    x: u16,
    y: u16,
}

impl TouchContact {
    const fn new() -> Self {
        Self {
            down: false,
            id: 0,
            source: 0,
            x: 0,
            y: 0,
        }
    }
}

/// Persistent `DualSense` report state (sequence counter + touchpad contact state).
pub struct DsState {
    seq: u8,
    touch: [TouchContact; 2],
    host_ts_us: u32,
    last_raw_ts: Option<u32>,
}

impl DsState {
    /// Creates a fresh `DualSense` report state.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            seq: 0,
            touch: [TouchContact::new(), TouchContact::new()],
            host_ts_us: 0,
            last_raw_ts: None,
        }
    }
}

impl Default for DsState {
    fn default() -> Self {
        Self::new()
    }
}

/// Number of consecutive stationary samples used to estimate raw gyro bias.
///
/// 250 samples is one second at the controller's 250 Hz rate.
const GYRO_CAL_SAMPLES: u16 = 250;
/// Maximum plausible per-axis gyro bias in raw SC2 counts (`~98 deg/s`).
const GYRO_CAL_MAX_BIAS: i32 = 1_600;
/// Maximum per-axis spread while collecting a stationary gyro window.
///
/// A tight `~2 deg/s` total spread rejects slow intentional aiming rotations
/// while still tolerating normal sensor noise at rest.
const GYRO_CAL_WINDOW: i32 = 32;
/// Maximum accelerometer spread while collecting a stationary window.
const ACCEL_CAL_WINDOW: i32 = 400;
/// Sticks must remain within this raw magnitude (~6% deflection) to count as idle.
const GYRO_CAL_STICK_IDLE: i32 = 2_048;
/// Minimum accepted squared acceleration magnitude (`~0.75 g`).
const ACCEL_MAG_MIN_SQ: i64 = 12_288i64 * 12_288;
/// Maximum accepted squared acceleration magnitude (`~1.25 g`).
const ACCEL_MAG_MAX_SQ: i64 = 20_480i64 * 20_480;

/// Estimates and stores the resting gyro bias for one controller slot.
///
/// The SC2 reports raw gyro counts with a non-zero resting offset. Hosts that
/// use feature report `0x05` can calibrate it, but games that read the raw
/// `DualSense` report directly cannot. Once a stationary window (1 g on the
/// accelerometer, stable accel/gyro vectors, plausible gyro magnitude) is
/// observed, the average raw gyro vector is stored as the bias and subtracted
/// from every subsequent report.
pub struct GyroCalibration {
    bias: [i16; 3],
    calibrated: bool,
    count: u16,
    first_accel: [i16; 3],
    first_gyro: [i16; 3],
    sum: [i32; 3],
}

fn input_is_idle(input: &PuckInput) -> bool {
    input.buttons == 0
        && input.lt <= 8
        && input.rt <= 8
        && i32::from(input.lx).abs() <= GYRO_CAL_STICK_IDLE
        && i32::from(input.ly).abs() <= GYRO_CAL_STICK_IDLE
        && i32::from(input.rx).abs() <= GYRO_CAL_STICK_IDLE
        && i32::from(input.ry).abs() <= GYRO_CAL_STICK_IDLE
}

impl GyroCalibration {
    /// Creates an uncalibrated gyro bias estimator (bias zero).
    #[must_use]
    pub const fn new() -> Self {
        Self {
            bias: [0; 3],
            calibrated: false,
            count: 0,
            first_accel: [0; 3],
            first_gyro: [0; 3],
            sum: [0; 3],
        }
    }

    /// Returns the current raw gyro bias to subtract.
    #[must_use]
    pub const fn bias(&self) -> [i16; 3] {
        self.bias
    }

    /// Returns true once a stationary bias window has been accepted.
    #[must_use]
    pub const fn is_calibrated(&self) -> bool {
        self.calibrated
    }

    /// Restores a previously persisted bias and marks calibration locked.
    pub fn set_calibration(&mut self, bias: [i16; 3]) {
        self.bias = bias;
        self.calibrated = true;
        self.count = 0;
    }

    fn start_window(&mut self, input: &PuckInput) {
        self.first_accel = [input.ax, input.ay, input.az];
        self.first_gyro = [input.gx, input.gy, input.gz];
        self.sum = [
            i32::from(input.gx),
            i32::from(input.gy),
            i32::from(input.gz),
        ];
        self.count = 1;
    }

    /// Feeds one fresh raw input sample into the bias estimator.
    ///
    /// Calibration is intentionally one-shot and only runs while the controller
    /// is completely idle (no buttons, triggers, or deflected sticks) and the
    /// IMU looks stationary. Any activity aborts the current window, so normal
    /// gameplay can never be folded into the bias estimate; after the first
    /// accepted window the bias is locked (and persisted by the firmware) until
    /// the slot's bond changes.
    ///
    /// Returns `true` on the sample that completes calibration.
    pub fn observe(&mut self, input: &PuckInput) -> bool {
        if self.calibrated {
            return false;
        }
        if !input_is_idle(input) {
            self.count = 0;
            return false;
        }
        let ax = i32::from(input.ax);
        let ay = i32::from(input.ay);
        let az = i32::from(input.az);
        let mag_sq = i64::from(ax) * i64::from(ax)
            + i64::from(ay) * i64::from(ay)
            + i64::from(az) * i64::from(az);
        if !(ACCEL_MAG_MIN_SQ..=ACCEL_MAG_MAX_SQ).contains(&mag_sq) {
            self.count = 0;
            return false;
        }
        let gx = i32::from(input.gx);
        let gy = i32::from(input.gy);
        let gz = i32::from(input.gz);
        if gx.abs() > GYRO_CAL_MAX_BIAS
            || gy.abs() > GYRO_CAL_MAX_BIAS
            || gz.abs() > GYRO_CAL_MAX_BIAS
        {
            self.count = 0;
            return false;
        }
        if self.count == 0 {
            self.start_window(input);
            return false;
        }
        let stable = (ax - i32::from(self.first_accel[0])).abs() <= ACCEL_CAL_WINDOW
            && (ay - i32::from(self.first_accel[1])).abs() <= ACCEL_CAL_WINDOW
            && (az - i32::from(self.first_accel[2])).abs() <= ACCEL_CAL_WINDOW
            && (gx - i32::from(self.first_gyro[0])).abs() <= GYRO_CAL_WINDOW
            && (gy - i32::from(self.first_gyro[1])).abs() <= GYRO_CAL_WINDOW
            && (gz - i32::from(self.first_gyro[2])).abs() <= GYRO_CAL_WINDOW;
        if !stable {
            self.start_window(input);
            return false;
        }
        self.sum[0] += gx;
        self.sum[1] += gy;
        self.sum[2] += gz;
        self.count += 1;
        if self.count >= GYRO_CAL_SAMPLES {
            let n = i32::from(self.count);
            self.bias = [
                (self.sum[0] / n) as i16,
                (self.sum[1] / n) as i16,
                (self.sum[2] / n) as i16,
            ];
            self.calibrated = true;
            self.count = 0;
            return true;
        }
        false
    }
}

impl Default for GyroCalibration {
    fn default() -> Self {
        Self::new()
    }
}

/// Maps a SC2 button bitfield to the PlayStation-layout button bits used by
/// the `DualSense` report.
///
/// Defaults match `OpenPuck`'s DS5 mapping: the four back paddles map to
/// L1/R1/L3/R3 (default `g_back = {5,6,7,8}`), face buttons use the standard
/// `PlayStation` layout, and face/d-pad presses are masked while all four back
/// paddles are held for mode-switch chords.
#[must_use]
pub fn ps_buttons_from_steam(raw: u32, remap: [u8; 4]) -> u32 {
    let mut b = raw;
    if (b & TB_BACK4) == TB_BACK4 {
        b &= !(TB_A | TB_B | TB_X | TB_Y | TB_DUP | TB_DDN | TB_DLF | TB_DRT);
    }
    let back_bits = [TB_L4, TB_R4, TB_L5, TB_R5];
    for (i, raw_bit) in back_bits.iter().enumerate() {
        if raw & raw_bit != 0 {
            b |= match remap[i] {
                1 => TB_A,
                2 => TB_B,
                3 => TB_X,
                4 => TB_Y,
                5 => TB_LB,
                6 => TB_RB,
                7 => TB_L3,
                8 => TB_R3,
                9 => TB_MENU,
                10 => TB_VIEW,
                11 => TB_STEAM,
                12 => TB_DUP,
                13 => TB_DDN,
                14 => TB_DLF,
                15 => TB_DRT,
                16 => TB_TOUCH,
                17 => TB_MUTE,
                19 => TB_L2,
                20 => TB_R2,
                _ => 0,
            };
        }
    }
    b
}

fn sw_stick(v: i16, invert: bool) -> u8 {
    let delta = i32::from(v) >> 8;
    let a = 0x80 + if invert { -delta } else { delta };
    a.clamp(0, 255) as u8
}

fn hat_nibble(b: u32) -> u8 {
    let up = b & TB_DUP != 0;
    let down = b & TB_DDN != 0;
    let left = b & TB_DLF != 0;
    let right = b & TB_DRT != 0;
    if up && right {
        1
    } else if right && down {
        3
    } else if down && left {
        5
    } else if left && up {
        7
    } else if up {
        0
    } else if right {
        2
    } else if down {
        4
    } else if left {
        6
    } else {
        8
    }
}

fn face_nibble(b: u32) -> u8 {
    let mut f = 0u8;
    if b & TB_A != 0 {
        f |= 0x20;
    }
    if b & TB_B != 0 {
        f |= 0x40;
    }
    if b & TB_X != 0 {
        f |= 0x10;
    }
    if b & TB_Y != 0 {
        f |= 0x80;
    }
    f
}

fn shoulders_byte(b: u32, lt: u8, rt: u8) -> u8 {
    let mut v = 0u8;
    if b & TB_LB != 0 {
        v |= 0x01;
    }
    if b & TB_RB != 0 {
        v |= 0x02;
    }
    if lt > SW_TRIG_ON || b & TB_L2 != 0 {
        v |= 0x04;
    }
    if rt > SW_TRIG_ON || b & TB_R2 != 0 {
        v |= 0x08;
    }
    if b & TB_MENU != 0 {
        v |= 0x10;
    }
    if b & TB_VIEW != 0 {
        v |= 0x20;
    }
    if b & TB_L3 != 0 {
        v |= 0x40;
    }
    if b & TB_R3 != 0 {
        v |= 0x80;
    }
    v
}

fn put_le16(out: &mut [u8], off: usize, v: i16) {
    let bytes = v.to_le_bytes();
    out[off] = bytes[0];
    out[off + 1] = bytes[1];
}

fn pad_norm_u16(v: i16, maxv: u16) -> u16 {
    let t = (i32::from(v) + 32768).clamp(0, 65535);
    ((t * i32::from(maxv)) / 65535) as u16
}

fn touch_half_x(v: i16, right_half: bool) -> u16 {
    let half_max = TOUCH_PAD_W / 2 - 1;
    let x = pad_norm_u16(v, half_max);
    if right_half { TOUCH_PAD_W / 2 + x } else { x }
}

fn touch_y_inv(v: i16) -> u16 {
    let max_y = TOUCH_PAD_H - 1;
    max_y - pad_norm_u16(v, max_y)
}

fn touch_pack_stateful_point(
    state: &mut DsState,
    base: &mut [u8],
    finger: usize,
    touch: bool,
    source: u8,
    x: u16,
    y: u16,
) {
    let st = &mut state.touch[finger];
    if touch {
        if !st.down || st.source != source {
            st.id = st.id.wrapping_add(1) & 0x7F;
            st.source = source;
        }
        st.down = true;
        st.x = x;
        st.y = y;
    } else if st.down {
        st.down = false;
    }
    let f = &mut base[finger * 4..finger * 4 + 4];
    f[0] = st.id | if st.down { 0x00 } else { 0x80 };
    f[1] = st.x as u8;
    f[2] = ((st.x >> 8) & 0x0F) as u8 | (((st.y & 0x0F) as u8) << 4);
    f[3] = ((st.y >> 4) & 0xFF) as u8;
}

#[allow(clippy::too_many_arguments)]
fn touch_pack_pads_stateful(
    state: &mut DsState,
    pts: &mut [u8],
    l_touch: bool,
    r_touch: bool,
    lx: u16,
    ly: u16,
    rx: u16,
    ry: u16,
) {
    if l_touch && r_touch {
        touch_pack_stateful_point(state, pts, 0, true, 1, lx, ly);
        touch_pack_stateful_point(state, pts, 1, true, 2, rx, ry);
    } else if l_touch {
        touch_pack_stateful_point(state, pts, 0, true, 1, lx, ly);
        touch_pack_stateful_point(state, pts, 1, false, 0, 0, 0);
    } else if r_touch {
        touch_pack_stateful_point(state, pts, 0, true, 2, rx, ry);
        touch_pack_stateful_point(state, pts, 1, false, 0, 0, 0);
    } else {
        touch_pack_stateful_point(state, pts, 0, false, 0, 0, 0);
        touch_pack_stateful_point(state, pts, 1, false, 0, 0, 0);
    }
}

impl DsState {
    /// Returns the current host-side sensor timestamp without advancing it.
    #[must_use]
    pub fn current_timestamp(&self) -> u32 {
        self.host_ts_us
    }

    /// Produces a monotonic microsecond timestamp for the `DualSense` sensor clock.
    ///
    /// `raw_ts` is the controller's IMU timestamp for a fresh sample, or `None`
    /// for neutral/periodic reports. Fresh samples preserve their inter-sample
    /// spacing (critical when one `0xF1` reply carries two input samples); a
    /// neutral report re-anchors to `host_now_us` so link drops/reconnects cannot
    /// create a large host-side timestamp jump.
    pub fn next_timestamp(&mut self, raw_ts: Option<u32>, host_now_us: u32) -> u32 {
        let Some(raw) = raw_ts else {
            self.host_ts_us = host_now_us;
            self.last_raw_ts = None;
            return self.host_ts_us;
        };
        let prev = self.last_raw_ts;
        let next = match prev {
            Some(prev_raw) => {
                let delta = raw.wrapping_sub(prev_raw);
                if delta > 0 && delta <= 50_000 {
                    self.host_ts_us.wrapping_add(delta)
                } else {
                    self.host_ts_us.wrapping_add(4_000)
                }
            }
            None => host_now_us,
        };
        self.host_ts_us = next;
        self.last_raw_ts = Some(raw);
        next
    }
}

/// Builds the 63-byte body of a `DualSense` USB input report (`0x01`).
///
/// `input` is the latest decoded SC2 report; `state` holds the per-device
/// sequence counter and touchpad contact IDs.
#[must_use]
pub fn build_input_report(
    input: &PuckInput,
    state: &mut DsState,
    gyro_bias: [i16; 3],
    remap: [u8; 4],
) -> [u8; DS_INPUT_BODY_LEN] {
    let raw = input.buttons;
    let b = ps_buttons_from_steam(raw, remap);

    let mut out = [0u8; DS_INPUT_BODY_LEN];
    out[0] = sw_stick(input.lx, false);
    out[1] = sw_stick(input.ly, true);
    out[2] = sw_stick(input.rx, false);
    out[3] = sw_stick(input.ry, true);
    out[4] = input.lt;
    out[5] = input.rt;
    out[6] = state.seq;
    state.seq = state.seq.wrapping_add(1);
    out[7] = hat_nibble(b) | face_nibble(b);
    out[8] = shoulders_byte(b, input.lt, input.rt);
    out[9] = u8::from(b & TB_STEAM != 0)
        | (u8::from(b & TB_TOUCH != 0 || b & TB_LPADC != 0 || b & TB_RPADC != 0) << 1)
        | (u8::from(b & TB_MUTE != 0) << 2);

    // IMU coordinate permutation shared by DualSense/DS4.
    // SC2 accelerometer is +/-2 g at 16384 counts/g while DualSense is +/-4 g
    // at 8192 counts/g, so halve accel to deliver the same physical scale.
    // Gyro is already at the DualSense raw scale (16.384 counts/deg/s) and is
    // normalized by the feature-0x05 calibration sensitivity of 64.
    let gx = input.gx.wrapping_sub(gyro_bias[0]);
    let gy = input.gy.wrapping_sub(gyro_bias[1]);
    let gz = input.gz.wrapping_sub(gyro_bias[2]);
    put_le16(&mut out, 15, gx);
    put_le16(&mut out, 17, gz);
    put_le16(&mut out, 19, gy.wrapping_neg());
    put_le16(&mut out, 21, input.ax / 2);
    put_le16(&mut out, 23, input.az / 2);
    put_le16(&mut out, 25, input.ay.wrapping_neg() / 2);

    // SDL treats the normal DualSense sensor timestamp as ~1/3 us ticks.
    let timestamp = input.imu_timestamp_us.wrapping_mul(3);
    out[27..31].copy_from_slice(&timestamp.to_le_bytes());

    // Trackpads map to the left/right halves of the `DualSense` touchpad.
    let l_touch = raw & (TB_LPADT | TB_LPADC) != 0;
    let r_touch = raw & (TB_RPADT | TB_RPADC) != 0;
    let mut lx = touch_half_x(input.lpx, false);
    let mut ly = touch_y_inv(input.lpy);
    let mut rx = touch_half_x(input.rpx, true);
    let mut ry = touch_y_inv(input.rpy);
    if l_touch && raw & TB_LPADT == 0 {
        lx = TOUCH_PAD_W / 4;
        ly = TOUCH_PAD_H / 2;
    }
    if r_touch && raw & TB_RPADT == 0 {
        rx = TOUCH_PAD_W / 4 * 3;
        ry = TOUCH_PAD_H / 2;
    }
    touch_pack_pads_stateful(state, &mut out[32..40], l_touch, r_touch, lx, ly, rx, ry);

    // Charging + 100% battery (`OpenPuck`'s live-captured constant).
    out[52] = 0x1A;
    out
}

fn put_calib(buf: &mut [u8], off: usize, v: i16) {
    put_le16(buf, off, v);
}

/// Fills the 40-byte `DualSense` motion calibration payload (after the report id).
pub fn fill_motion_calibration(buf: &mut [u8]) {
    if buf.len() < 40 {
        return;
    }
    buf[..40].fill(0);
    // SC2 raw gyro is 16.384 counts/deg/s; the DualSense host normalizes with
    // sensitivity = (speed_plus + speed_minus) * 1024 / (plus - minus).
    // 256 * 1024 / 4096 = 64, which maps SC2 raw counts to the host's
    // 1024 counts/deg/s (the OpenPuck values of +/-2844 / speed 2844+2844
    // produce sensitivity 1024, i.e. 16x too sensitive).
    put_calib(buf, 6, 2048);
    put_calib(buf, 8, -2048);
    put_calib(buf, 10, 2048);
    put_calib(buf, 12, -2048);
    put_calib(buf, 14, 2048);
    put_calib(buf, 16, -2048);
    put_calib(buf, 18, 128);
    put_calib(buf, 20, 128);
    put_calib(buf, 22, 8192);
    put_calib(buf, 24, -8192);
    put_calib(buf, 26, 8192);
    put_calib(buf, 28, -8192);
    put_calib(buf, 30, 8192);
    put_calib(buf, 32, -8192);
}

/// Builds a complete `DualSense` feature report (report id followed by payload)
/// into `buf` and returns the total byte count.
///
/// Supports the reports needed by Linux `hid-playstation` and SDL:
/// - `0x03`: capabilities (48 bytes total)
/// - `0x05`: motion calibration (41 bytes total)
/// - `0x09`: pairing info / MAC (20 bytes total)
/// - `0x20`: firmware info (64 bytes total)
#[must_use]
pub fn write_feature_report(rid: u8, mac: &[u8; 6], buf: &mut [u8]) -> Option<usize> {
    let mut payload = [0u8; 63];
    let plen = match rid {
        0x03 => {
            payload[0] = 0x00;
            payload[1] = 0x28;
            payload[2] = 0x01;
            payload[3] = 0x00;
            payload[4] = 0x0E;
            47
        }
        0x05 => {
            fill_motion_calibration(&mut payload);
            40
        }
        0x09 => {
            payload[..6].copy_from_slice(mac);
            19
        }
        0x20 => {
            payload = PS5_FIRMWARE_INFO;
            63
        }
        _ => return None,
    };
    if buf.len() < 1 + plen {
        return None;
    }
    buf[0] = rid;
    buf[1..=plen].copy_from_slice(&payload[..plen]);
    Some(1 + plen)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn neutral_input_report() {
        let mut st = DsState::new();
        let rep = build_input_report(&PuckInput::default(), &mut st, [0; 3], [5, 6, 7, 8]);
        assert_eq!(&rep[..4], &[0x80, 0x80, 0x80, 0x80]);
        assert_eq!(rep[4], 0);
        assert_eq!(rep[5], 0);
        assert_eq!(rep[6], 0);
        assert_eq!(rep[7], 0x08);
        assert_eq!(rep[8], 0);
        assert_eq!(rep[9], 0);
        assert!(rep[15..31].iter().all(|&b| b == 0));
        assert_eq!(rep[52], 0x1A);
        let rep2 = build_input_report(&PuckInput::default(), &mut st, [0; 3], [5, 6, 7, 8]);
        assert_eq!(rep2[6], 1);
    }

    #[test]
    fn imu_mapping_and_timestamp() {
        let mut st = DsState::new();
        let input = PuckInput {
            gx: 0x0102,
            gy: 0x0304,
            gz: 0x0506,
            ax: 0x0708,
            ay: 0x090A,
            az: 0x0B0C,
            imu_timestamp_us: 0x0011_2233,
            ..PuckInput::default()
        };
        let rep = build_input_report(&input, &mut st, [0; 3], [5, 6, 7, 8]);
        assert_eq!(&rep[15..17], &0x0102u16.to_le_bytes());
        assert_eq!(&rep[17..19], &0x0506u16.to_le_bytes());
        assert_eq!(&rep[19..21], &(-0x0304i16).to_le_bytes());
        assert_eq!(&rep[21..23], &(0x0708i16 / 2).to_le_bytes());
        assert_eq!(&rep[23..25], &(0x0B0Ci16 / 2).to_le_bytes());
        assert_eq!(&rep[25..27], &((-0x090Ai16) / 2).to_le_bytes());
        assert_eq!(&rep[27..31], &0x0033_6699u32.to_le_bytes());
    }

    #[test]
    fn buttons_and_triggers() {
        let mut st = DsState::new();
        let input = PuckInput {
            buttons: TB_A | TB_Y | TB_L4 | TB_R5 | TB_DUP,
            lt: 200,
            rt: 10,
            ..PuckInput::default()
        };
        let rep = build_input_report(&input, &mut st, [0; 3], [5, 6, 7, 8]);
        assert_eq!(rep[7], 0x20 | 0x80); // up hat (0) + Cross + Triangle
        // L1 from L4, L2 from analog lt, R3 from R5; no R1/R2.
        assert_eq!(rep[8], 0x01 | 0x04 | 0x80);
    }

    #[test]
    fn back_paddle_remap() {
        let mut st = DsState::new();
        let input = PuckInput {
            buttons: TB_L4 | TB_R4 | TB_L5 | TB_R5,
            ..PuckInput::default()
        };
        let rep = build_input_report(&input, &mut st, [0; 3], [5, 6, 7, 8]);
        assert_eq!(rep[8], 0x01 | 0x02 | 0x40 | 0x80); // LB, RB, L3, R3
        let rep = build_input_report(&input, &mut st, [0; 3], [1, 19, 17, 0]);
        assert_eq!(rep[7] & 0x20, 0x20); // A
        assert_eq!(rep[8], 0x04); // L2 digital
        assert_eq!(rep[9], 0x04); // mute
    }

    #[test]
    fn touchpad_contact_ids() {
        let mut st = DsState::new();
        let input = PuckInput {
            buttons: TB_LPADT,
            lpx: 0,
            lpy: 0,
            ..PuckInput::default()
        };
        let rep = build_input_report(&input, &mut st, [0; 3], [5, 6, 7, 8]);
        assert_eq!(rep[32] & 0x80, 0); // finger 0 down
        assert_eq!(rep[36] & 0x80, 0x80); // finger 1 up
        let rep2 = build_input_report(&PuckInput::default(), &mut st, [0; 3], [5, 6, 7, 8]);
        assert_eq!(rep2[32] & 0x80, 0x80);
    }

    #[test]
    fn feature_reports() {
        let mac = [0x00, 0x1B, 0xDC, 0x4F, 0x55, 0x60];
        let mut buf = [0u8; 64];

        let n = write_feature_report(0x05, &mac, &mut buf).unwrap();
        assert_eq!(n, 41);
        assert_eq!(buf[0], 0x05);
        assert_eq!(&buf[7..=8], &2048i16.to_le_bytes());
        assert_eq!(&buf[9..=10], &(-2048i16).to_le_bytes());
        // Sensitivity = (128 + 128) * 1024 / (2048 - -2048) = 64.
        assert_eq!(&buf[19..=20], &128i16.to_le_bytes());
        assert_eq!(&buf[21..=22], &128i16.to_le_bytes());

        let n = write_feature_report(0x09, &mac, &mut buf).unwrap();
        assert_eq!(n, 20);
        assert_eq!(buf[0], 0x09);
        assert_eq!(&buf[1..7], &mac);

        let n = write_feature_report(0x20, &mac, &mut buf).unwrap();
        assert_eq!(n, 64);
        assert_eq!(buf[0], 0x20);
        assert_eq!(&buf[1..64], &PS5_FIRMWARE_INFO);

        let n = write_feature_report(0x03, &mac, &mut buf).unwrap();
        assert_eq!(n, 48);
        assert_eq!(&buf[..5], &[0x03, 0x00, 0x28, 0x01, 0x00]);
        assert_eq!(buf[5], 0x0E);

        assert!(write_feature_report(0x99, &mac, &mut buf).is_none());
    }

    #[test]
    fn active_input_blocks_gyro_calibration() {
        let mut cal = GyroCalibration::new();
        let active = PuckInput {
            buttons: 0x1,
            az: 16_384,
            gx: 107,
            gy: 450,
            gz: 104,
            ..PuckInput::default()
        };
        for _ in 0..GYRO_CAL_SAMPLES * 2 {
            cal.observe(&active);
        }
        assert!(!cal.is_calibrated());
        assert_eq!(cal.bias(), [0, 0, 0]);
    }

    #[test]
    fn stationary_gyro_bias_is_removed() {
        let mut cal = GyroCalibration::new();
        let raw = PuckInput {
            ax: 0,
            ay: 0,
            az: 16_384,
            gx: 107,
            gy: 450,
            gz: 104,
            ..PuckInput::default()
        };
        for _ in 0..GYRO_CAL_SAMPLES - 1 {
            cal.observe(&raw);
            assert!(!cal.is_calibrated());
        }
        cal.observe(&raw);
        assert!(cal.is_calibrated());
        assert_eq!(cal.bias(), [107, 450, 104]);

        let mut st = DsState::new();
        let rep = build_input_report(&raw, &mut st, cal.bias(), [5, 6, 7, 8]);
        assert!(rep[15..21].iter().all(|&b| b == 0));
        assert_eq!(&rep[21..23], &0i16.to_le_bytes());
        assert_eq!(&rep[23..25], &(16_384i16 / 2).to_le_bytes());
        assert_eq!(&rep[25..27], &0i16.to_le_bytes());
    }

    #[test]
    fn moving_gyro_does_not_calibrate() {
        let mut cal = GyroCalibration::new();
        for i in 0..GYRO_CAL_SAMPLES * 2 {
            let step = i16::from((i as u8).wrapping_mul(16));
            let input = PuckInput {
                az: 16_384,
                gx: step,
                ..PuckInput::default()
            };
            cal.observe(&input);
        }
        assert!(!cal.is_calibrated());
        assert_eq!(cal.bias(), [0, 0, 0]);
    }

    #[test]
    fn dualsense_report_subtracts_gyro_bias() {
        let mut st = DsState::new();
        let input = PuckInput {
            gx: 110,
            gy: 460,
            gz: 110,
            ..PuckInput::default()
        };
        let rep = build_input_report(&input, &mut st, [107, 450, 104], [5, 6, 7, 8]);
        let gx = u16::from_le_bytes([rep[15], rep[16]]);
        let gy = u16::from_le_bytes([rep[17], rep[18]]);
        let gz = i16::from_le_bytes([rep[19], rep[20]]);
        assert_eq!(gx, 3);
        assert_eq!(gy, 6);
        assert_eq!(gz, -10);
    }
}
