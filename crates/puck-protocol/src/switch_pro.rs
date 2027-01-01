// SPDX-License-Identifier: AGPL-3.0-only
//! Nintendo Switch Pro Controller USB protocol for the `PhantomPuck`.
//!
//! The USB layer exposes a single `Pro Controller` HID interface
//! (`057E:2009`) using `OpenPuck`'s report descriptor and runs this state machine
//! for the USB handshake (`0x80`/`0x81`), subcommands (`0x01`/`0x21`), SPI
//! calibration reads, streaming `0x30` input reports (with gyro/accel), and
//! HD-rumble decoding.
#![allow(missing_docs)]

use crate::puck::PuckInput;

/// Input report body length (one report id byte is added by the USB writer).
pub const SWPRO_REPORT_LEN: usize = 63;
/// Depth of the handshake/subcommand reply queue.
pub const SWPRO_REPLY_QLEN: usize = 8;
/// Trigger threshold for digital ZL/ZR.
const SW_TRIG_ON: u8 = 40;

// SC2 button masks.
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
const TB_STEAM: u32 = 0x1_0000;
const TB_L4: u32 = 0x2_0000;
const TB_L5: u32 = 0x4_0000;
const TB_LB: u32 = 0x8_0000;
const TB_R2: u32 = 0x80_0000;
const TB_L2: u32 = 0x0800_0000;
const TB_BACK4: u32 = 0x0006_0180;

// Switch Pro button bits in the report's 3-byte button field.
const JC_BTN_Y: u32 = 1 << 0;
const JC_BTN_X: u32 = 1 << 1;
const JC_BTN_B: u32 = 1 << 2;
const JC_BTN_A: u32 = 1 << 3;
const JC_BTN_R: u32 = 1 << 6;
const JC_BTN_ZR: u32 = 1 << 7;
const JC_BTN_MINUS: u32 = 1 << 8;
const JC_BTN_PLUS: u32 = 1 << 9;
const JC_BTN_RSTICK: u32 = 1 << 10;
const JC_BTN_LSTICK: u32 = 1 << 11;
const JC_BTN_HOME: u32 = 1 << 12;
const JC_BTN_CAPTURE: u32 = 1 << 13;
const JC_BTN_DOWN: u32 = 1 << 16;
const JC_BTN_UP: u32 = 1 << 17;
const JC_BTN_RIGHT: u32 = 1 << 18;
const JC_BTN_LEFT: u32 = 1 << 19;
const JC_BTN_L: u32 = 1 << 22;
const JC_BTN_ZL: u32 = 1 << 23;

const HDR_AMP_MIN: i16 = -256;
const HDR_AMP_OFF: i16 = -256;

/// One queued input reply (`0x81` USB handshake reply or `0x21` subcommand reply).
#[derive(Clone, Copy)]
pub struct SwReply {
    pub rid: u8,
    pub data: [u8; SWPRO_REPORT_LEN],
}

#[derive(Clone, Copy)]
struct HdrBands {
    lo: i16,
    hi: i16,
}

impl HdrBands {
    const fn off() -> Self {
        Self {
            lo: HDR_AMP_OFF,
            hi: HDR_AMP_OFF,
        }
    }
}

/// Static factory SPI calibration blocks (copied from `OpenPuck`).
const SPI_IMU_CAL: [u8; 24] = [
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x40, 0x00, 0x40, 0x00, 0x40, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x3B, 0x34, 0x3B, 0x34, 0x3B, 0x34,
];
const SPI_PARAMS1: [u8; 24] = [
    0x50, 0xFD, 0x00, 0x00, 0xC6, 0x0F, 0x0F, 0x30, 0x61, 0x96, 0x30, 0xF3, 0xD4, 0x14, 0x54, 0x41,
    0x15, 0x54, 0xC7, 0x79, 0x9C, 0x33, 0x36, 0x63,
];
const SPI_PARAMS2: [u8; 18] = [
    0x0F, 0x30, 0x61, 0x96, 0x30, 0xF3, 0xD4, 0x14, 0x54, 0x41, 0x15, 0x54, 0xC7, 0x79, 0x9C, 0x33,
    0x36, 0x63,
];
const SPI_COLOR: [u8; 13] = [
    0x32, 0x32, 0x32, 0xE6, 0xE6, 0xE6, 0x32, 0x32, 0x32, 0x32, 0x32, 0x32, 0xFF,
];

const BT_PAIR_2: [u8; 31] = [
    0x02, 0xE5, 0xC8, 0xE4, 0x92, 0x05, 0xFF, 0xC9, 0x8A, 0x7D, 0xEA, 0x15, 0xF6, 0x19, 0xBA, 0x82,
    0x13, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
];
const BT_PAIR_3: [u8; 31] = [
    0x03, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
];

/// Fixed-point `exp2(u/32) * 65535` table for HD-rumble amplitudes.
const HDR_LEVELS: [u16; 257] = [
    0, 0, 267, 273, 279, 285, 292, 298, 304, 311, 318, 325, 332, 339, 347, 354, 362, 370, 378, 386,
    395, 403, 412, 421, 431, 440, 450, 459, 469, 480, 490, 501, 512, 523, 535, 546, 558, 571, 583,
    596, 609, 622, 636, 650, 664, 679, 693, 709, 724, 740, 756, 773, 790, 807, 825, 843, 861, 880,
    899, 919, 939, 960, 981, 1002, 1024, 1046, 1069, 1093, 1117, 1141, 1166, 1192, 1218, 1244,
    1272, 1299, 1328, 1357, 1387, 1417, 1448, 1480, 1512, 1545, 1579, 1614, 1649, 1685, 1722, 1760,
    1798, 1838, 1878, 1919, 1961, 2004, 2048, 2093, 2139, 2185, 2233, 2282, 2332, 2383, 2435, 2489,
    2543, 2599, 2656, 2714, 2773, 2834, 2896, 2960, 3024, 3091, 3158, 3228, 3298, 3370, 3444, 3520,
    3597, 3676, 3756, 3838, 3922, 4008, 4096, 4186, 4277, 4371, 4467, 4564, 4664, 4767, 4871, 4978,
    5087, 5198, 5312, 5428, 5547, 5668, 5793, 5919, 6049, 6181, 6317, 6455, 6596, 6741, 6889, 7039,
    7193, 7351, 7512, 7676, 7845, 8016, 8192, 8371, 8555, 8742, 8933, 9129, 9329, 9533, 9742, 9955,
    10173, 10396, 10624, 10856, 11094, 11337, 11585, 11839, 12098, 12363, 12634, 12910, 13193,
    13482, 13777, 14079, 14387, 14702, 15024, 15353, 15689, 16033, 16384, 16743, 17109, 17484,
    17867, 18258, 18658, 19066, 19484, 19910, 20346, 20792, 21247, 21712, 22188, 22674, 23170,
    23677, 24196, 24726, 25267, 25820, 26386, 26964, 27554, 28157, 28774, 29404, 30048, 30706,
    31378, 32065, 32768, 33485, 34218, 34968, 35733, 36516, 37315, 38132, 38967, 39821, 40693,
    41584, 42494, 43425, 44376, 45347, 46340, 47355, 48392, 49452, 50534, 51641, 52772, 53927,
    55108, 56315, 57548, 58808, 60096, 61412, 62757, 64131, 65535,
];

/// Switch Pro protocol state (handshake, SPI calibration mirror, rumble state).
pub struct SwitchState {
    mac: [u8; 6],
    report_mode: u8,
    timer: u8,
    replies: [SwReply; SWPRO_REPLY_QLEN],
    reply_head: u8,
    reply_tail: u8,
    user_cal: [u8; 0x100],
    stick_cal: [u8; 18],
    hdr_state: [HdrBands; 2],
    rumble_lo: u16,
    rumble_hi: u16,
}

impl SwitchState {
    /// Creates the Switch Pro handshake/calibration state.
    #[must_use]
    pub fn new() -> Self {
        Self {
            mac: [0x7C, 0xBB, 0x8A, 0x00, 0x00, 0x10],
            report_mode: 0,
            timer: 0,
            replies: [SwReply {
                rid: 0,
                data: [0; SWPRO_REPORT_LEN],
            }; SWPRO_REPLY_QLEN],
            reply_head: 0,
            reply_tail: 0,
            user_cal: [0xFF; 0x100],
            stick_cal: build_stick_cal(),
            hdr_state: [HdrBands::off(), HdrBands::off()],
            rumble_lo: 0,
            rumble_hi: 0,
        }
    }

    /// Sets the controller MAC exposed to the host (subcommand `0x02` and `0x80` replies).
    pub fn set_mac(&mut self, mac: [u8; 6]) {
        self.mac = mac;
    }

    /// Clears the HD-rumble decoder and deduplication state.
    pub fn reset_rumble(&mut self) {
        self.hdr_state = [HdrBands::off(), HdrBands::off()];
        self.rumble_lo = 0;
        self.rumble_hi = 0;
    }

    /// Clears per-connection handshake state (called on USB reconfiguration).
    pub fn reset_session(&mut self) {
        self.report_mode = 0;
        self.timer = 0;
        self.reply_head = 0;
        self.reply_tail = 0;
        self.reset_rumble();
    }

    /// Restores a persisted 0x8000 SPI user-calibration mirror.
    pub fn set_user_cal(&mut self, cal: [u8; 0x100]) {
        self.user_cal = cal;
    }

    /// Returns the current 0x8000 SPI user-calibration mirror.
    #[must_use]
    pub fn user_cal(&self) -> [u8; 0x100] {
        self.user_cal
    }

    /// True once the host has selected input report mode `0x30`.
    #[must_use]
    pub fn report_mode_selected(&self) -> bool {
        self.report_mode == 0x30
    }

    /// Peeks the oldest queued handshake/subcommand reply.
    #[must_use]
    pub fn peek_reply(&self) -> Option<SwReply> {
        if self.reply_head == self.reply_tail {
            None
        } else {
            Some(self.replies[usize::from(self.reply_head)])
        }
    }

    /// Pops the oldest queued handshake/subcommand reply.
    pub fn pop_reply(&mut self) -> Option<SwReply> {
        let reply = self.peek_reply()?;
        self.reply_head = ((usize::from(self.reply_head) + 1) % SWPRO_REPLY_QLEN) as u8;
        Some(reply)
    }

    fn enqueue(&mut self, rid: u8, data: &[u8]) {
        let tail = usize::from(self.reply_tail);
        let next = ((tail + 1) % SWPRO_REPLY_QLEN) as u8;
        if next == self.reply_head {
            return;
        }
        let mut rep = SwReply {
            rid,
            data: [0; SWPRO_REPORT_LEN],
        };
        let n = data.len().min(SWPRO_REPORT_LEN);
        rep.data[..n].copy_from_slice(&data[..n]);
        self.replies[tail] = rep;
        self.reply_tail = next;
    }

    fn jc_input_prefix(
        &mut self,
        out: &mut [u8; SWPRO_REPORT_LEN],
        input: &PuckInput,
        remap: [u8; 4],
        battery_pct: u8,
        battery_state: u8,
    ) {
        let b = input.buttons;
        let mut jc = 0u32;
        // Mirror OpenPuck: while the mode-switch chord is held, hide face/d-pad.
        let mut mapped = b;
        if (mapped & TB_BACK4) == TB_BACK4 {
            mapped &= !(TB_A | TB_B | TB_X | TB_Y | TB_DUP | TB_DDN | TB_DLF | TB_DRT);
        }
        // Physical face-button layout differs between SC2/Xbox and Switch:
        // SC2 south (A) -> Switch B (bottom), SC2 east (B) -> Switch A (right),
        // SC2 west (X) -> Switch Y (left), SC2 north (Y) -> Switch X (top).
        // This matches OpenPuck's ET_SWITCH g_abSwap = 1 default.
        if mapped & TB_Y != 0 {
            jc |= JC_BTN_X;
        }
        if mapped & TB_B != 0 {
            jc |= JC_BTN_A;
        }
        if mapped & TB_A != 0 {
            jc |= JC_BTN_B;
        }
        if mapped & TB_X != 0 {
            jc |= JC_BTN_Y;
        }
        if mapped & TB_LB != 0 {
            jc |= JC_BTN_L;
        }
        if mapped & TB_RB != 0 {
            jc |= JC_BTN_R;
        }
        if input.lt >= SW_TRIG_ON || mapped & TB_L2 != 0 {
            jc |= JC_BTN_ZL;
        }
        if input.rt >= SW_TRIG_ON || mapped & TB_R2 != 0 {
            jc |= JC_BTN_ZR;
        }
        if mapped & TB_VIEW != 0 {
            jc |= JC_BTN_PLUS;
        }
        if mapped & TB_MENU != 0 {
            jc |= JC_BTN_MINUS;
        }
        if mapped & TB_L3 != 0 {
            jc |= JC_BTN_LSTICK;
        }
        if mapped & TB_R3 != 0 {
            jc |= JC_BTN_RSTICK;
        }
        if mapped & TB_STEAM != 0 {
            jc |= JC_BTN_HOME;
        }
        if mapped & TB_DDN != 0 {
            jc |= JC_BTN_DOWN;
        }
        if mapped & TB_DUP != 0 {
            jc |= JC_BTN_UP;
        }
        if mapped & TB_DRT != 0 {
            jc |= JC_BTN_RIGHT;
        }
        if mapped & TB_DLF != 0 {
            jc |= JC_BTN_LEFT;
        }
        let back_bits = [TB_L4, TB_R4, TB_L5, TB_R5];
        for (i, raw_bit) in back_bits.iter().enumerate() {
            if b & raw_bit != 0 {
                jc |= code_to_jc(remap[i]);
            }
        }
        out[0] = self.timer;
        self.timer = self.timer.wrapping_add(1);
        let cap = if battery_pct >= 70 {
            4u8
        } else if battery_pct >= 50 {
            3
        } else if battery_pct >= 30 {
            2
        } else {
            u8::from(battery_pct >= 10)
        };
        let chg = if battery_state == 2 { 0x10 } else { 0x00 };
        out[1] = ((cap << 1) << 4) | chg;
        out[2] = (jc & 0xFF) as u8;
        out[3] = ((jc >> 8) & 0xFF) as u8;
        out[4] = ((jc >> 16) & 0xFF) as u8;
        let (lx, ly, rx, ry) = (input.lx, input.ly, input.rx, input.ry);
        pack_stick(&mut out[5..8], lx, ly);
        pack_stick(&mut out[8..11], rx, ry);
        out[11] = 0x09;
    }

    fn spi_read(&self, addr: u32, len: u8, dst: &mut [u8]) {
        for (i, slot) in dst.iter_mut().enumerate().take(usize::from(len)) {
            let a = addr.wrapping_add(i as u32);
            *slot = if (0x6020..0x6020 + 24).contains(&a) {
                SPI_IMU_CAL[(a - 0x6020) as usize]
            } else if (0x603D..0x603D + 18).contains(&a) {
                self.stick_cal[(a - 0x603D) as usize]
            } else if (0x6050..0x6050 + 13).contains(&a) {
                SPI_COLOR[(a - 0x6050) as usize]
            } else if (0x6080..0x6080 + 24).contains(&a) {
                SPI_PARAMS1[(a - 0x6080) as usize]
            } else if (0x6098..0x6098 + 18).contains(&a) {
                SPI_PARAMS2[(a - 0x6098) as usize]
            } else if (0x8000..0x8100).contains(&a) {
                self.user_cal[(a - 0x8000) as usize]
            } else {
                0xFF
            };
        }
    }

    fn spi_write_user_cal(&mut self, addr: u32, data: &[u8]) -> bool {
        let mut changed = false;
        for (i, &byte) in data.iter().enumerate() {
            let a = addr.wrapping_add(i as u32);
            if (0x8000..0x8100).contains(&a) {
                let idx = (a - 0x8000) as usize;
                if self.user_cal[idx] != byte {
                    self.user_cal[idx] = byte;
                    changed = true;
                }
            }
        }
        changed
    }

    /// Handles a Switch output report (`0x80` handshake, `0x01` subcommand, `0x10` rumble).
    ///
    /// Returns `(rumble_change, calibration_changed)` where `rumble_change` is
    /// the new `(low, high)` motor level pair when it changed.
    #[allow(clippy::too_many_arguments)]
    #[allow(clippy::too_many_lines)]
    pub fn handle_output(
        &mut self,
        rid: u8,
        body: &[u8],
        input: &PuckInput,
        remap: [u8; 4],
        battery_pct: u8,
        battery_state: u8,
    ) -> (Option<(u16, u16)>, bool) {
        let mut cal_dirty = false;
        let mut rumble = None;

        if rid == 0x80 {
            match body.first().copied() {
                Some(0x01) => {
                    let mut data = [0u8; SWPRO_REPORT_LEN];
                    data[0] = 0x01;
                    data[1] = 0x00;
                    data[2] = 0x03;
                    data[3..9].copy_from_slice(&self.mac);
                    self.enqueue(0x81, &data);
                }
                Some(0x02) => self.enqueue(0x81, &[0x02]),
                Some(0x03) => self.enqueue(0x81, &[0x03]),
                _ => {}
            }
            return (None, false);
        }

        if rid == 0x01 {
            if body.len() < 10 {
                return (None, false);
            }
            rumble = self.decode_rumble(&body[1..9]);
            let sub = body[9];
            let args = &body[10..];
            let mut p = [0u8; SWPRO_REPORT_LEN];
            self.jc_input_prefix(&mut p, input, remap, battery_pct, battery_state);
            p[13] = sub;
            match sub {
                0x01 => {
                    let typ = args.first().copied().unwrap_or(3);
                    p[12] = 0x81;
                    match typ {
                        1 => {
                            p[14] = 0x01;
                            p[15..21].copy_from_slice(&self.mac);
                            p[21] = 0x00;
                            p[22] = 0x25;
                            p[23] = 0x08;
                            p[24..38].copy_from_slice(b"Pro Controller");
                            p[38] = 0x00;
                            p[39] = 0x00;
                            p[40] = 0x00;
                            p[41] = 0x00;
                            p[42] = 0x00;
                            p[43] = 0x68;
                        }
                        2 => p[14..45].copy_from_slice(&BT_PAIR_2),
                        _ => p[14..45].copy_from_slice(&BT_PAIR_3),
                    }
                }
                0x02 => {
                    p[12] = 0x82;
                    p[14] = 0x03;
                    p[15] = 0x48;
                    p[16] = 0x03;
                    p[17] = 0x02;
                    p[18..24].copy_from_slice(&self.mac);
                    p[24] = 0x01;
                    p[25] = 0x01;
                }
                0x10 => {
                    if args.len() < 5 {
                        p[12] = 0x80;
                    } else {
                        let a = u32::from(args[0])
                            | (u32::from(args[1]) << 8)
                            | (u32::from(args[2]) << 16)
                            | (u32::from(args[3]) << 24);
                        let rl = args[4].min(0x1D);
                        p[12] = 0x90;
                        p[14] = args[0];
                        p[15] = args[1];
                        p[16] = args[2];
                        p[17] = args[3];
                        p[18] = rl;
                        self.spi_read(a, rl, &mut p[19..19 + usize::from(rl)]);
                    }
                }
                0x11 => {
                    if args.len() >= 5 {
                        let a = u32::from(args[0])
                            | (u32::from(args[1]) << 8)
                            | (u32::from(args[2]) << 16)
                            | (u32::from(args[3]) << 24);
                        cal_dirty = self.spi_write_user_cal(a, &args[5..]);
                    }
                    p[12] = 0x80;
                }
                0x03 => {
                    if args.first().copied() == Some(0x30) {
                        self.report_mode = 0x30;
                    }
                    p[12] = 0x80;
                }
                0x04 => {
                    p[12] = 0x83;
                    p[14] = 0x00;
                    p[15] = 0xCC;
                    p[16] = 0x00;
                    p[17] = 0xEE;
                    p[18] = 0x00;
                    p[19] = 0xFF;
                }
                0x21 => p[12] = 0xA0,
                _ => p[12] = 0x80,
            }
            self.enqueue(0x21, &p);
            return (rumble, cal_dirty);
        }

        if rid == 0x10 && body.len() >= 9 {
            rumble = self.decode_rumble(&body[1..9]);
        }
        (rumble, cal_dirty)
    }

    /// Builds a 63-byte Switch report `0x30` body with 3 IMU samples.
    #[must_use]
    pub fn build_input_report(
        &mut self,
        input: &PuckInput,
        remap: [u8; 4],
        battery_pct: u8,
        battery_state: u8,
        gyro_bias: [i16; 3],
    ) -> [u8; SWPRO_REPORT_LEN] {
        let mut out = [0u8; SWPRO_REPORT_LEN];
        self.jc_input_prefix(&mut out, input, remap, battery_pct, battery_state);
        // OpenPuck's Switch axis permutation: X <- +ay, Y <- -ax, Z <- +az.
        let ax = input.ay / 4;
        let ay = (-i32::from(input.ax) / 4) as i16;
        let az = input.az / 4;
        let gx = input.gx.wrapping_sub(gyro_bias[0]);
        let gy = input.gy.wrapping_sub(gyro_bias[1]);
        let gz = input.gz.wrapping_sub(gyro_bias[2]);
        let groll = ((i32::from(gy) * 4) / 5) as i16;
        let gpitch = (((-i32::from(gx)) * 9) / 10) as i16;
        let gyaw = ((i32::from(gz) * 9) / 10) as i16;
        for k in 0..3 {
            let o = 12 + k * 12;
            out[o..o + 2].copy_from_slice(&ax.to_le_bytes());
            out[o + 2..o + 4].copy_from_slice(&ay.to_le_bytes());
            out[o + 4..o + 6].copy_from_slice(&az.to_le_bytes());
            out[o + 6..o + 8].copy_from_slice(&groll.to_le_bytes());
            out[o + 8..o + 10].copy_from_slice(&gpitch.to_le_bytes());
            out[o + 10..o + 12].copy_from_slice(&gyaw.to_le_bytes());
        }
        out
    }

    // ---- HD rumble decoder (ported from OpenPuck) ----
    fn hdr_amp7(code: u8) -> i16 {
        if code == 0 {
            return HDR_AMP_MIN;
        }
        if code < 16 {
            8 * i16::from(code) - 248
        } else if code < 32 {
            2 * i16::from(code) - 158
        } else {
            i16::from(code) - 127
        }
    }

    fn hdr_amp5(code: u8, cur: i16) -> i16 {
        if code == 0 {
            return HDR_AMP_OFF;
        }
        if code <= 11 {
            return -16 * i16::from(code - 1);
        }
        let step: i16 = if (17..=19).contains(&code) {
            4
        } else if (20..=22).contains(&code) {
            1
        } else if (26..=28).contains(&code) {
            -1
        } else if (29..=31).contains(&code) {
            -4
        } else {
            0
        };
        cur.saturating_add(step).clamp(HDR_AMP_MIN, 0)
    }

    fn hdr_decode(&mut self, motor: usize, b: &[u8]) -> u16 {
        let state = &mut self.hdr_state[motor];
        let word = u32::from(b[0])
            | (u32::from(b[1]) << 8)
            | (u32::from(b[2]) << 16)
            | (u32::from(b[3]) << 24);
        let field =
            |shift: u8, width: u8| -> u8 { ((word >> shift) & ((1u32 << width) - 1)) as u8 };
        let mut peak = 0u16;
        let sample = |state: &HdrBands, peak: &mut u16| {
            let la = HDR_LEVELS[(i32::from(state.lo) - i32::from(HDR_AMP_MIN)) as usize];
            let ha = HDR_LEVELS[(i32::from(state.hi) - i32::from(HDR_AMP_MIN)) as usize];
            let lv = la.max(ha);
            if lv > *peak {
                *peak = lv;
            }
        };
        match (word >> 30) & 0x3 {
            0 => sample(state, &mut peak),
            1 => {
                if word.trailing_zeros() >= 20 {
                    state.lo = Self::hdr_amp5(field(25, 5), state.lo);
                    state.hi = Self::hdr_amp5(field(20, 5), state.hi);
                    sample(state, &mut peak);
                } else if word.trailing_zeros() >= 2 {
                    state.lo = Self::hdr_amp7(field(23, 7));
                    state.hi = Self::hdr_amp7(field(9, 7));
                    sample(state, &mut peak);
                } else {
                    let want_hi = (word & 1) != 0;
                    let is_freq = ((word >> 2) & 1) != 0;
                    if !is_freq {
                        if want_hi {
                            state.hi = Self::hdr_amp7(field(23, 7));
                        } else {
                            state.lo = Self::hdr_amp7(field(23, 7));
                        }
                    }
                    sample(state, &mut peak);
                    state.lo = Self::hdr_amp5(field(18, 5), state.lo);
                    state.hi = Self::hdr_amp5(field(13, 5), state.hi);
                    sample(state, &mut peak);
                    state.lo = Self::hdr_amp5(field(8, 5), state.lo);
                    state.hi = Self::hdr_amp5(field(3, 5), state.hi);
                    sample(state, &mut peak);
                }
            }
            2 => {
                if word.trailing_zeros() >= 10 {
                    state.lo = Self::hdr_amp5(field(25, 5), state.lo);
                    state.hi = Self::hdr_amp5(field(20, 5), state.hi);
                    sample(state, &mut peak);
                    state.lo = Self::hdr_amp5(field(15, 5), state.lo);
                    state.hi = Self::hdr_amp5(field(10, 5), state.hi);
                    sample(state, &mut peak);
                } else {
                    if word & 1 != 0 {
                        state.hi = Self::hdr_amp7(field(23, 7));
                        state.lo = Self::hdr_amp5(field(18, 5), state.lo);
                    } else {
                        state.lo = Self::hdr_amp7(field(23, 7));
                        state.hi = Self::hdr_amp5(field(18, 5), state.hi);
                    }
                    sample(state, &mut peak);
                    state.lo = Self::hdr_amp5(field(13, 5), state.lo);
                    state.hi = Self::hdr_amp5(field(8, 5), state.hi);
                    sample(state, &mut peak);
                }
            }
            _ => {
                state.lo = Self::hdr_amp5(field(25, 5), state.lo);
                state.hi = Self::hdr_amp5(field(20, 5), state.hi);
                sample(state, &mut peak);
                state.lo = Self::hdr_amp5(field(15, 5), state.lo);
                state.hi = Self::hdr_amp5(field(10, 5), state.hi);
                sample(state, &mut peak);
                state.lo = Self::hdr_amp5(field(5, 5), state.lo);
                state.hi = Self::hdr_amp5(field(0, 5), state.hi);
                sample(state, &mut peak);
            }
        }
        peak
    }

    fn decode_rumble(&mut self, b: &[u8]) -> Option<(u16, u16)> {
        if b.len() < 8 {
            return None;
        }
        let lo = self.hdr_decode(0, &b[0..4]);
        let hi = self.hdr_decode(1, &b[4..8]);
        if lo == self.rumble_lo && hi == self.rumble_hi {
            None
        } else {
            self.rumble_lo = lo;
            self.rumble_hi = hi;
            Some((lo, hi))
        }
    }
}

impl Default for SwitchState {
    fn default() -> Self {
        Self::new()
    }
}

fn code_to_jc(c: u8) -> u32 {
    match c {
        1 => JC_BTN_A,
        2 => JC_BTN_B,
        3 => JC_BTN_X,
        4 => JC_BTN_Y,
        5 => JC_BTN_L,
        6 => JC_BTN_R,
        7 => JC_BTN_LSTICK,
        8 => JC_BTN_RSTICK,
        9 => JC_BTN_MINUS,
        10 => JC_BTN_PLUS,
        11 => JC_BTN_HOME,
        12 => JC_BTN_UP,
        13 => JC_BTN_DOWN,
        14 => JC_BTN_LEFT,
        15 => JC_BTN_RIGHT,
        18 => JC_BTN_CAPTURE,
        19 => JC_BTN_ZL,
        20 => JC_BTN_ZR,
        _ => 0,
    }
}

fn pack_stick(out: &mut [u8], x: i16, y: i16) {
    let x = (2048 + (i32::from(x) >> 4)).clamp(0, 4095);
    let y = (2048 + (i32::from(y) >> 4)).clamp(0, 4095);
    out[0] = (x & 0xFF) as u8;
    out[1] = (((y & 0x0F) << 4) | ((x >> 8) & 0x0F)) as u8;
    out[2] = ((y >> 4) & 0xFF) as u8;
}

#[allow(clippy::many_single_char_names)]
fn pack12(o9: &mut [u8], v: [u16; 6]) {
    o9[0] = (v[0] & 0xFF) as u8;
    o9[1] = (((v[1] & 0x0F) << 4) | ((v[0] >> 8) & 0x0F)) as u8;
    o9[2] = ((v[1] >> 4) & 0xFF) as u8;
    o9[3] = (v[2] & 0xFF) as u8;
    o9[4] = (((v[3] & 0x0F) << 4) | ((v[2] >> 8) & 0x0F)) as u8;
    o9[5] = ((v[3] >> 4) & 0xFF) as u8;
    o9[6] = (v[4] & 0xFF) as u8;
    o9[7] = (((v[5] & 0x0F) << 4) | ((v[4] >> 8) & 0x0F)) as u8;
    o9[8] = ((v[5] >> 4) & 0xFF) as u8;
}

fn build_stick_cal() -> [u8; 18] {
    let mut out = [0u8; 18];
    let center: u16 = 2048;
    let range: u16 = 1800;
    let left: [u16; 6] = [range, range, center, center, range, range];
    let right: [u16; 6] = [center, center, range, range, range, range];
    pack12(&mut out[0..9], left);
    pack12(&mut out[9..18], right);
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::puck::PuckInput;

    #[test]
    fn handshake_and_device_info() {
        let mut st = SwitchState::new();
        st.set_mac([1, 2, 3, 4, 5, 6]);
        let input = PuckInput::default();
        let (_, _) = st.handle_output(0x80, &[0x01], &input, [5, 6, 7, 8], 100, 0);
        let r = st.pop_reply().unwrap();
        assert_eq!(r.rid, 0x81);
        assert_eq!(&r.data[..9], &[1, 0, 3, 1, 2, 3, 4, 5, 6]);

        let (_, _) = st.handle_output(0x80, &[0x02], &input, [5, 6, 7, 8], 100, 0);
        let r = st.pop_reply().unwrap();
        assert_eq!(r.rid, 0x81);
        assert_eq!(r.data[0], 0x02);

        let body = [0u8, 0, 0, 0, 0, 0, 0, 0, 0, 0x02];
        let (_, _) = st.handle_output(0x01, &body, &input, [5, 6, 7, 8], 100, 0);
        let r = st.pop_reply().unwrap();
        assert_eq!(r.rid, 0x21);
        assert_eq!(r.data[12], 0x82);
        assert_eq!(r.data[14], 0x03);
        assert_eq!(&r.data[18..24], &[1, 2, 3, 4, 5, 6]);
    }

    #[test]
    fn spi_factory_and_user_cal() {
        let mut st = SwitchState::new();
        let input = PuckInput::default();
        // SPI read 0x6020 length 24
        let mut body = [0u8; 10 + 5];
        body[9] = 0x10;
        body[10..14].copy_from_slice(&0x6020u32.to_le_bytes());
        body[14] = 24;
        let (_, _) = st.handle_output(0x01, &body, &input, [5, 6, 7, 8], 100, 0);
        let r = st.pop_reply().unwrap();
        assert_eq!(r.data[12], 0x90);
        assert_eq!(r.data[18], 24);
        assert_eq!(&r.data[19..43], &SPI_IMU_CAL);

        // SPI write to 0x8000, then read back
        let mut w = [0u8; 10 + 6];
        w[9] = 0x11;
        w[10..14].copy_from_slice(&0x8000u32.to_le_bytes());
        w[14] = 1;
        w[15] = 0x5A;
        let (_, dirty) = st.handle_output(0x01, &w, &input, [5, 6, 7, 8], 100, 0);
        assert!(dirty);
        let _ = st.pop_reply().unwrap();
        let mut rd = [0u8; 10 + 5];
        rd[9] = 0x10;
        rd[10..14].copy_from_slice(&0x8000u32.to_le_bytes());
        rd[14] = 1;
        let (_, _) = st.handle_output(0x01, &rd, &input, [5, 6, 7, 8], 100, 0);
        let r = st.pop_reply().unwrap();
        assert_eq!(r.data[19], 0x5A);
    }

    #[test]
    fn face_buttons_follow_switch_layout() {
        let mut st = SwitchState::new();
        let cases = [
            (TB_A, JC_BTN_B), // south
            (TB_B, JC_BTN_A), // east
            (TB_X, JC_BTN_Y), // west
            (TB_Y, JC_BTN_X), // north
        ];
        for (raw, expected) in cases {
            let input = PuckInput {
                buttons: raw,
                ..PuckInput::default()
            };
            let rep = st.build_input_report(&input, [5, 6, 7, 8], 100, 0, [0; 3]);
            let got = u32::from(rep[2]) | (u32::from(rep[3]) << 8) | (u32::from(rep[4]) << 16);
            assert_eq!(got & 0x0F, expected);
        }
    }

    #[test]
    fn hd_rumble_decodes_and_dedupes() {
        let mut st = SwitchState::new();
        // Mode 1, single 7-bit absolute update: low bits 0-1 clear, lowest 20 bits not all zero.
        let word = (1u32 << 30) | (96u32 << 23) | (96u32 << 9);
        let mut bytes = [0u8; 8];
        bytes[0..4].copy_from_slice(&word.to_le_bytes());
        bytes[4..8].copy_from_slice(&word.to_le_bytes());
        let first = st.decode_rumble(&bytes).expect("decoded rumble");
        assert!(first.0 > 0);
        assert_eq!(first.0, first.1);
        assert!(st.decode_rumble(&bytes).is_none());
        st.reset_rumble();
        assert!(st.decode_rumble(&bytes).is_some());
    }

    #[test]
    fn input_report_mode_gate_and_imu() {
        let mut st = SwitchState::new();
        let input = PuckInput {
            buttons: TB_A,
            ax: 0,
            ay: 0,
            az: 16_384,
            gx: 1024,
            gy: 0,
            gz: 0,
            ..PuckInput::default()
        };
        assert!(!st.report_mode_selected());
        let mut body = [0u8; 11];
        body[9] = 0x03;
        body[10] = 0x30;
        let (_, _) = st.handle_output(0x01, &body, &input, [5, 6, 7, 8], 100, 0);
        let _ = st.pop_reply().unwrap();
        assert!(st.report_mode_selected());

        let rep = st.build_input_report(&input, [5, 6, 7, 8], 100, 0, [0; 3]);
        assert_eq!(rep[2] & 0x04, 0x04); // SC2 A -> Switch B (bottom)
        // accel Z = 16384/4 = 4096 at offset 12+4
        assert_eq!(i16::from_le_bytes([rep[16], rep[17]]), 4096);
        // gpitch = -(1024)*9/10 = -921
        assert_eq!(i16::from_le_bytes([rep[20], rep[21]]), -921);
    }
}
