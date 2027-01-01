// SPDX-License-Identifier: AGPL-3.0-only
//! Xbox 360 wired controller (`XInput`) report mapping for the `PhantomPuck`.
//!
//! The USB layer presents the Microsoft `XInput` vendor interface
//! (`045E:028E`, class `0xFF`/`0x5D`/`0x01`, interrupt IN/OUT) and this module
//! builds the 20-byte `XInput` input report from the latest decoded SC2 input.
#![allow(missing_docs)]

use crate::puck::PuckInput;

/// `XInput` input report length in bytes.
pub const XINPUT_REPORT_LEN: usize = 20;

/// Neutral `XInput` report (`00 14` followed by zeroed state).
pub const XINPUT_NEUTRAL: [u8; XINPUT_REPORT_LEN] = {
    let mut r = [0u8; XINPUT_REPORT_LEN];
    r[1] = 0x14;
    r
};

// XInput digital button bits.
pub const XB_DUP: u16 = 0x0001;
pub const XB_DDOWN: u16 = 0x0002;
pub const XB_DLEFT: u16 = 0x0004;
pub const XB_DRIGHT: u16 = 0x0008;
pub const XB_START: u16 = 0x0010;
pub const XB_BACK: u16 = 0x0020;
pub const XB_L3: u16 = 0x0040;
pub const XB_R3: u16 = 0x0080;
pub const XB_LB: u16 = 0x0100;
pub const XB_RB: u16 = 0x0200;
pub const XB_GUIDE: u16 = 0x0400;
pub const XB_A: u16 = 0x1000;
pub const XB_B: u16 = 0x2000;
pub const XB_X: u16 = 0x4000;
pub const XB_Y: u16 = 0x8000;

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
const TB_L2: u32 = 0x800_0000;

/// Maps a remap target code (`OpenPuck` `codeToXB` plus triggers) to `XInput` state.
fn apply_target(target: u8, buttons: &mut u16, lt: &mut u8, rt: &mut u8) {
    match target {
        1 => *buttons |= XB_A,
        2 => *buttons |= XB_B,
        3 => *buttons |= XB_X,
        4 => *buttons |= XB_Y,
        5 => *buttons |= XB_LB,
        6 => *buttons |= XB_RB,
        7 => *buttons |= XB_L3,
        8 => *buttons |= XB_R3,
        9 => *buttons |= XB_BACK,
        10 => *buttons |= XB_START,
        11 => *buttons |= XB_GUIDE,
        12 => *buttons |= XB_DUP,
        13 => *buttons |= XB_DDOWN,
        14 => *buttons |= XB_DLEFT,
        15 => *buttons |= XB_DRIGHT,
        19 => *lt = 0xFF,
        20 => *rt = 0xFF,
        _ => {}
    }
}

/// Builds a 20-byte Xbox 360 `XInput` input report.
///
/// `remap` is the 4-entry target-code table for `L4`, `R4`, `L5`, `R5`
/// (`OpenPuck` default `{5, 6, 7, 8}` = LB, RB, L3, R3).
#[must_use]
pub fn build_report(input: &PuckInput, remap: [u8; 4]) -> [u8; XINPUT_REPORT_LEN] {
    let raw = input.buttons;
    let mut buttons = 0u16;

    if raw & TB_DUP != 0 {
        buttons |= XB_DUP;
    }
    if raw & TB_DDN != 0 {
        buttons |= XB_DDOWN;
    }
    if raw & TB_DLF != 0 {
        buttons |= XB_DLEFT;
    }
    if raw & TB_DRT != 0 {
        buttons |= XB_DRIGHT;
    }
    // TB_VIEW is the physical Menu/Start side; TB_MENU is Select/Back.
    if raw & TB_VIEW != 0 {
        buttons |= XB_START;
    }
    if raw & TB_MENU != 0 {
        buttons |= XB_BACK;
    }
    if raw & TB_STEAM != 0 {
        buttons |= XB_GUIDE;
    }
    if raw & TB_LB != 0 {
        buttons |= XB_LB;
    }
    if raw & TB_RB != 0 {
        buttons |= XB_RB;
    }
    if raw & TB_L3 != 0 {
        buttons |= XB_L3;
    }
    if raw & TB_R3 != 0 {
        buttons |= XB_R3;
    }
    if raw & TB_A != 0 {
        buttons |= XB_A;
    }
    if raw & TB_B != 0 {
        buttons |= XB_B;
    }
    if raw & TB_X != 0 {
        buttons |= XB_X;
    }
    if raw & TB_Y != 0 {
        buttons |= XB_Y;
    }

    let mut lt = input.lt;
    let mut rt = input.rt;
    if raw & TB_L2 != 0 {
        lt = 0xFF;
    }
    if raw & TB_R2 != 0 {
        rt = 0xFF;
    }

    let back_bits = [TB_L4, TB_R4, TB_L5, TB_R5];
    for (i, raw_bit) in back_bits.iter().enumerate() {
        if raw & raw_bit != 0 {
            apply_target(remap[i], &mut buttons, &mut lt, &mut rt);
        }
    }

    let mut report = XINPUT_NEUTRAL;
    report[2..4].copy_from_slice(&buttons.to_le_bytes());
    report[4] = lt;
    report[5] = rt;
    report[6..8].copy_from_slice(&input.lx.to_le_bytes());
    report[8..10].copy_from_slice(&input.ly.to_le_bytes());
    report[10..12].copy_from_slice(&input.rx.to_le_bytes());
    report[12..14].copy_from_slice(&input.ry.to_le_bytes());
    report
}

/// Decodes an 8-byte `XInput` rumble report `[00 08 00 left right 00 00 00]`.
///
/// Returns `(left, right)` motor bytes when the report carries rumble.
#[must_use]
pub fn decode_rumble(data: &[u8]) -> Option<(u8, u8)> {
    if data.len() >= 5
        && data[0] == 0
        && data[1] == 0x08
        && data[2] == 0
        && data.get(5).copied().unwrap_or(0) == 0
        && data.get(6).copied().unwrap_or(0) == 0
        && data.get(7).copied().unwrap_or(0) == 0
    {
        Some((data[3], data[4]))
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::puck::PuckInput;

    #[test]
    fn neutral_report() {
        let r = build_report(&PuckInput::default(), [5, 6, 7, 8]);
        assert_eq!(r, XINPUT_NEUTRAL);
    }

    #[test]
    fn face_buttons_and_triggers() {
        let input = PuckInput {
            buttons: TB_A | TB_B | TB_X | TB_Y | TB_DUP,
            lt: 123,
            rt: 45,
            lx: 100,
            ly: -100,
            rx: 32767,
            ry: -32768,
            ..PuckInput::default()
        };
        let r = build_report(&input, [5, 6, 7, 8]);
        assert_eq!(r[0], 0);
        assert_eq!(r[1], 20);
        assert_eq!(
            u16::from_le_bytes([r[2], r[3]]),
            XB_A | XB_B | XB_X | XB_Y | XB_DUP
        );
        assert_eq!(r[4], 123);
        assert_eq!(r[5], 45);
        assert_eq!(i16::from_le_bytes([r[6], r[7]]), 100);
        assert_eq!(i16::from_le_bytes([r[8], r[9]]), -100);
        assert_eq!(i16::from_le_bytes([r[10], r[11]]), 32767);
        assert_eq!(i16::from_le_bytes([r[12], r[13]]), -32768);
    }

    #[test]
    fn back_paddle_remap_defaults_and_custom() {
        let input = PuckInput {
            buttons: TB_L4 | TB_R4 | TB_L5 | TB_R5,
            ..PuckInput::default()
        };
        let r = build_report(&input, [5, 6, 7, 8]);
        assert_eq!(
            u16::from_le_bytes([r[2], r[3]]),
            XB_LB | XB_RB | XB_L3 | XB_R3
        );
        // Remap L4->A, R4->LT, L5->Start, R5->disabled.
        let r = build_report(&input, [1, 19, 10, 0]);
        assert_eq!(u16::from_le_bytes([r[2], r[3]]), XB_A | XB_START);
        assert_eq!(r[4], 0xFF);
        assert_eq!(r[5], 0);
    }

    #[test]
    fn rumble_decode() {
        assert_eq!(decode_rumble(&[0, 8, 0, 10, 20, 0, 0, 0]), Some((10, 20)));
        assert_eq!(decode_rumble(&[1, 3, 0, 0, 0, 0, 0, 0]), None);
    }
}
