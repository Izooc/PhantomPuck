#!/usr/bin/env python3
"""Configure PhantomPuck back-button remapping over the Steam-puck HID interface.

The puck must be in Steam Controller Puck mode (hold all four back paddles + A).
The tool talks to the feature report 2 command channel:

    [0xA4][len]["TCFG"][op]...

Operations:
    0x01 set one:   [mode][back][target]
    0x02 get all:   returns 4 modes x 4 back-button targets
    0x03 reset all to defaults ({5,6,7,8} = LB,RB,L3,R3)
    0x04 set all:   16 target bytes
    0x05/0x06 set/get RX gain percentage
    0x07/0x08 set/get TX DAC amplitude
    0x09/0x0A start/get auto-tune sweep status
    0x0B/0x0C set/get automatic radio-default recovery on link loss
    0x0D/0x0E set/get hardware RX AGC
    0x0F/0x10 set/get session RF channel
    0x11/0x12 set/get poll period (microseconds)
    0x13/0x14 set/get USB presentation mode (reboots)
    0x15     reset radio settings to defaults
    0x16     get live diagnostics/status (55-byte record)
    0x17     get bond slot info: [slot] -> flags/battery/link + 24-byte bond
    0x18     clear one bond slot: [slot]
    0x19     clear all bond slots
    0x1A/0x1B set/get RSSI report offset in dB (0..=60)
    0x1C/0x1D set/get adaptive polling (0/1)
    0x1E     get extended link diagnostics (raw/smoothed RSSI, boost/backoff state)

Reports use HID report ID 2. Requires the optional Python `hid` module from the
`hidapi` package (`pip install hidapi`; multiple upstream license choices; not
bundled with PhantomPuck).

Examples:
    python3 tools/phantom_config.py get
    python3 tools/phantom_config.py status
    python3 tools/phantom_config.py bonds
    python3 tools/phantom_config.py set dualsense L4 A
    python3 tools/phantom_config.py set xbox R4 LT
    python3 tools/phantom_config.py set switch L5 capture
    python3 tools/phantom_config.py reset
"""
# SPDX-License-Identifier: AGPL-3.0-only


from __future__ import annotations

import argparse
import sys
import time

VID = 0x28DE
PID = 0x1304
REPORT_ID = 2
MAGIC = b"TCFG"
PACKET_LEN = 64

MODES = {
    "steam": 0,
    "dualsense": 1,
    "ps5": 1,
    "ds5": 1,
    "xbox": 2,
    "xbox360": 2,
    "xinput": 2,
    "switch": 3,
    "switchpro": 3,
    "switch_pro": 3,
    "pro": 3,
}
MODE_NAMES = ["steam", "dualsense", "xbox360", "switchpro"]

BACKS = {"L4": 0, "R4": 1, "L5": 2, "R5": 3}

TARGETS = {
    "off": 0,
    "none": 0,
    "disabled": 0,
    "a": 1,
    "b": 2,
    "x": 3,
    "y": 4,
    "lb": 5,
    "l1": 5,
    "l": 5,
    "rb": 6,
    "r1": 6,
    "r": 6,
    "l3": 7,
    "lstick": 7,
    "r3": 8,
    "rstick": 8,
    "view": 9,
    "back": 9,
    "create": 9,
    "minus": 9,
    "menu": 10,
    "start": 10,
    "options": 10,
    "plus": 10,
    "guide": 11,
    "steam": 11,
    "home": 11,
    "ps": 11,
    "up": 12,
    "dpad-up": 12,
    "down": 13,
    "dpad-down": 13,
    "left": 14,
    "dpad-left": 14,
    "right": 15,
    "dpad-right": 15,
    "touch": 16,
    "touchpad": 16,
    "mute": 17,
    "capture": 18,
    "screenshot": 18,
    "lt": 19,
    "l2": 19,
    "zl": 19,
    "rt": 20,
    "r2": 20,
    "zr": 20,
}

TARGET_NAMES = {
    0: "off",
    1: "A",
    2: "B",
    3: "X",
    4: "Y",
    5: "LB/L1/L",
    6: "RB/R1/R",
    7: "L3",
    8: "R3",
    9: "View/Minus/Create",
    10: "Menu/Plus/Options",
    11: "Guide/Home/Steam",
    12: "D-pad Up",
    13: "D-pad Down",
    14: "D-pad Left",
    15: "D-pad Right",
    16: "Touchpad",
    17: "Mute",
    18: "Capture",
    19: "LT/L2/ZL",
    20: "RT/R2/ZR",
}


def find_puck():
    try:
        import hid  # type: ignore
    except Exception as exc:  # pragma: no cover
        raise SystemExit(
            "Python HID module not found. Install it with: pip install hidapi"
        ) from exc

    devices = hid.enumerate(VID, PID)
    if not devices:
        raise SystemExit(
            "No Steam Controller Puck (28DE:1304) HID interface found.\n"
            "Put the puck in Steam mode (hold all four back paddles + A) and retry."
        )
    # Any slot interface shares the same remap table; prefer interface 2 (slot 0).
    devices.sort(key=lambda d: d.get("interface_number", 0))
    return hid.device(), devices[0]


def open_puck():
    dev, info = find_puck()
    path = info.get("path")
    dev.open_path(path)
    return dev


def send_cmd(dev, payload: bytes) -> None:
    if len(payload) > 61:
        raise ValueError("payload too long")
    packet = bytearray(PACKET_LEN)
    packet[0] = REPORT_ID
    packet[1] = 0xA4
    packet[2] = len(payload)
    packet[3 : 3 + len(payload)] = payload
    dev.send_feature_report(bytes(packet))


def read_reply(dev, op: int, timeout_s: float = 0.5):
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        data = bytes(dev.get_feature_report(REPORT_ID, PACKET_LEN))
        # Tolerate platforms that include or omit the report ID byte.
        pos = data.find(MAGIC)
        if pos < 0:
            continue
        if pos + 2 >= len(data):
            continue
        got_op = data[pos + 4]
        status = data[pos + 5] if pos + 5 < len(data) else 1
        if got_op != op:
            time.sleep(0.005)
            continue
        return status, data[pos + 6 :]
    raise SystemExit(f"timed out waiting for config reply for op 0x{op:02X}")


STATUS_LEN = 55
BOND_INFO_LEN = 30
USB_MODE_NAMES = ["steam", "dualsense", "xbox360", "switchpro"]
BATTERY_STATE_NAMES = {0: "unknown", 1: "discharging", 2: "charging", 4: "charging-done"}


def s8(v):
    return v - 256 if v >= 128 else v


def u16le(data, off):
    return data[off] | (data[off + 1] << 8)


def u32le(data, off):
    return data[off] | (data[off + 1] << 8) | (data[off + 2] << 16) | (data[off + 3] << 24)


def rssi_label(dbm):
    if dbm > -50:
        return "Excellent"
    if dbm > -55:
        return "Good"
    if dbm > -60:
        return "Ok"
    return "Weak"


def reported_dbm(link_rssi, offset_db):
    if link_rssi == 0:
        return -35
    mag = max(0, link_rssi - offset_db)
    mag = max(25, min(95, mag))
    return -mag


def get_status(dev):
    send_cmd(dev, MAGIC + bytes([0x16]))
    status, data = read_reply(dev, 0x16)
    if status != 0 or len(data) < STATUS_LEN:
        raise SystemExit(f"GET status failed (status={status}, len={len(data)})")
    return data


def get_bond_info(dev, slot):
    send_cmd(dev, MAGIC + bytes([0x17, slot]))
    status, data = read_reply(dev, 0x17)
    if status != 0 or len(data) < BOND_INFO_LEN:
        raise SystemExit(f"GET bond {slot} failed (status={status}, len={len(data)})")
    return data


def bond_serial(rec):
    raw = bytes(rec[8:24])
    return "".join(chr(b) for b in raw if 32 <= b < 127) or "(empty)"


def bond_uuid(rec):
    return bytes(rec[0:8]).hex().upper()


def parse_status(data):
    st = {}
    st["version"] = (data[0], data[1], data[2])
    st["mode"] = data[3]
    st["used_mask"] = data[4]
    st["live_mask"] = data[5]
    st["active_slot"] = data[6]
    st["active_dbm"] = s8(data[7])
    st["raw_rssi"] = u16le(data, 8)
    if st["raw_rssi"] >= 0x8000:
        st["raw_rssi"] -= 0x10000
    st["health_pct"] = data[10]
    st["rssi_offset_db"] = data[11]
    st["poll_count"] = u32le(data, 12)
    st["reply_count"] = u32le(data, 16)
    st["relay_count"] = u32le(data, 20)
    st["rx_gain_pct"] = data[24]
    st["tx_amp"] = u16le(data, 25)
    st["rx_agc"] = bool(data[27])
    st["session_channel"] = data[28]
    st["poll_period_us"] = u16le(data, 29)
    st["auto_retune"] = bool(data[31] & 1)
    st["adaptive_poll"] = bool(data[31] & 2)
    st["tx_boost"] = bool(data[31] & 4)
    st["link_backoff"] = bool(data[31] & 8)
    st["auto_tune_active"] = bool(data[32] & 1)
    st["auto_tune_done"] = bool(data[32] & 2)
    st["auto_tune_phase"] = data[33]
    st["auto_tune_idx"] = data[34]
    st["auto_tune_best_idx"] = data[35]
    st["auto_tune_best_replies"] = u16le(data, 36)
    st["auto_tune_best_channel"] = data[38]
    slots = []
    for i in range(4):
        o = 39 + i * 4
        flags = data[o]
        slots.append(
            {
                "used": bool(flags & 1),
                "has_reply": bool(flags & 2),
                "live": bool(flags & 4),
                "powered_off": bool(flags & 8),
                "battery_state": data[o + 1],
                "battery": data[o + 2],
                "link_rssi": data[o + 3],
            }
        )
    st["slots"] = slots
    return st


def cmd_status(_args):
    dev = open_puck()
    try:
        st = parse_status(get_status(dev))
        ver = ".".join(str(x) for x in st["version"])
        print(f"PhantomPuck firmware {ver}, USB mode {USB_MODE_NAMES[st['mode']]}")
        print(
            f"Link: {st['live_mask']:04b} live / {st['used_mask']:04b} bonded, "
            f"active slot {st['active_slot']}"
        )
        print(
            f"Signal: {st['active_dbm']} dBm ({rssi_label(st['active_dbm'])}) "
            f"raw PHY RSSI: {st['raw_rssi']} dBm, reply health: {st['health_pct']}%"
        )
        print(
            f"Counters: polls={st['poll_count']} replies={st['reply_count']} "
            f"relays={st['relay_count']}"
        )
        print(
            f"Radio: RX gain {st['rx_gain_pct']}%, TX amp {st['tx_amp']}, "
            f"AGC {'on' if st['rx_agc'] else 'off'}, channel {st['session_channel']} "
            f"({2400 + st['session_channel']} MHz), poll {st['poll_period_us']} us "
            f"({1000000 // max(1, st['poll_period_us'])} Hz), "
            f"auto-retune {'on' if st['auto_retune'] else 'off'}, "
            f"adaptive-poll {'on' if st['adaptive_poll'] else 'off'}, "
            f"dynamic TX boost {'on' if st['tx_boost'] else 'off'}, "
            f"too-close backoff {'on' if st['link_backoff'] else 'off'}"
        )
        print(
            f"RSSI offset: {st['rssi_offset_db']} dB; "
            f"auto-tune: {'active' if st['auto_tune_active'] else ('done' if st['auto_tune_done'] else 'idle')} "
            f"phase={st['auto_tune_phase']} idx={st['auto_tune_idx']} "
            f"best={st['auto_tune_best_idx']} replies={st['auto_tune_best_replies']} "
            f"channel={st['auto_tune_best_channel']}"
        )
        for i, s in enumerate(st["slots"]):
            if not s["used"]:
                print(f"  slot {i}: empty")
                continue
            flags = []
            if s["has_reply"]:
                flags.append("seen")
            if s["live"]:
                flags.append("live")
            if s["powered_off"]:
                flags.append("powering-off")
            if not flags:
                flags.append("silent")
            batt_state = BATTERY_STATE_NAMES.get(s["battery_state"], str(s["battery_state"]))
            dbm = reported_dbm(s["link_rssi"], st["rssi_offset_db"])
            print(
                f"  slot {i}: {', '.join(flags)}; battery {s['battery']}% ({batt_state}); "
                f"link mag {s['link_rssi']} -> {dbm} dBm ({rssi_label(dbm)})"
            )
    finally:
        dev.close()


def cmd_bonds(_args):
    dev = open_puck()
    try:
        for slot in range(4):
            info = get_bond_info(dev, slot)
            flags = info[1]
            used = bool(flags & 1)
            has_reply = bool(flags & 2)
            live = bool(flags & 4)
            rec = info[6:30]
            print(
                f"slot {slot}: {'used' if used else 'empty'} "
                f"{'live' if live else ('seen' if has_reply else 'silent')} "
                f"serial={bond_serial(rec)} uuid={bond_uuid(rec)} "
                f"battery={info[3]}% link={info[4]} dbm={s8(info[5])}"
            )
    finally:
        dev.close()


def cmd_clear_bond(args):
    slot = int(args.slot)
    if not 0 <= slot < 4:
        raise SystemExit("slot must be 0..3")
    dev = open_puck()
    try:
        send_cmd(dev, MAGIC + bytes([0x18, slot]))
        status, data = read_reply(dev, 0x18)
        if status != 0:
            raise SystemExit(f"puck rejected clear bond (status={status})")
        print(f"cleared bond slot {slot}; used_mask={data[0] if data else 0:04b}")
        time.sleep(0.15)
    finally:
        dev.close()


def cmd_clear_bonds(_args):
    dev = open_puck()
    try:
        send_cmd(dev, MAGIC + bytes([0x19]))
        status, data = read_reply(dev, 0x19)
        if status != 0:
            raise SystemExit(f"puck rejected clear bonds (status={status})")
        print(f"cleared all bonds; used_mask={data[0] if data else 0:04b}")
        time.sleep(0.15)
    finally:
        dev.close()


def cmd_rssi_offset(args):
    val = max(0, min(60, int(args.db)))
    dev = open_puck()
    try:
        send_cmd(dev, MAGIC + bytes([0x1A, val]))
        status, data = read_reply(dev, 0x1A)
        if status != 0:
            raise SystemExit(f"puck rejected RSSI offset (status={status})")
        print(f"set RSSI report offset -> {data[0] if data else val} dB")
        time.sleep(0.15)
    finally:
        dev.close()


def cmd_adaptive(args):
    val = 1 if int(args.value) != 0 else 0
    dev = open_puck()
    try:
        send_cmd(dev, MAGIC + bytes([0x1C, val]))
        status, data = read_reply(dev, 0x1C)
        if status != 0:
            raise SystemExit(f"puck rejected adaptive polling (status={status})")
        print(f"set adaptive polling -> {bool(data[0]) if data else bool(val)}")
        time.sleep(0.15)
    finally:
        dev.close()


def get_remaps(dev):
    send_cmd(dev, MAGIC + bytes([0x02]))
    status, data = read_reply(dev, 0x02)
    if status != 0 or len(data) < 16:
        raise SystemExit(f"GET remaps failed (status={status})")
    flat = list(data[:16])
    return [flat[i * 4 : (i + 1) * 4] for i in range(4)]


def get_gain(dev):
    send_cmd(dev, MAGIC + bytes([0x06]))
    status, data = read_reply(dev, 0x06)
    if status != 0 or len(data) < 1:
        raise SystemExit(f"GET RX gain failed (status={status})")
    return data[0]


def get_txamp(dev):
    send_cmd(dev, MAGIC + bytes([0x08]))
    status, data = read_reply(dev, 0x08)
    if status != 0 or len(data) < 2:
        raise SystemExit(f"GET TX amplitude failed (status={status})")
    return data[0] | (data[1] << 8)


def cmd_mode(args):
    mode = int(args.mode)
    if not 0 <= mode <= 3:
        raise SystemExit("mode must be 0 (steam), 1 (dualsense), 2 (xbox360), or 3 (switchpro)")
    dev = open_puck()
    try:
        send_cmd(dev, MAGIC + bytes([0x13, mode]))
        status, data = read_reply(dev, 0x13)
        if status != 0:
            raise SystemExit(f"puck rejected mode selection (status={status})")
        names = ["steam", "dualsense", "xbox360", "switchpro"]
        print(f"USB mode set to {names[mode]}; puck will reboot")
        time.sleep(0.15)
    finally:
        dev.close()


def cmd_reset_radio(_args):
    dev = open_puck()
    try:
        send_cmd(dev, MAGIC + bytes([0x15]))
        status, _ = read_reply(dev, 0x15)
        if status != 0:
            raise SystemExit(f"puck rejected radio reset (status={status})")
        print("radio settings reset to safe defaults")
        time.sleep(0.15)
    finally:
        dev.close()


def cmd_autotune(_args):
    dev = open_puck()
    try:
        send_cmd(dev, MAGIC + bytes([0x09]))
        status, data = read_reply(dev, 0x09)
        if status != 0:
            raise SystemExit(f"puck rejected auto-tune start (status={status})")
        print(
            "auto-tune running (~8 s: gain/amplitude sweep on the current channel, "
            "channel fallback if silent); hold controller at play distance..."
        )
        while True:
            time.sleep(0.25)
            send_cmd(dev, MAGIC + bytes([0x0A]))
            status, data = read_reply(dev, 0x0A)
            if status != 0 or len(data) < 8:
                raise SystemExit("auto-tune status failed")
            state, idx, total, best_gain, best_amp, replies = (
                data[0],
                data[1],
                data[2],
                data[3],
                data[4] | (data[5] << 8),
                data[6] | (data[7] << 8),
            )
            print(f"  {min(idx + 1, total)}/{total} best RX={best_gain}% TX={best_amp} replies={replies}")
            if state != 1:
                break
        print("auto-tune complete")
        time.sleep(0.35)
    finally:
        dev.close()


def get_poll_period(dev):
    send_cmd(dev, MAGIC + bytes([0x12]))
    status, data = read_reply(dev, 0x12)
    if status != 0 or len(data) < 2:
        raise SystemExit(f"GET poll period failed (status={status})")
    return data[0] | (data[1] << 8)


def get_channel(dev):
    send_cmd(dev, MAGIC + bytes([0x10]))
    status, data = read_reply(dev, 0x10)
    if status != 0 or len(data) < 1:
        raise SystemExit(f"GET session channel failed (status={status})")
    return data[0]


def get_agc(dev):
    send_cmd(dev, MAGIC + bytes([0x0E]))
    status, data = read_reply(dev, 0x0E)
    if status != 0 or len(data) < 1:
        raise SystemExit(f"GET RX AGC failed (status={status})")
    return bool(data[0])


def get_rssi_offset(dev):
    send_cmd(dev, MAGIC + bytes([0x1B]))
    status, data = read_reply(dev, 0x1B)
    if status != 0 or len(data) < 1:
        raise SystemExit(f"GET RSSI offset failed (status={status})")
    return data[0]


def get_adaptive_poll(dev):
    send_cmd(dev, MAGIC + bytes([0x1D]))
    status, data = read_reply(dev, 0x1D)
    if status != 0 or len(data) < 1:
        raise SystemExit(f"GET adaptive polling failed (status={status})")
    return bool(data[0])


def cmd_get(_args):
    dev = open_puck()
    try:
        table = get_remaps(dev)
        for mode_idx, name in enumerate(MODE_NAMES):
            print(f"[{name}]")
            for back_idx, back_name in enumerate(BACKS):
                t = table[mode_idx][back_idx]
                print(f"  {back_name} -> {t:2d} ({TARGET_NAMES.get(t, '?')})")
        print(f"RX gain: {get_gain(dev)}%")
        print(f"TX amplitude: {get_txamp(dev)}")
        print(f"Hardware RX AGC: {get_agc(dev)}")
        channel = get_channel(dev)
        print(f"Session channel: {channel} ({2400 + channel} MHz)")
        print(f"Poll period: {get_poll_period(dev)} us")
        print(f"RSSI offset: {get_rssi_offset(dev)} dB")
        print(f"Adaptive polling: {get_adaptive_poll(dev)}")
    finally:
        dev.close()


def cmd_gain(args):
    pct = max(0, min(100, int(args.pct)))
    dev = open_puck()
    try:
        send_cmd(dev, MAGIC + bytes([0x05, pct]))
        status, data = read_reply(dev, 0x05)
        if status != 0:
            raise SystemExit(f"puck rejected RX gain (status={status})")
        print(f"set RX gain -> {data[0] if data else pct}%")
        time.sleep(0.15)
    finally:
        dev.close()


def cmd_agc(args):
    val = 1 if int(args.value) != 0 else 0
    dev = open_puck()
    try:
        send_cmd(dev, MAGIC + bytes([0x0D, val]))
        status, data = read_reply(dev, 0x0D)
        if status != 0:
            raise SystemExit(f"puck rejected RX AGC setting (status={status})")
        print(f"set hardware RX AGC -> {bool(data[0]) if data else bool(val)}")
        time.sleep(0.15)
    finally:
        dev.close()


def cmd_poll(args):
    us = max(1000, min(5000, int(args.us)))
    dev = open_puck()
    try:
        send_cmd(dev, MAGIC + bytes([0x11, us & 0xFF, (us >> 8) & 0xFF]))
        status, data = read_reply(dev, 0x11)
        if status != 0:
            raise SystemExit(f"puck rejected poll period (status={status})")
        val = (data[0] | (data[1] << 8)) if len(data) >= 2 else us
        print(f"set poll period -> {val} us ({1000000 // val} Hz)")
        time.sleep(0.15)
    finally:
        dev.close()


def cmd_channel(args):
    ch = max(2, min(80, int(args.channel)))
    dev = open_puck()
    try:
        send_cmd(dev, MAGIC + bytes([0x0F, ch]))
        status, data = read_reply(dev, 0x0F)
        if status != 0:
            raise SystemExit(f"puck rejected session channel (status={status})")
        print(f"set session channel -> {data[0] if data else ch} ({2400 + (data[0] if data else ch)} MHz)")
        time.sleep(0.15)
    finally:
        dev.close()


def cmd_txamp(args):
    amp = max(1, min(511, int(args.amp)))
    dev = open_puck()
    try:
        send_cmd(dev, MAGIC + bytes([0x07, amp & 0xFF, (amp >> 8) & 0xFF]))
        status, data = read_reply(dev, 0x07)
        if status != 0:
            raise SystemExit(f"puck rejected TX amplitude (status={status})")
        val = (data[0] | (data[1] << 8)) if len(data) >= 2 else amp
        print(f"set TX amplitude -> {val}")
        time.sleep(0.15)
    finally:
        dev.close()


def cmd_set(args):
    mode = MODES.get(args.mode.lower())
    if mode is None:
        raise SystemExit(f"unknown mode '{args.mode}' (use steam/dualsense/xbox/switch)")
    back = BACKS.get(args.back.upper())
    if back is None:
        raise SystemExit(f"unknown back button '{args.back}' (use L4/R4/L5/R5)")
    target = TARGETS.get(args.target.lower())
    if target is None:
        raise SystemExit(f"unknown target '{args.target}' (try: python3 tools/phantom_config.py targets)")
    if target > 20:
        raise SystemExit("target out of range")
    dev = open_puck()
    try:
        send_cmd(dev, MAGIC + bytes([0x01, mode, back, target]))
        status, _ = read_reply(dev, 0x01)
        if status != 0:
            raise SystemExit(f"puck rejected remap (status={status})")
        print(f"set {MODE_NAMES[mode]} {args.back.upper()} -> {TARGET_NAMES[target]}")
        # Give the firmware a moment to persist the updated table.
        time.sleep(0.15)
    finally:
        dev.close()


def cmd_reset(_args):
    dev = open_puck()
    try:
        send_cmd(dev, MAGIC + bytes([0x03]))
        status, _ = read_reply(dev, 0x03)
        if status != 0:
            raise SystemExit(f"puck rejected reset (status={status})")
        print("reset all mode remaps to L4=LB R4=RB L5=L3 R5=R3")
        time.sleep(0.15)
    finally:
        dev.close()


def cmd_targets(_args):
    for code in sorted(TARGET_NAMES):
        print(f"{code:2d}  {TARGET_NAMES[code]}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("get", help="read all mode remaps")
    st = sub.add_parser("set", help="set one back button remap")
    st.add_argument("mode", help="steam/dualsense/xbox/switch")
    st.add_argument("back", help="L4/R4/L5/R5")
    st.add_argument("target", help="target name, e.g. A, B, X, Y, LB, RB, LT, RT, up")
    sub.add_parser("reset", help="reset all remaps to defaults")
    sg = sub.add_parser("gain", help="set RX gain percentage (0-100)")
    sg.add_argument("pct")
    sa = sub.add_parser("txamp", help="set TX DAC amplitude (1-511)")
    sa.add_argument("amp")
    sg2 = sub.add_parser("agc", help="enable/disable hardware RX AGC (0/1)")
    sg2.add_argument("value")
    sc = sub.add_parser("channel", help="set session RF channel (2-80)")
    sc.add_argument("channel")
    sp = sub.add_parser("poll", help="set poll period in microseconds (1000-5000)")
    sp.add_argument("us")
    sm = sub.add_parser("mode", help="set USB mode (0=steam,1=dualsense,2=xbox360,3=switchpro)")
    sm.add_argument("mode")
    sub.add_parser("reset-radio", help="reset radio settings to safe defaults")
    sub.add_parser("autotune", help="sweep RX gain/TX amplitude to find best link")
    sub.add_parser("status", help="print live link diagnostics and reported signal strength")
    sub.add_parser("bonds", help="list bond slots")
    cb = sub.add_parser("clear-bond", help="clear one bond slot (0-3)")
    cb.add_argument("slot")
    sub.add_parser("clear-bonds", help="clear all bond slots")
    so = sub.add_parser("rssi-offset", help="set reported RSSI calibration offset in dB (0-60)")
    so.add_argument("db")
    sad = sub.add_parser("adaptive", help="enable/disable adaptive polling (0/1)")
    sad.add_argument("value")
    sub.add_parser("targets", help="list target names/codes")
    args = ap.parse_args(argv)
    if args.cmd == "get":
        cmd_get(args)
    elif args.cmd == "set":
        cmd_set(args)
    elif args.cmd == "reset":
        cmd_reset(args)
    elif args.cmd == "gain":
        cmd_gain(args)
    elif args.cmd == "txamp":
        cmd_txamp(args)
    elif args.cmd == "agc":
        cmd_agc(args)
    elif args.cmd == "channel":
        cmd_channel(args)
    elif args.cmd == "poll":
        cmd_poll(args)
    elif args.cmd == "mode":
        cmd_mode(args)
    elif args.cmd == "reset-radio":
        cmd_reset_radio(args)
    elif args.cmd == "autotune":
        cmd_autotune(args)
    elif args.cmd == "status":
        cmd_status(args)
    elif args.cmd == "bonds":
        cmd_bonds(args)
    elif args.cmd == "clear-bond":
        cmd_clear_bond(args)
    elif args.cmd == "clear-bonds":
        cmd_clear_bonds(args)
    elif args.cmd == "rssi-offset":
        cmd_rssi_offset(args)
    elif args.cmd == "adaptive":
        cmd_adaptive(args)
    elif args.cmd == "targets":
        cmd_targets(args)
    else:
        ap.print_help()
    return 0


if __name__ == "__main__":
    sys.exit(main())
