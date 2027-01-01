# PhantomPuck protocol and design

This document covers the ESP32-S3 implementation of a Steam Controller 2
(SC2) puck in `firmware/src/bin/phantom_puck.rs` and `crates/puck-protocol`.

## Hardware

- **SoC:** ESP32-S3 with the `esp32s3` and `tx` firmware features.
- **USB device port:** native USB OTG (`USB_FS`), D+ = GPIO20, D- = GPIO19.
- **Log/sniffer UART:** UART0 TX = GPIO43, `921600` baud, 8N1.

The ESP32-S3's USB OTG peripheral has five TX FIFOs total. The puck uses EP0
plus four HID IN endpoints, so the OpenPuck wake boot-mouse endpoint is omitted.
Interface 1 is a control-only placeholder to preserve the slot interfaces on
interfaces 2..=5.

## Build and flash

```bash
cd phantom-puck
source ~/export-esp.sh

# Host checks (protocol crate + vendored sdr-core)
cargo fmt --all --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace

# Firmware
cd firmware
cargo +esp build --release --target xtensa-esp32s3-none-elf \
  --no-default-features --features esp32s3,tx --bin phantom_puck
espflash flash --chip esp32s3 --port /dev/ttyACM0 --baud 921600 \
  target/xtensa-esp32s3-none-elf/release/phantom_puck
```

To enter download mode on the native USB port: hold **BOOT**, press/release
**RESET**, release **BOOT**. Reset or replug after flashing.

The passive sniffer is built without the `tx` feature. By default it listens on
the persisted session channel (or channel `18` when flash has no record) and
logs to UART0:

```bash
cd firmware
cargo +esp build --release --target xtensa-esp32s3-none-elf \
  --no-default-features --features esp32s3 --bin phantom_sniffer
espflash flash --chip esp32s3 --port /dev/ttyACM0 --baud 921600 \
  target/xtensa-esp32s3-none-elf/release/phantom_sniffer
```

Optional sniffer features:

```bash
# Log over the built-in USB Serial/JTAG CDC console instead of UART0
cargo +esp build --release --target xtensa-esp32s3-none-elf \
  --no-default-features --features esp32s3,sniffer-usb --bin phantom_sniffer

# Listen on the discovery rendezvous channel (2) instead of the session channel
cargo +esp build --release --target xtensa-esp32s3-none-elf \
  --no-default-features --features esp32s3,sniffer-discovery --bin phantom_sniffer

# Both
cargo +esp build --release --target xtensa-esp32s3-none-elf \
  --no-default-features --features esp32s3,sniffer-usb,sniffer-discovery --bin phantom_sniffer
```

With `sniffer-usb`, `espflash monitor --chip esp32s3 --port /dev/ttyACM0` or any
serial terminal on `/dev/ttyACM0` shows the packet log without an external
USB-UART adapter.

## Presentations and mode switching

The same RF firmware can present the controller in four ways:

- **Steam Controller Puck** (default): VID/PID `28DE:1304`, four HID slot
  interfaces on USB interfaces 2..5.
- **Sony DualSense**: VID/PID `054C:0CE6`, one HID interface with input report
  `0x01` including gyro/accelerometer, sticks, triggers, buttons, and trackpad
  contacts; feature reports `0x03`/`0x05`/`0x09`/`0x20` answer
  `hid-playstation`/SDL so native gyro works in DualSense-aware games. Feature
  `0x05` encodes the SC2 gyro scale (sensitivity `64`: `256 * 1024 / 4096`)
  and the accelerometer is halved from the SC2's `16384 counts/g` to the
  DualSense's `8192 counts/g`. The sensor timestamp comes from the ESP32-S3
  monotonic clock, so stale/neutral reports across a link drop cannot cause a
  large timestamp jump and a phantom spin. Resting gyro bias is estimated from
  a stationary 1 g window and subtracted before building the report, so games
  that do not read/apply feature-report calibration still receive centered gyro
  values. The estimator is one-shot per bond: it only runs while all buttons,
  triggers, sticks and touchpads are idle and the IMU has been stationary for
  one second with a tight (±32 raw count) gyro spread, then locks. Any activity
  aborts the window, so normal gameplay is never folded into the bias.

- **Microsoft Xbox 360 Controller**: VID/PID `045E:028E`, vendor interface
  `0xFF/0x5D/0x01` with interrupt IN/OUT endpoints carrying 20-byte XInput
  reports. Parameters, triggers, sticks, face/shoulder/d-pad/guide buttons and
  the back-paddle remaps are supported; rumble is forwarded to the controller.
  No gyro/trackpad is presented.
- **Nintendo Switch Pro Controller**: VID/PID `057E:2009`, one HID interface
  using `OpenPuck`'s Switch Pro report descriptor. Implements the `0x80` USB
  handshake, subcommands `0x01/0x02/0x03/0x04/0x10/0x11/0x21`, SPI factory
  calibration, a persisted 0x8000 user-calibration mirror, `0x30` input reports
  with 3 sample slots of accel/gyro, and HD-rumble decoding to the controller
  haptic relay. Trackpads are not presented.

Switch modes from the controller once it is connected:

| Chord | Presentation |
| :--- | :--- |
| all four back paddles + **A** | Steam Controller Puck |
| all four back paddles + **B** | Nintendo Switch Pro Controller |
| all four back paddles + **X** | Xbox 360 Controller |
| all four back paddles + **Y** | Sony DualSense |

Hold the chord for about 48 ms (12 fresh reports). The mode is stored next to
the bonds in the last flash sector and the ESP32-S3 reboots into the selected USB
presentation. Pair the controller in Steam mode first; the other modes use the
same persisted bond. If you have no `tio`/UART attached, the change is still
persisted and the board reboots automatically.

### Back-button remapping

In DualSense, Xbox 360, and Switch Pro modes the four back paddles (`L4`, `R4`,
`L5`, `R5`) are not native controller buttons, so they are mapped through a
per-mode remap table. Defaults are the `OpenPuck` defaults:

```text
L4 -> LB/L1/L   (code 5)
R4 -> RB/R1/R   (code 6)
L5 -> L3        (code 7)
R5 -> R3        (code 8)
```

The easiest way to change them without reflashing is the static WebHID page
`tools/remap.html`: open it in Chrome/Edge, put the puck in Steam mode
(back-4 + A), click **Connect puck**, edit the DualSense/Xbox 360/Switch Pro
tabs, and press **Save all modes**. It sends the same Steam-puck feature-2
channel (`report id 2`, command `0xA4`, payload starting with ASCII `TCFG`) with
no server or build step. WebHID requires a secure context (`file://` or
`http://localhost` work in Chrome/Edge).

The page also exposes USB mode selection (applied on reboot), a **Live
status** panel (firmware version, link state, reported signal dBm, raw PHY
RSSI, reply health, counters, per-slot state, and **Forget** buttons for bond
slots), and a **Reset radio defaults** button (channel 18, poll period `2000 us`,
RX gain `50%`, TX amplitude `240`, hardware AGC off, auto re-tune on, adaptive
poll on, RSSI offset `20 dB`). A CLI equivalent is also provided in
`tools/phantom_config.py`:

```bash
# requires Python HID: pip install hidapi
python3 tools/phantom_config.py get
python3 tools/phantom_config.py status
python3 tools/phantom_config.py bonds
python3 tools/phantom_config.py set dualsense L4 A
python3 tools/phantom_config.py set xbox R4 LT
python3 tools/phantom_config.py set switch L5 capture
python3 tools/phantom_config.py reset
python3 tools/phantom_config.py clear-bond 0
python3 tools/phantom_config.py targets
```

The puck must be in Steam Controller Puck mode while running the tool (switch
with back-4 + A, configure, then switch back to the target mode; remaps are
saved in flash). The WebHID page and CLI also set these persisted radio
parameters:

- **RX gain** (`0..=100%`, default `50`): manual gain index used when hardware RX AGC is off (and
  during an auto-tune sweep); applied immediately while in Steam mode (via
  `set_rx_gain_pct`) and at boot in other modes. Live testing showed `50%`
  outperforming `37%`, while values above ~`65%` can overload the receiver at
  close/medium range. RX gain is not adjusted dynamically because live testing
  showed `65%` could collapse reception at close/medium range while `50%` worked
  across the useful range. Changing it only updates the local gain register and
  never retunes or renegotiates the RF session.
- **Hardware RX AGC** (default `false`): optional experimental mode that hands
  receive-gain control to the ESP32-S3 PHY (`set_rx_gain_pct(None)`) so it can
  attenuate in close-range saturation and raise gain for weak signals. On raw
  2 Mbps FSK this proved less stable than fixed manual gain, so the default is
  the manual RX gain above. A fix in `refresh_rx_gain()` keeps manual-gain
  retunes from clobbering the AGC latch when AGC is enabled.
- **TX DAC amplitude** (`1..=511`, default `240`): the SC2 modulator clamps
  to this range; higher values increase PA drive but can increase distortion.
  Dynamic link management in `apply_radio_config()` (`firmware/src/bin/phantom_puck.rs`)
  has three tiers:
  - **Too-close backoff** (`0x7B` status bit 3): when recent smoothed raw RSSI
    is `>= -45 dBm`, effective TX amplitude is reduced to at most `160`; it
    releases when smoothed raw RSSI falls to `<= -50 dBm`. TX boost is disabled
    while backing off. This also applies while the link is briefly disconnected
    if the last reply was within 5 s.
  - **Dynamic TX boost** (bit 2): when acquiring or when the live reply rate is
    below `55%`, effective amplitude rises to `511`; it returns to the
    configured value once the live link is at `>= 70%`.
  - **Normal:** the configured amplitude (default `240`).

  All state changes are debounced over two 500 ms evaluations with a 1 s
  minimum hold. Changing amplitude is a local DAC/register update and never
  retunes or renegotiates the RF session.
- **Session RF channel** (`2..=80`, default `18` = 2418 MHz): the channel
  advertised in discovery `0xE1` and used for polls. Changing it causes the
  controller to re-adopt the session from the discovery beacon.
- **Poll period** (`1000..=5000 us`, default `2000 us` = 500 Hz): base `0xE3`
  poll cadence. Shorter periods (e.g. `2000 us` = 500 Hz) give more receive
  attempts when per-poll packet success is low; longer periods reduce airtime.
  Applied immediately in Steam mode and at boot in all modes.
- **Adaptive poll** (default `true`): while a link is live, the effective poll
  period is `base / 2` whenever the rolling reply rate is below `75%` (floored
  at `1000 us`, buying extra receive attempts), and `base * 2` at `>= 75%`
  (capped at `5000 us`, reducing airtime and battery use). With the default
  `2000 us` base this gives `1000 / 4000 us` bands. There is no middle threshold
  cliff that could cause the link to oscillate around 50% health. The effective
  period is re-evaluated on each poll without retuning or renegotiating the link.
- **RSSI offset** (`0..=60 dB`, default `20`): dB subtracted from the smoothed
  PHY RSSI magnitude before writing the signed dBm value into `0x7B` byte 8.
  Increase it to make Steam's signal indicator more optimistic, decrease it for
  a more conservative indication.

The periodic UART log reports `ch=`, `pp=`, `pp_eff=`, `gain=`, `amp=`,
`amp_eff=`, `agc=`, `rssi=`, `dbm=`, `raw_rssi=`, `sat=`, and `hpct=` (rolling
1 s E3 reply success percentage) so these can be evaluated without guesswork.
`pp_eff=` is the adaptive effective poll period, `amp_eff=` includes dynamic TX
boost, `dbm=` is the exact signed value reported to Steam in `0x7B` byte 8, and
`raw_rssi=` is the last uncompensated ESP32-S3 PHY estimate (link decisions use
a separately smoothed 64-sample copy). The same data is available over USB
through `TCFG` op `0x16` (see `tools/phantom_config.py status`).

The WebHID page (and `tools/phantom_config.py autotune`) also exposes an
**Auto-tune signal** sweep (~8 s). It is ordered to avoid disruptive channel churn:

1. **Gain/amplitude sweep on the current channel:** tests 12
   `(RX gain %, TX amplitude)` candidates for 400 ms each and keeps the
   candidate with the most successful `0xE3` replies. The known-good
   `50% / 240` point is first, so ties favor it.
2. **Fallback channel scan:** only if every gain/amplitude candidate on the
   current channel received zero replies, tests the alternative session
   channels (`52`, `80`, `2`, or `18` when starting elsewhere) with a 500 ms
   settle and 400 ms reply-count window. Channel changes are advertised through
   the discovery `0xE1` beacon.

The winner is saved to flash and hardware RX AGC is switched off so the chosen
manual gain is used. If no gain candidate or channel hears any reply, the
previous channel, gain, amplitude, and AGC settings are restored and nothing is
written. Hold the controller at the distance where you want the best link during
the sweep.

Automatic radio recovery is enabled by default:
- It starts after a previously live link has been down for 1.5 s.
- It **only restores the known-good local radio settings** (RX gain `50%`, TX
  amplitude `240`, hardware AGC off) on the current session channel.
- It does **not** scan channels or run a gain/amplitude sweep automatically,
  because changing the session during reconnect makes the controller flap
  between connect and disconnect.
- It has a 15 s backoff and runs once per outage; the outage latch resets when
  a link comes up again.
- It can be disabled in the WebHID page.
- Manual **Auto-tune signal** (`TCFG` op `0x09`) remains the way to search
  channels and gain/amplitude, and suppresses host connect/disconnect edges
  while a sweep is actively scanning.

The real Valve puck/`OpenPuck` uses a fixed nRF52840 TX level and hardware AGC
rather than software-tunable per-packet gain; this two-phase sweep is an
ESP32-S3 SDR-specific calibration mechanism. Target codes:

| Code | Target | DualSense | Xbox 360 | Switch Pro |
| ---: | :--- | :---: | :---: | :---: |
| 0 | disabled | yes | yes | yes |
| 1..4 | A/B/X/Y (platform face names) | yes | yes | yes |
| 5/6 | LB/RB (L1/R1, L/R) | yes | yes | yes |
| 7/8 | L3/R3 | yes | yes | yes |
| 9 | View / Create / Minus | yes | yes | yes |
| 10 | Menu / Options / Plus | yes | yes | yes |
| 11 | Guide / Home / Steam | yes | yes | yes |
| 12..15 | D-pad Up/Down/Left/Right | yes | yes | yes |
| 16 | Touchpad click | yes | - | - |
| 17 | Mute | yes | - | - |
| 18 | Capture | - | - | yes |
| 19/20 | Left/Right trigger | yes | yes | yes |

The feature response uses the same report-2 GET path:
`[0xA4][len]["TCFG"][op][status][data...]`; `op=0x02` returns all 16 mapping
bytes (`4 modes x 4 back buttons`, modes in order Steam, DualSense, Xbox 360,
Switch Pro). The configuration is stored in the same flash sector as bonds,
mode, and gyro calibration (see **Bond persistence**; current layout version
15, backward-compatible with older versions).

#### `TCFG` operation summary

| Op | Direction | Meaning |
| ---: | :--- | :--- |
| `0x01` | SET | one remap `[mode][back][target]` |
| `0x02` | GET | all 16 remap bytes |
| `0x03` | SET | reset remaps to defaults |
| `0x04` | SET | all 16 remap bytes |
| `0x05`/`0x06` | SET/GET | RX gain percentage (`0..=100`) |
| `0x07`/`0x08` | SET/GET | TX DAC amplitude (`1..=511`, LE `u16`) |
| `0x09`/`0x0A` | SET/GET | start / poll auto-tune and status |
| `0x0B`/`0x0C` | SET/GET | automatic radio-default recovery on link loss (`0`/`1`) |
| `0x0D`/`0x0E` | SET/GET | hardware RX AGC (`0`/`1`) |
| `0x0F`/`0x10` | SET/GET | session RF channel (`2..=80`) |
| `0x11`/`0x12` | SET/GET | poll period in microseconds (`1000..=5000`, LE `u16`) |
| `0x13`/`0x14` | SET/GET | USB presentation mode (`0..=3`, applied on reboot) |
| `0x15` | SET | reset all radio settings to defaults |
| `0x16` | GET | live status/diagnostics (55-byte record below) |
| `0x17` | GET | bond slot info: `[slot]` -> 30-byte record below |
| `0x18` | SET | clear one bond slot: `[slot]` -> returns used mask |
| `0x19` | SET | clear all bond slots -> returns used mask `0` |
| `0x1A`/`0x1B` | SET/GET | RSSI calibration offset in dB (`0..=60`) |
| `0x1C`/`0x1D` | SET/GET | adaptive polling (`0`/`1`) |
| `0x1E` | GET | extended link diagnostics: raw RSSI `i16`, 64-sample raw RSSI average `i16`, raw-valid flag, reserved (`0`), TX boost, too-close backoff, health %, base RX gain, base TX amp `u16`, active-slot `link_rssi`, active-slot `link_sat` |

Responses carry `status = 0` on success, `1` for invalid arguments, and `2` for
an unknown op.

#### Live status record (`op 0x16`)

55 bytes after the status byte:

| Offset | Size | Field |
| ---: | ---: | :--- |
| `0..3` | 3 | firmware version major, minor, patch (`0.1.1`) |
| `3` | 1 | USB presentation mode (`0..=3`) |
| `4` | 1 | bonded slot mask |
| `5` | 1 | live slot mask (replied within 1000 ms) |
| `6` | 1 | active slot (first live, else first bonded, else `0`) |
| `7` | 1 | active slot reported `0x7B` dBm (signed `i8`) |
| `8..10` | 2 | last uncompensated ESP32-S3 PHY RSSI estimate (signed `i16` LE, dBm) |
| `10` | 1 | rolling 1 s reply-success percentage (`0..=100`) |
| `11` | 1 | RSSI calibration offset (dB) |
| `12..16` | 4 | poll count (`u32` LE) |
| `16..20` | 4 | accepted reply count (`u32` LE) |
| `20..24` | 4 | relay count (`u32` LE) |
| `24` | 1 | RX gain percentage |
| `25..27` | 2 | TX DAC amplitude (`u16` LE) |
| `27` | 1 | hardware RX AGC (`0`/`1`) |
| `28` | 1 | session RF channel |
| `29..31` | 2 | configured poll period (`u16` LE, µs) |
| `31` | 1 | flags: bit0 auto recovery enabled, bit1 adaptive poll enabled, bit2 dynamic TX boost active, bit3 too-close backoff active |
| `32` | 1 | auto-tune flags: bit0 active, bit1 done |
| `33` | 1 | auto-tune phase (`0` channel fallback, `1` gain/amplitude) |
| `34` | 1 | auto-tune candidate index |
| `35` | 1 | auto-tune best candidate index |
| `36..38` | 2 | auto-tune best reply count (`u16` LE) |
| `38` | 1 | auto-tune best channel |
| `39..55` | 16 | four slots x 4 bytes: flags, battery state, battery %, `link_rssi` magnitude |

Per-slot flags: bit0 used, bit1 has replied, bit2 live, bit3 powering off.
`link_rssi` is the raw smoothed magnitude; the reported dBm is
`reported_rssi_dbm(link_rssi, rssi_offset_db)` (`0` magnitude keeps the
`-35 dBm` template value).

#### Bond slot record (`op 0x17`)

Request: `[TCFG][0x17][slot]` (`slot` `0..3`). 30-byte response:

| Offset | Size | Field |
| ---: | ---: | :--- |
| `0` | 1 | slot index |
| `1` | 1 | flags: bit0 used, bit1 has replied, bit2 live, bit3 powering off |
| `2` | 1 | battery state (`0` unknown, `1` discharging, `2` charging, `4` done) |
| `3` | 1 | battery percentage |
| `4` | 1 | `link_rssi` magnitude |
| `5` | 1 | reported dBm (signed `i8`) |
| `6..30` | 24 | raw bond record (`proteus_uuid[4]`, `ibex_uuid[4]`, `serial[16]`) |

The identity string returned by feature report 2, command `0xAE`, index `3` is
`PhantomPuck <version>` (currently `PhantomPuck 0.1.1`).

Translated rumble (DualSense output `0x02`, Xbox 360 rumble, and Switch Pro HD
rumble in output `0x01`/`0x10`) is scaled 2x and mapped onto the controller's
`0x80` haptic relay. Because that relay is NO-ACK, each off→on and on→off
transition is queued as a burst of 5 identical frames over successive poll
cycles; an unchanged active rumble is refreshed once per 100 ms, a 2.5 s
watchdog stops a latched motor if the host stops refreshing it, and a reconnect
scrubs queued ON frames and sends a stop burst when rumble was active. State is
tracked per slot so multiple controllers do not interfere.

The firmware also keeps the controller's raw gyro + accelerometer
mode enabled by writing setting `48` (`SETTING_IMU_MODE`) to `0x18` on connect
and every second while connected, since the controller's persisted IMU mode can otherwise be
left off. LEDs, adaptive triggers, and audio are not implemented.

## Steam puck USB identity and layout

- VID/PID: `28DE:1304` ("Valve Software" / "Steam Controller Puck")
- Unit serial: `FXB99602` + 5 hex digits (ESP32-S3 eFuse MAC derived)
- Board serial: `MXB99602` + 5 hex digits
- Device release: `0x0200`; `bcdUSB`: `0x0210` (embassy-usb does not expose the
  real puck's `0x0201`)
- Configuration attribute: bus-powered + remote wakeup (`0x80 | 0x20`)
- Interfaces:
  - IF0: vendor placeholder (WebUSB in OpenPuck)
  - IF1: control-only placeholder (wake boot mouse omitted)
  - IF2..IF5: HID slots 0..3, each with `OpenPuck`'s/real puck's `PUCK_HID_DESC`
    (report IDs `0x40`/`0x41`/`0x42`/`0x44`/`0x79`/`0x43`/`0x7B`/`0x45`/`0x47`
    inputs, `0x80..0x89` outputs, and 63-body-byte feature reports `0x01`/`0x02`)

Feature and output handling matches `OpenPuck`:

- Feature report `1` relays commands to the controller; queries
  (`0x82`, `0x83`, `0x89`, `0x8B`, `0x8C`, `0xA1`, `0xAE`, `0xBA`, `0xED`, `0xF2`)
  append the `[01 03 00]` trailer and arm a tag-4 answer. GET on report 1 stalls
  while that answer is pending.
- Feature report `2` answers locally: `0x83` attributes, `0xAE` string
  attributes, `0xB4` wireless state, `0xAD` pairing flag, `0xA2` bond
  write/clear, `0xA3` bond read.
- OUTPUT reports `0x80..0x86` relay haptics to a live slot; `0x80..0x89` stamp
  Steam presence; `0x87/0x88/0x89` settings reach the controller via the
  feature-1 relay path.
- `0x9F` on feature report 1 sends the three-frame `"off!"` burst, presents the
  slot disconnected for 2 seconds, and then relays once.
- Input (`0x42`/`0x45`/`0x47`) and aux (`0x43`/`0x44`) reports are forwarded
  verbatim; input content is deduplicated ignoring the sequence byte, and a
  neutral `0x45` is sent on a link-drop edge. Steam-mode input reports are
  coalesced to the newest state in the HID queue and drained at a steady 4 ms
  (250 Hz) cadence to smooth RF arrival jitter; DualSense input is paced at
  2 ms (500 Hz). Host forwarding is muted while USB is suspended and for
  1500 ms after resume.
- Status reports: `0x79` connection edges (resend every 750 ms until host ack,
  disconnect resend bounded to 6 s), `0x7B` every 500 ms with RSSI (matching the
  real puck's ~2 Hz status cadence), and a synthesized 14-byte `0x43` battery
  report every 2 s.

## RF behavior

- Discovery: `0xE1` host frame on `"ibex"` / prefix `0x10`, channel 2
  (2402 MHz). The physical on-air address is the stored base bytes in reverse
  byte order followed by the prefix (MSB-first bit groups), matching the
  nRF52840 RADIO address serializer.
- Session: per-bond address derived from the 8 bond UUID bytes and the ESP32-S3
  MAC-derived device id; channel 18 (2418 MHz). Like the real Valve puck, the
  puck sends no `0xE1` keepalive on the session channel once the controller has
  adopted the session; the discovery beacon on ch2 continues to advertise the
  session parameters every 200 ms while connected.
- Polls: bare `0xE3`, `S1 = (PID << 1) | 1`, configured cadence (default base
  `2000 us`; adaptive effective bands `1000/4000 us`), 1200 us reply
  window. A missed poll on a slot that replied within the last 5 s is retried
  with the next PID (and counted as a poll). One relay frame is flushed per slot
  before the poll with a PID offset by 2 from the poll PID. Cold/quiet/phantom
  slot throttling, 1000 ms link liveness, and the 2.5 s cooldown after `0xF2`
  follow `OpenPuck`'s rules.
- Signal strength: the `phy_get_rssi()` estimate is sampled at burst end
  (inside the burst callback, before FM demodulation) and folded into a per-slot
  256-sample Q16 fixed-point EWMA. `reported_rssi_dbm()` subtracts the
  configured RSSI offset (default 20 dB, `OpenPuck`-style) from the magnitude
  and clamps to `25..=95 dBm`; the resulting signed value is written into
  `0x7B` byte 8. The boost/backoff controller uses a separate 64-sample
  smoothed raw RSSI, so reported-signal smoothing cannot feed back into state
  decisions. The report itself is sent every 500 ms while the slot is live.

## Bond persistence

Bond slots are stored in the final 4 KiB sector of the flash chip using a small
magic/version/checksum record (current layout version 15; versions 1-14 remain
readable, with pre-14 radio-gain/amplitude/AGC/channel values discarded because
they were experimental/auto-tuned defaults, and versions 1-14 defaulting the
version-15 RSSI offset to `20 dB` and adaptive polling to on). Version 15 adds
the RSSI calibration offset and adaptive-poll toggle. A host feature `0xA2`
write or clear, or `TCFG` ops `0x18`/`0x19`, updates the in-RAM slot(s), marks
the state dirty, and the main loop saves the sector. Reflashing the application
does not erase that sector, so bonds normally survive firmware updates. Steam
pairing writes the bond to both the puck and the controller. The pure
encode/decode logic lives in `crates/puck-protocol/src/puck_store.rs` and is
host-tested against versions 1-15.

## Sniffer

`phantom_sniffer` is a passive RX-only wildcard receiver. It logs each
CRC-validated frame with on-air address, PID/NO_ACK, length, carrier offset,
PHY RSSI, and decoded payload details. By default it follows the session
channel stored in flash (falling back to channel 18); `--features
sniffer-discovery` forces channel 2 (the discovery rendezvous); `--features
sniffer-usb` routes the log to the built-in USB Serial/JTAG CDC console instead
of UART0.

## Using the puck

1. Flash `phantom_puck` and reset the board.
2. Plug the controller into the same PC over a data-capable USB cable.
3. In Steam: **Settings → Controllers → Add Controller** (or follow the
   automatic pairing prompt).
4. Unplug the controller's USB cable and let it connect wirelessly.
5. If a second controller slot is needed, park the controller in the matching
   slot first (see `OpenPuck`'s pairing notes) before pairing.

Logs are on UART0 at `921600`:

```bash
tio -b 921600 --timestamp /dev/ttyUSB0 | tee puck.log
```

Key diagnostic fields:

- `used=0001` — bond present in slot 0
- `live=0001` — slot 0 replied within the last 1000 ms
- `polls` / `replies` — poll attempts / accepted controller replies
- `tx_ok` / `tx_err` / `tune_err` — radio TX and retune outcomes
- `rx_any` / `last_rx=OP/len` — any CRC-valid received packet
- `e1s` / `e1d` — session / discovery `0xE1` beacons sent
- `bond slot N loaded onair=...` — persisted bond's physical on-air session address

## Known limitations

- Steam puck mode has no lizard keyboard/mouse mode and no WebUSB configuration
  panel.
- DualSense, Xbox 360, and Switch Pro presentations expose one virtual controller
  driven by the active/live bond slot; pairing a new controller still happens in
  Steam puck mode. Trackpads are only presented in Steam puck mode.
- Xbox 360 mode targets Windows XInput compatibility; Xbox 360 console XSM3
  authentication is not implemented. Xbox One / Series controllers use the
  vendor GIP protocol over USB and are not emulated; Xbox 360 XInput is the
  most broadly compatible wired Xbox presentation for Windows games.
- In Xbox 360 and Switch Pro modes, the controller's autonomous trackpad layer
  is held off by writing setting `9` (`SETTING_LIZARD_MODE`) = `0` every 2 s,
  so touching the physical trackpads does not produce the controller's
  autonomous haptic ticks.
- Switch Pro mode implements the standard HID handshake, SPI calibration/read
  and user-cal mirror, input report `0x30`, and HD rumble decoding; NFC/IR and
  Switch 2/BLE features are not implemented. Face buttons follow the physical
  Switch layout: SC2 south/right/west/north map to Switch B/A/Y/X (matching
  `OpenPuck`'s Switch `g_abSwap = 1`).
- DualSense rumble is mapped to `0x80` haptics; DualSense LEDs, adaptive
  triggers, audio, and feature writes beyond the supported GET reports are not
  implemented.
- Back-button remapping is configured from Steam puck mode using the `tools/
  phantom_config.py` helper; there is no on-device remap UI.
- No wake boot-mouse HID IN endpoint (ESP32-S3 FIFO limit); remote wakeup uses
  the OTG resume signal plus harmless `0x40` mouse jiggles on the slot HID.
- Signal strength in `0x7B` byte 8 is a rough ESP32-S3 PHY estimate, not a
  calibrated per-packet RSSI. It is sampled at burst end (before FM
  demodulation), smoothed over a 256-sample Q16 EWMA, offset by `20 dB` by
  default (user configurable through
  `TCFG` op `0x1A` and the WebHID UI), and clamped to `-25..-95 dBm`. Steam
  thresholds are `> -50` Excellent, `> -55` Good, `> -60` Ok, otherwise Weak.
  A low indicator does not imply dropped inputs because polling runs at 500 Hz
  with retries (and adapts to 250 Hz only while the reply rate is healthy).
- Only bonds written through feature `0xA2` are available; pairing/cloning tools
  that expect the official puck's WebUSB interface are not implemented.
