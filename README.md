# PhantomPuck

A standalone, bare-metal ESP32-S3 implementation of a Steam Controller 2 (SC2) wireless puck and 2.4 GHz sniffer.

PhantomPuck turns an ESP32-S3 into a USB dongle that bridges a Steam Controller 2 over 2.4 GHz and presents it to the host as a Steam Controller Puck, Sony DualSense, Xbox 360 controller, or Nintendo Switch Pro Controller. It includes a passive protocol sniffer.

The project is self-contained: its protocol crate and the minimal SDR core are in this repository. It is derived from and credits OpenPuck and `esp32-sdr-rs` (see [Credits & License](#credits--license)).

## Features

- Steam Controller 2 2 Mbps 2-FSK PHY, framing, CRC-16-CCITT, and puck protocol
- Four USB presentations:
  - **Steam Controller Puck** (`28DE:1304`) — four HID slots, feature/relay command channel, status/input forwarding, flash bonds
  - **Sony DualSense** (`054C:0CE6`) — report `0x01`, gyro/accel, touchpad, calibration feature reports, rumble forwarding
  - **Xbox 360** (`045E:028E`) — XInput vendor interface, 20-byte reports, rumble
  - **Nintendo Switch Pro Controller** (`057E:2009`) — HID handshake, SPI calibration, report `0x30` with gyro, HD-rumble decoding
  - Translated rumble (DualSense/Xbox 360/Switch Pro) is relayed with redundant bursts, refresh, reconnect stop, and a stuck-rumble watchdog
- Per-mode back-paddle remapping (`L4`, `R4`, `L5`, `R5`) via WebHID or CLI, no reflash required
- Persisted settings in flash: bonds, USB mode, remaps, gyro calibration, Switch user calibration, RX gain, TX amplitude, session channel, poll period, automatic retune, RSSI offset, adaptive polling
- Live diagnostics over the WebHID page or CLI: reported Steam dBm, raw PHY RSSI, reply health, counters, per-slot state, and bond management (including clearing stale bonds)
- On-demand two-phase auto-tune (gain/amplitude sweep on the current channel, then fallback channel scan)
- Adaptive polling: doubles the poll period while the reply rate is healthy (≥ 75%), reducing airtime
- Passive RX-only sniffer binary with optional USB Serial/JTAG console and session/discovery channel selection

## Hardware

- **SoC:** ESP32-S3 (developed on ESP32-S3-N16R8, 16 MB flash, 8 MB PSRAM unused)
- **USB device port:** native USB OTG (`USB_FS`), D+ = GPIO20, D- = GPIO19
- **UART0 logs:** GPIO43 TX, `921600` baud, 8N1
- **Download mode on native USB:** hold **BOOT**, press/release **RESET**, release **BOOT**

RF transmission is enabled only with the `tx` Cargo feature. The default feature set is RX-only. The firmware prints a regulatory warning whenever TX is enabled; you are responsible for complying with local 2.4 GHz band, power, and duty-cycle rules.

## Prerequisites

```bash
cargo install espup espflash
espup install --targets esp32s3
source ~/export-esp.sh
```

## Build and test

Host workspace (protocol + SDR core):

```bash
cd phantom-puck
cargo fmt --all --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
RUSTDOCFLAGS="-D warnings" cargo doc --workspace --no-deps

# Host tools
python3 -m py_compile tools/phantom_config.py
cd tools && python3 -m unittest -v test_phantom_config.py && cd ..
```

Firmware cross-build:

```bash
cd firmware
source ~/export-esp.sh

# Puck (requires the explicit TX opt-in)
cargo +esp build --release --target xtensa-esp32s3-none-elf \
  --no-default-features --features esp32s3,tx --bin phantom_puck

# Passive sniffer (RX-only, logs to UART0 on the persisted session channel)
cargo +esp build --release --target xtensa-esp32s3-none-elf \
  --no-default-features --features esp32s3 --bin phantom_sniffer

# Sniffer options: USB Serial/JTAG console instead of UART0, and/or discovery channel 2
cargo +esp build --release --target xtensa-esp32s3-none-elf \
  --no-default-features --features esp32s3,sniffer-usb --bin phantom_sniffer
cargo +esp build --release --target xtensa-esp32s3-none-elf \
  --no-default-features --features esp32s3,sniffer-discovery --bin phantom_sniffer
```

## Flash

```bash
cd phantom-puck/firmware
espflash flash --chip esp32s3 --port /dev/ttyACM0 --baud 921600 \
  target/xtensa-esp32s3-none-elf/release/phantom_puck
```

For the sniffer:

```bash
espflash flash --chip esp32s3 --port /dev/ttyACM0 --baud 921600 \
  target/xtensa-esp32s3-none-elf/release/phantom_sniffer
```

Reset or replug the board after flashing.

## Using PhantomPuck

### 1. Pair in Steam mode

1. Plug PhantomPuck into the PC over USB.
2. Connect the Steam Controller 2 to the same PC with a data-capable USB cable.
3. In Steam, open **Settings → Controllers → Add Controller** and pair the controller.
4. Unplug the controller’s USB cable and let it connect wirelessly.

Bond records are stored in the final flash sector and normally survive firmware updates.

### 2. Switch presentations

Hold all four back paddles (`L4 + R4 + L5 + R5`) and the face button for about 48 ms:

| Chord | USB presentation |
| :--- | :--- |
| back-4 + **A** | Steam Controller Puck |
| back-4 + **B** | Switch Pro Controller |
| back-4 + **X** | Xbox 360 Controller |
| back-4 + **Y** | DualSense |

The mode is saved and the ESP32-S3 reboots into the new USB presentation.

### 3. Remap / configure (no reflash)

Open [`tools/remap.html`](tools/remap.html) in Chrome or Edge with the puck connected in **Steam Controller Puck** mode. Click **Connect puck**, edit the remap table and radio settings, then click **Save all modes**.

The page also exposes:
- RX gain (`0..=100%`, default `50`)
- TX amplitude (`1..=511`, default `240`; dynamic link boost raises effective amplitude to `511` while acquiring or below 55% reply rate, releasing at 70%)
- Hardware RX AGC toggle (default off)
- Session RF channel (`2..=80`, default `18`)
- Poll period (`1000..=5000 µs`, default `2000`)
- Auto restore safe radio defaults after link loss (default on; no automatic channel scan)
- Adaptive poll (default on; halves period below 75% reply rate, doubles at ≥ 75%)
- RSSI report offset (`0..=60 dB`, default `20`)
- Auto-tune signal sweep
- Live status panel with per-slot bond management / **Forget** buttons
- USB mode selector and radio default reset

CLI equivalent (requires `pip install hidapi`):

```bash
python3 tools/phantom_config.py get
python3 tools/phantom_config.py status
python3 tools/phantom_config.py bonds
python3 tools/phantom_config.py set dualsense L4 A
python3 tools/phantom_config.py set xbox R4 LT
python3 tools/phantom_config.py set switch L5 capture
python3 tools/phantom_config.py gain 50
python3 tools/phantom_config.py txamp 240
python3 tools/phantom_config.py channel 18
python3 tools/phantom_config.py poll 2000
python3 tools/phantom_config.py rssi-offset 20
python3 tools/phantom_config.py adaptive 1
python3 tools/phantom_config.py autotune
python3 tools/phantom_config.py clear-bond 0
```

The puck must be in Steam Controller Puck mode while configuring. After saving, switch to the target mode.

### 4. UART logs

```bash
tio -b 921600 --timestamp /dev/ttyUSB0 | tee puck.log
```

Periodic status line fields include:

```text
mode= ch= pp= pp_eff= usb_cfg= sus= used= live= polls= replies= relays=
up= down= bonds_dirty= tx_ok= tx_err= tune_err= rx_any= e1s= e1d= last_rx=
gyro= gbias= gcal= imu_w= gain= amp= amp_eff= agc= rssi= dbm= raw_rssi= sat= hpct= tunes=
```

- `polls` / `replies` / `hpct`: poll attempts, accepted controller replies, and rolling 1 s reply success percentage
- `up` / `down`: link state edges
- `tx_err` / `tune_err`: radio TX and retune failures
- `gain` / `amp` / `agc` / `ch` / `pp`: active radio configuration
- `rssi` / `dbm` / `raw_rssi`: smoothed RSSI magnitude, the signed dBm value reported to Steam in `0x7B` byte 8, and the last uncompensated ESP32-S3 PHY estimate (link decisions use a separate 64-sample smoothed copy)
- `pp_eff` / `amp_eff`: adaptive effective poll period and dynamic TX amplitude
- `gyro` / `gbias` / `gcal` / `imu_w`: IMU data and calibration state
- `tunes`: number of auto-tune sweeps started

Steam's **Signal Strength** indicator is driven by `0x7B` byte 8. Steam labels values above
`-50 dBm` **Excellent**, above `-55 dBm` **Good**, above `-60 dBm` **Ok**, and everything else
**Weak**. PhantomPuck derives that byte from the ESP32-S3 PHY's receive estimate (sampled at burst
end, smoothed over a 256-sample Q16 EWMA, offset by 20 dB by
default, and clamped to `-25..-95 dBm`). That estimate is conservative and does not measure
delivered input rate: a link can feel drop-free while Steam reports a low dBm because adaptive
polling and retries absorb weak per-poll reception. The `dbm=` field shows exactly what is being
reported to Steam.

## Project layout

```text
phantom-puck/
├── Cargo.toml                  # host workspace (sdr-core + puck-protocol)
├── crates/
│   ├── sdr-core/               # minimal vendored SDR/DSP primitives from esp32-sdr-rs
│   └── puck-protocol/         # SC2 PHY, puck state machine, flash codec, USB report mappings
├── firmware/                   # ESP32-S3 bare-metal firmware (own Cargo workspace)
│   ├── src/bin/phantom_puck.rs     # main puck binary
│   ├── src/bin/phantom_puck/rf.rs  # RF polling, relays, beacons, auto-tune
│   ├── src/bin/phantom_sniffer.rs
│   ├── src/hal/esp32s3/       # ESP32-S3 radio HAL
│   ├── src/hal/pie/           # 128-bit PIE SIMD kernels
│   ├── src/hal/puck_store.rs  # flash read/erase/write wrapper
│   └── src/boot.rs
├── tools/
│   ├── remap.html             # WebHID configuration and live status UI
│   └── phantom_config.py      # Python HID CLI (config, status, bonds)
├── docs/
│   └── PROTOCOL.md            # USB/RF/protocol behavior, TCFG ops, and tuning details
├── .github/workflows/         # CI (host checks, firmware builds, tools) + release artifacts
├── LICENSE                    # AGPL-3.0-only
├── THIRD_PARTY_NOTICES.md     # attribution, third-party license texts, trademarks
├── DEPENDENCIES.md            # host-tool + resolved firmware crate/license inventory
├── licenses/                  # GPL-3.0, MIT, and Apache-2.0 texts
├── CHANGELOG.md
└── CONTRIBUTING.md
```

## Design notes

- The puck polls with bare `0xE3` frames; no legacy `0xE7`/GET-report path is used.
- Input samples from all type-6 TLVs in an `0xF1` reply are queued and preserved.
- DualSense and Steam input reports are paced at 2 ms per report (500 Hz).
- USB device events and HID draining run during RF receive waits.
- Periodic UART logging is non-blocking, and the same live diagnostics are available over USB via the `TCFG` configuration channel (WebHID/CLI), so no external UART adapter is required.
- Flash writes retry on failure with backoff.
- Automatic RF sweeps do not run while a link is healthy or during cold-boot acquisition; one sweep can run after a previously-live link-loss outage or when manually requested.
- Dynamic link management adapts without renegotiating the link: adaptive polling uses `1000/4000 µs` effective bands based on reply health (`1000 µs` below 75% health, `4000 µs` at ≥ 75%), dynamic TX boost raises the effective amplitude to `511` when the link is weak or acquiring (release at ≥ 70%), and too-close backoff lowers TX amplitude to at most `160` when the smoothed raw RSSI is `≥ -45 dBm` (release at `≤ -50 dBm`). Boost/backoff transitions are debounced (two 500 ms evaluations, 1 s minimum hold), decisions use a 64-sample smoothed raw RSSI, and reported RSSI uses a 256-sample Q16 EWMA so Steam's `0x7B` signal indication stays stable. RX gain stays at the configured value (default `50%`), which measured best across the usable range.
- Automatic loss recovery restores safe radio defaults on the current channel once per outage instead of scanning while the controller reconnects; manual Auto-tune remains available for full gain/amplitude/channel search.
- A missed poll on a recently-live slot is retried with the next PID; link liveness tolerates `1000 ms` gaps to avoid disconnect churn during brief obstructions.
- The ESP32-S3’s PIE SIMD kernels accelerate TX modulation and RX FM demodulation. The second core and PSRAM are intentionally unused because the workload is RF-cadence-bound.

See [`docs/PROTOCOL.md`](docs/PROTOCOL.md) for the complete USB/RF behavior, `TCFG` operation layouts, tuning commands, and limits. See [`CONTRIBUTING.md`](CONTRIBUTING.md) for development and hardware-testing instructions, and [`CHANGELOG.md`](CHANGELOG.md) for the release history.

## Credits & License

This project builds on the following open work:

- **OpenPuck** (https://github.com/safijari/openpuck) — Steam Controller 2 puck/controller protocol reverse engineering, USB descriptors, DualSense/Xbox/Switch mappings, and pairing/relay behavior. The on-air framing and host command behavior in this project follow the OpenPuck findings. OpenPuck is distributed under the **GNU Affero General Public License v3.0 (AGPL-3.0)**.
- **esp32-sdr-rs** (https://github.com/offlabelsilicon/esp32-sdr-rs) — ESP32/ESP32-S3 bare-metal SDR framework, ESP32-S3 radio HAL, PIE SIMD kernels, and the `sdr-core` DSP layer vendored under `crates/sdr-core`. esp32-sdr-rs is distributed under **GPL-3.0-or-later**.
- **GP2040-CE** (Jason Skuby) — XInput descriptor layout (MIT), via OpenPuck’s `xinput_descriptors.h`.
- **SDL** (Sam Lantinga, zlib license) — Switch Pro HD-rumble format cross-check.

**PhantomPuck is licensed under the GNU Affero General Public License, version 3 only (`AGPL-3.0-only`)**, because it is a derivative work of OpenPuck (AGPL-3.0). See [`LICENSE`](LICENSE). The vendored `crates/sdr-core` from esp32-sdr-rs retains its original **GPL-3.0-or-later** license; see [`licenses/GPL-3.0.txt`](licenses/GPL-3.0.txt). GPLv3 and AGPLv3 permit combining covered modules in one project (see GPLv3 §13 and AGPLv3 §13).

Full attribution, third-party license texts, trademark notices, the host-tool dependency scope, and the resolved firmware dependency inventory are in [`THIRD_PARTY_NOTICES.md`](THIRD_PARTY_NOTICES.md) and [`DEPENDENCIES.md`](DEPENDENCIES.md).
