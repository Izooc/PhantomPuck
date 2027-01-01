# Third-party notices and attribution

PhantomPuck is a standalone ESP32-S3 implementation of a Steam Controller 2
(SC2) wireless puck. It is an independent project, but it is a derivative work
that builds on the protocol reverse-engineering and source code of the projects
below. This file records attribution and license obligations. It does not
replace the full license texts in `LICENSE`, `licenses/`, or in the upstream
repositories.

## Project license

PhantomPuck is distributed under the **GNU Affero General Public License,
version 3 only (`AGPL-3.0-only`)**. The full text is in [`LICENSE`](LICENSE).

This license is required because `crates/puck-protocol` and the firmware
implement protocol behavior and use USB descriptors/mappings published by
**OpenPuck**, which is distributed under the GNU Affero General Public License
v3. The AGPL also means that if a modified version is made available to users
over a network, those users must be offered the Corresponding Source.

The vendored `crates/sdr-core` originates from **esp32-sdr-rs**, which is
licensed under **GPL-3.0-or-later**. Those files retain their original license.
GPLv3 and AGPLv3 permit combining covered modules in one project (see GPLv3
section 13 and AGPLv3 section 13); the full GPLv3 text is included at
[`licenses/GPL-3.0.txt`](licenses/GPL-3.0.txt).

Because the firmware crate directly contains both AGPL-3.0-only PhantomPuck code
and GPL-3.0-or-later files originating from esp32-sdr-rs, `firmware/Cargo.toml`
declares the package-level SPDX expression
`AGPL-3.0-only AND GPL-3.0-or-later`. Per-file SPDX headers identify which
license applies to each source file.

## OpenPuck

- Project: **OpenPuck** — <https://github.com/safijari/openpuck>
- Copyright: the OpenPuck project and its contributors
- License: **GNU Affero General Public License v3** (AGPL-3.0); see the upstream
  `LICENSE` (reproduced as this repository's [`LICENSE`](LICENSE))
- Used for: Steam Controller 2 puck/controller protocol reverse engineering,
  USB HID descriptors and report layout, Steam puck feature/output behavior,
  DualSense/Xbox 360/Switch Pro mappings, relay/pairing/status behavior, and
  the `0x7B` status report template.

Source comments in this repository identify the OpenPuck-derived pieces,
including:
- `crates/puck-protocol/src/dualsense.rs`
- `crates/puck-protocol/src/puck.rs`
- `crates/puck-protocol/src/puck_core.rs`
- `crates/puck-protocol/src/switch_pro.rs`
- `crates/puck-protocol/src/xinput.rs`
- `crates/puck-protocol/src/phy.rs`
- `firmware/src/bin/phantom_puck.rs`

## esp32-sdr-rs

- Project: **esp32-sdr-rs** — <https://github.com/offlabelsilicon/esp32-sdr-rs>
- Copyright: the esp32-sdr-rs contributors
- License: **GNU General Public License v3.0 or later (`GPL-3.0-or-later`)**;
  full text in [`licenses/GPL-3.0.txt`](licenses/GPL-3.0.txt)
- Used for:
  - `crates/sdr-core` (vendored DSP, FFT, FEC, burst gating, radio traits, LO
    planner)
  - ESP32-S3 bare-metal radio HAL in `firmware/src/hal/esp32s3/`
  - PIE SIMD kernels in `firmware/src/hal/pie/` and `pie_kernels.S`
  - SPSC queue and boot/radio initialization scaffolding

## Upstream research credited by esp32-sdr-rs

The ESP32/ESP32-S3 radio bring-up and register work in `sdr-core` and the
firmware HAL builds on findings from:

- **HeroesLament/newmodem** (MIT / Apache-2.0) — bare-metal ESP32-S3 radio
  bring-up, 2-bank gapless IQ streaming, front-end switching, filter/PLL research.
- **ESPARGOS/esp-sdr** (GPL-3.0) — IQ dump and DAC transmission documentation;
  included references to `rx_gain_verify.c` in HAL comments.
- **h0m3us3r/eSpDR** (0BSD) — direct `regi2c` RFPLL/SDM tuning, `5/6` LO
  divider, wideband `I2C_BB_FILTER` characterization, and the `esp32s3_plan_lo`
  specification cited in `crates/sdr-core/src/lo_plan.rs`.
- **jochenhammes/esp32-sdr-trx** (0BSD) — ESP32-S3 transceiver register mappings
  and timing notes.
- **ESP-DECT/esp-dect** — the repository as a whole is
  **AGPL-3.0-or-later** per its upstream README
  (<https://github.com/ESP-DECT/esp-dect>); the specific
  `components/dect_phy/dect_rx.c` and `components/dect_phy/dect_mac.c`
  reception findings referenced by esp32-sdr-rs are
  **GPL-3.0-or-later** per their file headers. No ESP-DECT source code is
  included in PhantomPuck.
- **Keven-Crick/esp32-space-observatory** (GPL-3.0) — inspiration for
  single-cycle `nop.n` sled `CCOUNT` trigger alignment and cached-register PLL
  hopping.
- **jonathanmuller/NoModem** (AGPL-3.0) — public register/hardware findings
  referenced by esp32-sdr-rs; no NoModem source code is included in PhantomPuck.

## GP2040-CE / Jason Skuby (MIT)

The Xbox 360 `XInput` class-specific descriptor body in
`firmware/src/bin/phantom_puck.rs` (`XINPUT_DESC_21`) was adapted via
OpenPuck's `xinput_descriptors.h`, which credits **GP2040-CE**'s
`XInputDescriptors.h`.

```text
SPDX-License-Identifier: MIT
SPDX-FileCopyrightText: Copyright (c) 2021 Jason Skuby (mytechtoybox.com)

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in
all copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.
```

## SDL (zlib license)

The Switch Pro HD-rumble format implemented in
`crates/puck-protocol/src/switch_pro.rs` (ported via OpenPuck) was cross-checked
against SDL's `hidapi_switch` implementation.

```text
Copyright (C) 1997-2026 Sam Lantinga <slouken@libsdl.org>

This software is provided 'as-is', without any express or implied
warranty.  In no event will the authors be held liable for any damages
arising from the use of this software.

Permission is granted to anyone to use this software for any purpose,
including commercial applications, and to alter it and redistribute it
freely, subject to the following restrictions:

1. The origin of this software must not be misrepresented; you must not
   claim that you wrote the original software. If you use this software
   in a product, an acknowledgment in the product documentation would be
   appreciated but is not required.
2. Altered source versions must be plainly marked as such, and must not be
   misrepresented as being the original software.
3. This notice may not be removed or altered from any source distribution.
```

## Rust dependencies

The firmware depends on published crates from the Rust ecosystem, including:

- **esp-hal**, **esp-phy**, **esp-bootloader-esp-idf** — Espressif / esp-rs,
  `MIT OR Apache-2.0`, <https://github.com/esp-rs/esp-hal>
- **embassy-usb**, **embassy-time**, **embassy-time-driver** — Embassy
  contributors, `MIT OR Apache-2.0`, <https://github.com/embassy-rs/embassy>
- **static_cell** — Embassy contributors, `MIT OR Apache-2.0`,
  <https://github.com/embassy-rs/static-cell>

The full resolved firmware dependency inventory (direct and transitive, with
the license expression declared by each crate and its repository URL) is in
[`DEPENDENCIES.md`](DEPENDENCIES.md). That file also lists the separate host-tool
dependencies: the optional Python `hidapi` package used by
`tools/phantom_config.py`, the Python standard library, and Node.js used only
for the CI syntax check. None of those host packages are bundled in the
firmware release archive.

The standard MIT and Apache-2.0 license texts are included at
[`licenses/MIT.txt`](licenses/MIT.txt) and
[`licenses/Apache-2.0.txt`](licenses/Apache-2.0.txt). Each dependency's
copyright notices and full license files remain in its published crate and
upstream repository.

## Trademarks and firmware disclaimer

**Steam**, **Steam Controller**, and **Steam Controller Puck** are trademarks
of Valve Corporation. **DualSense** and **PlayStation** are trademarks of Sony
Interactive Entertainment. **Xbox** and **Xbox 360** are trademarks of Microsoft
Corporation. **Nintendo Switch** and **Switch Pro Controller** are trademarks of
Nintendo Co., Ltd.

PhantomPuck is not affiliated with, sponsored by, or endorsed by Valve, Sony,
Microsoft, or Nintendo. No proprietary Valve, Sony, Microsoft, or Nintendo
firmware or software is included in this repository.

## Regulatory note

RF transmission is enabled only with the `tx` Cargo feature. The operator is
responsible for complying with local 2.4 GHz band, power, and duty-cycle rules.
See the regulatory warning printed at build time and `README.md`.
