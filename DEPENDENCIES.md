# Dependency inventory

## Host tools

The host tools are `tools/remap.html` (browser-native WebHID; no third-party JavaScript libraries) and `tools/phantom_config.py` (Python 3 standard library plus an optional `hid` module for talking to the device).

| Component | When needed | License / terms | Upstream |
| :--- | :--- | :--- | :--- |
| Python 3 standard library | Running `tools/phantom_config.py` | Python Software Foundation License Version 2 | https://www.python.org/ |
| `hidapi` (provides Python module `hid`) | Optional; only when running `tools/phantom_config.py` against hardware (`pip install hidapi`) | User may choose among the upstream license options: GPL-3.0, BSD-style, or the original cython-hidapi license | https://github.com/trezor/cython-hidapi |
| Node.js | Only for the CI syntax check of the WebHID JavaScript; not a runtime dependency | MIT | https://nodejs.org/ |

Neither the Python interpreter nor `hidapi` is bundled in this repository or in the firmware release bundle. If you redistribute a bundle that includes them, you are responsible for complying with their licenses.

## Firmware crates

This section lists the crates resolved by `firmware/Cargo.lock` (direct and transitive) and the license expression declared in each crate's `Cargo.toml`. It is generated from the lockfile and local crate metadata. Registry dependencies are not vendored in this repository; their exact upstream sources, copyright notices, and license texts are available from the repositories/registries listed. The separate vendored copy of `crates/sdr-core` from `esp32-sdr-rs` is described in `THIRD_PARTY_NOTICES.md`.

The project itself is licensed under **AGPL-3.0-only** (see `LICENSE`); the vendored `crates/sdr-core` is from `esp32-sdr-rs` under **GPL-3.0-or-later** (see `THIRD_PARTY_NOTICES.md`).

| Crate | Version | License | Upstream |
| :--- | :--- | :--- | :--- |
| `aligned` | 0.4.3 | MIT OR Apache-2.0 | https://github.com/rust-embedded-community/aligned |
| `as-slice` | 0.2.1 | MIT OR Apache-2.0 | https://github.com/japaric/as-slice |
| `autocfg` | 1.5.2 | Apache-2.0 OR MIT | https://github.com/cuviper/autocfg |
| `bitfield` | 0.19.5 | MIT OR Apache-2.0 | https://github.com/dzamlo/rust-bitfield |
| `bitfield-macros` | 0.19.5 | MIT OR Apache-2.0 | https://github.com/dzamlo/rust-bitfield |
| `bitflags` | 2.13.4 | MIT OR Apache-2.0 | https://github.com/bitflags/bitflags |
| `block-buffer` | 0.10.4 | MIT OR Apache-2.0 | https://github.com/RustCrypto/utils |
| `block-buffer` | 0.12.3 | MIT OR Apache-2.0 | https://github.com/RustCrypto/utils |
| `block-device-driver` | 0.2.0 | MIT |  |
| `bytemuck` | 1.25.2 | Zlib OR Apache-2.0 OR MIT | https://github.com/Lokathor/bytemuck |
| `byteorder` | 1.5.1 | Unlicense OR MIT | https://github.com/BurntSushi/byteorder |
| `cfg-if` | 1.0.5 | MIT OR Apache-2.0 | https://github.com/rust-lang/cfg-if |
| `cmov` | 0.5.4 | Apache-2.0 OR MIT | https://github.com/RustCrypto/utils |
| `cpubits` | 0.1.1 | MIT OR Apache-2.0 | https://github.com/RustCrypto/utils |
| `cpufeatures` | 0.3.2 | MIT OR Apache-2.0 | https://github.com/RustCrypto/utils |
| `critical-section` | 1.2.0 | MIT OR Apache-2.0 | https://github.com/rust-embedded/critical-section |
| `crypto-common` | 0.1.7 | MIT OR Apache-2.0 | https://github.com/RustCrypto/traits |
| `crypto-common` | 0.2.2 | MIT OR Apache-2.0 | https://github.com/RustCrypto/traits |
| `ctutils` | 0.4.9 | Apache-2.0 OR MIT | https://github.com/RustCrypto/utils |
| `darling` | 0.21.3 | MIT | https://github.com/TedDriggs/darling |
| `darling` | 0.24.1 | MIT | https://github.com/TedDriggs/darling |
| `darling_core` | 0.21.3 | MIT | https://github.com/TedDriggs/darling |
| `darling_core` | 0.24.1 | MIT | https://github.com/TedDriggs/darling |
| `darling_macro` | 0.21.3 | MIT | https://github.com/TedDriggs/darling |
| `darling_macro` | 0.24.1 | MIT | https://github.com/TedDriggs/darling |
| `delegate` | 0.13.5 | MIT OR Apache-2.0 | https://github.com/kobzol/rust-delegate |
| `digest` | 0.10.7 | MIT OR Apache-2.0 | https://github.com/RustCrypto/traits |
| `digest` | 0.11.3 | MIT OR Apache-2.0 | https://github.com/RustCrypto/traits |
| `document-features` | 0.2.12 | MIT OR Apache-2.0 | https://github.com/slint-ui/document-features |
| `embassy-embedded-hal` | 0.6.0 | MIT OR Apache-2.0 | https://github.com/embassy-rs/embassy |
| `embassy-futures` | 0.1.2 | MIT OR Apache-2.0 | https://github.com/embassy-rs/embassy |
| `embassy-hal-internal` | 0.4.0 | MIT OR Apache-2.0 | https://github.com/embassy-rs/embassy |
| `embassy-net-driver-channel` | 0.5.0 | MIT OR Apache-2.0 | https://github.com/embassy-rs/embassy |
| `embassy-sync` | 0.8.0 | MIT OR Apache-2.0 | https://github.com/embassy-rs/embassy |
| `embassy-sync` | 0.9.0 | MIT OR Apache-2.0 | https://github.com/embassy-rs/embassy |
| `embassy-time` | 0.5.2 | MIT OR Apache-2.0 | https://github.com/embassy-rs/embassy |
| `embassy-time-driver` | 0.2.3 | MIT OR Apache-2.0 | https://github.com/embassy-rs/embassy |
| `embassy-usb` | 0.7.0 | MIT OR Apache-2.0 | https://github.com/embassy-rs/embassy |
| `embassy-usb-driver` | 0.3.0 | MIT OR Apache-2.0 | https://github.com/embassy-rs/embassy |
| `embassy-usb-synopsys-otg` | 0.5.0 | MIT OR Apache-2.0 | https://github.com/embassy-rs/embassy |
| `embedded-can` | 0.4.1 | MIT OR Apache-2.0 | https://github.com/rust-embedded/embedded-hal |
| `embedded-hal` | 0.2.7 | MIT OR Apache-2.0 | https://github.com/rust-embedded/embedded-hal |
| `embedded-hal` | 1.0.0 | MIT OR Apache-2.0 | https://github.com/rust-embedded/embedded-hal |
| `embedded-hal-async` | 1.0.0 | MIT OR Apache-2.0 | https://github.com/rust-embedded/embedded-hal |
| `embedded-io` | 0.6.1 | MIT OR Apache-2.0 | https://github.com/rust-embedded/embedded-hal |
| `embedded-io` | 0.7.1 | MIT OR Apache-2.0 | https://github.com/rust-embedded/embedded-hal |
| `embedded-io-async` | 0.6.1 | MIT OR Apache-2.0 | https://github.com/rust-embedded/embedded-hal |
| `embedded-io-async` | 0.7.0 | MIT OR Apache-2.0 | https://github.com/rust-embedded/embedded-hal |
| `embedded-storage` | 0.3.2 | MIT OR Apache-2.0 | https://github.com/rust-embedded-community/embedded-storage |
| `embedded-storage-async` | 0.4.2 | MIT OR Apache-2.0 | https://github.com/rust-embedded-community/embedded-storage |
| `enumset` | 1.1.15 | MIT/Apache-2.0 | https://github.com/Lymia/enumset |
| `enumset_derive` | 0.15.1 | MIT/Apache-2.0 | https://github.com/Lymia/enumset |
| `equivalent` | 1.0.3 | Apache-2.0 OR MIT | https://github.com/indexmap-rs/equivalent |
| `esp-bootloader-esp-idf` | 0.7.0 | MIT OR Apache-2.0 | https://github.com/esp-rs/esp-hal |
| `esp-config` | 0.9.0 | MIT OR Apache-2.0 | https://github.com/esp-rs/esp-hal |
| `esp-hal` | 1.3.0 | MIT OR Apache-2.0 | https://github.com/esp-rs/esp-hal |
| `esp-hal-procmacros` | 0.24.0 | MIT OR Apache-2.0 | https://github.com/esp-rs/esp-hal |
| `esp-metadata-generated` | 0.7.0 | MIT OR Apache-2.0 | https://github.com/esp-rs/esp-hal |
| `esp-phy` | 0.4.0 | MIT OR Apache-2.0 | https://github.com/esp-rs/esp-hal |
| `esp-riscv-rt` | 0.16.0 | MIT OR Apache-2.0 | https://github.com/esp-rs/esp-hal |
| `esp-rom-sys` | 0.1.6 | MIT OR Apache-2.0 | https://github.com/esp-rs/esp-hal |
| `esp-sync` | 0.4.0 | MIT OR Apache-2.0 | https://github.com/esp-rs/esp-hal |
| `esp-wifi-sys-esp32s3` | 0.4.0 | MIT OR Apache-2.0 | https://github.com/esp-rs/esp-wifi-sys |
| `esp32` | 0.43.0 | MIT OR Apache-2.0 | https://github.com/esp-rs/esp-pacs |
| `esp32c2` | 0.32.0 | MIT OR Apache-2.0 | https://github.com/esp-rs/esp-pacs |
| `esp32c3` | 0.35.0 | MIT OR Apache-2.0 | https://github.com/esp-rs/esp-pacs |
| `esp32c5` | 0.5.0 | MIT OR Apache-2.0 | https://github.com/esp-rs/esp-pacs |
| `esp32c6` | 0.26.0 | MIT OR Apache-2.0 | https://github.com/esp-rs/esp-pacs |
| `esp32c61` | 0.6.0 | MIT OR Apache-2.0 | https://github.com/esp-rs/esp-pacs |
| `esp32h2` | 0.22.0 | MIT OR Apache-2.0 | https://github.com/esp-rs/esp-pacs |
| `esp32h4` | 0.1.0 | MIT OR Apache-2.0 | https://github.com/esp-rs/esp-pacs |
| `esp32p4` | 0.5.0 | MIT OR Apache-2.0 | https://github.com/esp-rs/esp-pacs |
| `esp32s2` | 0.34.0 | MIT OR Apache-2.0 | https://github.com/esp-rs/esp-pacs |
| `esp32s3` | 0.38.0 | MIT OR Apache-2.0 | https://github.com/esp-rs/esp-pacs |
| `esp32s31` | 0.4.0 | MIT OR Apache-2.0 | https://github.com/esp-rs/esp-pacs |
| `fnv` | 1.0.7 | Apache-2.0 / MIT | https://github.com/servo/rust-fnv |
| `fugit` | 0.5.0 | MIT OR Apache-2.0 | https://github.com/korken89/fugit |
| `futures-core` | 0.3.34 | MIT OR Apache-2.0 | https://github.com/rust-lang/futures-rs |
| `futures-sink` | 0.3.34 | MIT OR Apache-2.0 | https://github.com/rust-lang/futures-rs |
| `gcd` | 2.3.0 | MIT/Apache-2.0 | https://github.com/frewsxcv/rust-gcd |
| `generic-array` | 0.14.7 | MIT | https://github.com/fizyk20/generic-array.git |
| `ghash` | 0.6.0 | Apache-2.0 OR MIT | https://github.com/RustCrypto/universal-hashes |
| `hash32` | 0.3.1 | MIT OR Apache-2.0 | https://github.com/japaric/hash32 |
| `hashbrown` | 0.17.2 | MIT OR Apache-2.0 | https://github.com/rust-lang/hashbrown |
| `heapless` | 0.9.4 | MIT OR Apache-2.0 | https://github.com/rust-embedded/heapless |
| `heck` | 0.5.0 | MIT OR Apache-2.0 | https://github.com/withoutboats/heck |
| `hybrid-array` | 0.4.16 | MIT OR Apache-2.0 | https://github.com/RustCrypto/hybrid-array |
| `ident_case` | 1.0.1 | MIT/Apache-2.0 | https://github.com/TedDriggs/ident_case |
| `indexmap` | 2.15.0 | Apache-2.0 OR MIT | https://github.com/indexmap-rs/indexmap |
| `indoc` | 2.0.9 | MIT OR Apache-2.0 | https://github.com/dtolnay/indoc |
| `instability` | 0.3.14 | MIT | https://github.com/ratatui/instability |
| `itoa` | 1.0.19 | MIT OR Apache-2.0 | https://github.com/dtolnay/itoa |
| `jiff` | 0.2.46 | Unlicense OR MIT | https://github.com/BurntSushi/jiff |
| `jiff-core` | 0.1.8 | Unlicense OR MIT | https://github.com/BurntSushi/jiff |
| `jiff-static` | 0.2.46 | Unlicense OR MIT | https://github.com/BurntSushi/jiff |
| `libc` | 0.2.192 | MIT OR Apache-2.0 | https://github.com/rust-lang/libc |
| `litrs` | 1.1.0 | MIT OR Apache-2.0 | https://github.com/LukasKalbertodt/litrs |
| `log` | 0.4.35 | MIT OR Apache-2.0 | https://github.com/rust-lang/log |
| `memchr` | 2.8.4 | Unlicense OR MIT | https://github.com/BurntSushi/memchr |
| `mutex-traits` | 1.0.1 | MIT OR Apache-2.0 | https://github.com/tosc-rs/scoped-mutex |
| `nb` | 0.1.3 | MIT OR Apache-2.0 | https://github.com/rust-embedded/nb |
| `nb` | 1.1.0 | MIT OR Apache-2.0 | https://github.com/rust-embedded/nb |
| `num-traits` | 0.2.19 | MIT OR Apache-2.0 | https://github.com/rust-num/num-traits |
| `object` | 0.37.3 | Apache-2.0 OR MIT | https://github.com/gimli-rs/object |
| `paste` | 1.0.15 | MIT OR Apache-2.0 | https://github.com/dtolnay/paste |
| `polyval` | 0.7.3 | Apache-2.0 OR MIT | https://github.com/RustCrypto/universal-hashes |
| `portable-atomic` | 1.15.0 | Apache-2.0 OR MIT | https://github.com/taiki-e/portable-atomic |
| `portable-atomic-util` | 0.2.8 | Apache-2.0 OR MIT | https://github.com/taiki-e/portable-atomic-util |
| `proc-macro-crate` | 3.5.0 | MIT OR Apache-2.0 | https://github.com/bkchr/proc-macro-crate |
| `proc-macro2` | 1.0.113 | MIT OR Apache-2.0 | https://github.com/dtolnay/proc-macro2 |
| `quote` | 1.0.47 | MIT OR Apache-2.0 | https://github.com/dtolnay/quote |
| `rand_core` | 0.10.1 | MIT OR Apache-2.0 | https://github.com/rust-random/rand_core |
| `rand_core` | 0.6.4 | MIT OR Apache-2.0 | https://github.com/rust-random/rand |
| `rand_core` | 0.9.5 | MIT OR Apache-2.0 | https://github.com/rust-random/rand |
| `riscv` | 0.15.0 | ISC | https://github.com/rust-embedded/riscv |
| `riscv-macros` | 0.3.0 | MIT OR Apache-2.0 | https://github.com/rust-embedded/riscv |
| `riscv-pac` | 0.2.0 | ISC | https://github.com/rust-embedded/riscv |
| `riscv-rt` | 0.16.0 | ISC | https://github.com/rust-embedded/riscv |
| `riscv-rt-macros` | 0.6.1 | MIT OR Apache-2.0 | https://github.com/rust-embedded/riscv |
| `riscv-target-parser` | 0.1.3 | ISC | https://github.com/rust-embedded/riscv |
| `rustversion` | 1.0.23 | MIT OR Apache-2.0 | https://github.com/dtolnay/rustversion |
| `ryu` | 1.0.23 | Apache-2.0 OR BSL-1.0 | https://github.com/dtolnay/ryu |
| `sdio` | 0.5.4 | MIT OR Apache-2.0 | https://github.com/embassy-rs/sdio |
| `serde` | 1.0.230 | MIT OR Apache-2.0 | https://github.com/serde-rs/serde |
| `serde_core` | 1.0.230 | MIT OR Apache-2.0 | https://github.com/serde-rs/serde |
| `serde_derive` | 1.0.230 | MIT OR Apache-2.0 | https://github.com/serde-rs/serde |
| `serde_yaml` | 0.9.34+deprecated | MIT OR Apache-2.0 | https://github.com/dtolnay/serde-yaml |
| `sha2` | 0.11.3 | MIT OR Apache-2.0 | https://github.com/RustCrypto/hashes |
| `somni-expr` | 0.3.2 | MIT OR Apache-2.0 | https://github.com/bugadani/somni |
| `somni-parser` | 0.3.1 | MIT OR Apache-2.0 | https://github.com/bugadani/somni |
| `somni-template` | 0.3.2 | MIT OR Apache-2.0 | https://github.com/bugadani/somni |
| `stable_deref_trait` | 1.2.1 | MIT OR Apache-2.0 | https://github.com/storyyeller/stable_deref_trait |
| `static_cell` | 2.1.1 | MIT OR Apache-2.0 | https://github.com/embassy-rs/static-cell |
| `strsim` | 0.11.1 | MIT | https://github.com/rapidfuzz/strsim-rs |
| `strum` | 0.27.2 | MIT | https://github.com/Peternator7/strum |
| `strum_macros` | 0.27.2 | MIT | https://github.com/Peternator7/strum |
| `syn` | 2.0.119 | MIT OR Apache-2.0 | https://github.com/dtolnay/syn |
| `syn` | 3.0.14 | MIT OR Apache-2.0 | https://github.com/dtolnay/syn |
| `termcolor` | 1.4.1 | Unlicense OR MIT | https://github.com/BurntSushi/termcolor |
| `toml_datetime` | 1.1.3+spec-1.1.0 | MIT OR Apache-2.0 | https://github.com/toml-rs/toml |
| `toml_edit` | 0.25.22+spec-1.1.0 | MIT OR Apache-2.0 | https://github.com/toml-rs/toml |
| `toml_parser` | 1.1.7+spec-1.1.0 | MIT OR Apache-2.0 | https://github.com/toml-rs/toml |
| `typenum` | 1.20.1 | MIT OR Apache-2.0 | https://github.com/paholg/typenum |
| `ufmt-write` | 0.1.0 | MIT OR Apache-2.0 | https://github.com/japaric/ufmt |
| `unicode-ident` | 1.0.27 | (MIT OR Apache-2.0) AND Unicode-3.0 | https://github.com/dtolnay/unicode-ident |
| `universal-hash` | 0.6.1 | MIT OR Apache-2.0 | https://github.com/RustCrypto/traits |
| `unsafe-libyaml` | 0.2.11 | MIT | https://github.com/dtolnay/unsafe-libyaml |
| `vcell` | 0.1.3 | MIT OR Apache-2.0 | https://github.com/japaric/vcell |
| `version_check` | 0.9.5 | MIT/Apache-2.0 | https://github.com/SergioBenitez/version_check |
| `void` | 1.0.2 | MIT | https://github.com/reem/rust-void.git |
| `winapi-util` | 0.1.11 | Unlicense OR MIT | https://github.com/BurntSushi/winapi-util |
| `windows-link` | 0.2.1 | MIT OR Apache-2.0 | https://github.com/microsoft/windows-rs |
| `windows-sys` | 0.61.2 | MIT OR Apache-2.0 | https://github.com/microsoft/windows-rs |
| `winnow` | 1.0.5 | MIT | https://github.com/winnow-rs/winnow |
| `xarxa-driver` | 0.2.0 | 0BSD | https://github.com/embassy-rs/xarxa.git |
| `xtensa-lx` | 0.13.0 | MIT OR Apache-2.0 | https://github.com/esp-rs/esp-hal |
| `xtensa-lx-rt` | 0.24.0 | MIT OR Apache-2.0 | https://github.com/esp-rs/esp-hal |
| `xtensa-lx-rt-proc-macros` | 0.5.0 | MIT OR Apache-2.0 | https://github.com/esp-rs/esp-hal |
| `zeroize` | 1.9.2 | Apache-2.0 OR MIT | https://github.com/RustCrypto/utils |
