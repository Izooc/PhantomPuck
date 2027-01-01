# Contributing to PhantomPuck

Thanks for helping improve PhantomPuck.

## Development setup

1. Install the Rust ESP32 toolchain:
   ```bash
   cargo install espup espflash
   espup install --targets esp32s3
   source ~/export-esp.sh
   ```
2. Run the host checks from the repository root:
   ```bash
   cargo fmt --all --check
   cargo clippy --workspace --all-targets -- -D warnings
   cargo test --workspace
   RUSTDOCFLAGS="-D warnings" cargo doc --workspace --no-deps
   ```
3. Build the firmware from `firmware/`:
   ```bash
   cargo +esp build --release --target xtensa-esp32s3-none-elf \
     --no-default-features --features esp32s3,tx --bin phantom_puck
   cargo +esp build --release --target xtensa-esp32s3-none-elf \
     --no-default-features --features esp32s3 --bin phantom_sniffer
   ```
4. Check the host tools:
   ```bash
   python3 -m py_compile tools/phantom_config.py
   cd tools && python3 -m unittest -v test_phantom_config.py
   ```

## Hardware testing

- Put the ESP32-S3 into download mode by holding **BOOT**, pressing/releasing
  **RESET**, then releasing **BOOT**.
- Flash with:
  ```bash
  espflash flash --chip esp32s3 --port /dev/ttyACM0 --baud 921600 \
    firmware/target/xtensa-esp32s3-none-elf/release/phantom_puck
  ```
- Power-cycle the board after flashing to boot the application.
- Verify the Steam puck presentation, mode chords, remapping, and the other three
  presentations on real hardware whenever possible.

## Pull requests

- Keep the protocol crate hardware-independent and host-testable.
- Keep RF transmissions behind the `tx` Cargo feature; RX-only builds must keep
  working.
- Update `README.md`, `docs/PROTOCOL.md`, and `CHANGELOG.md` for user-visible
  changes.
- Include the exact commands and results used to verify your change.
