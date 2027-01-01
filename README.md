# PhantomPuck

PhantomPuck turns an ESP32-S3 board into a wireless USB receiver for the Steam Controller 2. Use it as a Steam Controller Puck, or switch to a DualSense, Xbox 360, or Switch Pro-style controller. A separate receive-only firmware build can listen to the controller's wireless traffic.

> [!NOTE]
> **AI-generated code disclosure:** I did not write the code in this repository. It was generated with an LLM; my contribution has been testing it, finding bugs, and iterating on fixes.

## What it can do

- Connect a Steam Controller 2 wirelessly to a computer.
- Present the controller as a Steam Controller Puck, DualSense, Xbox 360 controller, or Switch Pro Controller.
- Remap the controller's four back paddles and change settings without rebuilding the firmware.
- Save pairing information and settings in the board's flash.
- Build a separate, receive-only wireless sniffer.

## What you'll need

- An ESP32-S3 board. PhantomPuck was developed on an ESP32-S3-N16R8; other boards may need adjustments.
- A USB data cable connected to the board's native USB port.
- A computer to download the firmware and flash it to the board.

The board's native USB port uses D+ on GPIO20 and D- on GPIO19. UART logs use GPIO43 TX at 921600 baud.

> [!WARNING]
> The puck firmware transmits over 2.4 GHz. Only use it where permitted, and follow your local rules for radio bands, power, and airtime. The sniffer firmware is receive-only.

## Download and flash

Download the latest [`phantom_puck` firmware](https://github.com/Izooc/PhantomPuck/releases/latest) from Releases. The release also includes a receive-only `phantom_sniffer` build, the configuration tools, checksums, and the project's license/third-party/source notices. **You do not need to build the firmware on your computer.**

Install the prebuilt `espflash` program for your operating system from its [latest release](https://github.com/esp-rs/espflash/releases/latest), then connect the board.

If you're repurposing an ESP32-S3 that was used for another project, I recommend erasing its flash before installing PhantomPuck. This also gives you a completely clean PhantomPuck reinstall.

> [!WARNING]
> Erasing flash is destructive: it removes the existing firmware and all data stored on the board, including PhantomPuck bonds, USB mode, calibration, and radio settings. You must flash firmware afterward. If this board already had PhantomPuck on it, you will need to pair and configure the controller again.

```bash
espflash erase-flash --chip esp32s3 --port /dev/ttyACM0 --baud 921600
```

You can skip the erase step when you do not want to wipe the board. Then flash the downloaded firmware (replace the port and file path for your system):

```bash
espflash flash --chip esp32s3 --port /dev/ttyACM0 --baud 921600 \
  ./phantom_puck
```

To use the sniffer, flash the `phantom_sniffer` file from the same PhantomPuck release instead. If the board does not enter download mode automatically, hold **BOOT**, press and release **RESET**, then release **BOOT**. Reset or reconnect the board after flashing.

<details>
<summary>Building firmware from source (optional)</summary>

Most users should use the prebuilt files above. To build the puck firmware yourself, install the ESP32-S3 toolchain:

```bash
cargo install espup espflash
espup install --targets esp32s3
source ~/export-esp.sh
```

Then build from the repository's `firmware` directory. The `tx` feature explicitly enables radio transmission:

```bash
cd firmware
cargo +esp build --release --target xtensa-esp32s3-none-elf \
  --no-default-features --features esp32s3,tx --bin phantom_puck
```

See the [protocol guide](docs/PROTOCOL.md) for sniffer build options and detailed firmware behavior.
</details>

## Pair and use the controller

1. Connect the board to your computer over USB.
2. Connect the controller to the computer with a data-capable USB cable.
3. In Steam, open **Settings → Controllers → Add Controller** and pair it.
4. Disconnect the controller's USB cable; it should connect wirelessly to PhantomPuck.

To change the USB controller type, hold all four back paddles (`L4 + R4 + L5 + R5`) and press:

| Button | Controller type |
| :--- | :--- |
| **A** | Steam Controller Puck |
| **B** | Switch Pro Controller |
| **X** | Xbox 360 controller |
| **Y** | DualSense |

The new mode is saved and the board restarts. Pair the controller in Steam Controller Puck mode first; the other modes use the same saved pairing.

## Change settings and remap paddles

Open the web configurator at [PhantomPuck](https://izooc.github.io/PhantomPuck/) (or [`tools/remap.html`](tools/remap.html) locally) in Chrome or Edge, connect the board in Steam Controller Puck mode, make your changes, and choose **Save all modes**. The page shows live link status and saved pairings and lets you change paddle mappings. Radio settings (including USB mode) are inside an **Advanced radio settings** section that is collapsed by default; you do not need to touch them for normal remapping.

There is also a command-line tool at [`tools/phantom_config.py`](tools/phantom_config.py). It requires Python and `hidapi` (`pip install hidapi`; optional host dependencies are listed in [`DEPENDENCIES.md`](DEPENDENCIES.md)); run it with `--help` to see available commands.

## More information

- [Protocol and detailed configuration guide](docs/PROTOCOL.md)
- [Development and hardware testing](CONTRIBUTING.md)
- [Change history](CHANGELOG.md)
- [License](LICENSE)
- [Third-party notices and attributions](THIRD_PARTY_NOTICES.md)
- [Dependency and license inventory (firmware crates and host tools)](DEPENDENCIES.md)

PhantomPuck is licensed under the GNU Affero General Public License v3.0 only (`AGPL-3.0-only`). The vendored `crates/sdr-core` from `esp32-sdr-rs` retains its original `GPL-3.0-or-later` license; see [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

PhantomPuck is an independent project and is not affiliated with or endorsed by Valve, Sony, Microsoft, or Nintendo. Product names and trademarks belong to their respective owners.
