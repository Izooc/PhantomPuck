# Changelog

## 0.1.1

- Steam-mode input reports (`0x42`/`0x45`/`0x47`) coalesce to the newest state
  in the HID queue and drain at a steady 4 ms (250 Hz) cadence, smoothing RF
  arrival jitter without building latency. DualSense input reports remain paced
  at 2 ms (500 Hz).
- Link-controller robustness fixes: link decisions use a separate 64-sample
  smoothed uncompensated raw RSSI, the reported RSSI uses a 256-sample Q16
  fixed-point EWMA, too-close detection uses an explicit no-sample sentinel and
  works across a link drop, automatic radio recovery only marks flash dirty when
  a default actually changes, and bond rewrites reset all per-slot state.

## 0.1.0

- Initial standalone ESP32-S3 **PhantomPuck** firmware and `puck-protocol` crate.
- Steam Controller 2 2 Mbps 2-FSK PHY, framing, CRC-16-CCITT, and puck protocol.
- Four USB presentations: Steam Controller Puck (`28DE:1304`), DualSense, Xbox 360,
  and Switch Pro Controller.
- Per-mode back-paddle remapping, radio settings, auto-tune, auto re-tune, and
  flash persistence (layout version 15).
- Automatic radio recovery only after a previously-live link goes down: restores
  safe defaults on the current channel without scanning or sweeping while the
  controller reconnects; no cold-boot channel sweep during initial acquisition.
- Passive RX-only `phantom_sniffer` with optional USB Serial/JTAG console and
  discovery/session channel selection.
- Live diagnostics, bond management, RSSI calibration offset, and adaptive
  polling over the WebHID configuration channel.
- Dynamic RF link management: 50% default RX gain, adaptive polling at
  1000 us below 75% reply health and 4000 us at >= 75% (no middle threshold
  cliff), dynamic TX amplitude boost to 511 while acquiring/weak (release at
  >= 70%), too-close backoff (TX amplitude at most 160 when recent smoothed
  raw RSSI >= -45 dBm, release at <= -50 dBm; engages even if the link just
  dropped). All boost/backoff transitions are debounced over 500 ms evaluations
  with a 1 s minimum hold. Link decisions use a 64-sample smoothed raw RSSI;
  reported `0x7B` RSSI uses a 256-sample Q16 EWMA so Steam's signal indication
  stays stable. Also adds per-cycle relay PID differentiation, missed-poll retry
  with the next PID, and 1000 ms link liveness tolerance.
- Non-disruptive automatic link recovery restores safe radio defaults on the
  current channel once per outage; it no longer scans channels or sweeps
  gain/amplitude during reconnect. Manual auto-tune remains available, and
  connect/disconnect edges are suppressed while a manual sweep is scanning.
- Reliable translated rumble in DualSense, Xbox 360, and Switch Pro modes:
  burst ON/OFF relay frames over the NO-ACK RF link, 100 ms refresh for active
  rumble, per-slot state, 2.5 s stuck-rumble watchdog, and stop burst on reconnect.
- Pure-Rust host-tested flash record codec and auto-tune state transitions.
- Pre-release audit fixes: Q16 fixed-point RSSI smoothing (including a
  convergence regression test), per-cycle relay PID separation, WebHID raw-RSSI
  `i16` decoding and two-band poll display, relay-queue clearing on bond
  overwrite, relay reply accounting, Switch HD-rumble dedupe reset, and
  fuzz-style no-panic tests for host inputs and flash decoding.
- Licensed under AGPL-3.0-only (derived from OpenPuck), with GPL-3.0-or-later
  vendored `sdr-core` from esp32-sdr-rs and full third-party notices in
  `THIRD_PARTY_NOTICES.md`.
