// SPDX-License-Identifier: AGPL-3.0-only
//! ESP32-S3 radio scheduling and frame glue for the Steam Controller 2 puck.
//!
//! Drives bare-`0xE3` polls, per-slot relay frames, `0xE1` session/discovery
//! beacons, reply decoding, and the per-slot link scheduling rules.
//!
//! The RF state lives behind the shared `RefCell` so long RX windows can
//! cooperatively service USB and drain HID reports without holding a borrow
//! across the wait.

use core::cell::RefCell;

use esp_hal::time::{Duration, Instant};
use phantom_puck_fw::hal::pie::Esp32S3Pie;
use phantom_puck_fw::hal::{SocRadio, read_rssi_raw_now};
use puck_protocol::puck_core::{AUTO_TUNE_DWELL_MS, NSLOT, Puck, RelayMsg};
use puck_protocol::{
    BondRecord, DISCOVERY_BASE, DISCOVERY_CHANNEL, DISCOVERY_PREFIX, MAX_FRAME_BITS, PuckPacket,
    PuckProfile, PuckScratch, build_frame_bits, build_host_frame, build_poll_bare, onair_addr,
};
use sdr_core::dsp::BurstExtractor;

/// Worst-case 96-byte frame is `454 us` on air; keep headroom for gate pre-roll.
pub(crate) const MAX_BURST_WORDS: usize = 12_288;
/// Reply window after a poll (`OpenPuck` `g_rxWin`).
const REPLY_WINDOW_US: u64 = 1200;
/// Reply window after a relay frame (harvests input if present).
const RELAY_REPLY_WINDOW_US: u64 = 400;
/// Discovery rendezvous frequency (`channel 2`).
const DISCOVERY_FREQ_KHZ: u32 = 2_400_000 + DISCOVERY_CHANNEL as u32 * 1000;
/// Session frequency (`channel 18` default).
const SESSION_FREQ_KHZ: u32 = 2_400_000 + puck_protocol::DEFAULT_SESSION_CHANNEL as u32 * 1000;

fn session_freq_khz(channel: u8) -> u32 {
    2_400_000 + u32::from(channel.min(80)) * 1000
}
/// Cold-slot silence threshold.
const SLOT_COLD_MS: u32 = 5000;
/// Cold-slot retry interval.
const SLOT_COLD_RETRY_MS: u32 = 2000;
/// Quiet-slot silence threshold.
const SLOT_QUIET_MS: u32 = 2500;
/// Quiet-slot retry interval.
const SLOT_QUIET_RETRY_MS: u32 = 50;
/// Post-F2 global cooldown pausing polls and beacons.
const CONN_COOLDOWN_MS: u32 = 2500;
/// Discovery beacon interval while no controller is connected. `OpenPuck`'s loop
/// is naturally ~1 kHz; our cached-tune loop is faster, so rate-limit to avoid
/// flooding channel 2 with E1 frames.
const DISCOVERY_IDLE_MS: u32 = 10;
/// Silence after which a previously-live, now-disconnected controller is
/// treated as asleep and acquisition polling/beacons are throttled.
const ACQUIRE_SLEEP_SILENCE_MS: u32 = 2_000;
/// Throttled poll interval while acquiring after a controller went silent.
const ACQUIRE_SLEEP_POLL_MS: u32 = 100;
/// Throttled discovery beacon interval while acquiring after a controller went silent.
const DISCOVERY_SLEEP_MS: u32 = 100;
/// Refresh cached VCO calibration periodically to track temperature drift.
const PLL_CACHE_REFRESH_MS: u32 = 30_000;
/// Service USB/HID every N RX chunks while waiting for a reply (`4 * 16 us`).
const IDLE_STRIDE_CHUNKS: u32 = 4;

/// Hardware/radio bookkeeping kept alongside the radio driver.
pub(crate) struct RfContext {
    pub(crate) cur_freq_khz: u32,
    pub(crate) last_poll_us: u64,
    pub(crate) acq_idx: u8,
    pub(crate) tx_ok: u32,
    pub(crate) tx_err: u32,
    pub(crate) tune_err: u32,
    pub(crate) rx_any: u32,
    pub(crate) e1_sess: u32,
    pub(crate) e1_disc: u32,
    pub(crate) last_rx_op: u8,
    pub(crate) last_rx_len: u8,
    pub(crate) last_pll_refresh_ms: u32,
    /// Current TX DAC amplitude (`1..=511`), including dynamic link boost.
    pub(crate) tx_amp: i16,
    /// Whether dynamic link boost is currently raising TX amplitude.
    pub(crate) tx_boost: bool,
    /// Whether too-close backoff is currently reducing TX amplitude.
    pub(crate) backoff: bool,
    /// Last RX gain code applied to the radio (`0xFF` = hardware AGC).
    pub(crate) rx_gain_applied: u8,
    /// Last dynamic-link debounce evaluation timestamp.
    pub(crate) link_eval_ms: u32,
    /// Consecutive evaluations requesting the opposite backoff state.
    pub(crate) backoff_ticks: u8,
    /// Timestamp when the current backoff state was entered.
    pub(crate) backoff_since_ms: u32,
    /// Window counters for link auto-tuning.
    pub(crate) win_polls: u32,
    pub(crate) win_replies: u32,
    pub(crate) last_auto_tune_idx: u8,
    /// Rolling 1 s link-health counters (diagnostics; no automatic sweep).
    pub(crate) health_start_ms: u32,
    pub(crate) health_polls: u32,
    pub(crate) health_replies: u32,
    pub(crate) health_pct: u8,
}

impl RfContext {
    /// Creates the context assuming the radio is already tuned to the session channel.
    pub(crate) const fn new() -> Self {
        Self {
            cur_freq_khz: SESSION_FREQ_KHZ,
            last_poll_us: 0,
            acq_idx: 0,
            tx_ok: 0,
            tx_err: 0,
            tune_err: 0,
            rx_any: 0,
            e1_sess: 0,
            e1_disc: 0,
            last_rx_op: 0,
            last_rx_len: 0,
            last_pll_refresh_ms: 0,
            tx_amp: puck_protocol::puck_core::DEFAULT_PUCK_TX_AMP as i16,
            tx_boost: false,
            backoff: false,
            rx_gain_applied: u8::MAX,
            link_eval_ms: 0,
            backoff_ticks: 0,
            backoff_since_ms: 0,
            win_polls: 0,
            win_replies: 0,
            last_auto_tune_idx: 0xFF,
            health_start_ms: 0,
            health_polls: 0,
            health_replies: 0,
            health_pct: 0,
        }
    }
}

/// Returns monotonic milliseconds since boot truncated to 32 bits.
pub(crate) fn millis() -> u32 {
    Instant::now().duration_since_epoch().as_millis() as u32
}

pub(crate) fn micros() -> u64 {
    Instant::now().duration_since_epoch().as_micros()
}

fn set_freq(radio: &mut SocRadio, ctx: &mut RfContext, khz: u32) -> bool {
    if ctx.cur_freq_khz == khz {
        return true;
    }
    if radio.fast_tune_cached_khz(khz).is_ok() {
        ctx.cur_freq_khz = khz;
        true
    } else {
        ctx.tune_err = ctx.tune_err.wrapping_add(1);
        false
    }
}

#[allow(clippy::too_many_arguments)]
fn transmit_payload(
    radio: &mut SocRadio,
    ctx: &mut RfContext,
    bits: &mut [u8; MAX_FRAME_BITS],
    addr: [u8; 5],
    pid: u8,
    no_ack: bool,
    payload: &[u8],
) -> bool {
    let nb = build_frame_bits(addr, pid, no_ack, payload, bits);
    if nb == 0 {
        ctx.tx_err = ctx.tx_err.wrapping_add(1);
        return false;
    }
    let amp = ctx.tx_amp.clamp(1, 511);
    let ok = radio
        .transmit_dac_in_place(None, |bank| {
            puck_protocol::modulate_40msps_dac_iq10_with(Esp32S3Pie, &bits[..nb], amp, bank)
        })
        .is_ok();
    if ok {
        ctx.tx_ok = ctx.tx_ok.wrapping_add(1);
    } else {
        ctx.tx_err = ctx.tx_err.wrapping_add(1);
    }
    ok
}

#[allow(clippy::too_many_arguments)]
fn transmit_s1(
    radio: &mut SocRadio,
    ctx: &mut RfContext,
    bits: &mut [u8; MAX_FRAME_BITS],
    addr: [u8; 5],
    s1: u8,
    payload: &[u8],
) -> bool {
    transmit_payload(
        radio,
        ctx,
        bits,
        addr,
        (s1 >> 1) & 3,
        (s1 & 1) != 0,
        payload,
    )
}

/// One demodulated reply plus the signal measurement sampled at burst end.
struct Reply {
    pkt: PuckPacket,
    /// `phy_get_rssi()` estimate sampled at burst end, before demodulation.
    rssi_raw: i16,
}

fn wait_reply(
    radio: &mut SocRadio,
    extractor: &mut BurstExtractor<MAX_BURST_WORDS>,
    scratch: &mut PuckScratch,
    profile: PuckProfile,
    timeout_us: u64,
    idle: &mut dyn FnMut(),
) -> Option<Reply> {
    extractor.reset_burst();
    let mut got: Option<Reply> = None;
    let t0 = Instant::now();
    let mut chunks = 0u32;
    radio.stream_gapless(256, |raw, _| {
        extractor.push_chunk(raw, profile.gate, |burst| {
            if got.is_none() {
                // Sample the PHY estimate right at burst end, before the FM
                // demodulation delay lets the RSSI field decay.
                let rssi_raw = read_rssi_raw_now();
                let mut pkt: Option<PuckPacket> = None;
                let found = puck_protocol::demod_iq10_window_with(
                    Esp32S3Pie,
                    burst,
                    profile,
                    scratch,
                    |p| {
                        if pkt.is_none() {
                            pkt = Some(*p);
                        }
                    },
                );
                if found > 0
                    && let Some(p) = pkt
                {
                    got = Some(Reply { pkt: p, rssi_raw });
                }
            }
        });
        chunks = chunks.wrapping_add(1);
        if got.is_none() && chunks.is_multiple_of(IDLE_STRIDE_CHUNKS) {
            idle();
        }
        got.is_none() && t0.elapsed() < Duration::from_micros(timeout_us)
    });
    got
}

fn note_rx(ctx: &mut RfContext, pkt: &PuckPacket) {
    ctx.rx_any = ctx.rx_any.wrapping_add(1);
    let payload = pkt.payload_bytes();
    ctx.last_rx_op = payload.first().copied().unwrap_or(0);
    ctx.last_rx_len = pkt.len;
}

fn encode_relay(pid: u8, msg: &RelayMsg) -> Option<puck_protocol::Relay> {
    let data = &msg.data[..usize::from(msg.len).min(puck_protocol::RELAY_MAXP)];
    if msg.is_haptic {
        puck_protocol::Relay::haptic(pid, msg.rid, data)
    } else {
        puck_protocol::Relay::feature_query(pid, msg.rid, data, msg.expect_reply)
    }
}

fn process_packet(
    radio: &SocRadio,
    shared: &RefCell<Puck>,
    slot: usize,
    reply: &Reply,
    now: u32,
) -> bool {
    let diag = radio.read_rf_diag();
    let rssi_raw = if reply.rssi_raw == 0 {
        diag.rssi_raw
    } else {
        reply.rssi_raw
    };
    let rssi = rssi_raw.unsigned_abs().min(127) as u8;
    let sat = diag.rx_sat_field;
    let mut p = shared.borrow_mut();
    p.raw_rssi_dbm = rssi_raw;
    if p.raw_rssi_seen {
        let target = i32::from(rssi_raw) << 16;
        p.raw_rssi_avg_q16 +=
            (target - p.raw_rssi_avg_q16) / puck_protocol::puck_core::RAW_RSSI_EWMA_SAMPLES;
        p.raw_rssi_avg_dbm = (p.raw_rssi_avg_q16 >> 16) as i16;
    } else {
        p.raw_rssi_avg_q16 = i32::from(rssi_raw) << 16;
        p.raw_rssi_avg_dbm = rssi_raw;
        p.raw_rssi_seen = true;
    }
    p.slots[slot].link_sat = sat;
    p.process_reply(slot, reply.pkt.payload_bytes(), now, Some(rssi))
}

/// Polls one slot: drains at most one relay frame, then sends a bare `0xE3`
/// poll (with one retransmit for a recently live slot when budget allows).
#[allow(clippy::too_many_arguments, clippy::too_many_lines)]
fn poll_slot(
    radio: &mut SocRadio,
    extractor: &mut BurstExtractor<MAX_BURST_WORDS>,
    scratch: &mut PuckScratch,
    bits: &mut [u8; MAX_FRAME_BITS],
    ctx: &mut RfContext,
    shared: &RefCell<Puck>,
    slot: usize,
    idle: &mut dyn FnMut(),
) {
    let now = millis();
    let (session_onair, session_profile, session_freq, poll, relay, relay_pid) = {
        let mut p = shared.borrow_mut();
        let session_freq = session_freq_khz(p.session_channel);
        let can_relay = Puck::slot_live(&p.slots[slot], now);
        let relay = if can_relay { p.relay_pop(slot) } else { None };
        let s = &mut p.slots[slot];
        s.last_attempt_ms = Some(now);
        let session_onair = s.session_onair;
        let poll_pid = s.poll_pid;
        s.poll_pid = poll_pid.wrapping_add(1);
        let poll = build_poll_bare(poll_pid);
        // Keep relay PIDs distinct from both the previous frame and the poll
        // sent immediately after the relay (the controller deduplicates equal
        // ESB PIDs as retransmissions).
        let relay_pid = poll_pid.wrapping_add(2);
        (
            session_onair,
            PuckProfile::addr(session_onair),
            session_freq,
            poll,
            relay,
            relay_pid,
        )
    };

    // One queued relay frame per poll cycle.
    if let Some(msg) = relay
        && let Some(encoded) = encode_relay(relay_pid & 3, &msg)
        && set_freq(radio, ctx, session_freq)
        && transmit_s1(
            radio,
            ctx,
            bits,
            session_onair,
            encoded.s1,
            &encoded.payload[..usize::from(encoded.len)],
        )
    {
        {
            let mut p = shared.borrow_mut();
            p.relay_count = p.relay_count.wrapping_add(1);
        }
        if let Some(reply) = wait_reply(
            radio,
            extractor,
            scratch,
            session_profile,
            RELAY_REPLY_WINDOW_US,
            idle,
        ) {
            note_rx(ctx, &reply.pkt);
            let reply_now = millis();
            if process_packet(radio, shared, slot, &reply, reply_now) {
                ctx.win_replies = ctx.win_replies.wrapping_add(1);
                ctx.health_replies = ctx.health_replies.wrapping_add(1);
                let mut p = shared.borrow_mut();
                p.reply_count = p.reply_count.wrapping_add(1);
            }
        }
    }

    if !set_freq(radio, ctx, session_freq) {
        return;
    }
    {
        let mut p = shared.borrow_mut();
        p.poll_count = p.poll_count.wrapping_add(1);
    }
    if !transmit_s1(
        radio,
        ctx,
        bits,
        session_onair,
        poll.s1,
        &poll.payload[..usize::from(poll.len)],
    ) {
        return;
    }
    ctx.win_polls = ctx.win_polls.wrapping_add(1);
    ctx.health_polls = ctx.health_polls.wrapping_add(1);
    let mut pkt = wait_reply(
        radio,
        extractor,
        scratch,
        session_profile,
        REPLY_WINDOW_US,
        idle,
    );
    if pkt.is_none() {
        let now_ms = millis();
        let recently_live = {
            let p = shared.borrow();
            let s = &p.slots[slot];
            s.has_reply && now_ms.wrapping_sub(s.last_reply_ms) < 5_000
        };
        if recently_live {
            // Retry with the NEXT poll PID. Reusing the same PID can be
            // discarded by the controller as an ESB duplicate when the first
            // poll was received but its reply was the packet we missed.
            // On a weak link this also buys extra receive attempts inside the
            // same scheduling cycle.
            let retry_pid = ((poll.s1 >> 1) & 3).wrapping_add(1);
            let retry = build_poll_bare(retry_pid);
            {
                let mut p = shared.borrow_mut();
                p.poll_count = p.poll_count.wrapping_add(1);
                p.slots[slot].poll_pid = retry_pid.wrapping_add(1);
            }
            ctx.win_polls = ctx.win_polls.wrapping_add(1);
            ctx.health_polls = ctx.health_polls.wrapping_add(1);
            pkt = wait_reply_after_retransmit(
                radio,
                ctx,
                extractor,
                scratch,
                bits,
                session_onair,
                retry.s1,
                &retry.payload[..usize::from(retry.len)],
                session_profile,
                idle,
            );
        }
    }
    if let Some(reply) = pkt {
        note_rx(ctx, &reply.pkt);
        let reply_now = millis();
        if process_packet(radio, shared, slot, &reply, reply_now) {
            ctx.win_replies = ctx.win_replies.wrapping_add(1);
            ctx.health_replies = ctx.health_replies.wrapping_add(1);
            let mut p = shared.borrow_mut();
            p.reply_count = p.reply_count.wrapping_add(1);
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn wait_reply_after_retransmit(
    radio: &mut SocRadio,
    ctx: &mut RfContext,
    extractor: &mut BurstExtractor<MAX_BURST_WORDS>,
    scratch: &mut PuckScratch,
    bits: &mut [u8; MAX_FRAME_BITS],
    session_onair: [u8; 5],
    s1: u8,
    payload: &[u8],
    profile: PuckProfile,
    idle: &mut dyn FnMut(),
) -> Option<Reply> {
    if !transmit_s1(radio, ctx, bits, session_onair, s1, payload) {
        return None;
    }
    wait_reply(radio, extractor, scratch, profile, REPLY_WINDOW_US, idle)
}

/// Runs one connected-mode polling pass (gated to the 4 ms puck cadence).
#[allow(clippy::too_many_arguments)]
fn conn_step(
    radio: &mut SocRadio,
    extractor: &mut BurstExtractor<MAX_BURST_WORDS>,
    scratch: &mut PuckScratch,
    bits: &mut [u8; MAX_FRAME_BITS],
    ctx: &mut RfContext,
    shared: &RefCell<Puck>,
    idle: &mut dyn FnMut(),
) {
    if !shared.borrow().slots.iter().any(|s| s.used) {
        return;
    }
    let now_ms = millis();
    let poll_period_us = u64::from(shared.borrow().effective_poll_period_us(now_ms));
    let started_us = micros();
    if started_us.wrapping_sub(ctx.last_poll_us) < poll_period_us {
        return;
    }
    ctx.last_poll_us += poll_period_us;
    if started_us.wrapping_sub(ctx.last_poll_us) >= poll_period_us {
        ctx.last_poll_us = started_us;
    }

    if shared.borrow().any_link_up(now_ms) {
        // Connected: poll every warm slot, throttling silent/cold/phantom ones.
        for k in 0..NSLOT {
            let due = {
                let p = shared.borrow();
                let s = &p.slots[k];
                if s.used {
                    let ever_replied = s.has_reply;
                    let silent_ms = if ever_replied {
                        now_ms.wrapping_sub(s.last_reply_ms)
                    } else {
                        0
                    };
                    let cold = ever_replied && silent_ms > SLOT_COLD_MS;
                    let quiet = ever_replied
                        && !cold
                        && (silent_ms > SLOT_QUIET_MS || (s.powered_off && silent_ms > 300));
                    let phantom = !ever_replied;
                    let retry = if cold || phantom {
                        SLOT_COLD_RETRY_MS
                    } else if quiet {
                        SLOT_QUIET_RETRY_MS
                    } else {
                        0
                    };
                    retry == 0
                        || s.last_attempt_ms
                            .is_none_or(|t| now_ms.wrapping_sub(t) >= retry)
                } else {
                    false
                }
            };
            if due {
                poll_slot(radio, extractor, scratch, bits, ctx, shared, k, idle);
            }
        }
    } else {
        // Re-acquire: prefer slots that have replied since boot so a stale
        // bonded slot cannot halve the poll rate of a real controller. If no
        // slot has replied yet, round-robin all used slots. Once a previously
        // live controller has been silent long enough to be asleep, throttle
        // acquisition so polling does not repeatedly half-wake it.
        let (chosen, throttled) = {
            let p = shared.borrow();
            let any_known = p.slots.iter().any(|s| s.used && s.has_reply);
            let chosen = (0..NSLOT)
                .map(|n| (usize::from(ctx.acq_idx) + n) % NSLOT)
                .find(|&k| p.slots[k].used && (!any_known || p.slots[k].has_reply));
            let throttled = chosen.is_some_and(|k| {
                let s = &p.slots[k];
                p.link_was_live
                    && s.has_reply
                    && now_ms.wrapping_sub(s.last_reply_ms) >= ACQUIRE_SLEEP_SILENCE_MS
                    && s.last_attempt_ms
                        .is_some_and(|t| now_ms.wrapping_sub(t) < ACQUIRE_SLEEP_POLL_MS)
            });
            (chosen, throttled)
        };
        if let Some(k) = chosen
            && !throttled
        {
            ctx.acq_idx = ((k + 1) % NSLOT) as u8;
            poll_slot(radio, extractor, scratch, bits, ctx, shared, k, idle);
        }
    }
}

/// Sends the discovery `0xE1` host-frame beacon on channel 2.
fn beacons(
    radio: &mut SocRadio,
    bits: &mut [u8; MAX_FRAME_BITS],
    ctx: &mut RfContext,
    shared: &RefCell<Puck>,
    now: u32,
) {
    let (conn_now, sleep_acquire) = {
        let p = shared.borrow();
        let conn = p.any_link_up(now);
        let sleep = !conn
            && p.link_was_live
            && p.slots.iter().filter(|s| s.used).all(|s| {
                s.has_reply && now.wrapping_sub(s.last_reply_ms) >= ACQUIRE_SLEEP_SILENCE_MS
            });
        (conn, sleep)
    };
    let discovery_onair = onair_addr(DISCOVERY_BASE, DISCOVERY_PREFIX);

    // Discovery beacon on "ibex"/ch2.
    let interval = if conn_now {
        200
    } else if sleep_acquire {
        DISCOVERY_SLEEP_MS
    } else {
        DISCOVERY_IDLE_MS
    };
    let disc_due = shared
        .borrow()
        .last_disc_beacon_ms
        .is_none_or(|t| now.wrapping_sub(t) >= interval);
    if disc_due {
        for slot in 0..NSLOT {
            let frame = {
                let mut p = shared.borrow_mut();
                if !p.slots[slot].used {
                    continue;
                }
                let bond = BondRecord::from_bytes(&p.slots[slot].rec);
                let session = p.slots[slot].session;
                let host_pid = p.host_pid;
                p.host_pid = p.host_pid.wrapping_add(1) & 3;
                let host = build_host_frame(&bond, session, p.session_channel, host_pid);
                (host, p.slots[slot].session_onair)
            };
            if set_freq(radio, ctx, DISCOVERY_FREQ_KHZ)
                && transmit_s1(
                    radio,
                    ctx,
                    bits,
                    discovery_onair,
                    frame.0.s1,
                    &frame.0.payload,
                )
            {
                ctx.e1_disc = ctx.e1_disc.wrapping_add(1);
            }
        }
        shared.borrow_mut().last_disc_beacon_ms = Some(now);
    }
}

/// Updates the rolling 1 s reply-rate diagnostic and returns the new percentage
/// when a full window completes.
fn health_metrics_step(ctx: &mut RfContext, now: u32) -> Option<u8> {
    if now.wrapping_sub(ctx.health_start_ms) < 1_000 {
        return None;
    }
    ctx.health_start_ms = now;
    let polls = core::mem::take(&mut ctx.health_polls);
    let replies = core::mem::take(&mut ctx.health_replies);
    ctx.health_pct = replies
        .saturating_mul(100)
        .checked_div(polls)
        .unwrap_or(0)
        .min(100) as u8;
    Some(ctx.health_pct)
}

fn auto_tune_step(ctx: &mut RfContext, shared: &RefCell<Puck>, now: u32) {
    if !shared.borrow().auto_tune_active {
        ctx.last_auto_tune_idx = 0xFF;
        return;
    }
    let (phase, idx) = {
        let p = shared.borrow();
        (p.auto_tune_phase, p.auto_tune_idx)
    };
    let key = idx | (phase << 4);
    if ctx.last_auto_tune_idx != key {
        ctx.last_auto_tune_idx = key;
        ctx.win_polls = 0;
        ctx.win_replies = 0;
        return;
    }
    let elapsed = {
        let p = shared.borrow();
        now.wrapping_sub(p.auto_tune_phase_start_ms)
    };
    // Phase 1 (gain/amp on the current channel) needs no retune settle.
    // Phase 0 (channel fallback) waits for the controller to re-adopt each channel.
    let settle = if phase == 0 {
        puck_protocol::puck_core::AUTO_TUNE_CHANNEL_SETTLE_MS
    } else {
        0
    };
    if phase == 0 && elapsed < settle {
        ctx.win_replies = 0;
        return;
    }
    if elapsed < settle.saturating_add(AUTO_TUNE_DWELL_MS) {
        return;
    }

    let replies = ctx.win_replies.min(u32::from(u16::MAX)) as u16;
    {
        let mut p = shared.borrow_mut();
        p.auto_tune_advance(replies, now);
    }
    ctx.win_polls = 0;
    ctx.win_replies = 0;
}

/// Runs one RF scheduling step: polls/relays on the 4 ms cadence, sends
/// discovery beacons, and updates link-drop/wake edges.
#[allow(clippy::too_many_arguments)]
pub(crate) fn rf_step(
    radio: &mut SocRadio,
    extractor: &mut BurstExtractor<MAX_BURST_WORDS>,
    scratch: &mut PuckScratch,
    bits: &mut [u8; MAX_FRAME_BITS],
    ctx: &mut RfContext,
    shared: &RefCell<Puck>,
    idle: &mut dyn FnMut(),
) {
    let now = millis();
    if now.wrapping_sub(ctx.last_pll_refresh_ms) >= PLL_CACHE_REFRESH_MS {
        radio.clear_pll_cache();
        ctx.last_pll_refresh_ms = now;
    }
    {
        let mut p = shared.borrow_mut();
        p.now_ms = now;
    }
    let in_cooldown = shared
        .borrow()
        .conn_cooldown_ms
        .is_some_and(|t| now.wrapping_sub(t) <= CONN_COOLDOWN_MS);
    if !in_cooldown {
        conn_step(radio, extractor, scratch, bits, ctx, shared, idle);
        // Re-sample time after polling: a reply just processed sets
        // last_reply_ms to a value slightly ahead of the pre-poll `now`, which
        // would make `any_link_up(now)` look false and drop the beacon interval
        // to the unconnected 10 ms cadence.
        let beacon_now = millis();
        beacons(radio, bits, ctx, shared, beacon_now);
    }
    let now_after = millis();
    {
        let mut p = shared.borrow_mut();
        p.update_link_edges(now_after);
        p.rumble_watchdog_task(now_after);
    }
    if let Some(pct) = health_metrics_step(ctx, now_after) {
        shared.borrow_mut().link_health_pct = pct;
    }
    shared.borrow_mut().auto_retune_task(now_after);
    auto_tune_step(ctx, shared, now_after);
}
