// SPDX-License-Identifier: AGPL-3.0-only
//! Steam Controller 2 `2 Mbps` 2-GFSK PHY and framing codec.
//!
//! Matches the nRF52840 RADIO packet engine configuration used by the Valve
//! puck and `OpenPuck` (`MODE=Ble_2Mbit`, `PCNF0=0x00030008`, `PCNF1=0x01040060`,
//! `CRCCNF=2`, `CRCPOLY=0x11021`, `CRCINIT=0xFFFF`, whitening off).

use sdr_core::dsp::{
    BurstGateConfig, crc16_ccitt_bits, find_burst_window_iq10, fm_demod_quad_iq10,
    modulate_2fsk_bits, modulate_2fsk_bits_dac_iq10,
};
use sdr_core::{BurstRxModem, DspAccel, FskBitsTxStream, RxMeta, Sample, ScalarDsp, TxModem};

/// Maximum 16 MS/s input samples per demod call (`1.024 ms`, `16,384` words).
pub const MAX_INPUT_SAMPLES: usize = 16_384;

/// Maximum on-air payload length (`PCNF1.MAXLEN = 96`).
pub const MAX_PAYLOAD: usize = 96;

/// Number of lead bits emitted before the preamble for burst settling.
const LEAD_BITS: usize = 4;
/// 16-bit preamble (`MODE = Ble_2Mbit` requires a 2-byte preamble per the nRF52840
/// PS: `0xAAAA`/`0x5555` sent LSB-first, i.e. alternating bits ending opposite
/// to the first on-air address bit). `OpenPuck` writes `PCNF0.PLEN = 0` but the
/// hardware still interoperates; 16 bits is the strict BLE 2M-compatible choice
/// and receivers only need alternating transitions to lock.
const PREAMBLE_BITS: usize = 16;
/// 5-byte address (`BALEN = 4`).
const ADDR_BITS: usize = 40;
/// 8-bit length + 3-bit S1 (`LFLEN = 8`, `S1LEN = 3`).
const PCF_BITS: usize = 11;
/// CRC-16-CCITT.
const CRC_BITS: usize = 16;
/// Zero tail bits emitted after the CRC for receiver/burst settling.
const TAIL_BITS: usize = 3;

/// Total bits in the longest frame: lead + preamble + address + PCF + 96-byte
/// payload + CRC + tail (`858` bits = `429 µs` on air at `2 Mbps`).
pub const MAX_FRAME_BITS: usize =
    LEAD_BITS + PREAMBLE_BITS + ADDR_BITS + PCF_BITS + MAX_PAYLOAD * 8 + CRC_BITS + TAIL_BITS;

/// Number of bits covered by the CRC: address + length + S1 + payload.
const MAX_CRC_BITS: usize = ADDR_BITS + PCF_BITS + MAX_PAYLOAD * 8;

/// RX boxcar decimation (`16 MS/s -> 8 MS/s`, `4` samples/symbol at `2 Mbps`).
const DECIM: usize = 2;
/// Samples per symbol after decimation.
const SPS: usize = 4;
/// `fm` scratch length for one maximum-size input window.
const MAX_FM: usize = MAX_INPUT_SAMPLES / DECIM;
/// Hard-sliced bit capacity for one maximum-size input window.
const MAX_BITS: usize = MAX_FM / SPS + 8;

/// DAC phase step for `±500 kHz` deviation at `40.0 MS/s`:
/// `round(2^32 * 500_000 / 40_000_000) = 53_687_091`.
///
/// With `20` samples/symbol this is a quarter-turn MSK (`h = 0.5`), so the
/// quarter-turn accelerator table path applies (`20 * DPHI ≈ 2^30`).
pub const DPHI_2M: u32 = 53_687_091;

/// Reverses the bits of one byte (nRF stored address byte -> on-air byte).
#[must_use]
pub const fn bitrev8(x: u8) -> u8 {
    let mut y = 0u8;
    let mut i = 0;
    let mut v = x;
    while i < 8 {
        y = (y << 1) | (v & 1);
        v >>= 1;
        i += 1;
    }
    y
}

/// Converts a stored 4-byte base + 1-byte prefix into the 5 on-air address
/// bytes in the MSB-first grouping used by [`build_frame_bits`].
///
/// `OpenPuck` programs the nRF52 radio with:
/// `BASE0 = bitrev8(base[0]) << 24 | ... | bitrev8(base[3])`,
/// `PREFIX0 = bitrev8(prefix)`.
/// The nRF52840 RADIO transmits the address least-significant byte first and
/// least-significant bit first, so the physical bit stream is `base[3]`,
/// `base[2]`, `base[1]`, `base[0]`, `prefix`, with each byte sent most
/// significant bit first. Passing that byte sequence to [`build_frame_bits`]
/// reproduces the hardware waveform.
#[must_use]
pub const fn onair_addr(base: [u8; 4], prefix: u8) -> [u8; 5] {
    [base[3], base[2], base[1], base[0], prefix]
}

/// Inverse of [`onair_addr`]: converts 5 on-air address bytes (MSB-first groups)
/// back to the stored `(base, prefix)` representation.
#[must_use]
pub const fn stored_addr(onair: [u8; 5]) -> ([u8; 4], u8) {
    ([onair[3], onair[2], onair[1], onair[0]], onair[4])
}

/// Decoded and CRC-16-CCITT verified Steam Controller 2 packet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PuckPacket {
    /// 5 on-air address bytes (MSB-first, as they appeared on air).
    pub addr: [u8; 5],
    /// 2-bit ESB Packet ID (`0..=3`).
    pub pid: u8,
    /// 1-bit `NO_ACK` flag from the 3-bit S1 field.
    pub no_ack: bool,
    /// Payload length (`0..=96`).
    pub len: u8,
    /// Estimated carrier frequency offset in kHz.
    pub cfo_khz: i16,
    /// Verified CRC-16-CCITT value.
    pub crc: u16,
    /// Sample offset (in 16 MS/s input samples) of the final CRC bit.
    pub end_sample: usize,
    /// Payload bytes (valid slice is `&payload[..len as usize]`).
    pub payload: [u8; MAX_PAYLOAD],
}

impl PuckPacket {
    /// Returns the valid payload slice.
    #[must_use]
    pub fn payload_bytes(&self) -> &[u8] {
        &self.payload[..usize::from(self.len)]
    }

    /// Returns S1 as the 3-bit field value `(pid << 1) | no_ack`.
    #[must_use]
    pub const fn s1(&self) -> u8 {
        ((self.pid & 3) << 1) | (self.no_ack as u8)
    }
}

/// Caller-owned scratch buffers for zero-heap SC2 demodulation (~18 KiB).
pub struct PuckScratch {
    fm: [i16; MAX_FM],
    bits: [u8; MAX_BITS],
}

impl PuckScratch {
    /// Creates zero-initialized scratch memory suitable for a `static`.
    #[must_use]
    #[allow(clippy::large_stack_arrays)]
    pub const fn new() -> Self {
        Self {
            fm: [0; MAX_FM],
            bits: [0; MAX_BITS],
        }
    }
}

impl Default for PuckScratch {
    fn default() -> Self {
        Self::new()
    }
}

#[inline]
fn read_bits_msb(bits: &[u8], pos: usize, count: usize, inv: u8) -> u32 {
    let mut v = 0u32;
    for &b in &bits[pos..pos + count] {
        v = (v << 1) | u32::from((b ^ inv) & 1);
    }
    v
}

const MASK40: u64 = (1u64 << 40) - 1;

#[inline]
fn addr_match(diff: u64, max_addr_err: u8) -> bool {
    if diff == 0 {
        return true;
    }
    if max_addr_err == 1 {
        return (diff & diff.wrapping_sub(1)) == 0;
    }
    max_addr_err > 1 && diff.count_ones() <= u32::from(max_addr_err)
}

/// Matcher parameters grouped for bitstream scanning.
#[derive(Clone, Copy)]
struct ScanParams {
    profile: PuckProfile,
    target40: u64,
    cfo_khz: i16,
    ph: usize,
}

/// Scans an MSB-first hard-sliced bitstream for SC2 frames.
///
/// Framing after the 40-bit address: `[len: 8 bits][S1: 3 bits][payload][CRC-16]`.
/// The CRC covers address + length + S1 + payload bits.
fn scan_bits_for_puck(
    bits: &[u8],
    params: &ScanParams,
    on_packet: &mut impl FnMut(&PuckPacket),
) -> usize {
    const MIN_BITS: usize = ADDR_BITS + PCF_BITS + CRC_BITS;
    if bits.len() < MIN_BITS {
        return 0;
    }
    let profile = params.profile;
    let inv_target40 = (!params.target40) & MASK40;
    let mut inv_buf = [0u8; MAX_CRC_BITS];
    let mut found = 0usize;
    let mut pos = 0usize;
    // Rolling 40-bit window ending at `pos + 39` for fixed-address matching,
    // mirroring sdr-esb's O(1)-per-bit scan (important for the 1.2 ms RX window).
    let mut sh = 0u64;
    if !profile.wildcard {
        for &b in &bits[..ADDR_BITS - 1] {
            sh = (sh << 1) | u64::from(b & 1);
        }
    }
    while pos + MIN_BITS <= bits.len() {
        let inv = if profile.wildcard {
            // Sniffer mode: only attempt a frame right after an alternating
            // 8-bit preamble tail, so noise does not trigger a CRC scan per bit.
            if pos < 8 {
                pos += 1;
                continue;
            }
            let first = bits[pos] & 1;
            let preamble_ok = (0..8).all(|k| {
                let expect = first ^ (((k + 1) & 1) as u8);
                (bits[pos - 1 - k] & 1) == expect
            });
            if !preamble_ok {
                pos += 1;
                continue;
            }
            0u8
        } else {
            sh = ((sh << 1) | u64::from(bits[pos + ADDR_BITS - 1] & 1)) & MASK40;
            if addr_match(sh ^ params.target40, profile.max_addr_err) {
                0u8
            } else if addr_match(sh ^ inv_target40, profile.max_addr_err) {
                1u8
            } else {
                pos += 1;
                continue;
            }
        };

        let plen = read_bits_msb(bits, pos + 40, 8, inv) as usize;
        if plen > MAX_PAYLOAD {
            pos += 1;
            continue;
        }
        let data_bits = ADDR_BITS + PCF_BITS + plen * 8;
        if pos + data_bits + CRC_BITS > bits.len() {
            pos += 1;
            continue;
        }
        let got_crc = read_bits_msb(bits, pos + data_bits, CRC_BITS, inv) as u16;
        let calc_crc = if inv == 0 {
            crc16_ccitt_bits(&bits[pos..pos + data_bits])
        } else {
            for (dst, &b) in inv_buf[..data_bits]
                .iter_mut()
                .zip(&bits[pos..pos + data_bits])
            {
                *dst = b ^ 1;
            }
            crc16_ccitt_bits(&inv_buf[..data_bits])
        };
        if got_crc != calc_crc {
            pos += 1;
            continue;
        }

        let s1 = read_bits_msb(bits, pos + 48, 3, inv) as u8;
        let mut addr = [0u8; 5];
        for (i, slot) in addr.iter_mut().enumerate() {
            *slot = read_bits_msb(bits, pos + i * 8, 8, inv) as u8;
        }
        let mut payload = [0u8; MAX_PAYLOAD];
        for (i, slot) in payload[..plen].iter_mut().enumerate() {
            *slot = read_bits_msb(bits, pos + 51 + i * 8, 8, inv) as u8;
        }
        let pkt = PuckPacket {
            addr,
            pid: (s1 >> 1) & 3,
            no_ack: (s1 & 1) != 0,
            len: plen as u8,
            cfo_khz: params.cfo_khz,
            crc: got_crc,
            end_sample: ((pos + data_bits + CRC_BITS) * SPS + params.ph) * DECIM,
            payload,
        };
        on_packet(&pkt);
        found += 1;
        pos += data_bits + CRC_BITS;
        if !profile.wildcard && pos + MIN_BITS <= bits.len() {
            sh = 0;
            for &b in &bits[pos..pos + ADDR_BITS - 1] {
                sh = (sh << 1) | u64::from(b & 1);
            }
        }
    }
    found
}

fn demod_fm_slice_with<A: DspAccel>(
    accel: A,
    fm_n: usize,
    win_lo: usize,
    profile: PuckProfile,
    scratch: &mut PuckScratch,
    mut on_packet: impl FnMut(&PuckPacket),
) -> usize {
    if fm_n < 40 {
        return 0;
    }
    let thr = accel.fm_threshold_q12(&scratch.fm[..fm_n]);
    let cfo_khz = ((i32::from(thr) * 4000) >> 12) as i16;
    let mut target40 = 0u64;
    for b in profile.addr {
        target40 = (target40 << 8) | u64::from(b);
    }

    for ph in [0usize, 2, 1, 3] {
        let mut nb = 0usize;
        for i in 0..MAX_BITS {
            let base = ph + i * SPS;
            if base >= fm_n {
                break;
            }
            // Average two adjacent samples near the eye centre at 4 sps.
            let s = if base + 1 < fm_n {
                (i32::from(scratch.fm[base]) + i32::from(scratch.fm[base + 1])) >> 1
            } else {
                i32::from(scratch.fm[base])
            };
            scratch.bits[i] = u8::from(s > i32::from(thr));
            nb = i + 1;
        }
        if nb < 40 + PCF_BITS + CRC_BITS {
            continue;
        }
        let params = ScanParams {
            profile,
            target40,
            cfo_khz,
            ph,
        };
        let found = scan_bits_for_puck(&scratch.bits[..nb], &params, &mut |pkt| {
            let mut shifted = *pkt;
            shifted.end_sample += win_lo;
            on_packet(&shifted);
        });
        if found > 0 {
            return found;
        }
    }
    0
}

/// Hardware-accelerated variant of [`demod_iq10_window`] using `accel`
/// (IRAM ASM `decim=2` FM demod + fast strided IRAM threshold on ESP32-S3).
pub fn demod_iq10_window_with<A: DspAccel>(
    accel: A,
    words: &[u32],
    profile: PuckProfile,
    scratch: &mut PuckScratch,
    on_packet: impl FnMut(&PuckPacket),
) -> usize {
    let fm_n = accel.fm_demod_quad_iq10(words, DECIM, &mut scratch.fm);
    demod_fm_slice_with(accel, fm_n, 0, profile, scratch, on_packet)
}

/// Demodulates an already burst-gated slice of packed Espressif 10-bit `16 MS/s`
/// words using the scalar quadrature FM discriminator.
pub fn demod_iq10_window(
    words: &[u32],
    profile: PuckProfile,
    scratch: &mut PuckScratch,
    on_packet: impl FnMut(&PuckPacket),
) -> usize {
    demod_iq10_window_with(ScalarDsp, words, profile, scratch, on_packet)
}

/// Zero-copy demodulator operating directly on packed Espressif 10-bit `16 MS/s`
/// I/Q words with an AC burst-energy gate.
pub fn demod_iq10_16msps(
    words: &[u32],
    profile: PuckProfile,
    scratch: &mut PuckScratch,
    mut on_packet: impl FnMut(&PuckPacket),
) -> usize {
    let Some((win_lo, win_hi)) = find_burst_window_iq10(words, profile.gate) else {
        return 0;
    };
    let fm_n = fm_demod_quad_iq10(&words[win_lo..win_hi], DECIM, &mut scratch.fm);
    demod_fm_slice_with(ScalarDsp, fm_n, win_lo, profile, scratch, &mut on_packet)
}

/// Demodulates 2 Mbps SC2 packets matching `profile.addr` (or any 5-byte
/// address when `profile.wildcard` is set) from a `16 MS/s` baseband slice.
pub fn demod_16msps(
    samples: &[Sample],
    profile: PuckProfile,
    scratch: &mut PuckScratch,
    mut on_packet: impl FnMut(&PuckPacket),
) -> usize {
    let fm_n = sdr_core::dsp::fm_demod_boxcar_samples(samples, DECIM, &mut scratch.fm);
    demod_fm_slice_with(ScalarDsp, fm_n, 0, profile, scratch, &mut on_packet)
}

/// Builds a SC2 frame bitstream into `out` and returns the bit count.
///
/// Wire layout (all fields MSB-first, except the preamble which nRF hardware
/// shifts out LSB-first; the emitted bit sequence is identical to a 16-bit
/// `0xAAAA`/`0x5555` preamble):
/// `4 lead 1 bits | 16-bit preamble | 40-bit address | 8-bit length |
/// 3-bit S1 (2b PID, 1b NO_ACK) | payload | 16-bit CRC-CCITT | 3 tail 0 bits`.
///
/// `addr` is the 5 on-air address bytes (use [`onair_addr`] to convert stored
/// base/prefix bytes). Returns `0` if the payload is too long or `out` is too
/// small.
pub fn build_frame_bits(
    addr: [u8; 5],
    pid: u8,
    no_ack: bool,
    payload: &[u8],
    out: &mut [u8],
) -> usize {
    let total =
        LEAD_BITS + PREAMBLE_BITS + ADDR_BITS + PCF_BITS + payload.len() * 8 + CRC_BITS + TAIL_BITS;
    if payload.len() > MAX_PAYLOAD || out.len() < total {
        return 0;
    }
    let mut nb = 0usize;
    for _ in 0..LEAD_BITS {
        out[nb] = 1;
        nb += 1;
    }
    // Alternating preamble (`0xAAAA` on air for first address bit 1, `0x5555`
    // for first address bit 0); its final bit differs from the first address
    // bit (MSB-first) to guarantee a transition for receiver lock.
    let first_addr_bit = (addr[0] >> 7) & 1;
    for i in 0..PREAMBLE_BITS {
        out[nb] = first_addr_bit ^ ((i & 1) as u8);
        nb += 1;
    }
    let crc_start = nb;
    for byte in addr {
        for i in (0..8).rev() {
            out[nb] = (byte >> i) & 1;
            nb += 1;
        }
    }
    let plen = payload.len() as u8;
    for i in (0..8).rev() {
        out[nb] = (plen >> i) & 1;
        nb += 1;
    }
    out[nb] = (pid >> 1) & 1;
    out[nb + 1] = pid & 1;
    out[nb + 2] = u8::from(no_ack);
    nb += 3;
    for &byte in payload {
        for i in (0..8).rev() {
            out[nb] = (byte >> i) & 1;
            nb += 1;
        }
    }
    let crc = crc16_ccitt_bits(&out[crc_start..nb]);
    for i in (0..16).rev() {
        out[nb] = ((crc >> i) & 1) as u8;
        nb += 1;
    }
    for _ in 0..TAIL_BITS {
        out[nb] = 0;
        nb += 1;
    }
    nb
}

/// Modulates a 2 Mbps SC2 bitstream into `40 MS/s` baseband I/Q samples
/// (`±500 kHz` 2-FSK, `20` samples/bit, zero-float). Returns samples written.
pub fn modulate_40msps(bits: &[u8], amp: i16, out: &mut [Sample]) -> usize {
    modulate_2fsk_bits(bits, 20, DPHI_2M, amp, out)
}

/// Modulates a 2 Mbps SC2 bitstream into `40 MS/s` pre-packed Espressif
/// 10-bit DAC words (`±500 kHz` 2-FSK, `20` samples/bit). Returns words written.
pub fn modulate_40msps_dac_iq10(bits: &[u8], amp: i16, out: &mut [u32]) -> usize {
    modulate_2fsk_bits_dac_iq10(bits, 20, DPHI_2M, amp.clamp(1, 511), out)
}

/// Hardware-accelerated `40 MS/s` packed DAC modulator for SC2 bitstreams
/// (`bits.len()` rounded up to bytes with alternating tail padding) using
/// `accel`'s cached quarter-turn MSK table.
pub fn modulate_40msps_dac_iq10_with<A: DspAccel>(
    accel: A,
    bits: &[u8],
    amp: i16,
    out: &mut [u32],
) -> usize {
    const MAX_PACKED_BYTES: usize = MAX_FRAME_BITS.div_ceil(8);
    let n_bytes = bits.len().div_ceil(8).min(MAX_PACKED_BYTES);
    let mut packed = [0x55u8; MAX_PACKED_BYTES];
    for (byte_i, slot) in packed[..n_bytes].iter_mut().enumerate() {
        let mut v = 0u8;
        for b in 0..8usize {
            let idx = byte_i * 8 + b;
            let bit = if idx < bits.len() {
                bits[idx] & 1
            } else {
                // Pad with an alternating pattern so the tail does not create
                // a long constant-frequency run.
                (b & 1) as u8
            };
            v = (v << 1) | bit;
        }
        *slot = v;
    }
    accel.modulate_2fsk_bytes_dac_iq10(&packed[..n_bytes], 20, DPHI_2M, amp.clamp(1, 511), out)
}

/// Operating profile for [`PuckModem`] and the free demod functions.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PuckProfile {
    /// 5 on-air address bytes to match (ignored when `wildcard` is set).
    pub addr: [u8; 5],
    /// Allowed address bit errors (`0` or `1`; CRC still validates the frame).
    pub max_addr_err: u8,
    /// Accept any 5-byte address and let CRC-16 validate the frame (sniffer).
    pub wildcard: bool,
    /// Burst gate configuration (`LOW_LATENCY_ISM` for poll replies).
    pub gate: BurstGateConfig,
}

impl PuckProfile {
    /// Fixed-address profile for the discovery rendezvous (`"ibex"`/`0x10`).
    #[must_use]
    pub const fn discovery() -> Self {
        Self {
            addr: onair_addr(*b"ibex", 0x10),
            max_addr_err: 0,
            wildcard: false,
            gate: BurstGateConfig::LOW_LATENCY_ISM,
        }
    }

    /// Fixed-address profile for an arbitrary 5-byte on-air address.
    #[must_use]
    pub const fn addr(addr: [u8; 5]) -> Self {
        Self {
            addr,
            max_addr_err: 0,
            wildcard: false,
            gate: BurstGateConfig::LOW_LATENCY_ISM,
        }
    }

    /// Promiscuous profile that decodes any SC2 packet whose CRC validates.
    #[must_use]
    pub const fn wildcard() -> Self {
        Self {
            addr: [0; 5],
            max_addr_err: 0,
            wildcard: true,
            gate: BurstGateConfig::LOW_LATENCY_ISM,
        }
    }
}

/// Zero-sized SC2 modem implementing [`BurstRxModem`] and [`TxModem`].
#[derive(Clone, Copy, Debug, Default)]
pub struct PuckModem;

impl BurstRxModem for PuckModem {
    type Profile = PuckProfile;
    type Scratch = PuckScratch;
    type Frame = PuckPacket;

    #[inline]
    fn gate_config(&self, profile: Self::Profile) -> BurstGateConfig {
        profile.gate
    }

    #[inline]
    fn demod_burst_iq10(
        &self,
        profile: Self::Profile,
        words: &[u32],
        scratch: &mut Self::Scratch,
        mut on_frame: impl FnMut(&Self::Frame, RxMeta),
    ) -> usize {
        demod_iq10_window(words, profile, scratch, |pkt| {
            on_frame(
                pkt,
                RxMeta {
                    cfo_khz: pkt.cfo_khz,
                    ..RxMeta::default()
                },
            );
        })
    }
}

impl TxModem for PuckModem {
    type Profile = PuckProfile;
    type TxFrame<'a> = &'a [u8];
    type Stream<'a> = FskBitsTxStream<'a>;

    #[inline]
    fn begin_tx<'a>(
        &'a self,
        _profile: Self::Profile,
        frame_bits: Self::TxFrame<'a>,
        amp: i16,
    ) -> Self::Stream<'a> {
        FskBitsTxStream::new(frame_bits, 20, DPHI_2M, amp.clamp(1, 511), 40_000_000)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sdr_core::{BurstAdapter, BurstAdapterState, StreamingRxModem};

    fn tx_to_rx_iq10(bits: &[u8], amp: i16, noise_amp: i32, cfo_khz: i32) -> std::vec::Vec<u32> {
        use sdr_core::SIN256_Q15;
        let mut tx = std::vec![0u32; bits.len() * 20 + 320];
        let n_tx = modulate_40msps_dac_iq10(bits, amp, &mut tx);
        assert!(n_tx > 400);
        // Resample 40 MS/s -> 16 MS/s (2.5x) with quiet padding on both sides.
        let pad = 512usize;
        let n_rx = n_tx * 2 / 5 + pad * 2;
        let mut rx = std::vec![Sample::ZERO.to_esp_iq10(); n_rx];
        let cfo_step = (((i64::from(cfo_khz)) << 32) / 16_000) as u32;
        let mut ph = 0x1357_9BDFu32;
        let mut rng = 0xCAFE_BABEu32 ^ (cfo_khz as u32);
        let quiet = Sample::new(2, -1).to_esp_iq10();
        rx.fill(quiet);
        for i in 0..(n_tx * 2 / 5) {
            let s = Sample::from_esp_dac_iq10(tx[(i * 5) / 2]);
            let mut re = i32::from(s.re);
            let mut im = i32::from(s.im);
            let idx = (ph >> 24) as usize;
            let c = i32::from(SIN256_Q15[(idx + 64) & 255]);
            let sn = i32::from(SIN256_Q15[idx]);
            ph = ph.wrapping_add(cfo_step);
            let rr = (re * c - im * sn + 16_384) >> 15;
            let ri = (re * sn + im * c + 16_384) >> 15;
            re = rr;
            im = ri;
            if noise_amp > 0 {
                rng = rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                re += (((rng >> 24) as i32) - 128) * noise_amp / 128;
                rng = rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                im += (((rng >> 24) as i32) - 128) * noise_amp / 128;
            }
            rx[pad + i] = Sample::new(
                (re + 12).clamp(-511, 511) as i16,
                (im - 9).clamp(-511, 511) as i16,
            )
            .to_esp_iq10();
        }
        rx
    }

    #[test]
    fn address_transform_matches_openpuck() {
        // OpenPuck programs BASE0=0x9646A61E and PREFIX0=0x08 for "ibex"/0x10.
        // nRF52 shifts the address out LSB-first, so the physical MSB-first bit
        // stream is the stored base in reverse byte order followed by the prefix.
        let onair = onair_addr(*b"ibex", 0x10);
        assert_eq!(onair, [0x78, 0x65, 0x62, 0x69, 0x10]);
        assert_eq!(bitrev8(onair[0]), 0x1E); // BASE0 bits 7:0
        assert_eq!(bitrev8(onair[3]), 0x96); // BASE0 bits 31:24
        let (base, prefix) = stored_addr(onair);
        assert_eq!(&base, b"ibex");
        assert_eq!(prefix, 0x10);
    }

    #[test]
    fn frame_bits_layout_and_crc() {
        let addr = onair_addr(*b"ibex", 0x10);
        let payload = [0xE3u8];
        let mut bits = [0u8; MAX_FRAME_BITS];
        let nb = build_frame_bits(addr, 1, true, &payload, &mut bits);
        assert_eq!(nb, 4 + 16 + 40 + 8 + 3 + 8 + 16 + 3);
        // Lead + preamble: first address bit is 0 ("x" = 0x78 MSB), so preamble is
        // 16 alternating bits starting with 0 (on-air 0xAAAA LSB-first).
        assert_eq!(&bits[..4], &[1, 1, 1, 1]);
        for (i, &bit) in bits[4..20].iter().enumerate() {
            assert_eq!(bit, (i & 1) as u8, "preamble bit {i}");
        }
        assert_eq!(
            &bits[4..12],
            &[0, 1, 0, 1, 0, 1, 0, 1],
            "first preamble byte"
        );
        // 40-bit address.
        for (i, &byte) in addr.iter().enumerate() {
            let start = 20 + i * 8;
            assert_eq!(read_bits_msb(&bits, start, 8, 0) as u8, byte);
        }
        // Length = 1, S1 = (1 << 1) | 1 = 3 -> 011.
        assert_eq!(read_bits_msb(&bits, 60, 8, 0), 1);
        assert_eq!(read_bits_msb(&bits, 68, 3, 0), 3);
        assert_eq!(read_bits_msb(&bits, 71, 8, 0), 0xE3);
        // CRC is over address + PCF + payload.
        let crc = read_bits_msb(&bits, 79, 16, 0) as u16;
        assert_eq!(crc, crc16_ccitt_bits(&bits[20..79]));
    }

    #[test]
    fn preamble_polarity_follows_first_address_bit() {
        let mut bits = [0u8; MAX_FRAME_BITS];
        let addr = [0x10, 0x20, 0x30, 0x40, 0x50];
        let nb = build_frame_bits(addr, 0, false, &[0x55], &mut bits);
        assert!(nb > 0);
        // First address bit is 0 -> preamble is 16 alternating bits starting
        // with 0 (on-air 0xAAAA LSB-first).
        for (i, &bit) in bits[4..20].iter().enumerate() {
            assert_eq!(bit, (i & 1) as u8, "preamble bit {i}");
        }
        assert_eq!(&bits[4..12], &[0, 1, 0, 1, 0, 1, 0, 1]);
    }

    fn run_roundtrip(len: usize, pid: u8, no_ack: bool, wildcard: bool, cfo: i32, noise: i32) {
        let addr = onair_addr([0x69, 0x62, 0x65, 0x78], 0x10);
        let mut payload = std::vec![0u8; len];
        for (i, b) in payload.iter_mut().enumerate() {
            *b = (i as u8).wrapping_mul(37).wrapping_add(11);
        }
        let mut bits = [0u8; MAX_FRAME_BITS];
        let nb = build_frame_bits(addr, pid, no_ack, &payload, &mut bits);
        assert!(nb > 0);
        let rx = tx_to_rx_iq10(&bits[..nb], 192, noise, cfo);
        let profile = if wildcard {
            PuckProfile::wildcard()
        } else {
            PuckProfile::addr(addr)
        };
        let mut scratch = PuckScratch::new();
        let mut got = None;
        let count = demod_iq10_16msps(&rx, profile, &mut scratch, |pkt| got = Some(*pkt));
        assert_eq!(
            count, 1,
            "len={len} pid={pid} noack={no_ack} wildcard={wildcard}"
        );
        let pkt = got.expect("decoded packet");
        assert_eq!(pkt.len as usize, len);
        assert_eq!(pkt.pid, pid);
        assert_eq!(pkt.no_ack, no_ack);
        assert_eq!(pkt.addr, addr);
        assert_eq!(pkt.payload_bytes(), &payload[..]);
        assert_eq!(pkt.s1(), ((pid & 3) << 1) | u8::from(no_ack));
    }

    #[test]
    fn roundtrip_all_sizes_and_profiles() {
        run_roundtrip(1, 0, false, false, 0, 0);
        run_roundtrip(1, 1, true, false, 0, 0);
        run_roundtrip(18, 2, false, false, 0, 0);
        run_roundtrip(46, 3, false, false, 0, 0);
        run_roundtrip(66, 1, false, false, 0, 0);
        run_roundtrip(96, 2, true, false, 0, 0);
    }

    #[test]
    fn roundtrip_wildcard_and_impaired() {
        run_roundtrip(46, 1, false, true, 0, 0);
        run_roundtrip(66, 2, true, true, 45, 20);
        run_roundtrip(18, 3, false, false, -55, 24);
    }

    #[test]
    fn burst_adapter_streams_frames() {
        use sdr_core::TxStream;
        let addr = onair_addr(*b"ibex", 0x10);
        let payload: [u8; 18] = [
            0xE1, 1, 2, 3, 4, 5, 6, 7, 8, 18, 0, 0, 0, 0x11, 0x22, 0x33, 0x44, 0x55,
        ];
        let mut bits = [0u8; MAX_FRAME_BITS];
        let nb = build_frame_bits(addr, 2, false, &payload, &mut bits);
        let profile = PuckProfile::addr(addr);
        let modem = PuckModem;
        let mut stream = modem.begin_tx(profile, &bits[..nb], 192);
        let mut dac = std::vec![0u32; bits.len() * 20 + 400];
        let mut written = 0usize;
        loop {
            let ch = stream.next_chunk(&mut dac[written..]);
            written += ch.written;
            if ch.done || ch.written == 0 {
                break;
            }
        }
        let quiet = Sample::new(2, -1).to_esp_iq10();
        let mut rx = std::vec![quiet; written * 2 / 5 + 1024];
        for i in 0..(written * 2 / 5) {
            rx[512 + i] = Sample::from_esp_dac_iq10(dac[(i * 5) / 2]).to_esp_iq10();
        }
        let adapter: BurstAdapter<PuckModem, 4_096> = BurstAdapter::new(modem);
        let mut state = std::boxed::Box::new(BurstAdapterState::new(PuckScratch::new()));
        let mut got = None;
        for blk in rx.chunks(256) {
            adapter.push_iq10(profile, blk, &mut state, |pkt, _| got = Some(*pkt));
        }
        let pkt = got.expect("decoded host frame");
        assert_eq!(pkt.pid, 2);
        assert!(!pkt.no_ack);
        assert_eq!(pkt.payload_bytes(), &payload);
    }
}
