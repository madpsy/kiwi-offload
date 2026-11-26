//! UberSDR-IQ ("PCM4", UberSDR's WebSocket protocol version 4): the decoder. A port of the reference decoder
//! (ubersdr-iq, `go/ubersdriq`: header.go, codec.go, predictor.go, rice.go, scaled.go; SPEC.md), checked bit for bit
//! against its conformance vectors (`cargo test`, with ubersdr-iq beside this repository or `UIQ_TESTDATA` set).
//!
//! A packet: the magic "PCM4", a flags byte (escape, quality, metadata, silent, count, 3-bit profile), the timestamp
//! (a full u64 at resynchronisation points, else a signed varint delta), the sample count (uvarint, when it changes),
//! the rate (uvarint) and channel count (u8) at resynchronisation points, signal quality (two i16 centi-dB) when it
//! changes, then the body: Rice-coded residuals of a backward-adaptive sign-sign LMS predictor (int arithmetic, so
//! both ends stay in step exactly), verbatim little-endian int16 (escape), or nothing (silent). The predictor's state
//! is never sent: every packet of a stream must be decoded, in order, from the first.

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Header {
    pub timestamp_ns: u64,
    pub sample_rate: u32,
    pub channels: u32,
    /// Samples in the packet (I and Q counted separately).
    pub sample_count: usize,
    pub baseband_power: f32,
    pub noise: f32,
    pub profile: u8,
    pub escape: bool,
    pub silent: bool,
}

const MAGIC: u32 = 0x344D_4350; // "PCM4" little-endian
const FLAG_ESCAPE: u8 = 1 << 7;
const FLAG_QUALITY: u8 = 1 << 6;
const FLAG_METADATA: u8 = 1 << 5;
const FLAG_SILENT: u8 = 1 << 4;
const FLAG_COUNT: u8 = 1 << 3;
const PROFILE_MASK: u8 = 0x07;
const QUALITY_NO_READING: i16 = -32768;
const MAX_SHIFT: u32 = 15;

fn quality(q: i16) -> f32 {
    if q == QUALITY_NO_READING {
        -999.0
    } else {
        q as f32 / 100.0
    }
}

fn uvarint(b: &[u8]) -> Option<(u64, usize)> {
    let mut x = 0u64;
    let mut s = 0u32;
    for (i, &c) in b.iter().enumerate() {
        if i == 10 {
            return None;
        }
        if c < 0x80 {
            if i == 9 && c > 1 {
                return None;
            }
            return Some((x | (c as u64) << s, i + 1));
        }
        x |= ((c & 0x7f) as u64) << s;
        s += 7;
    }
    None
}
/// Go's binary.Varint: a zigzag-coded uvarint.
fn varint(b: &[u8]) -> Option<(i64, usize)> {
    let (u, n) = uvarint(b)?;
    let x = (u >> 1) as i64;
    Some((if u & 1 != 0 { !x } else { x }, n))
}

#[derive(Default)]
struct HeaderDecoder {
    have_metadata: bool,
    last_ts: u64,
    rate: u32,
    channels: u32,
    count: usize,
    power: i16,
    noise: i16,
}

impl HeaderDecoder {
    fn new() -> Self {
        HeaderDecoder { power: QUALITY_NO_READING, noise: QUALITY_NO_READING, ..Default::default() }
    }
    fn decode(&mut self, pkt: &[u8]) -> Result<(Header, usize), String> {
        if pkt.len() < 5 {
            return Err(format!("packet too short ({} bytes)", pkt.len()));
        }
        let magic = u32::from_le_bytes(pkt[0..4].try_into().unwrap());
        if magic != MAGIC {
            return Err(format!("bad magic {magic:#010x}"));
        }
        let flags = pkt[4];
        let mut off = 5;
        let mut h = Header { profile: flags & PROFILE_MASK, escape: flags & FLAG_ESCAPE != 0, silent: flags & FLAG_SILENT != 0, ..Default::default() };
        if h.escape && h.silent {
            return Err("escape and silent together".into());
        }
        if flags & FLAG_METADATA != 0 {
            if pkt.len() < off + 8 {
                return Err("truncated timestamp".into());
            }
            self.last_ts = u64::from_le_bytes(pkt[off..off + 8].try_into().unwrap());
            off += 8;
        } else {
            if !self.have_metadata {
                return Err("delta packet before any resynchronisation point".into());
            }
            let (d, n) = varint(&pkt[off..]).ok_or("malformed timestamp delta")?;
            off += n;
            self.last_ts = (self.last_ts as i64).wrapping_add(d) as u64;
        }
        h.timestamp_ns = self.last_ts;
        if flags & FLAG_COUNT != 0 {
            let (c, n) = uvarint(&pkt[off..]).ok_or("malformed sample count")?;
            off += n;
            self.count = c as usize;
        }
        if flags & FLAG_METADATA != 0 {
            let (r, n) = uvarint(&pkt[off..]).ok_or("malformed sample rate")?;
            off += n;
            if pkt.len() < off + 1 {
                return Err("truncated channel count".into());
            }
            self.rate = r as u32;
            self.channels = pkt[off] as u32;
            off += 1;
            self.have_metadata = true;
        } else if !self.have_metadata {
            return Err("payload before any metadata".into());
        }
        if flags & FLAG_QUALITY != 0 {
            if pkt.len() < off + 4 {
                return Err("truncated signal quality".into());
            }
            self.power = i16::from_le_bytes([pkt[off], pkt[off + 1]]);
            self.noise = i16::from_le_bytes([pkt[off + 2], pkt[off + 3]]);
            off += 4;
        }
        if self.rate == 0 || self.channels == 0 {
            return Err(format!("implausible metadata (rate {}, channels {})", self.rate, self.channels));
        }
        if self.count == 0 {
            return Err("implausible sample count 0".into());
        }
        h.sample_rate = self.rate;
        h.channels = self.channels;
        h.sample_count = self.count;
        h.baseband_power = quality(self.power);
        h.noise = quality(self.noise);
        Ok((h, off))
    }
}

// ---- the predictor (predictor.go): integer sign-sign LMS, taps in Q16

const TAP_SHIFT: u32 = 16;
const TAP_LIMIT: i64 = 1 << 24;
const LEAK_SHIFT_COMPLEX: u32 = 14;
const LEAK_SHIFT_REAL: u32 = 16;

fn sgn(v: i64) -> i64 {
    v.signum()
}
/// Round half away from zero, then shift.
fn round_shift(v: i64, shift: u32) -> i64 {
    let m = v >> 63;
    let r = (((v ^ m) - m) + (1 << (shift - 1))) >> shift;
    (r ^ m) - m
}
fn leak(w: i64, shift: u32) -> i64 {
    let m = w >> 63;
    ((((w ^ m) - m) >> shift) ^ m) - m
}
fn clamp_tap(w: i64) -> i64 {
    w.clamp(-TAP_LIMIT, TAP_LIMIT)
}
fn history_len(order: usize) -> usize {
    (order * 8).max(64)
}

struct ComplexStage {
    order: usize,
    mu: i64,
    wr: Vec<i64>,
    wi: Vec<i64>,
    fast: bool,
    hr: Vec<i64>,
    hi: Vec<i64>,
    sr: Vec<i64>,
    si: Vec<i64>,
    idx: usize,
}
impl ComplexStage {
    fn new(order: usize, mu: i64) -> Self {
        let n = history_len(order);
        ComplexStage { order, mu, wr: vec![0; order], wi: vec![0; order], fast: false, hr: vec![0; n], hi: vec![0; n], sr: vec![0; n], si: vec![0; n], idx: order }
    }
    fn predict(&self) -> (i64, i64) {
        let lo = self.idx - self.order;
        let (mut pr, mut pi) = (0i64, 0i64);
        for j in 0..self.order {
            let (br, bi) = (self.hr[lo + j], self.hi[lo + j]);
            let (w, wi) = (self.wr[j], self.wi[j]);
            pr = pr.wrapping_add(w.wrapping_mul(br).wrapping_sub(wi.wrapping_mul(bi)));
            pi = pi.wrapping_add(w.wrapping_mul(bi).wrapping_add(wi.wrapping_mul(br)));
        }
        (round_shift(pr, TAP_SHIFT), round_shift(pi, TAP_SHIFT))
    }
    fn adapt(&mut self, er: i64, ei: i64) {
        if er == 0 && ei == 0 {
            return;
        }
        let (mr, mi) = (self.mu * sgn(er), self.mu * sgn(ei));
        let lo = self.idx - self.order;
        for j in 0..self.order {
            let hrs = self.sr[lo + j];
            let his = -self.si[lo + j];
            let a = self.wr[j] + mr * hrs - mi * his - leak(self.wr[j], LEAK_SHIFT_COMPLEX);
            let b = self.wi[j] + mr * his + mi * hrs - leak(self.wi[j], LEAK_SHIFT_COMPLEX);
            if self.fast {
                self.wr[j] = a;
                self.wi[j] = b;
            } else {
                self.wr[j] = clamp_tap(a);
                self.wi[j] = clamp_tap(b);
            }
        }
    }
    /// Whether no tap can reach the limit within this packet (the clamp is then skipped: same result).
    fn begin_packet(&mut self, steps: usize) {
        let max = self.wr.iter().chain(&self.wi).map(|w| w.abs()).max().unwrap_or(0);
        self.fast = max + 2 * self.mu * steps as i64 <= TAP_LIMIT;
    }
    fn push(&mut self, xr: i64, xi: i64) {
        self.hr[self.idx] = xr;
        self.hi[self.idx] = xi;
        self.sr[self.idx] = sgn(xr);
        self.si[self.idx] = sgn(xi);
        self.idx += 1;
        if self.idx == self.hr.len() {
            let n = self.order;
            let s = self.idx - n;
            self.hr.copy_within(s..self.idx, 0);
            self.hi.copy_within(s..self.idx, 0);
            self.sr.copy_within(s..self.idx, 0);
            self.si.copy_within(s..self.idx, 0);
            self.idx = n;
        }
    }
    fn forward(&mut self, xr: i64, xi: i64) -> (i64, i64) {
        let (pr, pi) = self.predict();
        let (er, ei) = (xr - pr, xi - pi);
        self.adapt(er, ei);
        self.push(xr, xi);
        (er, ei)
    }
    fn inverse(&mut self, er: i64, ei: i64) -> (i64, i64) {
        let (pr, pi) = self.predict();
        let (xr, xi) = (er + pr, ei + pi);
        self.adapt(er, ei);
        self.push(xr, xi);
        (xr, xi)
    }
}

struct RealStage {
    order: usize,
    mu: i64,
    w: Vec<i64>,
    h: Vec<i64>,
    s: Vec<i64>,
    idx: usize,
    fast: bool,
}
impl RealStage {
    fn new(order: usize, mu: i64) -> Self {
        let n = history_len(order);
        RealStage { order, mu, w: vec![0; order], h: vec![0; n], s: vec![0; n], idx: order, fast: false }
    }
    fn predict(&self) -> i64 {
        let lo = self.idx - self.order;
        let mut p = 0i64;
        for j in 0..self.order {
            p = p.wrapping_add(self.w[j].wrapping_mul(self.h[lo + j]));
        }
        round_shift(p, TAP_SHIFT)
    }
    fn adapt(&mut self, e: i64) {
        if e == 0 {
            return;
        }
        let m = self.mu * sgn(e);
        let lo = self.idx - self.order;
        for j in 0..self.order {
            let v = self.w[j] + m * self.s[lo + j] - leak(self.w[j], LEAK_SHIFT_REAL);
            self.w[j] = if self.fast { v } else { clamp_tap(v) };
        }
    }
    fn begin_packet(&mut self, steps: usize) {
        let max = self.w.iter().map(|w| w.abs()).max().unwrap_or(0);
        self.fast = max + self.mu * steps as i64 <= TAP_LIMIT;
    }
    fn push(&mut self, x: i64) {
        self.h[self.idx] = x;
        self.s[self.idx] = sgn(x);
        self.idx += 1;
        if self.idx == self.h.len() {
            let n = self.order;
            let s = self.idx - n;
            self.h.copy_within(s..self.idx, 0);
            self.s.copy_within(s..self.idx, 0);
            self.idx = n;
        }
    }
    fn forward(&mut self, x: i64) -> i64 {
        let p = self.predict();
        let e = x - p;
        self.adapt(e);
        self.push(x);
        e
    }
    fn inverse(&mut self, e: i64) -> i64 {
        let p = self.predict();
        let x = e + p;
        self.adapt(e);
        self.push(x);
        x
    }
}

// ---- the order-16 complex stage in SIMD (ubersdr_iq.hpp: Cx16AVX2 / Cx16NEON)
//
// Taps and the newest 16 history samples in int32 (exact: a tap never leaves +-2^24, and the products are formed in
// int64 lanes). The kernels always clamp the taps, which where the scalar path skips the clamp is an identity. They
// run whole frames, and stop before a reconstructed sample that would leave int32 (only a corrupt stream makes one).

#[derive(Default, Clone, Copy)]
struct Cx16 {
    wr: [i32; 16],
    wi: [i32; 16],
    hr: [i32; 16],
    hi: [i32; 16],
}

static SIMD_OFF: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
/// Tests hold the SIMD and the scalar paths to the same output.
#[cfg(test)]
fn set_simd(on: bool) {
    SIMD_OFF.store(!on, std::sync::atomic::Ordering::Relaxed);
}

/// The kernel for this machine, if it has one: AVX2 (chosen at run time) or NEON (every arm64 has it).
pub fn simd_name() -> &'static str {
    #[cfg(target_arch = "x86_64")]
    {
        if std::is_x86_feature_detected!("avx2") {
            return "AVX2";
        }
    }
    #[cfg(target_arch = "aarch64")]
    {
        return "NEON";
    }
    #[allow(unreachable_code)]
    "none"
}

impl ComplexStage {
    /// The window and taps as the kernel holds them (None if a history sample is outside int32).
    fn load16(&self) -> Option<Cx16> {
        let mut st = Cx16::default();
        let lo = self.idx - 16;
        for j in 0..16 {
            let (r, i) = (self.hr[lo + j], self.hi[lo + j]);
            if r != r as i32 as i64 || i != i as i32 as i64 {
                return None;
            }
            st.wr[j] = self.wr[j] as i32;
            st.wi[j] = self.wi[j] as i32;
            st.hr[j] = r as i32;
            st.hi[j] = i as i32;
        }
        Some(st)
    }
    fn store16(&mut self, st: &Cx16) {
        for j in 0..16 {
            self.wr[j] = st.wr[j] as i64;
            self.wi[j] = st.wi[j] as i64;
            let (r, i) = (st.hr[j] as i64, st.hi[j] as i64);
            self.hr[j] = r;
            self.hi[j] = i;
            self.sr[j] = sgn(r);
            self.si[j] = sgn(i);
        }
        self.idx = 16;
    }
    /// Inverse over whole frames through the kernel: how many samples it did (0: no kernel here).
    fn inverse_simd(&mut self, res: &[i32], out: &mut [i16]) -> usize {
        if self.order != 16 || SIMD_OFF.load(std::sync::atomic::Ordering::Relaxed) || res.len() < 2 {
            return 0;
        }
        let Some(mut st) = self.load16() else { return 0 };
        let frames = res.len() / 2;
        let done = kernel_inverse(&mut st, res, out, frames, self.mu);
        let Some(done) = done else { return 0 };
        self.store16(&st);
        2 * done
    }
}

fn kernel_inverse(st: &mut Cx16, res: &[i32], out: &mut [i16], frames: usize, mu: i64) -> Option<usize> {
    #[cfg(target_arch = "x86_64")]
    {
        if std::is_x86_feature_detected!("avx2") {
            // SAFETY: AVX2 is present (checked above); the slices hold `frames` whole frames
            return Some(unsafe { avx2::inverse(st, res, out, frames, mu) });
        }
        return None;
    }
    #[cfg(target_arch = "aarch64")]
    {
        // SAFETY: NEON is part of every aarch64 core; the slices hold `frames` whole frames
        return Some(unsafe { neon::inverse(st, res, out, frames, mu) });
    }
    #[allow(unreachable_code)]
    {
        let _ = (st, res, out, frames, mu);
        None
    }
}

#[cfg(target_arch = "aarch64")]
mod neon {
    use super::{round_shift, sgn, Cx16, LEAK_SHIFT_COMPLEX, TAP_LIMIT, TAP_SHIFT};
    use std::arch::aarch64::*;

    #[target_feature(enable = "neon")]
    pub unsafe fn inverse(st: &mut Cx16, rin: &[i32], xout: &mut [i16], frames: usize, mu: i64) -> usize {
        let mut hr = [vdupq_n_s32(0); 4];
        let mut hi = [vdupq_n_s32(0); 4];
        let mut wr = [vdupq_n_s32(0); 4];
        let mut wi = [vdupq_n_s32(0); 4];
        for k in 0..4 {
            hr[k] = vld1q_s32(st.hr.as_ptr().add(4 * k));
            hi[k] = vld1q_s32(st.hi.as_ptr().add(4 * k));
            wr[k] = vld1q_s32(st.wr.as_ptr().add(4 * k));
            wi[k] = vld1q_s32(st.wi.as_ptr().add(4 * k));
        }
        let lim = vdupq_n_s32(TAP_LIMIT as i32);
        let nlim = vdupq_n_s32(-(TAP_LIMIT as i32));
        let mut f = 0;
        while f < frames {
            // two accumulators a part, each a pair of int64 lanes
            let mut ar0 = vmull_s32(vget_low_s32(wr[0]), vget_low_s32(hr[0]));
            let mut ar1 = vmull_high_s32(wr[0], hr[0]);
            let mut ai0 = vmull_s32(vget_low_s32(wr[0]), vget_low_s32(hi[0]));
            let mut ai1 = vmull_high_s32(wr[0], hi[0]);
            ar0 = vmlsl_s32(ar0, vget_low_s32(wi[0]), vget_low_s32(hi[0]));
            ar1 = vmlsl_high_s32(ar1, wi[0], hi[0]);
            ai0 = vmlal_s32(ai0, vget_low_s32(wi[0]), vget_low_s32(hr[0]));
            ai1 = vmlal_high_s32(ai1, wi[0], hr[0]);
            for k in 1..4 {
                ar0 = vmlal_s32(ar0, vget_low_s32(wr[k]), vget_low_s32(hr[k]));
                ar1 = vmlal_high_s32(ar1, wr[k], hr[k]);
                ai0 = vmlal_s32(ai0, vget_low_s32(wr[k]), vget_low_s32(hi[k]));
                ai1 = vmlal_high_s32(ai1, wr[k], hi[k]);
                ar0 = vmlsl_s32(ar0, vget_low_s32(wi[k]), vget_low_s32(hi[k]));
                ar1 = vmlsl_high_s32(ar1, wi[k], hi[k]);
                ai0 = vmlal_s32(ai0, vget_low_s32(wi[k]), vget_low_s32(hr[k]));
                ai1 = vmlal_high_s32(ai1, wi[k], hr[k]);
            }
            let qr = round_shift(vaddvq_s64(vaddq_s64(ar0, ar1)), TAP_SHIFT);
            let qi = round_shift(vaddvq_s64(vaddq_s64(ai0, ai1)), TAP_SHIFT);
            let (er, ei) = (rin[2 * f] as i64, rin[2 * f + 1] as i64);
            let (xr, xi) = (er + qr, ei + qi);
            if xr < i32::MIN as i64 || xr > i32::MAX as i64 || xi < i32::MIN as i64 || xi > i32::MAX as i64 {
                break;
            }
            xout[2 * f] = xr as i16;
            xout[2 * f + 1] = xi as i16;
            if er != 0 || ei != 0 {
                let mr = (mu * sgn(er)) as i32;
                let mi = (mu * sgn(ei)) as i32;
                for k in 0..4 {
                    // signs as -1/0/+1: the (h < 0) mask less the (h > 0) mask
                    let sr = vsubq_s32(vreinterpretq_s32_u32(vcltzq_s32(hr[k])), vreinterpretq_s32_u32(vcgtzq_s32(hr[k])));
                    let si = vsubq_s32(vreinterpretq_s32_u32(vcltzq_s32(hi[k])), vreinterpretq_s32_u32(vcgtzq_s32(hi[k])));
                    // leak: |w| >> 14 with w's sign put back
                    let gr = vshrq_n_s32::<31>(wr[k]);
                    let gi = vshrq_n_s32::<31>(wi[k]);
                    let lr = vsubq_s32(veorq_s32(vshrq_n_s32::<{ LEAK_SHIFT_COMPLEX as i32 }>(vabsq_s32(wr[k])), gr), gr);
                    let li = vsubq_s32(veorq_s32(vshrq_n_s32::<{ LEAK_SHIFT_COMPLEX as i32 }>(vabsq_s32(wi[k])), gi), gi);
                    let nr = vsubq_s32(vmlaq_n_s32(vmlaq_n_s32(wr[k], sr, mr), si, mi), lr);
                    let ni = vsubq_s32(vmlsq_n_s32(vmlaq_n_s32(wi[k], sr, mi), si, mr), li);
                    wr[k] = vmaxq_s32(vminq_s32(nr, lim), nlim);
                    wi[k] = vmaxq_s32(vminq_s32(ni, lim), nlim);
                }
            }
            hr[0] = vextq_s32::<1>(hr[0], hr[1]);
            hr[1] = vextq_s32::<1>(hr[1], hr[2]);
            hr[2] = vextq_s32::<1>(hr[2], hr[3]);
            hr[3] = vextq_s32::<1>(hr[3], vdupq_n_s32(xr as i32));
            hi[0] = vextq_s32::<1>(hi[0], hi[1]);
            hi[1] = vextq_s32::<1>(hi[1], hi[2]);
            hi[2] = vextq_s32::<1>(hi[2], hi[3]);
            hi[3] = vextq_s32::<1>(hi[3], vdupq_n_s32(xi as i32));
            f += 1;
        }
        for k in 0..4 {
            vst1q_s32(st.wr.as_mut_ptr().add(4 * k), wr[k]);
            vst1q_s32(st.wi.as_mut_ptr().add(4 * k), wi[k]);
            vst1q_s32(st.hr.as_mut_ptr().add(4 * k), hr[k]);
            vst1q_s32(st.hi.as_mut_ptr().add(4 * k), hi[k]);
        }
        f
    }
}

#[cfg(target_arch = "x86_64")]
mod avx2 {
    use super::{round_shift, sgn, Cx16, LEAK_SHIFT_COMPLEX, TAP_LIMIT, TAP_SHIFT};
    use std::arch::x86_64::*;

    #[target_feature(enable = "avx2")]
    pub unsafe fn inverse(st: &mut Cx16, rin: &[i32], xout: &mut [i16], frames: usize, mu: i64) -> usize {
        let ld = |p: *const i32| _mm256_loadu_si256(p as *const __m256i);
        let mut hr0 = ld(st.hr.as_ptr());
        let mut hr1 = ld(st.hr.as_ptr().add(8));
        let mut hi0 = ld(st.hi.as_ptr());
        let mut hi1 = ld(st.hi.as_ptr().add(8));
        let mut wr0 = ld(st.wr.as_ptr());
        let mut wr1 = ld(st.wr.as_ptr().add(8));
        let mut wi0 = ld(st.wi.as_ptr());
        let mut wi1 = ld(st.wi.as_ptr().add(8));
        let rot = _mm256_setr_epi32(1, 2, 3, 4, 5, 6, 7, 0);
        let lim = _mm256_set1_epi32(TAP_LIMIT as i32);
        let nlim = _mm256_set1_epi32(-(TAP_LIMIT as i32));
        let mut f = 0;
        while f < frames {
            // even lanes multiply directly, odd ones once shifted down: VPMULDQ reads only each quadword's low half
            let (wr0o, wr1o) = (_mm256_srli_epi64::<32>(wr0), _mm256_srli_epi64::<32>(wr1));
            let (wi0o, wi1o) = (_mm256_srli_epi64::<32>(wi0), _mm256_srli_epi64::<32>(wi1));
            let (hr0o, hr1o) = (_mm256_srli_epi64::<32>(hr0), _mm256_srli_epi64::<32>(hr1));
            let (hi0o, hi1o) = (_mm256_srli_epi64::<32>(hi0), _mm256_srli_epi64::<32>(hi1));
            let mut acc_r = _mm256_add_epi64(
                _mm256_add_epi64(_mm256_mul_epi32(wr0, hr0), _mm256_mul_epi32(wr0o, hr0o)),
                _mm256_add_epi64(_mm256_mul_epi32(wr1, hr1), _mm256_mul_epi32(wr1o, hr1o)),
            );
            acc_r = _mm256_sub_epi64(
                acc_r,
                _mm256_add_epi64(
                    _mm256_add_epi64(_mm256_mul_epi32(wi0, hi0), _mm256_mul_epi32(wi0o, hi0o)),
                    _mm256_add_epi64(_mm256_mul_epi32(wi1, hi1), _mm256_mul_epi32(wi1o, hi1o)),
                ),
            );
            let mut acc_i = _mm256_add_epi64(
                _mm256_add_epi64(_mm256_mul_epi32(wr0, hi0), _mm256_mul_epi32(wr0o, hi0o)),
                _mm256_add_epi64(_mm256_mul_epi32(wr1, hi1), _mm256_mul_epi32(wr1o, hi1o)),
            );
            acc_i = _mm256_add_epi64(
                acc_i,
                _mm256_add_epi64(
                    _mm256_add_epi64(_mm256_mul_epi32(wi0, hr0), _mm256_mul_epi32(wi0o, hr0o)),
                    _mm256_add_epi64(_mm256_mul_epi32(wi1, hr1), _mm256_mul_epi32(wi1o, hr1o)),
                ),
            );
            let s_r = _mm_add_epi64(_mm256_castsi256_si128(acc_r), _mm256_extracti128_si256::<1>(acc_r));
            let s_i = _mm_add_epi64(_mm256_castsi256_si128(acc_i), _mm256_extracti128_si256::<1>(acc_i));
            let sum = _mm_add_epi64(_mm_unpacklo_epi64(s_r, s_i), _mm_unpackhi_epi64(s_r, s_i));
            let qr = round_shift(_mm_cvtsi128_si64(sum), TAP_SHIFT);
            let qi = round_shift(_mm_extract_epi64::<1>(sum), TAP_SHIFT);
            let (er, ei) = (rin[2 * f] as i64, rin[2 * f + 1] as i64);
            let (xr, xi) = (er + qr, ei + qi);
            if xr < i32::MIN as i64 || xr > i32::MAX as i64 || xi < i32::MIN as i64 || xi > i32::MAX as i64 {
                break;
            }
            xout[2 * f] = xr as i16;
            xout[2 * f + 1] = xi as i16;
            if er != 0 || ei != 0 {
                let mr = _mm256_set1_epi32((mu * sgn(er)) as i32);
                let mi = _mm256_set1_epi32((mu * sgn(ei)) as i32);
                // wr += mr sgn(hr) + mi sgn(hi) - leak(wr); wi += mi sgn(hr) - mr sgn(hi) - leak(wi); clamped
                let adapt = |wr: __m256i, wi: __m256i, hr: __m256i, hi: __m256i| -> (__m256i, __m256i) {
                    let lr = _mm256_sign_epi32(_mm256_srli_epi32::<{ LEAK_SHIFT_COMPLEX as i32 }>(_mm256_abs_epi32(wr)), wr);
                    let li = _mm256_sign_epi32(_mm256_srli_epi32::<{ LEAK_SHIFT_COMPLEX as i32 }>(_mm256_abs_epi32(wi)), wi);
                    let nr = _mm256_sub_epi32(_mm256_add_epi32(wr, _mm256_add_epi32(_mm256_sign_epi32(mr, hr), _mm256_sign_epi32(mi, hi))), lr);
                    let ni = _mm256_sub_epi32(_mm256_add_epi32(wi, _mm256_sub_epi32(_mm256_sign_epi32(mi, hr), _mm256_sign_epi32(mr, hi))), li);
                    (_mm256_max_epi32(_mm256_min_epi32(nr, lim), nlim), _mm256_max_epi32(_mm256_min_epi32(ni, lim), nlim))
                };
                (wr0, wi0) = adapt(wr0, wi0, hr0, hi0);
                (wr1, wi1) = adapt(wr1, wi1, hr1, hi1);
            }
            let (r0, r1) = (_mm256_permutevar8x32_epi32(hr0, rot), _mm256_permutevar8x32_epi32(hr1, rot));
            let (i0, i1) = (_mm256_permutevar8x32_epi32(hi0, rot), _mm256_permutevar8x32_epi32(hi1, rot));
            hr0 = _mm256_blend_epi32::<0x80>(r0, r1);
            hi0 = _mm256_blend_epi32::<0x80>(i0, i1);
            hr1 = _mm256_blend_epi32::<0x80>(r1, _mm256_set1_epi32(xr as i32));
            hi1 = _mm256_blend_epi32::<0x80>(i1, _mm256_set1_epi32(xi as i32));
            f += 1;
        }
        let stv = |p: *mut i32, v: __m256i| _mm256_storeu_si256(p as *mut __m256i, v);
        stv(st.wr.as_mut_ptr(), wr0);
        stv(st.wr.as_mut_ptr().add(8), wr1);
        stv(st.wi.as_mut_ptr(), wi0);
        stv(st.wi.as_mut_ptr().add(8), wi1);
        stv(st.hr.as_mut_ptr(), hr0);
        stv(st.hr.as_mut_ptr().add(8), hr1);
        stv(st.hi.as_mut_ptr(), hi0);
        stv(st.hi.as_mut_ptr().add(8), hi1);
        f
    }
}

// ---- the profiles (profiles.go) and the codec (codec.go)

struct Codec {
    complex: bool,
    scaled: bool,
    cx: Vec<ComplexStage>,
    rl: Vec<RealStage>,
    res: Vec<i32>,
}
impl Codec {
    fn new(profile: u8) -> Result<Codec, String> {
        let (complex, scaled, stages): (bool, bool, &[(usize, i64)]) = match profile {
            0 => (true, false, &[(16, 16)]),
            1 => (false, false, &[(8, 16), (8, 16), (4, 32), (2, 32)]),
            2 => (true, true, &[(16, 16)]),
            p => return Err(format!("unknown profile {p}")),
        };
        let mut c = Codec { complex, scaled, cx: Vec::new(), rl: Vec::new(), res: Vec::new() };
        for &(o, m) in stages {
            if complex {
                c.cx.push(ComplexStage::new(o, m));
            } else {
                c.rl.push(RealStage::new(o, m));
            }
        }
        Ok(c)
    }
    fn step(&self) -> usize {
        if self.complex {
            2
        } else {
            1
        }
    }
    fn begin_packet(&mut self, steps: usize) {
        for s in &mut self.cx {
            s.begin_packet(steps);
        }
        for s in &mut self.rl {
            s.begin_packet(steps);
        }
    }
    fn forward(&mut self, a: i64, b: i64) {
        if self.complex {
            let (mut a, mut b) = (a, b);
            for s in &mut self.cx {
                (a, b) = s.forward(a, b);
            }
        } else {
            let mut a = a;
            for s in &mut self.rl {
                a = s.forward(a);
            }
        }
    }
    fn advance_silence(&mut self, count: usize) -> Result<(), String> {
        let st = self.step();
        if count == 0 || count % st != 0 {
            return Err(format!("bad sample count {count}"));
        }
        self.begin_packet(count / st);
        for _ in (0..count).step_by(st) {
            self.forward(0, 0);
        }
        Ok(())
    }
    fn decode(&mut self, body: &[u8], count: usize, escape: bool) -> Result<Vec<i16>, String> {
        let st = self.step();
        if count == 0 || count % st != 0 {
            return Err(format!("bad sample count {count} for a {st}-channel profile"));
        }
        let mut out = vec![0i16; count];
        if escape {
            if body.len() < count * 2 {
                return Err(format!("escape body truncated ({} bytes for {count} samples)", body.len()));
            }
            for (i, o) in out.iter_mut().enumerate() {
                *o = i16::from_le_bytes([body[2 * i], body[2 * i + 1]]);
            }
            self.begin_packet(count / st);
            for i in (0..count).step_by(st) {
                let b = if st == 2 { out[i + 1] as i64 } else { 0 };
                self.forward(out[i] as i64, b);
            }
            return Ok(out);
        }
        self.res.resize(count, 0);
        rice_decode(body, &mut self.res)?;
        self.begin_packet(count / st);
        if self.complex {
            // the IQ profiles' one order-16 stage: through the SIMD kernel, as far as it goes (all of it, but for a
            // corrupt stream), then frame by frame
            let mut start = 0;
            if self.cx.len() == 1 {
                start = self.cx[0].inverse_simd(&self.res, &mut out);
            }
            for i in (start..count).step_by(2) {
                let (mut a, mut b) = (self.res[i] as i64, self.res[i + 1] as i64);
                for s in self.cx.iter_mut().rev() {
                    (a, b) = s.inverse(a, b);
                }
                out[i] = a as i16;
                out[i + 1] = b as i16;
            }
        } else {
            for i in 0..count {
                let mut a = self.res[i] as i64;
                for s in self.rl.iter_mut().rev() {
                    a = s.inverse(a);
                }
                out[i] = a as i16;
            }
        }
        Ok(out)
    }
}

/// Rice-coded residuals (rice.go): the parameter k (one byte), then per value a unary quotient (ones ended by a zero)
/// and k remainder bits, least significant bit first, of the zigzag-coded value.
fn rice_decode(src: &[u8], out: &mut [i32]) -> Result<(), String> {
    let Some((&k, src)) = src.split_first() else { return Err("rice: empty bitstream".into()) };
    let k = k as u32;
    if k > 30 {
        return Err(format!("rice: invalid k {k}"));
    }
    let mut acc: u64 = 0;
    let mut nbits: u32 = 0;
    let mut i = 0usize;
    let refill = |acc: &mut u64, nbits: &mut u32, i: &mut usize| {
        while *nbits <= 56 && *i < src.len() {
            *acc |= (src[*i] as u64) << *nbits;
            *i += 1;
            *nbits += 8;
        }
    };
    refill(&mut acc, &mut nbits, &mut i);
    let mask = (1u64 << k) - 1;
    for (j, o) in out.iter_mut().enumerate() {
        if nbits < 48 {
            refill(&mut acc, &mut nbits, &mut i);
        }
        let mut q: u32 = 0;
        loop {
            let c = (!acc).trailing_zeros();
            if c < nbits {
                q = q.wrapping_add(c);
                // (a shift by the whole width is zero, as in Go: Rust's >> would mask it to a shift by nothing)
                acc = acc.checked_shr(c + 1).unwrap_or(0);
                nbits -= c + 1;
                break;
            }
            if i >= src.len() {
                return Err(format!("rice: truncated at value {j}"));
            }
            q = q.wrapping_add(nbits);
            acc = 0;
            nbits = 0;
            refill(&mut acc, &mut nbits, &mut i);
        }
        if nbits < k {
            refill(&mut acc, &mut nbits, &mut i);
        }
        if nbits < k {
            return Err(format!("rice: truncated remainder at value {j}"));
        }
        let u = q.wrapping_shl(k) | (acc & mask) as u32;
        acc = acc.checked_shr(k).unwrap_or(0);
        nbits -= k;
        *o = (u >> 1) as i32 ^ -((u & 1) as i32);
    }
    Ok(())
}

/// One stream's decoder: every packet, in order, from the first.
pub struct StreamDecoder {
    header: HeaderDecoder,
    codec: Option<Codec>,
    profile: u8,
}
impl Default for StreamDecoder {
    fn default() -> Self {
        Self::new()
    }
}
impl StreamDecoder {
    pub fn new() -> Self {
        StreamDecoder { header: HeaderDecoder::new(), codec: None, profile: 0xff }
    }
    pub fn decode(&mut self, pkt: &[u8]) -> Result<(Header, Vec<i16>), String> {
        let (h, mut off) = self.header.decode(pkt)?;
        if self.codec.is_none() || h.profile != self.profile {
            self.codec = Some(Codec::new(h.profile)?);
            self.profile = h.profile;
        }
        let codec = self.codec.as_mut().unwrap();
        if h.silent {
            if pkt.len() != off {
                return Err(format!("silent packet carries {} bytes of body", pkt.len() - off));
            }
            codec.advance_silence(h.sample_count)?;
            return Ok((h, vec![0; h.sample_count]));
        }
        let mut shift = 0u32;
        if codec.scaled {
            if pkt.len() <= off {
                return Err("scaled packet carries no shift byte".into());
            }
            shift = pkt[off] as u32;
            if shift > MAX_SHIFT {
                return Err(format!("shift {shift} out of range"));
            }
            off += 1;
        }
        let mut s = codec.decode(&pkt[off..], h.sample_count, h.escape)?;
        if shift > 0 {
            for v in s.iter_mut() {
                *v = ((*v as i32) << shift).clamp(-32768, 32767) as i16;
            }
        }
        Ok((h, s))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    /// ubersdr-iq's conformance vectors: UIQ_TESTDATA, or ubersdr-iq checked out beside this repository.
    fn testdata() -> Option<PathBuf> {
        if let Some(p) = std::env::var_os("UIQ_TESTDATA") {
            return Some(PathBuf::from(p));
        }
        let p = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../../../ubersdr-iq/testdata");
        p.is_dir().then_some(p)
    }

    #[test]
    fn conformance_vectors_decode_exactly() {
        for simd in [true, false] {
            set_simd(simd);
            eprintln!("-- {}", if simd { simd_name() } else { "scalar" });
            conformance();
        }
        set_simd(true);
    }

    /// Decoding speed on the 384 kHz vector (cargo test --release -- --ignored --nocapture speed).
    #[test]
    #[ignore]
    fn speed() {
        let Some(dir) = testdata() else { return };
        let uiq = std::fs::read(dir.join("iq-384k.uiq")).unwrap();
        let mut pkts = Vec::new();
        let mut off = 0;
        while off < uiq.len() {
            let len = u32::from_le_bytes(uiq[off..off + 4].try_into().unwrap()) as usize;
            pkts.push(uiq[off + 4..off + 4 + len].to_vec());
            off += 4 + len;
        }
        for simd in [false, true] {
            set_simd(simd);
            let t = std::time::Instant::now();
            let reps = 200;
            let mut samples = 0usize;
            for _ in 0..reps {
                let mut d = StreamDecoder::new();
                for p in &pkts {
                    samples += d.decode(p).unwrap().1.len();
                }
            }
            let s = t.elapsed().as_secs_f64();
            let frames_per_s = samples as f64 / 2.0 / s;
            eprintln!("{:7}: {:.1} M I/Q frames/s = {:.0}x real time at 384 kS/s", if simd { simd_name() } else { "scalar" }, frames_per_s / 1e6, frames_per_s / 384e3);
        }
        set_simd(true);
    }

    fn conformance() {
        let Some(dir) = testdata() else {
            eprintln!("ubersdr-iq's testdata not found (set UIQ_TESTDATA): skipped");
            return;
        };
        let mut n = 0;
        for name in ["audio-cw-12k", "audio-usb-12k", "iq-12k", "iq-384k", "iq-384k-mw", "rice-63", "edge-cases", "iq-scaled"] {
            let uiq = std::fs::read(dir.join(format!("{name}.uiq"))).unwrap();
            let pcm = std::fs::read(dir.join(format!("{name}.pcm"))).unwrap();
            let want: Vec<i16> = pcm.chunks_exact(2).map(|b| i16::from_le_bytes([b[0], b[1]])).collect();
            let mut d = StreamDecoder::new();
            let mut got: Vec<i16> = Vec::new();
            let mut off = 0;
            let mut packets = 0;
            while off < uiq.len() {
                let len = u32::from_le_bytes(uiq[off..off + 4].try_into().unwrap()) as usize;
                let pkt = &uiq[off + 4..off + 4 + len];
                off += 4 + len;
                let (_, s) = d.decode(pkt).unwrap_or_else(|e| panic!("{name}: packet {packets}: {e}"));
                got.extend(s);
                packets += 1;
            }
            assert_eq!(got.len(), want.len(), "{name}: sample count");
            let first_diff = got.iter().zip(&want).position(|(a, b)| a != b);
            assert!(first_diff.is_none(), "{name}: differs from sample {}", first_diff.unwrap());
            eprintln!("{name}: {packets} packets, {} samples: exact", got.len());
            n += 1;
        }
        assert_eq!(n, 8);
    }

    #[test]
    fn varints_as_go() {
        assert_eq!(uvarint(&[0x96, 0x01]), Some((150, 2)));
        assert_eq!(varint(&[0x03]), Some((-2, 1)));
        assert_eq!(varint(&[0x04]), Some((2, 1)));
        assert_eq!(uvarint(&[0x80]), None);
    }
}
