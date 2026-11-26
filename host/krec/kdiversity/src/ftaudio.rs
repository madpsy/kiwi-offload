//! A dial's audio for the FT8 / FT4 / WSPR decoders as ubersdr-skimmer makes it (its src/ft8_audio.cpp, ported):
//! 12 kS/s, flat from the dial to `width` above it, from IQ at any multiple of 12 kS/s. The passband's middle shifted
//! to 0; a short filter down to 12 kS/s (cut at 6 kHz, 10 taps a decimation: ~69 dB down where anything would fold
//! onto the band); a sharp one there (321 taps, +-(width / 2 + 100 Hz) at -6 dB); shifted up by width / 2 and its real
//! part taken. Levels: RMS about 1000 in 16 bits, followed over 5 s, then rounded to 16 bits as jt9 reads them.
//!
//! krec's way (kweb's USB demodulator at 24 kS/s in 16 bits, then halved) is a general receiver's; this is the one the
//! skimmer's decoders are fed, so decodes compare like with like.

use rustfft::num_complex::Complex32 as C32;

pub const OUT_RATE: f64 = 12_000.0;
const EDGE_HZ: f64 = 100.0;
const LEVEL_RMS: f64 = 1000.0;
const LEVEL_S: f64 = 5.0;

/// A Blackman-windowed sinc low-pass, cut at fc (of the rate), unity at DC.
fn lowpass(n: usize, fc: f64) -> Vec<f32> {
    let pi = std::f64::consts::PI;
    let mut taps = Vec::with_capacity(n);
    let mut sum = 0.0;
    for i in 0..n {
        let m = i as f64 - (n - 1) as f64 / 2.0;
        let sinc = if m == 0.0 { 2.0 * fc } else { (2.0 * pi * fc * m).sin() / (pi * m) };
        let w = 0.42 - 0.5 * (2.0 * pi * i as f64 / (n - 1) as f64).cos() + 0.08 * (4.0 * pi * i as f64 / (n - 1) as f64).cos();
        taps.push(sinc * w);
        sum += sinc * w;
    }
    taps.into_iter().map(|t| (t / sum) as f32).collect()
}

struct Fir {
    taps: Vec<f32>,
    /// A doubled ring: the newest len samples always contiguous.
    hist: Vec<C32>,
    at: usize,
    decim: usize,
    phase: usize,
}
impl Fir {
    fn new(taps: Vec<f32>, decim: usize) -> Fir {
        let n = taps.len();
        Fir { taps, hist: vec![C32::new(0.0, 0.0); 2 * n], at: 0, decim, phase: 0 }
    }
    fn push(&mut self, x: C32) -> Option<C32> {
        let len = self.taps.len();
        self.hist[self.at] = x;
        self.hist[self.at + len] = x;
        self.at = (self.at + 1) % len;
        self.phase += 1;
        if self.phase < self.decim {
            return None;
        }
        self.phase = 0;
        let h = &self.hist[self.at..self.at + len];
        let mut acc = C32::new(0.0, 0.0);
        for (x, &t) in h.iter().zip(&self.taps) {
            acc += x * t;
        }
        Some(acc)
    }
}

pub struct FtAudio {
    decim: usize,
    first: Fir,
    second: Fir,
    lo: C32,
    lo_step: C32,
    up: C32,
    up_step: C32,
    turns: u32,
    ms: f64,
    /// Input samples taken, and the delay from an input sample to the audio sample standing for it (input samples).
    taken: u64,
    delay_in: f64,
}

impl FtAudio {
    /// Whether IQ at `rate` can be made into the audio (a whole multiple of 12 kS/s).
    pub fn supports(rate: f64) -> bool {
        let d = (rate / OUT_RATE).round();
        d >= 1.0 && (rate - d * OUT_RATE).abs() < 1e-6 * rate
    }

    /// `offset_hz`: the dial from the IQ's centre; `width`: the audio kept (3200 Hz for FT8 / FT4, 2400 WSPR).
    pub fn new(rate: f64, offset_hz: f64, width: f64) -> FtAudio {
        let decim = (rate / OUT_RATE).round().max(1.0) as usize;
        let n1 = 10 * decim + 1;
        let tau = std::f64::consts::TAU;
        let (lo_step, up_step) = (-tau * (offset_hz + width / 2.0) / rate, tau * (width / 2.0) / OUT_RATE);
        FtAudio {
            decim,
            first: Fir::new(lowpass(n1, 6000.0 / rate), decim),
            second: Fir::new(lowpass(321, (width / 2.0 + EDGE_HZ) / OUT_RATE), 1),
            lo: C32::new(1.0, 0.0),
            lo_step: C32::new(lo_step.cos() as f32, lo_step.sin() as f32),
            up: C32::new(1.0, 0.0),
            up_step: C32::new(up_step.cos() as f32, up_step.sin() as f32),
            turns: 0,
            ms: 0.0,
            taken: 0,
            // (the first filter's half-length at the input's rate; the second's, 160 samples at 12 kS/s)
            delay_in: (n1 - 1) as f64 / 2.0 + 160.0 * decim as f64,
        }
    }

    /// IQ in (full scale +-1); the audio out appended (16-bit units, as the decoders read them). Returns the input
    /// sample (counted from the first ever pushed, fractional) the first appended sample stands for, if any.
    pub fn push(&mut self, iq: &[C32], out: &mut Vec<f32>) -> Option<f64> {
        let mut raw = Vec::with_capacity(iq.len() / self.decim + 1);
        let first = self.push_raw(iq, &mut raw);
        let follow = 1.0 / (LEVEL_S * OUT_RATE);
        for v in raw {
            let v = v as f64;
            self.ms += follow * (v * v - self.ms);
            let g = if self.ms > 0.0 { LEVEL_RMS / self.ms.sqrt() } else { 1.0 };
            out.push((v * g).clamp(-32767.0, 32767.0).trunc() as f32);
        }
        first
    }

    /// As `push`, before the level.
    fn push_raw(&mut self, iq: &[C32], out: &mut Vec<f32>) -> Option<f64> {
        let mut first = None;
        for &s in iq {
            let x = s * self.lo;
            self.lo *= self.lo_step;
            self.turns = self.turns.wrapping_add(1);
            if self.turns & 1023 == 0 {
                // (the phasors kept at unit length)
                self.lo /= self.lo.norm();
                self.up /= self.up.norm();
            }
            let idx = self.taken;
            self.taken += 1;
            let Some(y) = self.first.push(x) else { continue };
            let Some(z) = self.second.push(y) else { continue };
            let v = (z * self.up).re;
            self.up *= self.up_step;
            if first.is_none() {
                first = Some(idx as f64 - self.delay_in);
            }
            out.push(v);
        }
        first
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A tone at dial + 1500 Hz comes out at 1500 Hz, at the level, on time: an IQ pulse's audio peaks where its
    /// input sample says.
    #[test]
    fn tone_and_timing() {
        let rate = 48_000.0;
        let off = -2000.0; // (the dial 2 kHz below the IQ's centre)
        let mut a = FtAudio::new(rate, off, 3200.0);
        let f = off + 1500.0;
        let n = (rate * 40.0) as usize; // (the level follower settled: a few of its 5 s)
        let iq: Vec<C32> = (0..n).map(|i| {
            let p = std::f64::consts::TAU * f * i as f64 / rate;
            C32::new(p.cos() as f32, p.sin() as f32) * 0.01
        }).collect();
        let mut out = Vec::new();
        a.push(&iq, &mut out);
        // the tone's frequency: zero crossings over the last 5 s
        let tail = &out[out.len() - 60_000..];
        let zc = tail.windows(2).filter(|w| (w[0] < 0.0) != (w[1] < 0.0)).count();
        let hz = zc as f64 / 2.0 / 5.0;
        assert!((hz - 1500.0).abs() < 2.0, "{hz} Hz");
        let rms = (tail.iter().map(|x| (*x as f64).powi(2)).sum::<f64>() / tail.len() as f64).sqrt();
        assert!((rms - 1000.0).abs() < 50.0, "rms {rms}");

        // timing: a 1 ms burst of the tone at input sample 240,000 (5 s): its raw audio's envelope peaks there
        let mut b = FtAudio::new(rate, off, 3200.0);
        let iq: Vec<C32> = (0..n).map(|i| if (240_000..240_048).contains(&i) { iq[i] } else { C32::new(0.0, 0.0) }).collect();
        let mut out = Vec::new();
        let mut first = None;
        for ch in iq.chunks(4800) {
            let f = b.push_raw(ch, &mut out);
            if first.is_none() {
                first = f;
            }
        }
        // (the envelope: |x| smoothed over a cycle of 1500 Hz, 8 samples)
        let env: Vec<f32> = (0..out.len()).map(|k| out[k.saturating_sub(4)..(k + 4).min(out.len())].iter().map(|x| x.abs()).sum()).collect();
        let peak = env.iter().enumerate().max_by(|a, b| a.1.total_cmp(b.1)).unwrap().0;
        let t_in = first.unwrap() + peak as f64 * 4.0;
        assert!((t_in - 240_024.0).abs() < 4.0 * 3.0, "the burst at input {t_in:.0}, expected 240024");
    }
}
