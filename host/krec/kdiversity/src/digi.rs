//! The decoders' combiner: for decoding a band of digital signals (FT8, FT4, WSPR), where many stations from many
//! directions share the passband, each reaching A and B in its own proportion.
//!
//! Null and Peak set one weight per ~100 Hz band, right for one signal at a time; in a band of FT8 signals each band
//! holds several, and one weight adds one of them in phase and the rest at whatever phase they have: weak ones partly
//! cancel. Here each signal gets its own weight: covariances in bins a few Hz apart, averaged over about a second (a
//! station's transmission is 12.6 s; the next cycle brings others) and over the bins either side.
//!
//! A stream has one receiver as its reference, taken as it is, and the other added in: Y = R + r O per bin, with r the
//! maximum-SNR combination's ratio (from the largest generalized eigenvector of the noise covariance R_n and the bin's
//! covariance R_x: R_n^-1 h), so a signal both receivers have comes out with the SNRs added (+3 dB at equal). r is
//! trusted only as far as it can be measured: the bin's best SNR from -5 to 0 dB, A and B alike from 5 to 20 %, one
//! signal in the bin (the second eigenvalue at the noise); elsewhere r goes to 0 and the reference stands alone.
//!
//! Decoding runs one stream with A as reference and one with B, beside A and B themselves; their decodes together are
//! what A + B decoded. Measured on 250 s of 40 m FT8 from two receivers 10 m apart (16 cycles): A 763, B 773, the two
//! lists together 856, all four together 871 (+98 on the better receiver, +15 on A's and B's lists together).
//!
//! What didn't work, and why (`kdiversity digitest` replays a recording to try such things):
//! - Choosing the reference bin by bin (whichever receiver is stronger there, or the maximum-SNR weight turned to the
//!   stronger): the weights must be a short filter (below), which smooths them across bins, and where the choice
//!   changes inside a signal its A and B parts are added at whatever phase lies between them. -3 dB and 120-160 fewer
//!   decodes than the better receiver. One reference for every bin has no such seam.
//! - The weights applied in windowed, overlapped frames without limiting the filter: a weight jumping from bin to bin is
//!   a filter as long as the frame (0.34 s), wrapped round in time, smearing each 0.16 s symbol into its neighbours.
//!   The weights are made a filter no longer than +-25 ms (FT8: each signal's 50 Hz still gets its own) and applied by
//!   overlap-save, exact.
//!
//! R_n comes from the passband's quietest bins (each receiver's lowest quarter). Each bin's output is scaled to the
//! reference's noise (an even floor, so the decoders' SNRs are comparable with the receivers' own). Each frame's
//! filter is faded into the next over its output. Outputs carry their input's tick, as the listening combiner's do.

use rustfft::num_complex::Complex;
use rustfft::{Fft, FftPlanner};
use std::sync::Arc;

type C32 = Complex<f32>;
type C64 = Complex<f64>;

/// How the combiner is set for a mode.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tuning {
    /// The bins' width (Hz), the covariances' averaging (s) and the bins either side averaged in.
    pub bin_hz: f64,
    pub tau_s: f64,
    pub smooth: usize,
    /// The filter's half-length (s): how sharply the weights can change with frequency (about 1 / (2 taps_s) Hz).
    pub taps_s: f64,
    /// A bin is left to the reference when neither receiver's SNR there reaches this (linear).
    pub quiet: f64,
    /// How often the weights are made again: a fraction of the most a frame can give (n - 2 l samples).
    pub step: f64,
    /// Trust: none below coherence `coh_lo`, full from `coh_lo + coh_span`; the other receiver's weight at most `cap`.
    pub coh_lo: f64,
    pub coh_span: f64,
    /// Trust by the bin's best SNR: none below `snr_lo` (linear), full from 3.16x it (5 dB more).
    pub snr_lo: f64,
    pub cap: f64,
    /// Single: B's weight where only B has a signal, and how much stronger (dB) B must be there for it to be taken
    /// fully (none at 3 dB, all from this).
    pub b_only: f64,
    pub b_only_db: f64,
    pub policy: Policy,
}

/// The stream's reference.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Policy {
    /// A with B added in.
    RefA,
    /// B with A added in.
    RefB,
    /// A as it is (a check of the chain: decodes as A does).
    PassA,
    /// One stream for both receivers: A with B added in where both have a signal (as RefA), and B taken where only B
    /// has one (A has nothing there to cancel: B on a fixed phase, smooth across its signal).
    Single,
}

impl Tuning {
    pub fn for_mode(m: crate::decode::DMode) -> Tuning {
        use crate::decode::DMode;
        let t = Tuning { bin_hz: 3.0, tau_s: 1.0, smooth: 4, taps_s: 0.025, quiet: 0.25, step: 0.25, coh_lo: 0.05, coh_span: 0.15, snr_lo: 0.316, cap: 1.0, b_only: 4.0, b_only_db: 7.0, policy: Policy::RefA };
        match m {
            // FT8: tones 6.25 Hz apart, 50 Hz in all; 12.6 s transmissions
            DMode::Ft8 => t,
            // FT4: tones 20.8 Hz apart, 83 Hz in all; 4.5 s transmissions
            DMode::Ft4 => Tuning { bin_hz: 6.0, tau_s: 0.5, taps_s: 0.012, ..t },
            // WSPR: tones 1.46 Hz apart, 6 Hz in all; 110 s transmissions, drifting slowly
            DMode::Wspr => Tuning { bin_hz: 0.75, tau_s: 4.0, smooth: 2, taps_s: 0.15, ..t },
        }
    }
}

/// What the combiner did lately (for the window): the share of the passband's bins with the other receiver added in
/// fully, not at all, partly; and the mean SNR gain its weights predict over the reference where they add (dB).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DigiStats {
    pub combined: f32,
    pub chosen: f32,
    pub blended: f32,
    pub gain_db: f32,
}

pub struct DigiComb {
    n: usize,
    /// The filter's half-length (samples), and the samples a frame gives out.
    l: usize,
    hop: usize,
    /// The analysis window (Hann: for the covariances only) and the taps' taper.
    win: Vec<f32>,
    taper: Vec<f32>,
    fwd: Arc<dyn Fft<f32>>,
    inv: Arc<dyn Fft<f32>>,
    /// The frame being gathered (n samples once full): A, B, ticks.
    ba: Vec<C32>,
    bb: Vec<C32>,
    bt: Vec<f64>,
    /// Per bin, averaged: |A|^2, |B|^2, A B*.
    saa: Vec<f64>,
    sbb: Vec<f64>,
    sab: Vec<C64>,
    lambda: f64,
    t: Tuning,
    /// The last frame's filters (faded from).
    prev: Option<(Vec<C32>, Vec<C32>)>,
    /// The passband's bins (the decoder's audio, as offsets from the slice's centre), in order of frequency.
    band: Vec<usize>,
    frames: u64,
    pub stats: DigiStats,
}

impl DigiComb {
    /// For a slice at `fs`, the decoder's audio from `lo_hz` to `hi_hz` off the slice's centre.
    pub fn new(fs: f64, lo_hz: f64, hi_hz: f64, t: Tuning) -> DigiComb {
        let n = 1usize << ((fs / t.bin_hz).log2().ceil() as u32).clamp(8, 20);
        let l = ((t.taps_s * fs).round() as usize).clamp(2, n / 4);
        let hop = (((n - 2 * l) as f64 * t.step.clamp(0.05, 1.0)) as usize).max(1);
        let win: Vec<f32> = (0..n).map(|i| (0.5 - 0.5 * (std::f64::consts::TAU * (i as f64 + 0.5) / n as f64).cos()) as f32).collect();
        // (a Hann taper over the taps' -l..l, 1 at 0)
        let taper: Vec<f32> = (0..=l).map(|m| (0.5 + 0.5 * (std::f64::consts::PI * m as f64 / (l + 1) as f64).cos()) as f32).collect();
        let mut pl = FftPlanner::<f32>::new();
        let df = fs / n as f64;
        let margin = (t.smooth + 2) as f64 * df;
        let fk = |k: usize| if k < n / 2 { k as f64 * df } else { (k as f64 - n as f64) * df };
        // (in order of frequency: the smoothing's neighbours are the bins either side, through 0 Hz)
        let mut band: Vec<usize> = (0..n).filter(|&k| fk(k) >= lo_hz - margin && fk(k) <= hi_hz + margin).collect();
        band.sort_by(|&x, &y| fk(x).total_cmp(&fk(y)));
        DigiComb {
            n,
            l,
            hop,
            win,
            taper,
            fwd: pl.plan_fft_forward(n),
            inv: pl.plan_fft_inverse(n),
            // (l samples of padding first: the first frame's output starts at the first real sample)
            ba: vec![C32::new(0.0, 0.0); l],
            bb: vec![C32::new(0.0, 0.0); l],
            bt: vec![f64::NAN; l],
            saa: vec![0.0; n],
            sbb: vec![0.0; n],
            sab: vec![C64::new(0.0, 0.0); n],
            // (the covariances are updated once a frame: every hop samples)
            lambda: (-(hop as f64) / (fs * t.tau_s)).exp(),
            t,
            prev: None,
            band,
            frames: 0,
            stats: DigiStats::default(),
        }
    }

    /// The delay from input to output (samples): a frame less the filter's half-length.
    #[cfg_attr(not(test), allow(dead_code))]
    pub fn delay(&self) -> usize {
        self.n - self.l
    }

    /// One sample of A and B' and its tick; each finished frame's outputs (Y and its tick) go to `out`.
    pub fn push(&mut self, a: C32, b: C32, t: f64, out: &mut dyn FnMut(C32, f64)) {
        self.ba.push(a);
        self.bb.push(b);
        self.bt.push(t);
        if self.ba.len() < self.n {
            return;
        }
        // overlap-save: of the frame's circular convolution, samples l..n-l are the true (linear) one; this frame
        // gives the first hop of them
        let y = self.frame();
        for i in self.l..self.l + self.hop {
            out(y[i], self.bt[i]);
        }
        self.ba.drain(..self.hop);
        self.bb.drain(..self.hop);
        self.bt.drain(..self.hop);
    }

    fn frame(&mut self) -> Vec<C32> {
        let n = self.n;
        // the covariances from the frame windowed (no leakage from strong signals into quiet bins)
        let mut fa: Vec<C32> = self.ba.iter().zip(&self.win).map(|(x, w)| x * w).collect();
        let mut fb: Vec<C32> = self.bb.iter().zip(&self.win).map(|(x, w)| x * w).collect();
        self.fwd.process(&mut fa);
        self.fwd.process(&mut fb);
        // (the first frame sets them: no slow start from zero)
        let l = if self.frames == 0 { 0.0 } else { self.lambda };
        self.frames += 1;
        for &k in &self.band {
            let (a, b) = (C64::new(fa[k].re as f64, fa[k].im as f64), C64::new(fb[k].re as f64, fb[k].im as f64));
            self.saa[k] = l * self.saa[k] + (1.0 - l) * a.norm_sqr();
            self.sbb[k] = l * self.sbb[k] + (1.0 - l) * b.norm_sqr();
            self.sab[k] = l * self.sab[k] + (1.0 - l) * a * b.conj();
        }
        // the noise: each receiver's quietest quarter of the passband, and A x B over the bins quiet in both
        let pct = |v: &mut Vec<f64>, q: f64| -> f64 {
            v.sort_by(|x, y| x.total_cmp(y));
            v.get(((v.len() as f64 * q) as usize).min(v.len().saturating_sub(1))).copied().unwrap_or(0.0)
        };
        let mut va: Vec<f64> = self.band.iter().map(|&k| self.saa[k]).collect();
        let mut vb: Vec<f64> = self.band.iter().map(|&k| self.sbb[k]).collect();
        let (na, nb) = (pct(&mut va, 0.25), pct(&mut vb, 0.25));
        let (qa, qb) = (pct(&mut va, 0.35), pct(&mut vb, 0.35));
        let (mut nab, mut cnt) = (C64::new(0.0, 0.0), 0usize);
        for &k in &self.band {
            if self.saa[k] <= qa && self.sbb[k] <= qb {
                nab += self.sab[k];
                cnt += 1;
            }
        }
        let mut nab = if cnt > 0 { nab / cnt as f64 } else { C64::new(0.0, 0.0) };
        // (kept a proper covariance: |nab|^2 < 0.9 na nb)
        let lim = (0.9 * na * nb).sqrt();
        if nab.norm() > lim {
            nab *= lim / nab.norm();
        }
        // the weights, bin by bin: the reference 1, the other r (outside the passband, the reference as it is)
        let ref_b = self.t.policy == Policy::RefB;
        let mut ha = vec![C32::new(if ref_b { 0.0 } else { 1.0 }, 0.0); n];
        let mut hb = vec![C32::new(if ref_b { 1.0 } else { 0.0 }, 0.0); n];
        let (mut n_comb, mut n_none, mut n_part, mut gsum, mut gn) = (0usize, 0usize, 0usize, 0.0f64, 0usize);
        let usable = na > 1e-30 && nb > 1e-30 && self.t.policy != Policy::PassA;
        let len = self.band.len();
        for (bi, &k) in self.band.iter().enumerate() {
            if !usable {
                break;
            }
            // the bin with its neighbours
            let (lo, hi) = (bi.saturating_sub(self.t.smooth), (bi + self.t.smooth).min(len - 1));
            let (mut xa, mut xb, mut xab) = (0.0, 0.0, C64::new(0.0, 0.0));
            for &j in &self.band[lo..=hi] {
                xa += self.saa[j];
                xb += self.sbb[j];
                xab += self.sab[j];
            }
            let m = (hi - lo + 1) as f64;
            let (r, g, gain) = ref_weight(xa / m, xb / m, xab / m, na, nb, nab, ref_b, &self.t, self.t.policy == Policy::Single);
            if g >= 1.0 {
                n_comb += 1;
            } else if g <= 0.0 {
                n_none += 1;
            } else {
                n_part += 1;
            }
            if let Some(x) = gain {
                gsum += x;
                gn += 1;
            }
            // R + r O, scaled to the reference's noise (an even floor: the decoders measure SNR against it). Its noise
            // with ha, hb: |ha|^2 na + |hb|^2 nb + 2 Re(ha conj(hb) nab)
            let (h_a, h_b) = if ref_b { (r, C64::new(1.0, 0.0)) } else { (C64::new(1.0, 0.0), r) };
            let pn = h_a.norm_sqr() * na + h_b.norm_sqr() * nb + 2.0 * (h_a * h_b.conj() * nab).re;
            let sc = if pn > 0.0 { ((if ref_b { nb } else { na }) / pn).sqrt() } else { 1.0 };
            ha[k] = C32::new((h_a.re * sc) as f32, (h_a.im * sc) as f32);
            hb[k] = C32::new((h_b.re * sc) as f32, (h_b.im * sc) as f32);
        }
        if usable && len > 0 {
            let s = len as f32;
            self.stats = DigiStats { combined: n_comb as f32 / s, chosen: n_none as f32 / s, blended: n_part as f32 / s, gain_db: if gn > 0 { (gsum / gn as f64) as f32 } else { 0.0 } };
        }
        // the weights as filters no longer than -l..l (tapered): smooth enough in frequency that the overlap-save
        // is exact; a weight jumping from bin to bin would be a filter as long as the frame
        for h in [&mut ha, &mut hb] {
            self.inv.process(h);
            let sc = 1.0 / n as f32;
            for (m, x) in h.iter_mut().enumerate() {
                let d = m.min(n - m);
                *x = if d <= self.l { *x * self.taper[d] * sc } else { C32::new(0.0, 0.0) };
            }
            self.fwd.process(h);
        }
        // the frame as it is (no window) through them, and through the last frame's (faded from those to these)
        let mut xa: Vec<C32> = self.ba.clone();
        let mut xb: Vec<C32> = self.bb.clone();
        self.fwd.process(&mut xa);
        self.fwd.process(&mut xb);
        let through = |ha: &[C32], hb: &[C32], inv: &Arc<dyn Fft<f32>>| -> Vec<C32> {
            let mut y: Vec<C32> = (0..n).map(|k| xa[k] * ha[k] + xb[k] * hb[k]).collect();
            inv.process(&mut y);
            let sc = 1.0 / n as f32;
            y.iter_mut().for_each(|x| *x *= sc);
            y
        };
        let mut y = through(&ha, &hb, &self.inv);
        if let Some((pa, pb)) = &self.prev {
            let yo = through(pa, pb, &self.inv);
            for i in 0..self.hop {
                let r = (i as f32 + 0.5) / self.hop as f32;
                y[self.l + i] = yo[self.l + i] * (1.0 - r) + y[self.l + i] * r;
            }
        }
        self.prev = Some((ha, hb));
        y
    }
}

/// The other receiver's coefficient r (Y = R + r O) for a bin with covariance (xa, xb, xab = E[A B*]) and noise
/// (na, nb, nab): the maximum-SNR combination's ratio, scaled by how far it can be trusted (g, 0 to 1), at most
/// `cap`. With the SNR gain it gives over the reference alone (dB).
fn ref_weight(xa: f64, xb: f64, xab: C64, na: f64, nb: f64, nab: C64, ref_b: bool, t: &Tuning, single: bool) -> (C64, f64, Option<f64>) {
    let zero = C64::new(0.0, 0.0);
    let det_n = na * nb - nab.norm_sqr();
    if !(det_n > 0.0) {
        return (zero, 0.0, None);
    }
    // M = R_n^-1 R_x: its eigenvalues (real, positive) are the SNRs + 1 of the best and worst combinations
    let (rn00, rn01, rn10, rn11) = (nb / det_n, -nab / det_n, -nab.conj() / det_n, na / det_n);
    let (x00, x01, x10, x11) = (C64::new(xa, 0.0), xab, xab.conj(), C64::new(xb, 0.0));
    let m00 = rn00 * x00 + rn01 * x10;
    let m01 = rn00 * x01 + rn01 * x11;
    let m10 = rn10 * x00 + rn11 * x10;
    let m11 = rn10 * x01 + rn11 * x11;
    let tr = (m00 + m11).re;
    let det = (m00 * m11 - m01 * m10).re;
    let disc = (tr * tr / 4.0 - det).max(0.0).sqrt();
    let (mu1, mu2) = (tr / 2.0 + disc, tr / 2.0 - disc);
    let snr_best = mu1 - 1.0;
    let (snr_a, snr_b) = ((xa / na - 1.0).max(0.0), (xb / nb - 1.0).max(0.0));
    let snr_r = if ref_b { snr_b } else { snr_a };
    // nothing there, or two signals (one weight can't serve both): the reference alone
    if snr_a.max(snr_b) < t.quiet || mu2 - 1.0 > 0.5 {
        return (zero, 0.0, None);
    }
    // the best combination, Y = conj(v0) A + conj(v1) B: (M - mu1) v = 0
    let v = {
        let v1 = (m01, C64::new(mu1, 0.0) - m00);
        let v2 = (C64::new(mu1, 0.0) - m11, m10);
        if v1.0.norm_sqr() + v1.1.norm_sqr() >= v2.0.norm_sqr() + v2.1.norm_sqr() { v1 } else { v2 }
    };
    // as R + r O: r = conj(v_o / v_r)
    let (vr, vo) = if ref_b { (v.1, v.0) } else { (v.0, v.1) };
    if vr.norm() == 0.0 {
        return (zero, 0.0, None);
    }
    let mut r = (vo / vr).conj();
    if r.norm() > t.cap {
        r *= t.cap / r.norm();
    }
    let coh = (xab.norm_sqr() / (xa * xb).max(1e-300)).clamp(0.0, 1.0);
    let g = ((snr_best - t.snr_lo) / (2.16 * t.snr_lo)).clamp(0.0, 1.0) * ((coh - t.coh_lo) / t.coh_span).clamp(0.0, 1.0);
    let gain = (snr_best > 0.0 && snr_r > 0.0 && g > 0.0).then(|| 10.0 * (snr_best / snr_r).log10() * g);
    if single {
        // where only B has the signal (B clearly the stronger, too little alike to turn it): B taken, on a fixed phase
        let db = 10.0 * (snr_b.max(1e-6) / snr_a.max(1e-3)).log10();
        let h = ((db - 3.0) / (t.b_only_db - 3.0)).clamp(0.0, 1.0);
        let rb = r * g + C64::new(t.b_only * h * (1.0 - g), 0.0);
        return (rb, g.max(h), gain);
    }
    (r * g, g, gain)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A deterministic Gaussian-ish noise.
    struct Rng(u64);
    impl Rng {
        fn u(&mut self) -> f64 {
            self.0 ^= self.0 << 13;
            self.0 ^= self.0 >> 7;
            self.0 ^= self.0 << 17;
            (self.0 >> 11) as f64 / (1u64 << 53) as f64
        }
        fn g(&mut self) -> C32 {
            let (u1, u2) = (self.u().max(1e-12), self.u());
            let r = (-2.0 * u1.ln()).sqrt();
            C32::new((r * (std::f64::consts::TAU * u2).cos()) as f32, (r * (std::f64::consts::TAU * u2).sin()) as f32) * std::f32::consts::FRAC_1_SQRT_2
        }
    }

    /// A narrowband "station": noise filtered to `bw` Hz round `f0` (a one-pole low-pass, shifted).
    fn station(rng: &mut Rng, fs: f64, f0: f64, bw: f64, n: usize, amp: f32) -> Vec<C32> {
        let a = (-std::f64::consts::TAU * bw / fs).exp() as f32;
        let mut z = C32::new(0.0, 0.0);
        (0..n)
            .map(|i| {
                z = z * a + rng.g() * (1.0 - a);
                let ph = std::f64::consts::TAU * f0 * i as f64 / fs;
                z * C32::new(ph.cos() as f32, ph.sin() as f32) * amp * 12.0
            })
            .collect()
    }

    /// Power in a band (Hz round f0, +-half) of x, from its second half (Welch, 4096-point frames).
    fn band_power(x: &[C32], fs: f64, f0: f64, half: f64) -> f64 {
        let n = 4096;
        let mut pl = FftPlanner::<f32>::new();
        let f = pl.plan_fft_forward(n);
        let mut acc = vec![0.0f64; n];
        let mut frames = 0;
        let mut i = x.len() / 2;
        while i + n <= x.len() {
            let mut b: Vec<C32> = (0..n).map(|k| x[i + k] * (0.5 - 0.5 * (std::f32::consts::TAU * k as f32 / n as f32).cos())).collect();
            f.process(&mut b);
            for k in 0..n {
                acc[k] += b[k].norm_sqr() as f64;
            }
            frames += 1;
            i += n / 2;
        }
        let df = fs / n as f64;
        (0..n)
            .filter(|&k| {
                let fk = if k < n / 2 { k as f64 * df } else { (k as f64 - n as f64) * df };
                (fk - f0).abs() <= half
            })
            .map(|k| acc[k] / frames as f64)
            .sum()
    }

    /// SNR (dB) of the station at f0 in x: its band's power over the same width of an empty band, less one.
    fn snr(x: &[C32], fs: f64, f0: f64) -> f64 {
        let s = band_power(x, fs, f0, 20.0);
        let nz = band_power(x, fs, 2600.0, 20.0);
        10.0 * ((s - nz) / nz).log10()
    }

    /// Three stations in one passband, from different directions, at a level, through both streams:
    ///   500 Hz alike in level at A and B, B 100 degrees on; 1100 Hz alike in level, B -120 degrees on (combining:
    ///   ~+3 dB on either reference, each with its own turn); 1800 Hz faded at A by 15 dB (B's stream has it at B's
    ///   level or better; A's stream at A's or better).
    fn stations(amp: f32) {
        let fs = 12_000.0;
        let n = (fs * 40.0) as usize;
        let mut rng = Rng(0x1234_5678_9abc_def1);
        let s1 = station(&mut rng, fs, 500.0, 15.0, n, amp);
        let s2 = station(&mut rng, fs, 1100.0, 15.0, n, amp);
        let s3 = station(&mut rng, fs, 1800.0, 15.0, n, amp);
        let rot = |d: f64| C32::new(d.to_radians().cos() as f32, d.to_radians().sin() as f32);
        let (mut a, mut b) = (Vec::with_capacity(n), Vec::with_capacity(n));
        for i in 0..n {
            a.push(s1[i] + s2[i] + s3[i] * 0.178 + rng.g());
            b.push(s1[i] * rot(100.0) + s2[i] * rot(-120.0) + s3[i] * rot(30.0) + rng.g());
        }
        for policy in [Policy::RefA, Policy::RefB, Policy::Single] {
            let cap = if policy == Policy::Single { 4.0 } else { 1.0 };
            let mut c = DigiComb::new(fs, 100.0, 3300.0, Tuning { policy, cap, ..Tuning::for_mode(crate::decode::DMode::Ft8) });
            let mut y = Vec::with_capacity(n);
            for i in 0..n {
                c.push(a[i], b[i], i as f64, &mut |v, _| y.push(v));
            }
            let r = if policy == Policy::RefB { &b } else { &a };
            for f0 in [500.0, 1100.0, 1800.0] {
                let (sa, sb, sr, sy) = (snr(&a, fs, f0), snr(&b, fs, f0), snr(r, fs, f0), snr(&y, fs, f0));
                eprintln!("amp {amp} {policy:?}: {f0} Hz: A {sa:.1} B {sb:.1} Y {sy:.1} dB ({:+.1} on its reference)", sy - sr);
                assert!(sy >= sr - 0.5, "{policy:?} {f0} Hz: Y {sy:.1} below its reference {sr:.1}");
                // one stream for both: every station at least as the better receiver has it
                if policy == Policy::Single && sa.max(sb) > -1.5 {
                    assert!(sy >= sa.max(sb) - 0.6, "Single {f0} Hz: Y {sy:.1} below the better receiver {:.1}", sa.max(sb));
                }
                if f0 < 1500.0 && sa > 0.0 {
                    assert!(sy >= sr + 1.8, "{policy:?} {f0} Hz: equal at both: combining should add ~3 dB, got {:+.1}", sy - sr);
                }
            }
            // (the noise where there's no signal: the reference's)
            let nz = 10.0 * (band_power(&y, fs, 2600.0, 20.0) / band_power(r, fs, 2600.0, 20.0)).log10();
            // (Single takes B in a few noise-only bins where B's noise happens to stand 3 dB over A's: a little lower
            // there, harmless to the decoders)
            let lim = if policy == Policy::Single { 0.5 } else { 0.3 };
            assert!(nz.abs() < lim, "{policy:?}: the noise floor moved {nz:+.2} dB");
        }
    }

    #[test]
    fn each_station_its_own_weight() {
        for amp in [1.0, 0.3, 0.15, 0.08] {
            stations(amp);
        }
    }

    #[test]
    fn a_alone_passes_through_on_its_tick() {
        // B silent: Y is A, delayed by the combiner, each output on its own input's tick
        let fs = 12_000.0;
        let n = 40_000;
        let mut rng = Rng(42);
        let a: Vec<C32> = (0..n).map(|_| rng.g()).collect();
        let mut c = DigiComb::new(fs, 100.0, 3300.0, Tuning::for_mode(crate::decode::DMode::Ft8));
        let mut got: Vec<(C32, f64)> = Vec::new();
        for (i, &x) in a.iter().enumerate() {
            c.push(x, C32::new(0.0, 0.0), i as f64, &mut |v, t| got.push((v, t)));
        }
        let mut checked = 0;
        for (v, t) in &got {
            if !t.is_finite() {
                continue;
            }
            let i = *t as usize;
            if i < c.n {
                continue; // (the first frame's edge)
            }
            assert!((v - a[i]).norm() < 1e-3, "sample {i}: {v} vs {}", a[i]);
            checked += 1;
        }
        assert!(checked > 30_000);
        assert_eq!(c.delay(), c.n - c.l);
    }
}

#[cfg(test)]
mod bench {
    use super::*;
    /// The combiner's speed at each slice rate (s of signal per s of CPU): run with --ignored --nocapture.
    #[test]
    #[ignore]
    fn speed() {
        for fs in [12_000.0, 48_000.0, 96_000.0, 192_000.0, 384_000.0] {
            let mut c = DigiComb::new(fs, 100.0, 3300.0, Tuning::for_mode(crate::decode::DMode::Ft8));
            let n = (fs * 10.0) as usize;
            let x = C32::new(0.001, 0.0);
            let t0 = std::time::Instant::now();
            let mut k = 0usize;
            for i in 0..n {
                c.push(x, x, i as f64, &mut |_, _| k += 1);
            }
            let dt = t0.elapsed().as_secs_f64();
            eprintln!("{fs:>7} S/s: n {} hop {}: {:.0}x real time", c.n, c.hop, 10.0 / dt);
        }
    }
}

/// A decoder's level, as ubersdr-skimmer keeps it: its audio held at an RMS of about 1000 in 16 bits, followed over
/// 5 s, whatever a receiver's AGC left. The gain goes on the IQ before the decoder's demodulator (which adds krec's
/// fixed +60 dB, right for a Kiwi's raw IQ: on an UberSDR's, levelled near -15 dBFS, it clipped the audio at RMS
/// ~20,000, tens of thousands of samples a cycle, and the weak signals went with it).
#[derive(Clone, Copy, Debug)]
pub struct Leveller {
    pub gain: f32,
    started: bool,
}
impl Default for Leveller {
    fn default() -> Self {
        Leveller { gain: 1.0, started: false }
    }
}
impl Leveller {
    pub const RMS: f64 = 1000.0;
    pub const FOLLOW_S: f64 = 5.0;
    /// A block of the decoder's audio (16-bit, `secs` long) made with the gain as it is: the gain follows.
    pub fn update(&mut self, pcm: &[i16], secs: f64) {
        if pcm.is_empty() {
            return;
        }
        let ms = pcm.iter().map(|&x| (x as f64) * (x as f64)).sum::<f64>() / pcm.len() as f64;
        let clipped = pcm.iter().filter(|&&x| x.unsigned_abs() >= 32_000).count();
        if !(ms > 0.0) {
            return;
        }
        let want = Self::RMS / ms.sqrt();
        let step = if !self.started {
            // (the first block: straight there, and further down if it clipped)
            self.started = true;
            want
        } else {
            want.powf((secs / Self::FOLLOW_S).min(1.0))
        };
        let step = if clipped * 1000 > pcm.len() { step.min(0.5) } else { step };
        self.gain = (self.gain as f64 * step).clamp(1e-5, 1e5) as f32;
    }
}
