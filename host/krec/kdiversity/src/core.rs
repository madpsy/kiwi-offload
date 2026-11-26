//! The diversity DSP, apart from the network and the sound card (so the tests can feed it made-up Kiwis).
//!
//! # The model
//!
//! Each Kiwi samples with its own clock: Kiwi k's ADC runs at C_k, while kbridge tunes with an assumed clock C'_k
//! (nominal, or GPS-corrected: `tuning_ppm`). A DDC told to tune to f therefore mixes with f (1 + e_k), where
//! e_k = C_k / C'_k - 1 (a few hundredths of a ppm with GPS, a few ppm without). After lining the two Kiwis' samples up
//! in time, the phase between them at a listening slice centred on f_L drifts as 2 pi f_L (e_B - e_A) t: a slow
//! rotation (0.3 Hz at 14 MHz for 0.02 ppm) plus the oscillators' wander. Nothing on the Kiwis can measure that to a
//! fraction of a degree; a carrier both Kiwis receive can.
//!
//! **The reference.** Both Kiwis also run a narrow slice centred on a carrier both hear (the leak of a GPSDO, say).
//! Its phase difference D(t) = phi_A - phi_B drifts as 2 pi f_R (e_B - e_A) t, from the same e's: so the listening
//! slice's drift is D(t) f_L / f_R, and Kiwi B's listening samples are turned by e^{+j D f_L / f_R} to cancel it. The
//! carrier itself needs no stability and no known frequency: only that both Kiwis hear the same one. D is measured
//! every 5 ms (a Hann-windowed 10 ms sum around the carrier) and smoothed by a second-order tracking loop (an
//! alpha-beta filter: it follows a steady frequency difference without lag).
//!
//! **Time.** A Kiwi's samples are placed on its own ADC tick count (exact: every DDC configuration starts at a known
//! tick, `rtick`, and sample k of it at rtick + 2Rk plus the filters' delay). Kiwi B's ticks follow Kiwi A's as
//! tick_B = b0 + alpha (tick_A - a0): b0 first from the two Kiwis' tick -> UTC maps (KOT1: sub-microsecond with GPS,
//! about 0.1 ms on NTP), then refined by cross-correlating the two listening slices (GCC-PHAT: the delay at which their
//! common signals line up); alpha = C_B / C_A, from the clocks the Kiwis tune with and the reference's frequency
//! difference. B's samples are then interpolated (32-tap windowed sinc) at the instants of A's.
//!
//! **Combining.** out = A + w B', with B' Kiwi B's aligned, drift-corrected samples and w a complex weight: set by hand
//! (gain and phase), or from the cross-spectra of A and B' in the listening passband: "null" minimises the output there
//! (w = -S_AB / S_BB: a noise picked up by both antennas cancels), "peak" adds B' in phase with A at A's level
//! (w = S_AB / |S_AB| sqrt(S_AA / S_BB)).

use crate::net::{kiwi_of, is_ref, NetMsg, LISTEN_A, LISTEN_B, REF_A, REF_B};
use ko_proto::{KiwiInfo, TimeMap};
use rustfft::num_complex::{Complex32 as C32, Complex64 as C64};
use rustfft::{Fft, FftPlanner};
use std::collections::VecDeque;
use std::f64::consts::PI;
use std::sync::Arc;

/// The filters' start-up after a DDC's release: its first samples are not yet valid.
const SKIP: u64 = 64;
const TWO_PI: f64 = 2.0 * PI;
/// The tick counter's width (kbridge's 48-bit ADC tick).
const TICK_MASK: u64 = (1 << 48) - 1;

fn wrap(x: f64) -> f64 {
    x - TWO_PI * (x / TWO_PI).round()
}
fn db(p: f64) -> f64 {
    10.0 * (p + 1e-30).log10()
}

// ------------------------------------------------------------------------------------------------------------------
// the interpolator

const TAPS: usize = 32;
const HALF: i64 = (TAPS / 2) as i64;
const PHASES: usize = 4096;

/// A windowed-sinc (Kaiser, beta 8) fractional-delay interpolator: flat to about 0.42 fs, the stop band ~80 dB down.
/// 4096 phases: the nearest phase is at most 1/8192 sample off (0.02 degrees at 0.4 fs).
pub struct Interp {
    table: Vec<f32>,
}
impl Interp {
    pub fn new() -> Interp {
        fn bessel_i0(x: f64) -> f64 {
            let (mut s, mut t) = (1.0, 1.0);
            for k in 1..50 {
                t *= (x / 2.0 / k as f64).powi(2);
                s += t;
            }
            s
        }
        let beta = 8.0;
        let mut table = vec![0f32; PHASES * TAPS];
        for p in 0..PHASES {
            let frac = p as f64 / PHASES as f64;
            let mut h = [0f64; TAPS];
            for (j, hj) in h.iter_mut().enumerate() {
                // tap j multiplies sample i - (HALF - 1) + j; its distance from the point wanted (i + frac)
                let x = (j as i64 - (HALF - 1)) as f64 - frac;
                let sinc = if x.abs() < 1e-12 { 1.0 } else { (PI * x).sin() / (PI * x) };
                let r = x / HALF as f64;
                let win = if r.abs() >= 1.0 { 0.0 } else { bessel_i0(beta * (1.0 - r * r).sqrt()) / bessel_i0(beta) };
                *hj = sinc * win;
            }
            let sum: f64 = h.iter().sum();
            for j in 0..TAPS {
                table[p * TAPS + j] = (h[j] / sum) as f32;
            }
        }
        Interp { table }
    }
    /// The value at position `pos` (in samples since `base`) of `buf`; None unless all the taps are there.
    pub fn at(&self, buf: &VecDeque<C32>, base: u64, pos: f64) -> Option<C32> {
        let i = pos.floor();
        let frac = pos - i;
        let first = i as i64 - (HALF - 1) - base as i64;
        if first < 0 || first as usize + TAPS > buf.len() {
            return None;
        }
        let p = ((frac * PHASES as f64).round() as usize).min(PHASES - 1);
        let (p, first) = if (frac * PHASES as f64).round() as usize >= PHASES { (0, first + 1) } else { (p, first) };
        if first as usize + TAPS > buf.len() {
            return None;
        }
        let h = &self.table[p * TAPS..(p + 1) * TAPS];
        let mut acc = C32::new(0.0, 0.0);
        for (j, &c) in h.iter().enumerate() {
            acc += buf[first as usize + j] * c;
        }
        Some(acc)
    }
}

// ------------------------------------------------------------------------------------------------------------------
// the streams

#[derive(Default)]
struct Stream {
    fs_nom: f64,
    fc: f64,
    r: u32,
    /// Ticks between samples.
    tps: f64,
    /// The current segment's release tick (None: waiting for it).
    rtick: Option<u64>,
    /// The segment index of buf[0].
    base: u64,
    started: bool,
    buf: VecDeque<C32>,
    refused: Option<String>,
}
impl Stream {
    fn end(&self) -> u64 {
        self.base + self.buf.len() as u64
    }
    fn reset(&mut self) {
        self.rtick = None;
        self.started = false;
        self.buf.clear();
        self.base = 0;
    }
    fn push(&mut self, index: u64, iq: &[[i16; 2]]) {
        if self.rtick.is_none() || self.fs_nom <= 0.0 {
            return;
        }
        let (mut index, mut iq) = (index, iq);
        if index < SKIP {
            let d = ((SKIP - index) as usize).min(iq.len());
            iq = &iq[d..];
            index += d as u64;
        }
        if iq.is_empty() {
            return;
        }
        if !self.started {
            self.started = true;
            self.base = index;
        }
        let end = self.end();
        if index > end {
            let gap = index - end;
            if gap as f64 > self.fs_nom {
                self.buf.clear(); // (over a second lost: start afresh there)
                self.base = index;
            } else {
                self.buf.extend(std::iter::repeat_n(C32::new(0.0, 0.0), gap as usize));
            }
        } else if index < end {
            let d = ((end - index) as usize).min(iq.len());
            iq = &iq[d..];
        }
        self.buf.extend(iq.iter().map(|s| C32::new(s[0] as f32 / 32768.0, s[1] as f32 / 32768.0)));
        // a consumer that stopped (B never came): keep at most 4 s
        let max = (self.fs_nom * 4.0) as usize;
        if self.buf.len() > max {
            let n = self.buf.len() - max;
            self.buf.drain(..n);
            self.base += n as u64;
        }
    }
    fn pop(&mut self, n: usize) {
        let n = n.min(self.buf.len());
        self.buf.drain(..n);
        self.base += n as u64;
    }
}

#[derive(Default)]
pub struct Kiwi {
    /// Its ticks' width (48: a Kiwi's ADC tick count; 64: UberSDR's nanoseconds; 0 until told: 48) and what it is.
    pub tick_bits: u32,
    pub kind: &'static str,
    /// Datagrams lost on the way from this Kiwi (since connecting).
    pub lost: u64,
    pub link_ok: bool,
    pub link_text: String,
    pub info: Option<KiwiInfo>,
    pub map: Option<TimeMap>,
    /// The tick this Kiwi's relative ticks count from (its first segment's).
    t0: Option<u64>,
}
impl Kiwi {
    /// A tick as a (signed) count from t0, through the 48-bit wrap.
    fn rel(&self, t: u64) -> f64 {
        let d = t.wrapping_sub(self.t0.unwrap_or(t));
        if self.tick_bits == 64 {
            return d as i64 as f64;
        }
        let d = d & TICK_MASK;
        (if d >= 1 << 47 { d as i64 - (1i64 << 48) } else { d as i64 }) as f64
    }
    /// The filters' delay in ticks for decimation R (negative: a sample stands for an earlier instant).
    fn off(&self, r: u32) -> f64 {
        self.map.map_or(0.0, |m| m.t_off_c0 as f64 + m.t_off_c1 as f64 * r as f64)
    }
    /// The tuning's assumed clock relative to the nominal: 1 + tuning_ppm.
    fn assumed(&self) -> f64 {
        1.0 + self.info.as_ref().and_then(|i| i.gps.as_ref()).map_or(0.0, |g| g.tuning_ppm) * 1e-6
    }
}

// ------------------------------------------------------------------------------------------------------------------
// the reference carrier

#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub enum PilotState {
    #[default]
    Waiting,
    Searching,
    /// Not found: (the best candidate's SNR, dB in 1 Hz).
    NotFound(f64),
    Locked,
    /// Was locked; the carrier has dropped 20 dB.
    Lost,
}

/// One Kiwi's view of the reference carrier: found by an FFT of its first 1.0 s, then followed every 5 ms.
#[derive(Default)]
pub struct Pilot {
    pub state: PilotState,
    /// Its offset from the slice centre (Hz, as first found), level (dBFS) and SNR (dB in 1 Hz) at the search.
    pub f_det: f64,
    pub level_db: f64,
    pub snr_db: f64,
    /// The level now, relative to the level when found (dB).
    pub fade_db: f64,
    amp0: f64,
    /// The carrier's phase noise per 5 ms measurement (rad^2), measured: the mean square of the unwrapped phase's
    /// second difference is 6 sigma^2 for white phase noise (a steady frequency offset and slow wander add ~nothing).
    pub sigma2: f64,
    psi_prev: [Option<f64>; 2],
    /// The last ~0.5 s of the reference slice, for the window's picture of the carrier, and that picture: (offset from
    /// the slice centre in Hz, dBFS) around the carrier, renewed every second.
    recent: VecDeque<C32>,
    pub view: Vec<(f64, f32)>,
    view_due: u32,
    /// The rate and the 5 ms step, for the noise's translation.
    pub fs: f64,
    /// Measurements in a row 20 dB down, and how many since it was declared lost.
    low: u32,
    lost_blocks: u64,
    /// Measurements: (relative tick of the window's centre, unwrapped phase, rad). The phase includes the mixing by
    /// f_det, put back, so it is the carrier's own phase as this Kiwi sees it.
    pub hist: VecDeque<(f64, f64)>,
    psi: Option<f64>,
    hop: usize,
    win: Vec<f32>,
}

impl Pilot {
    fn reset(&mut self) {
        *self = Pilot::default();
    }
}

/// A carrier's picture for the window: the bins within 250 Hz of it, in dBFS (a full-scale tone at 0).
fn spectrum_view(pw: &[f64], n: usize, df: f64, f_det: f64, wsum: f64) -> Vec<(f64, f32)> {
    let k0 = ((f_det - 250.0) / df).floor() as i64;
    let k1 = ((f_det + 250.0) / df).ceil() as i64;
    (k0..=k1).map(|k| (k as f64 * df, db(pw[k.rem_euclid(n as i64) as usize] / (wsum * wsum)) as f32)).collect()
}

/// Whether the reference is good enough to combine with: from the phase noise it would add at the listening slice.
#[derive(Clone, Debug, PartialEq, Default)]
pub enum Verdict {
    /// Not needed (one Kiwi for both: one clock) or the user turned the correction off.
    #[default]
    NotNeeded,
    /// Good: the noise it adds limits a null to deeper than -30 dB. (degrees rms at the listening slice, the limit dB)
    Good(f64, f64),
    /// Usable, between -20 and -30 dB.
    Marginal(f64, f64),
    /// Not usable: why. Combining is paused (A is played) until it is.
    Bad(String),
}
impl Verdict {
    pub fn ok(&self) -> bool {
        !matches!(self, Verdict::Bad(_))
    }
}

// ------------------------------------------------------------------------------------------------------------------
// the two Kiwis' timelines

/// tick_B = b0 + alpha (tick_A - a0), relative ticks of each Kiwi.
#[derive(Clone, Copy, Debug)]
pub struct TimeLink {
    a0: f64,
    b0: f64,
    pub alpha: f64,
    /// How it was set: from the Kiwis' clocks (0), and since corrected by correlation (1).
    pub refined: bool,
}
impl TimeLink {
    fn map(&self, ta: f64) -> f64 {
        self.b0 + self.alpha * (ta - self.a0)
    }
    /// A new alpha from tick `ta` on (continuous there).
    fn set_alpha(&mut self, ta: f64, alpha: f64) {
        self.b0 = self.map(ta);
        self.a0 = ta;
        self.alpha = alpha;
    }
}

/// The reference's phase difference D (A minus B), tracked: value at A tick `t`, rate (rad per second of A's ticks).
#[derive(Clone, Copy, Debug, Default)]
pub struct Drift {
    pub d: f64,
    pub v: f64,
    pub t: f64,
    pub on: bool,
    /// The rate, smoothed over ~10 s (for alpha).
    pub v_slow: f64,
}

// ------------------------------------------------------------------------------------------------------------------
// the analyser: cross-spectra of A and B' for the weights, the meters and the delay

pub struct Analyser {
    pub n: usize,
    fft: Arc<dyn Fft<f64>>,
    win: Vec<f64>,
    a: Vec<C64>,
    b: Vec<C64>,
    y: Vec<C64>,
    pub saa: Vec<f64>,
    pub sbb: Vec<f64>,
    pub sab: Vec<C64>,
    /// What is heard (the combiner's output), measured: averaged as S_AA is. `y_frames`: frames of it so far (0: none
    /// was given, and what is heard is worked out from the weights instead).
    pub syy: Vec<f64>,
    pub y_frames: u64,
    /// The longer average the delay is measured from, and how many frames it holds since its last reset.
    gab: Vec<C64>,
    gaa: Vec<f64>,
    gbb: Vec<f64>,
    pub g_frames: u32,
    norm: f64,
    pub frames: u64,
    /// The window's leakage: the worst power response (relative to its peak) m bins from a signal, over where in its
    /// bin the signal sits.
    leak_env: Vec<f64>,
}
impl Analyser {
    fn new(n: usize) -> Analyser {
        let mut pl = FftPlanner::<f64>::new();
        // 4-term Blackman-Harris (sidelobes -92 dB): a strong carrier stays within ~4 bins of itself, where a Hann
        // window's sidelobes would spread it, coherent at both Kiwis, over dozens (and outvote the band's other signals
        // in the delay measurement)
        let win: Vec<f64> = (0..n)
            .map(|k| {
                let x = TWO_PI * k as f64 / n as f64;
                0.35875 - 0.48829 * x.cos() + 0.14128 * (2.0 * x).cos() - 0.01168 * (3.0 * x).cos()
            })
            .collect();
        let s: f64 = win.iter().sum();
        // the window's response at 1/8-bin steps (zero-padded FFT), its worst within each bin's +-1/2
        const OVER: usize = 8;
        let mut wz: Vec<C64> = (0..n * OVER).map(|k| C64::new(if k < n { win[k] } else { 0.0 }, 0.0)).collect();
        pl.plan_fft_forward(n * OVER).process(&mut wz);
        let p0 = wz[0].norm_sqr();
        let resp = |u: usize| wz[u % (n * OVER)].norm_sqr() / p0;
        let leak_env: Vec<f64> = (0..n / 2)
            .map(|m| (0..=OVER).map(|j| resp((m * OVER + j).saturating_sub(OVER / 2))).fold(0.0, f64::max))
            .collect();
        Analyser {
            leak_env,
            n,
            fft: pl.plan_fft_forward(n),
            win,
            a: Vec::with_capacity(n),
            b: Vec::with_capacity(n),
            y: Vec::with_capacity(n),
            syy: vec![0.0; n],
            y_frames: 0,
            saa: vec![0.0; n],
            sbb: vec![0.0; n],
            sab: vec![C64::new(0.0, 0.0); n],
            gab: vec![C64::new(0.0, 0.0); n],
            gaa: vec![0.0; n],
            gbb: vec![0.0; n],
            g_frames: 0,
            // a full-scale tone in its bin: |X|^2 = (sum w)^2; the window's noise bandwidth is 2.0 bins
            norm: 1.0 / (s * s * 2.0),
            frames: 0,
        }
    }
    fn clear(&mut self) {
        self.a.clear();
        self.b.clear();
        self.y.clear();
        self.syy.iter_mut().for_each(|x| *x = 0.0);
        self.y_frames = 0;
        self.saa.iter_mut().for_each(|x| *x = 0.0);
        self.sbb.iter_mut().for_each(|x| *x = 0.0);
        self.sab.iter_mut().for_each(|x| *x = C64::new(0.0, 0.0));
        self.clear_delay();
        self.frames = 0;
    }
    /// Start what-is-heard's average afresh (the weights were just set: what was heard before no longer counts).
    fn restart_y(&mut self) {
        self.y_frames = 0;
    }
    fn clear_delay(&mut self) {
        self.gab.iter_mut().for_each(|x| *x = C64::new(0.0, 0.0));
        self.gaa.iter_mut().for_each(|x| *x = 0.0);
        self.gbb.iter_mut().for_each(|x| *x = 0.0);
        self.g_frames = 0;
    }
    /// One sample of A and B', and of what is heard for them (None: not known); true when a frame completed (every
    /// n/2 samples). `lambda`: the averages' memory per frame.
    fn push(&mut self, a: C32, b: C32, y: Option<C32>, lambda: f64) -> bool {
        self.a.push(C64::new(a.re as f64, a.im as f64));
        self.b.push(C64::new(b.re as f64, b.im as f64));
        if let Some(y) = y {
            self.y.push(C64::new(y.re as f64, y.im as f64));
        }
        if self.a.len() < self.n {
            return false;
        }
        let mut fa: Vec<C64> = self.a.iter().zip(&self.win).map(|(x, w)| x * w).collect();
        let mut fb: Vec<C64> = self.b.iter().zip(&self.win).map(|(x, w)| x * w).collect();
        self.fft.process(&mut fa);
        self.fft.process(&mut fb);
        let first = self.frames == 0;
        let l = if first { 0.0 } else { lambda };
        // what is heard, when every sample of this frame came with it
        if self.y.len() == self.n {
            let mut fy: Vec<C64> = self.y.iter().zip(&self.win).map(|(x, w)| x * w).collect();
            self.fft.process(&mut fy);
            // (a plain mean until it is as long as the others' memory: so after `restart_y` it reads right at once,
            // without the old level's tail)
            let ly = lambda.min(self.y_frames as f64 / (self.y_frames as f64 + 1.0));
            for k in 0..self.n {
                self.syy[k] = ly * self.syy[k] + (1.0 - ly) * fy[k].norm_sqr() * self.norm;
            }
            self.y_frames += 1;
        } else {
            self.y_frames = 0;
        }
        for k in 0..self.n {
            let (x, y) = (fa[k], fb[k]);
            let (pa, pb, pab) = (x.norm_sqr() * self.norm, y.norm_sqr() * self.norm, x * y.conj() * self.norm);
            self.saa[k] = l * self.saa[k] + (1.0 - l) * pa;
            self.sbb[k] = l * self.sbb[k] + (1.0 - l) * pb;
            self.sab[k] = self.sab[k] * l + pab * (1.0 - l);
            self.gaa[k] += pa;
            self.gbb[k] += pb;
            self.gab[k] += pab;
        }
        self.g_frames += 1;
        self.frames += 1;
        let h = self.n / 2;
        self.a.drain(..h);
        self.b.drain(..h);
        if self.y.len() == self.n {
            self.y.drain(..h);
        } else {
            self.y.clear();
        }
        true
    }
    /// Sums over the bins from `lo` to `hi` Hz off the centre: (S_AA, S_BB, S_AB).
    pub fn band(&self, lo: f64, hi: f64, fs: f64) -> (f64, f64, C64) {
        let (k0, k1) = ((lo / fs * self.n as f64).round() as i64, (hi / fs * self.n as f64).round() as i64);
        let (mut aa, mut bb, mut ab) = (0.0, 0.0, C64::new(0.0, 0.0));
        for k in k0.min(k1)..=k0.max(k1) {
            let i = k.rem_euclid(self.n as i64) as usize;
            aa += self.saa[i];
            bb += self.sbb[i];
            ab += self.sab[i];
        }
        (aa, bb, ab)
    }
    /// B's delay behind A (samples), its standard error (samples) and how much of the band it was measured on
    /// (0..1), from the bins within +-`usable` of the centre (a fraction of fs).
    ///
    /// A delay d turns the cross-spectrum's phase by 2 pi k d / n across bins k, but only within one signal: each
    /// station reaches two antennas from its own direction, with its own phase between them, and a carrier carries no
    /// delay at all (its window's bins all hold its one phase). So the band is cut into segments, runs of bins where A
    /// and B clearly share a signal (coherence above what F averaged frames of unrelated noise give: 10 / F), at least
    /// 16 bins wide (wider than a carrier's window lobe); the phase is unwrapped bin to bin within each (unambiguous
    /// for |d| < n / 2), and one slope fitted to all of them with an offset of its own for each. Bins mostly made of a
    /// stronger signal's window leakage are left out (they hold that signal's phase, not their own). Each bin counts
    /// by its coherence g (phase variance (1 - g) / (2 F g)); the standard error is scaled by the fit's measured
    /// scatter (reduced chi^2), so a slope the data doesn't bear out comes out unsure.
    pub fn delay(&self, usable: f64) -> Option<(f64, f64, f64)> {
        let n = self.n as i64;
        let f = self.g_frames.max(1) as f64 * 0.7; // (frames overlapping by half: ~0.7 independent each)
        let kmax = (usable * self.n as f64) as i64;
        let at = |k: i64| self.gaa[k.rem_euclid(n) as usize];
        // the leakage sources: peaks 30 dB over the band's median bin
        let mut sorted: Vec<f64> = (-kmax..=kmax).map(at).collect();
        sorted.sort_by(f64::total_cmp);
        let floor = sorted[sorted.len() / 2].max(1e-300);
        let peaks: Vec<(i64, f64)> = (-kmax..=kmax).filter(|&k| at(k) > 1000.0 * floor && at(k) >= at(k - 1) && at(k) >= at(k + 1)).map(|k| (k, at(k))).collect();
        // carriers: peaks 20 dB above their own surroundings (the median 8 to 24 bins either side). A carrier is one
        // frequency: no slope to give, and inside or over another signal its phase is not that signal's
        let carriers: Vec<i64> = peaks
            .iter()
            .filter(|&&(j, pj)| {
                let mut around: Vec<f64> = (8..=24).flat_map(|m| [at(j - m), at(j + m)]).collect();
                around.sort_by(f64::total_cmp);
                pj > 100.0 * around[around.len() / 2]
            })
            .map(|&(j, _)| j)
            .collect();
        let leaky = |k: i64| -> bool {
            if carriers.iter().any(|&j| (k - j).abs() <= 4) {
                return true;
            }
            let mut l = 0.0;
            for &(j, pj) in &peaks {
                let m = (k - j).unsigned_abs() as usize;
                if m > 4 && m < self.leak_env.len() {
                    l += pj * self.leak_env[m];
                }
            }
            l > 0.1 * at(k)
        };
        // each usable bin: Some(weight) if it clearly holds a signal common to both
        let weight = |k: i64| -> Option<f64> {
            let i = k.rem_euclid(n) as usize;
            let den = self.gaa[i] * self.gbb[i];
            if den <= 0.0 || leaky(k) {
                return None;
            }
            let coh = (self.gab[i].norm_sqr() / den).min(0.99);
            // (its phase is never taken as surer than 0.1 rad, however strong: two antennas and receivers don't respond
            // alike to within less across a band, and without this a few strong bins outvote the rest: on the 31 m
            // band 3 measurements in 75 came out usable, with it 44)
            (coh >= 10.0 / f).then(|| 1.0 / ((1.0 - coh) / (2.0 * f * coh) + 0.01))
        };
        // the segments: runs of such bins, gaps of up to 2 bridged
        let mut segs: Vec<Vec<(i64, f64)>> = Vec::new();
        let mut cur: Vec<(i64, f64)> = Vec::new();
        for k in -kmax..=kmax {
            if let Some(w) = weight(k) {
                if cur.last().is_some_and(|&(j, _)| k - j > 3) {
                    segs.push(std::mem::take(&mut cur));
                }
                cur.push((k, w));
            }
        }
        segs.push(cur);
        segs.retain(|s| s.len() >= 12 && s.last().unwrap().0 - s[0].0 + 1 >= 16);
        let used: usize = segs.iter().map(|s| s.len()).sum();
        let coverage = used as f64 / (2 * kmax + 1) as f64;
        if segs.is_empty() {
            return Some((0.0, f64::INFINITY, coverage));
        }
        // The fit, with the phases first turned back by a delay of `gross` whole samples (so it finds what is left):
        // unwrap within each segment; per segment the weighted sums, then the common slope. (delay, error) in samples.
        let fit = |gross: i64| -> (f64, f64) {
            let mut data: Vec<Vec<(f64, f64, f64)>> = Vec::new(); // (k, unwrapped phase, weight)
            let (mut sxx, mut sxy) = (0.0, 0.0);
            for sg in &segs {
                let mut v = Vec::with_capacity(sg.len());
                let mut prev: Option<(f64, f64)> = None; // (raw, unwrapped)
                for &(k, w) in sg {
                    let back = C64::from_polar(1.0, -TWO_PI * (k * gross).rem_euclid(n) as f64 / n as f64);
                    let q = (self.gab[k.rem_euclid(n) as usize] * back).arg();
                    let u = match prev {
                        Some((r, u)) => u + wrap(q - r),
                        None => q,
                    };
                    prev = Some((q, u));
                    v.push((k as f64, u, w));
                }
                let sw: f64 = v.iter().map(|x| x.2).sum();
                let mk = v.iter().map(|x| x.2 * x.0).sum::<f64>() / sw;
                let mu = v.iter().map(|x| x.2 * x.1).sum::<f64>() / sw;
                sxx += v.iter().map(|x| x.2 * (x.0 - mk).powi(2)).sum::<f64>();
                sxy += v.iter().map(|x| x.2 * (x.0 - mk) * (x.1 - mu)).sum::<f64>();
                data.push(v);
            }
            if sxx <= 0.0 {
                return (gross as f64, f64::INFINITY);
            }
            let slope = sxy / sxx;
            let (mut chi2, mut m) = (0.0, 0usize);
            for v in &data {
                let sw: f64 = v.iter().map(|x| x.2).sum();
                let c = v.iter().map(|x| x.2 * (x.1 - slope * x.0)).sum::<f64>() / sw;
                for x in v {
                    chi2 += x.2 * (x.1 - c - slope * x.0).powi(2);
                    m += 1;
                }
            }
            let dof = m.saturating_sub(data.len() + 1).max(1);
            let red = (chi2 / dof as f64).max(1.0);
            // (twice the variance: neighbouring bins share much of their samples through the window)
            let sd = (2.0 * red / sxx).sqrt() * self.n as f64 / TWO_PI;
            let d = slope * self.n as f64 / TWO_PI + gross as f64;
            // A fit whose scatter is far beyond its noise is the wrong model for what's in the band: unsure. Unless
            // its error, that scatter counted in, is still small: a band of strong signals both hear well (medium wave
            // by day) claims a precision per bin that two antennas' and receivers' responses never bear out, and was
            // refused for that, every time, though its delay was plain to a tenth of a sample.
            if red > 50.0 && sd > 0.25 {
                return (d, f64::INFINITY);
            }
            (d, sd)
        };
        // As the phases come, and with a gross delay taken out first: the cross-correlation's peak (the segments' bins,
        // each at unit size, transformed), to the nearest sample. Unwrapping bin to bin alone can't follow a large
        // one: two receivers 116 samples apart read -32 (their phase climbs 0.18 rad a bin, through bins of little
        // coherence). The better fit of the two stands.
        let mut x = vec![C64::new(0.0, 0.0); self.n];
        for &(k, _) in segs.iter().flatten() {
            let i = k.rem_euclid(n) as usize;
            x[i] = self.gab[i] / self.gab[i].norm().max(1e-300);
        }
        // (forward: bins e^{+j 2 pi k d / n} for a delay d sum to a peak at lag d)
        self.fft.process(&mut x);
        let mag: Vec<f64> = x.iter().map(|c| c.norm()).collect();
        let (m, &pk) = mag.iter().enumerate().max_by(|a, b| a.1.total_cmp(b.1)).unwrap();
        let mut sorted = mag.clone();
        sorted.sort_by(f64::total_cmp);
        let lag = if m as i64 >= n / 2 { m as i64 - n } else { m as i64 };
        let plain = fit(0);
        // (a peak of chance among n lags of unrelated phases is about 3.5 times the median)
        let (d, sd) = if lag != 0 && pk > 8.0 * sorted[sorted.len() / 2] {
            let turned = fit(lag);
            if turned.1 < plain.1 { turned } else { plain }
        } else {
            plain
        };
        Some((d, sd, coverage))
    }
}

// ------------------------------------------------------------------------------------------------------------------
// the combiner: per frequency bin

/// What you hear, bin by bin: Y = g_A A + W(f) B', with W the per-bin weights. They're applied as a filter on B',
/// exactly: W is turned into its impulse response, kept to N/2 + 1 taps (a Hann taper over -N/4 .. N/4) and delayed
/// N/4 to be causal, then run by overlap-save (frames of N, N/2 new samples each: linear convolution, nothing wrapping
/// round from one frame into the next, so no pre- or post-echo). A takes the same N/4 delay. N is a power of two near
/// fs / 47 Hz (4096 at most): bins narrow enough to follow how two antennas and receivers differ across a passband (a
/// single weight cancels exactly at only one frequency; on a medium-wave station's sidebands bins of 47 Hz nulled 5 dB
/// deeper than bins of 190 Hz); with W flat this is exactly g_A A + w B'. What you hear is N/4 + N/2 samples later
/// (~16 ms); A and B come out delayed alike.
pub struct Fdc {
    pub n: usize,
    /// The filter's half-length and the delay (N/4).
    l: usize,
    fwd: Arc<dyn Fft<f32>>,
    inv: Arc<dyn Fft<f32>>,
    /// The last N input samples (oldest first), and A's tick of each (NaN: the start's padding).
    ha: VecDeque<C32>,
    hb: VecDeque<C32>,
    ht: VecDeque<f64>,
    fresh: usize,
    /// B's filter in use (its spectrum), and A's (g_A and the delay); each gliding a quarter of the way to its target
    /// each frame (no clicks).
    fb: Vec<C32>,
    fb_target: Vec<C32>,
    fa: Vec<C32>,
    fa_target: Vec<C32>,
    taper: Vec<f32>,
}
impl Fdc {
    pub fn size_for(fs: f64) -> usize {
        (1usize << ((fs / 47.0).log2().round().max(8.0) as u32)).min(4096)
    }
    pub fn new(n: usize) -> Fdc {
        let mut pl = FftPlanner::<f32>::new();
        let l = n / 4;
        let taper: Vec<f32> = (0..=2 * l).map(|i| 0.5 - 0.5 * (std::f32::consts::TAU * (i as f32 + 0.5) / (2 * l + 1) as f32).cos()).collect();
        let mut f = Fdc {
            n,
            l,
            fwd: pl.plan_fft_forward(n),
            inv: pl.plan_fft_inverse(n),
            ha: std::iter::repeat_n(C32::new(0.0, 0.0), n / 2).collect(),
            hb: std::iter::repeat_n(C32::new(0.0, 0.0), n / 2).collect(),
            ht: std::iter::repeat_n(f64::NAN, n / 2).collect(),
            fresh: 0,
            fb: vec![C32::new(0.0, 0.0); n],
            fb_target: vec![C32::new(0.0, 0.0); n],
            fa: vec![C32::new(0.0, 0.0); n],
            fa_target: vec![C32::new(0.0, 0.0); n],
            taper,
        };
        f.set(1.0, &vec![C64::new(0.0, 0.0); n]);
        f.fa = f.fa_target.clone();
        f
    }
    /// The delay (samples) of the pure delay by `l` as a spectrum, times g.
    fn delay(&self, g: f32) -> Vec<C32> {
        let n = self.n;
        (0..n).map(|k| C32::from_polar(g, -std::f32::consts::TAU * (k * self.l % n) as f32 / n as f32)).collect()
    }
    /// B's filter's taps (time domain, causal: index i is i samples back) for per-bin weights `w` (FFT order).
    pub fn taps(&self, w: &[C64]) -> Vec<C32> {
        let n = self.n;
        let mut h: Vec<C32> = w.iter().map(|x| C32::new(x.re as f32, x.im as f32)).collect();
        self.inv.process(&mut h);
        let mut d = vec![C32::new(0.0, 0.0); n];
        for lag in -(self.l as i64)..=(self.l as i64) {
            let src = h[lag.rem_euclid(n as i64) as usize] / n as f32;
            d[(lag + self.l as i64) as usize] = src * self.taper[(lag + self.l as i64) as usize];
        }
        d
    }
    /// The weights as the filter really applies them (its taps kept to N/2 + 1: a little smoother than asked), so the
    /// meters show what you hear.
    pub fn effective(&self, w: &[C64]) -> Vec<C64> {
        let n = self.n;
        let mut d = self.taps(w);
        self.fwd.process(&mut d);
        d.iter()
            .enumerate()
            .map(|(k, x)| {
                let undo = C32::from_polar(1.0, std::f32::consts::TAU * (k * self.l % n) as f32 / n as f32);
                let v = x * undo;
                C64::new(v.re as f64, v.im as f64)
            })
            .collect()
    }
    /// The weights to move to (FFT order, n of them) and A's coefficient.
    pub fn set(&mut self, ga: f32, target: &[C64]) {
        let mut d = self.taps(target);
        self.fwd.process(&mut d);
        self.fb_target = d;
        self.fa_target = self.delay(ga);
    }
    /// One sample of A and B' (and A's tick for it); each finished half-frame's outputs (A, B', Y and the tick,
    /// delayed alike) go to `out`.
    pub fn push(&mut self, a: C32, b: C32, t: f64, out: &mut dyn FnMut(C32, C32, C32, f64)) {
        self.ha.push_back(a);
        self.hb.push_back(b);
        self.ht.push_back(t);
        self.fresh += 1;
        if self.ha.len() < self.n || self.fresh < self.n / 2 {
            return;
        }
        self.fresh = 0;
        let n = self.n;
        let mut xa: Vec<C32> = self.ha.iter().copied().collect();
        let mut xb: Vec<C32> = self.hb.iter().copied().collect();
        self.fwd.process(&mut xa);
        self.fwd.process(&mut xb);
        for k in 0..n {
            let (da, db) = ((self.fa_target[k] - self.fa[k]) * 0.25, (self.fb_target[k] - self.fb[k]) * 0.25);
            self.fa[k] += da;
            self.fb[k] += db;
            xa[k] = xa[k] * self.fa[k] + xb[k] * self.fb[k];
        }
        self.inv.process(&mut xa);
        let scale = 1.0 / n as f32;
        // overlap-save: the second half is the linear convolution's (the filters span at most N/2 + 1 taps)
        for j in n / 2..n {
            out(self.ha[j - self.l], self.hb[j - self.l], xa[j] * scale, self.ht[j - self.l]);
        }
        self.ha.drain(..n / 2);
        self.hb.drain(..n / 2);
        self.ht.drain(..n / 2);
    }
}

// ------------------------------------------------------------------------------------------------------------------
// the core

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum Source {
    A,
    B,
    #[default]
    Diversity,
    /// A in the left ear, B in the right.
    Stereo,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum Auto {
    #[default]
    Off,
    Null,
    Peak,
}

/// The passband as the weight pad shows it: the sums of S_AA, S_BB' and S_AB' over it (which give the level heard for
/// any one weight), and the one weight Null and Peak would each choose now.
#[derive(Clone, Copy, Debug)]
pub struct Pad {
    pub aa: f64,
    pub bb: f64,
    pub ab: C64,
    pub null: Option<C64>,
    pub peak: Option<C64>,
}

impl Pad {
    /// What would be heard against A (dB) with the one weight w for B', scaled as the output is (by 1 / |w| above 1).
    pub fn level_db(&self, w: C64) -> f64 {
        let g = 1.0 / w.norm().max(1.0);
        db((g * g * (self.aa + w.norm_sqr() * self.bb + 2.0 * (w.conj() * self.ab).re)).max(0.0) / self.aa)
    }
    /// The deepest null one weight can give (dB against A): 1 - the passband's coherence.
    pub fn floor_db(&self) -> f64 {
        db((1.0 - self.ab.norm_sqr() / (self.aa * self.bb)).max(1e-12))
    }
}

/// What the combiner produced for one of A's samples.
#[derive(Clone, Copy)]
pub struct Out {
    pub a: C32,
    /// B, aligned and drift-corrected (before the weight).
    pub b: C32,
    pub y: C32,
    /// A's tick of this sample (relative; NaN for the combiner's start-up padding): its time, by `Core::utc_of`.
    pub t: f64,
}

pub struct Core {
    pub kiwis: [Kiwi; 2],
    streams: [Stream; 4],
    pub pilots: [Pilot; 2],
    pub loopback: bool,
    /// No reference: both receivers' clocks taken as locked (GPSDO), the drift between them neither measured nor
    /// corrected.
    pub no_ref: bool,
    pub link: Option<TimeLink>,
    pub drift: Drift,
    pub drift_on: bool,
    /// The drift tracking loop's bandwidth (Hz).
    pub track_hz: f64,
    interp: Interp,
    pub an: Analyser,
    /// The weight: `w_target` the one figure (the passband's, shown as B gain and phase), `wk` the per-bin weights
    /// Null and Peak set (FFT order of the combiner's bins; None: `w_target` across the band). `w` = `w_target` (kept
    /// for the meters' history).
    pub w: C64,
    pub w_target: C64,
    pub wk: Option<Vec<C64>>,
    /// `wk` as the combiner's filter applies it (its taps kept to N/2 + 1: `Fdc::effective`), for working out what a
    /// weight would give. The filter itself is made from `wk`: making it from this would taper the taps twice.
    wk_eff: Option<Vec<C64>>,
    /// The analyser frame at which what-is-heard's average starts afresh: a little after Null or Peak was pressed,
    /// once the combiner has glided to the new weights.
    y_restart: Option<u64>,
    pub fdc: Fdc,
    pub auto: Auto,
    /// The averaging of the cross-spectra (seconds).
    pub avg_s: f64,
    pub source: Source,
    /// The passband (Hz, absolute) the weights and meters look at.
    pub band: (f64, f64),
    pub keep_aligned: bool,
    /// The delay last measured (samples of A), its strength, and the total correction applied (seconds).
    pub delay: Option<(f64, f64, f64)>,
    pub delay_applied_s: f64,
    t_delay: u64,
    /// The delay measurements since the last correction ('keep lined up' acts on their median).
    delay_hist: VecDeque<f64>,
    /// The last nine measurements good to 60 µs (samples), whatever their size: a gross offset is their median.
    delay_all: VecDeque<f64>,
    /// The last 10 usable delay measurements (s), for how much they scatter.
    pub delay_recent: VecDeque<f64>,
    /// B's samples were missing for some of A's (late or lost): count.
    pub b_missing: u64,
    pub log: Vec<String>,
    /// The listening slices changed since the weight was set (its phase no longer means anything).
    pub stale: bool,
    /// A + B wanted but the reference isn't good enough: A alone is played.
    pub paused: bool,
    /// The weight has been set (by hand, Null, Peak or Reset) since connecting; until then it starts level-matched.
    pub touched: bool,
    pending_a: VecDeque<(f64, f64)>,
}

impl Default for Core {
    fn default() -> Self {
        Self::new()
    }
}

impl Core {
    pub fn new() -> Core {
        Core {
            kiwis: Default::default(),
            streams: Default::default(),
            pilots: Default::default(),
            loopback: false,
            no_ref: false,
            link: None,
            drift: Drift::default(),
            drift_on: true,
            track_hz: 5.0,
            interp: Interp::new(),
            an: Analyser::new(4096),
            w: C64::new(1.0, 0.0),
            w_target: C64::new(1.0, 0.0),
            wk: None,
            wk_eff: None,
            y_restart: None,
            fdc: Fdc::new(1024),
            auto: Auto::Off,
            avg_s: 0.5,
            source: Source::Diversity,
            band: (0.0, 0.0),
            keep_aligned: true,
            delay: None,
            delay_applied_s: 0.0,
            t_delay: 0,
            delay_hist: VecDeque::new(),
            delay_all: VecDeque::new(),
            delay_recent: VecDeque::new(),
            b_missing: 0,
            log: Vec::new(),
            stale: false,
            paused: false,
            touched: false,
            pending_a: VecDeque::new(),
        }
    }
    fn say(&mut self, s: String) {
        self.log.push(s);
    }

    /// UTC (s) of one of A's ticks (relative, as `Out::t`), from A's time map. None without one.
    pub fn utc_of(&self, t: f64) -> Option<f64> {
        let k = &self.kiwis[0];
        let m = k.map?;
        if !t.is_finite() || m.adc_hz <= 0.0 {
            return None;
        }
        Some(m.map_utc + (t - k.rel(m.map_ticks)) / m.adc_hz)
    }

    /// The listening slice as A has it: (rate, centre). 0 until it runs.
    pub fn listen(&self) -> (f64, f64) {
        let s = &self.streams[LISTEN_A];
        (s.fs_nom, s.fc)
    }
    /// The reference slice's centre (A's), 0 until it runs.
    pub fn ref_fc(&self) -> f64 {
        self.streams[REF_A].fc
    }
    pub fn refused(&self, stream: usize) -> Option<&str> {
        self.streams[stream].refused.as_deref()
    }
    /// B's clock rate relative to A's (ppm), once known.
    /// B's clock against A's (ppm): the tick ratio against the two sources' nominal clocks' ratio.
    pub fn alpha_ppm(&self) -> Option<f64> {
        let nominal = self.c_nom(1) / self.c_nom(0);
        self.link.map(|l| (l.alpha / nominal - 1.0) * 1e6)
    }
    /// The phase noise the reference adds at the listening slice (degrees rms), from both Kiwis' measured carrier
    /// noise through the tracking loop: a loop of noise bandwidth B_L updated every T passes 2 B_L T of the
    /// measurements' variance, and the correction is D scaled by f_L / f_R.
    pub fn ref_noise_deg(&self) -> Option<f64> {
        let (pa, pb) = (&self.pilots[0], &self.pilots[1]);
        if pa.state != PilotState::Locked || pb.state != PilotState::Locked || pa.sigma2 <= 0.0 || pb.sigma2 <= 0.0 {
            return None;
        }
        let t = pa.hop as f64 / pa.fs.max(1.0);
        let k_s = self.streams[LISTEN_A].fc / self.streams[REF_A].fc.max(1.0);
        let var = (pa.sigma2 + pb.sigma2) * (2.0 * self.track_hz * t).min(1.0);
        Some(k_s.max(1e-3) * var.sqrt().to_degrees())
    }
    /// The reference's SNR now (dB in 1 Hz), from its measured phase noise: SNR in the 5 ms measurement's noise
    /// bandwidth (a 10 ms Hann window: 150 Hz) is 1 / (2 sigma^2).
    pub fn ref_snr_now(&self, kiwi: usize) -> Option<f64> {
        let p = &self.pilots[kiwi];
        (p.state == PilotState::Locked && p.sigma2 > 0.0).then(|| db(1.0 / (2.0 * p.sigma2)) + db(1.5 * p.fs / (2.0 * p.hop as f64)))
    }
    pub fn verdict(&self) -> Verdict {
        if self.loopback || !self.drift_on || self.no_ref {
            return Verdict::NotNeeded;
        }
        let name = |k: usize| if k == 0 { "A" } else { "B" };
        for k in 0..2 {
            let why = match self.pilots[k].state {
                PilotState::Waiting => Some("its reference slice hasn't started".to_string()),
                PilotState::Searching => Some("looking for the reference".to_string()),
                PilotState::NotFound(snr) => Some(format!("no reference found (best {snr:.0} dB in 1 Hz, 30 needed)")),
                PilotState::Lost => Some(format!("the reference has faded ({:.0} dB)", self.pilots[k].fade_db)),
                PilotState::Locked => None,
            };
            if let Some(w) = why {
                return Verdict::Bad(format!("{}: {w}", name(k)));
            }
        }
        if !self.drift.on {
            return Verdict::Bad("measuring the drift between the Kiwis…".into());
        }
        match self.ref_noise_deg() {
            None => Verdict::Bad("measuring the reference's noise…".into()),
            Some(deg) => {
                let limit = 20.0 * deg.to_radians().max(1e-9).log10();
                if limit <= -30.0 {
                    Verdict::Good(deg, limit)
                } else if limit <= -20.0 {
                    Verdict::Marginal(deg, limit)
                } else {
                    let worse = if self.pilots[0].sigma2 >= self.pilots[1].sigma2 { 0 } else { 1 };
                    Verdict::Bad(format!(
                        "the reference is too noisy ({} worst): it would wobble B's phase by {deg:.1}° and spoil any null below {limit:.0} dB. A stronger reference, or a slower tracking setting",
                        name(worse)
                    ))
                }
            }
        }
    }

    /// The relative drift seen on the reference (Hz) and what it is at the listening slice.
    pub fn drift_hz(&self) -> Option<(f64, f64)> {
        let (fr, fl) = (self.streams[REF_A].fc, self.streams[LISTEN_A].fc);
        (self.drift.on && fr > 0.0).then(|| (self.drift.v / TWO_PI, self.drift.v / TWO_PI * fl / fr))
    }

    pub fn net(&mut self, m: NetMsg) {
        match m {
            NetMsg::Link { kiwi, ok, text } => {
                let k = &mut self.kiwis[kiwi];
                if k.link_ok != ok || k.link_text != text {
                    self.log.push(format!("{}: {text}", if kiwi == 0 { "A" } else { "B" }));
                }
                let k = &mut self.kiwis[kiwi];
                k.link_ok = ok;
                k.link_text = text;
                if !ok {
                    for s in [2 * kiwi, 2 * kiwi + 1] {
                        self.streams[s].reset();
                    }
                    self.pilots[kiwi].reset();
                    self.restart_drift();
                    self.link = None;
                }
            }
            NetMsg::Info { kiwi, info } => {
                let old = self.kiwis[kiwi].assumed();
                self.kiwis[kiwi].info = Some(*info);
                if (self.kiwis[kiwi].assumed() - old).abs() > 1e-12 && self.link.is_some() && !self.loopback {
                    self.say(format!(
                        "Kiwi {} retuned to a new clock correction ({:+.3} ppm): its slices restart; set adc_clock_ppm by hand on both Kiwis to avoid this",
                        if kiwi == 0 { "A" } else { "B" },
                        (self.kiwis[kiwi].assumed() - 1.0) * 1e6
                    ));
                }
            }
            NetMsg::Note { kiwi, text } => {
                self.say(format!("{}: {text}", if kiwi == 0 { "A" } else { "B" }));
            }
            NetMsg::Lost { kiwi, lost } => {
                if lost > self.kiwis[kiwi].lost {
                    let d = lost - self.kiwis[kiwi].lost;
                    self.say(format!("{}: {d} datagram{} lost on the network", if kiwi == 0 { "A" } else { "B" }, if d == 1 { "" } else { "s" }));
                }
                self.kiwis[kiwi].lost = lost;
            }
            NetMsg::Time { kiwi, map } => {
                self.kiwis[kiwi].map = Some(map);
            }
            NetMsg::Clock { kiwi, tick_bits, kind } => {
                self.kiwis[kiwi].tick_bits = tick_bits;
                self.kiwis[kiwi].kind = kind;
            }
            NetMsg::Slice { stream, fs_nom, fc, r, tps } => {
                let s = &mut self.streams[stream];
                // (a retune: it ran somewhere else before; the first slice isn't one)
                let changed = s.fs_nom > 0.0 && (s.fc != fc || s.tps != tps);
                s.reset();
                s.fs_nom = fs_nom;
                s.fc = fc;
                s.r = r;
                s.tps = tps;
                s.refused = None;
                if is_ref(stream) {
                    self.pilots[kiwi_of(stream)].reset();
                    self.restart_drift();
                } else if changed {
                    self.stale = true;
                    self.an.clear();
                    if stream == LISTEN_A {
                        self.delay = None;
                    }
                }
            }
            NetMsg::Refused { stream, msg } => {
                self.say(format!("{} {} slice: {msg}", if kiwi_of(stream) == 0 { "A" } else { "B" }, if is_ref(stream) { "reference" } else { "listening" }));
                self.streams[stream].refused = Some(msg);
            }
            NetMsg::Segment { stream, rtick, r } => {
                let k = kiwi_of(stream);
                if self.kiwis[k].t0.is_none() {
                    self.kiwis[k].t0 = Some(rtick);
                    if self.loopback {
                        self.kiwis[1 - k].t0 = Some(rtick); // (one Kiwi: one tick count)
                    }
                }
                let s = &mut self.streams[stream];
                s.reset();
                s.rtick = Some(rtick);
                s.r = r;
            }
            NetMsg::Samples { stream, index, iq } => self.streams[stream].push(index, &iq),
        }
    }

    fn restart_drift(&mut self) {
        self.drift.on = false;
        self.pending_a.clear();
    }

    /// The relative tick of sample `k` of a stream's current segment (None until it has one and its Kiwi a time map).
    fn tick(&self, stream: usize, k: f64) -> Option<f64> {
        let s = &self.streams[stream];
        let kw = &self.kiwis[kiwi_of(stream)];
        let rt = s.rtick?;
        kw.map?;
        Some(kw.rel(rt) + s.tps * k + kw.off(s.r))
    }
    /// A Kiwi's nominal clock (Hz): its listening slice's rate x 2R (or its reference's).
    fn c_nom(&self, kiwi: usize) -> f64 {
        for s in [2 * kiwi + 1, 2 * kiwi] {
            let st = &self.streams[s];
            if st.fs_nom > 0.0 && st.tps > 0.0 {
                return st.fs_nom * st.tps;
            }
        }
        self.kiwis[kiwi].map.map_or(66_666_600.0, |m| m.adc_hz)
    }

    /// The link between the two Kiwis' ticks, once both have a time map and a segment.
    fn ensure_link(&mut self) {
        if self.link.is_some() {
            return;
        }
        if self.loopback {
            if self.kiwis[0].t0.is_some() && self.kiwis[0].map.is_some() {
                self.link = Some(TimeLink { a0: 0.0, b0: 0.0, alpha: 1.0, refined: true });
            }
            return;
        }
        let (Some(ma), Some(mb)) = (self.kiwis[0].map, self.kiwis[1].map) else { return };
        let (Some(_), Some(_)) = (self.kiwis[0].t0, self.kiwis[1].t0) else { return };
        if !ma.valid() || !mb.valid() {
            return;
        }
        // A's map tick -> UTC -> B's tick; both relative to each Kiwi's t0
        let ta = self.kiwis[0].rel(ma.map_ticks);
        let utc = ma.map_utc;
        let tb = self.kiwis[1].rel(mb.map_ticks) + (utc - mb.map_utc) * mb.adc_hz;
        // (B's ticks per A tick: about 1 for two of a kind, 15 for an UberSDR's nanoseconds against a Kiwi's ADC ticks)
        let alpha = mb.adc_hz / ma.adc_hz;
        if !(alpha.is_finite() && alpha > 0.0) {
            return;
        }
        self.link = Some(TimeLink { a0: ta, b0: tb, alpha, refined: false });
        self.say(format!(
            "lined A and B up by their clocks ({} on A, {} on B)",
            time_src(&ma),
            time_src(&mb)
        ));
    }

    /// Process what has arrived: the reference carriers, then the listening slices. Each combined sample goes to `out`.
    pub fn process(&mut self, out: &mut dyn FnMut(&Out)) {
        self.ensure_link();
        for k in 0..2 {
            self.pilot_run(k);
        }
        self.drift_run();
        self.combine(out);
    }

    // ---- the reference carrier on one Kiwi

    fn pilot_run(&mut self, kiwi: usize) {
        let st = if kiwi == 0 { REF_A } else { REF_B };
        if self.tick(st, 0.0).is_none() || !self.streams[st].started {
            return;
        }
        let fs = self.streams[st].fs_nom;
        let c_nom = self.c_nom(kiwi);
        let p = &mut self.pilots[kiwi];
        match p.state {
            PilotState::Waiting | PilotState::Searching | PilotState::NotFound(_) => {
                p.state = if matches!(p.state, PilotState::NotFound(_)) { p.state } else { PilotState::Searching };
                let n = 1usize << ((fs * 1.0).log2().floor() as u32); // ~1 s: bins under 1 Hz... 2 Hz
                if self.streams[st].buf.len() < n {
                    return;
                }
                let s = &self.streams[st];
                let mut x: Vec<C64> = (0..n)
                    .map(|i| {
                        let w = 0.5 - 0.5 * (TWO_PI * i as f64 / n as f64).cos();
                        let v = s.buf[s.buf.len() - n + i];
                        C64::new(v.re as f64 * w, v.im as f64 * w)
                    })
                    .collect();
                FftPlanner::<f64>::new().plan_fft_forward(n).process(&mut x);
                let pw: Vec<f64> = x.iter().map(|c| c.norm_sqr()).collect();
                let df = fs / n as f64;
                // within +-600 Hz (a Kiwi without any clock correction is a few ppm off: ~100 Hz at 25 MHz)
                let kmax = (600.0 / df) as i64;
                let (mut best, mut bk) = (0.0, 0i64);
                for k in -kmax..=kmax {
                    let v = pw[k.rem_euclid(n as i64) as usize];
                    if v > best {
                        best = v;
                        bk = k;
                    }
                }
                // the noise: the median bin within +-5 kHz
                let kn = ((5000.0 / df) as i64).min(n as i64 / 2 - 1);
                let mut around: Vec<f64> = (-kn..=kn).map(|k| pw[k.rem_euclid(n as i64) as usize]).collect();
                around.sort_by(f64::total_cmp);
                let noise = around[around.len() / 2].max(1e-30);
                let at = |k: i64| pw[k.rem_euclid(n as i64) as usize].max(1e-30);
                let (l, m, r) = (at(bk - 1).ln(), at(bk).ln(), at(bk + 1).ln());
                let den = l - 2.0 * m + r;
                let frac = if den.abs() > 1e-12 { 0.5 * (l - r) / den } else { 0.0 };
                let wsum = n as f64 * 0.5;
                let level = db(best / (wsum * wsum));
                // SNR in 1 Hz: the peak against the median bin (a Hann bin is 1.5 df wide; the median of an exponential
                // spread is ln 2 of the mean)
                let snr = db(best / (noise / std::f64::consts::LN_2)) + db(1.5 * df);
                p.f_det = (bk as f64 + frac) * df;
                p.level_db = level;
                p.snr_db = snr;
                p.view = spectrum_view(&pw, n, df, p.f_det, wsum);
                p.fs = fs;
                if snr >= 30.0 {
                    p.state = PilotState::Locked;
                    p.sigma2 = 0.0;
                    p.psi_prev = [None, None];
                    p.amp0 = 0.0;
                    p.hop = ((fs * 0.005).round() as usize).max(8);
                    let wl = 2 * p.hop;
                    p.win = (0..wl).map(|i| (0.5 - 0.5 * (TWO_PI * (i as f64 + 0.5) / wl as f64).cos()) as f32).collect();
                    p.psi = None;
                    p.hist.clear();
                    let (f, lv, sn) = (p.f_det, level, snr);
                    self.say(format!("{}: reference found {:+.2} Hz from its centre, {lv:.0} dBFS, SNR {sn:.0} dB in 1 Hz", if kiwi == 0 { "A" } else { "B" }, f));
                    // track from the samples searched (the drift then starts at once)
                    let keep = n;
                    let s = &mut self.streams[st];
                    let drop = s.buf.len() - keep;
                    s.pop(drop);
                } else {
                    p.state = PilotState::NotFound(snr);
                    let s = &mut self.streams[st];
                    let drop = s.buf.len() - n / 2; // (search again with half new samples)
                    s.pop(drop);
                }
            }
            PilotState::Locked | PilotState::Lost => {
                let (hop, wl) = (p.hop, 2 * p.hop);
                let f_det = p.f_det;
                loop {
                    let s = &self.streams[st];
                    if s.buf.len() < wl {
                        break;
                    }
                    let k0 = s.base;
                    let Some(t0) = self.tick(st, k0 as f64) else { break };
                    let step_t = s.tps;
                    let tc = t0 + step_t * (wl as f64 - 1.0) / 2.0;
                    // mix by f_det on this Kiwi's own timeline: e^{-j 2 pi f_det t}, t = tick / c_nom; the window's
                    // sum then holds the carrier at its centre less that rotation, which is put back below
                    let ph0 = -TWO_PI * f_det * (t0 / c_nom);
                    let dph = -TWO_PI * f_det * step_t / c_nom;
                    let p = &self.pilots[kiwi];
                    let mut z = C64::new(0.0, 0.0);
                    for i in 0..wl {
                        let v = s.buf[i];
                        let rot = C64::from_polar(p.win[i] as f64, wrap(ph0 + dph * i as f64));
                        z += C64::new(v.re as f64, v.im as f64) * rot;
                    }
                    let amp = z.norm();
                    let p = &mut self.pilots[kiwi];
                    if p.amp0 == 0.0 {
                        p.amp0 = amp;
                    }
                    p.amp0 = if p.state == PilotState::Locked { 0.999 * p.amp0 + 0.001 * amp } else { p.amp0 };
                    p.fade_db = db((amp / p.amp0.max(1e-30)).powi(2));
                    let was = p.state;
                    // lost only after 100 ms (20 measurements) 20 dB down: a lost datagram's zeros, or a moment's
                    // fade, is bridged (the correction carries on along the drift's rate meanwhile)
                    p.low = if p.fade_db < -20.0 { p.low + 1 } else { 0 };
                    p.state = if p.low >= 20 { PilotState::Lost } else { PilotState::Locked };
                    if p.state == PilotState::Lost {
                        p.lost_blocks += 1;
                    }
                    if p.state != was {
                        let name = if kiwi == 0 { "A" } else { "B" };
                        if p.state == PilotState::Lost {
                            self.log.push(format!("{name}: reference lost (20 dB down): A + B paused"));
                        } else {
                            // gone over a second: its phase was carried along its rate meanwhile, which may be a cycle
                            // out by now, and at the listening frequency that is any angle: the setting is unsure
                            let secs = p.lost_blocks as f64 * p.hop as f64 / p.fs.max(1.0);
                            p.lost_blocks = 0;
                            if secs > 1.0 {
                                self.stale = true;
                                self.log.push(format!("{name}: reference back after {secs:.1} s: press Null or Peak again"));
                            } else {
                                self.log.push(format!("{name}: reference back"));
                            }
                        }
                    }
                    let p = &mut self.pilots[kiwi];
                    if p.state == PilotState::Locked && p.low == 0 {
                        let a = z.arg();
                        let psi = match p.psi {
                            Some(prev) => prev + wrap(a - prev),
                            None => a,
                        };
                        p.psi = Some(psi);
                        if let [Some(p1), Some(p2)] = p.psi_prev {
                            let e = psi - 2.0 * p1 + p2;
                            let e2 = e * e / 6.0;
                            // (an average over ~2 s: 400 measurements; the first ones count fully)
                            p.sigma2 = if p.sigma2 == 0.0 { e2 } else { p.sigma2 + (e2 - p.sigma2) / 400.0 };
                        }
                        p.psi_prev = [Some(psi), p.psi_prev[0]];
                        // the carrier's own phase: put the mixing back
                        let phi = psi + TWO_PI * f_det * (tc / c_nom);
                        p.hist.push_back((tc, phi));
                        while p.hist.len() > 2000 {
                            p.hist.pop_front();
                        }
                        if kiwi == 0 {
                            self.pending_a.push_back((tc, phi));
                        }
                    }
                    let s = &self.streams[st];
                    let p = &mut self.pilots[kiwi];
                    p.recent.extend(s.buf.iter().take(hop).copied());
                    let nview = 1usize << ((fs * 0.5).log2().floor() as u32);
                    while p.recent.len() > nview {
                        p.recent.pop_front();
                    }
                    p.view_due += 1;
                    if p.view_due >= 200 && p.recent.len() == nview {
                        p.view_due = 0;
                        let wsum = nview as f64 * 0.5;
                        let mut x: Vec<C64> = p
                            .recent
                            .iter()
                            .enumerate()
                            .map(|(i, v)| C64::new(v.re as f64, v.im as f64) * (0.5 - 0.5 * (TWO_PI * i as f64 / nview as f64).cos()))
                            .collect();
                        FftPlanner::<f64>::new().plan_fft_forward(nview).process(&mut x);
                        let pw: Vec<f64> = x.iter().map(|c| c.norm_sqr()).collect();
                        p.view = spectrum_view(&pw, nview, fs / nview as f64, p.f_det, wsum);
                        // the level now
                        p.level_db = p.view.iter().map(|v| v.1 as f64).fold(-300.0, f64::max);
                    }
                    self.streams[st].pop(hop);
                }
            }
        }
    }

    // ---- the drift: A's and B's reference phases at the same instant

    fn drift_run(&mut self) {
        let Some(link) = self.link else { return };
        if self.pilots[0].state != PilotState::Locked || self.pilots[1].state != PilotState::Locked {
            if self.pending_a.len() > 400 {
                self.pending_a.clear();
            }
            return;
        }
        let c_a = self.c_nom(0);
        while let Some(&(ta, pa)) = self.pending_a.front() {
            let tb = link.map(ta);
            let hb = &self.pilots[1].hist;
            let Some(&(last_t, _)) = hb.back() else { break };
            if last_t < tb {
                break; // (B's reference hasn't got there yet)
            }
            self.pending_a.pop_front();
            let Some(&(first_t, _)) = hb.front() else { break };
            if first_t > tb {
                continue;
            }
            // B's phase at tb, linear between its measurements (they are 5 ms apart: the carrier turns little)
            let i = hb.partition_point(|&(t, _)| t <= tb).max(1);
            let (t1, p1) = hb[i - 1];
            let (t2, p2) = hb[i.min(hb.len() - 1)];
            let pb = if t2 > t1 { p1 + (p2 - p1) * (tb - t1) / (t2 - t1) } else { p1 };
            let dmeas = pa - pb;
            let d = &mut self.drift;
            if !d.on {
                // start: D now, and its rate from the two Kiwis' carrier offsets (A minus B)
                d.d = dmeas;
                d.v = TWO_PI * (self.pilots[0].f_det - self.pilots[1].f_det);
                d.v_slow = d.v;
                d.t = ta;
                d.on = true;
                continue;
            }
            let dt = (ta - d.t) / c_a;
            if dt <= 0.0 {
                continue;
            }
            // a second-order loop (zeta 0.707) of noise bandwidth B_L = track_hz: wn = 8 zeta B_L / (1 + 4 zeta^2)
            // rad/s; the gains for this step
            let zeta = 0.707;
            let wn = 8.0 * zeta * self.track_hz / (1.0 + 4.0 * zeta * zeta);
            let g1 = (2.0 * zeta * wn * dt).min(1.0);
            let g2 = (wn * dt).powi(2);
            let pred = d.d + d.v * dt;
            let r = wrap(dmeas - pred); // (a slip of 2 pi in either Kiwi's unwrapping is no step in D)
            d.d = pred + g1 * r;
            d.v += g2 / dt * r;
            d.t = ta;
            let k = (dt / 10.0).min(1.0);
            d.v_slow += k * (d.v - d.v_slow);
        }
        // alpha from the clocks: B's tick rate over A's = (B's assumed clock x (1 + e_B)) / (A's x (1 + e_A)), with
        // e_B - e_A = (rate of D) / (2 pi f_R)
        if !self.loopback && self.drift.on {
            let f_r = self.streams[REF_A].fc;
            if f_r > 0.0 {
                let ca = self.c_nom(0) * self.kiwis[0].assumed();
                let cb = self.c_nom(1) * self.kiwis[1].assumed();
                let alpha = cb / ca * (1.0 + self.drift.v_slow / (TWO_PI * f_r));
                if let Some(l) = self.link.as_mut() {
                    if (alpha / l.alpha - 1.0).abs() > 1e-12 {
                        l.set_alpha(self.drift.t, alpha);
                    }
                }
            }
        }
    }

    /// D at A tick `t` (extrapolated along its rate from the last measurement).
    fn d_at(&self, t: f64, c_a: f64) -> f64 {
        self.drift.d + self.drift.v * (t - self.drift.t) / c_a
    }

    // ---- the listening slices

    fn combine(&mut self, out: &mut dyn FnMut(&Out)) {
        if self.link.is_none() {
            return;
        }
        let (Some(_), Some(_)) = (self.tick(LISTEN_A, 0.0), self.tick(LISTEN_B, 0.0)) else { return };
        if !self.streams[LISTEN_A].started {
            return;
        }
        let c_a = self.c_nom(0);
        let fs = self.streams[LISTEN_A].fs_nom;
        let k_s = self.streams[LISTEN_A].fc / self.streams[REF_A].fc.max(1.0);
        let correct = self.drift_on && self.drift.on && !self.loopback && !self.no_ref;
        let lambda = self.prepare(fs);
        let tps_b = self.streams[LISTEN_B].tps;
        let late = (fs * 0.5) as usize;
        loop {
            let sa = &self.streams[LISTEN_A];
            let Some(&a) = sa.buf.front() else { break };
            let ka = sa.base;
            let ta = self.tick(LISTEN_A, ka as f64).unwrap();
            // (the link as it is now: a delay correction made after the last frame applies at once)
            let tb = self.link.unwrap().map(ta);
            let tb0 = self.tick(LISTEN_B, 0.0).unwrap();
            let pos = (tb - tb0) / tps_b;
            let sb = &self.streams[LISTEN_B];
            let b = match self.interp.at(&sb.buf, sb.base, pos) {
                Some(b) => Some(b),
                None if pos + (HALF as f64) + 1.0 > sb.end() as f64 && sa.buf.len() <= late => break, // (wait for B)
                None => None,
            };
            let b = b.unwrap_or_else(|| {
                self.b_missing += 1;
                C32::new(0.0, 0.0)
            });
            // drop what B no longer needs
            let keep_from = (pos.floor() as i64 - HALF - 2).max(0) as u64;
            if keep_from > sb.base {
                let n = (keep_from - sb.base) as usize;
                self.streams[LISTEN_B].pop(n);
            }
            self.streams[LISTEN_A].pop(1);
            let theta = if correct { k_s * self.d_at(ta, c_a) } else { 0.0 };
            let rot = C64::from_polar(1.0, wrap(theta));
            let bc = C64::new(b.re as f64, b.im as f64) * rot;
            let bc32 = C32::new(bc.re as f32, bc.im as f32);
            self.put(a, bc32, ta, lambda, fs, out);
        }
    }

    /// Before a batch of samples: the combiner sized for this rate, with its weights for what's chosen. Returns the
    /// averages' memory per analyser frame.
    fn prepare(&mut self, fs: f64) -> f64 {
        // A + B only with a reference good enough (or none needed): otherwise A alone, until it is
        let combine_ok = self.verdict().ok();
        self.paused = !combine_ok && self.source == Source::Diversity;
        let nc = Fdc::size_for(fs);
        if self.fdc.n != nc {
            self.fdc = Fdc::new(nc);
            self.wk = None;
            self.wk_eff = None;
        }
        let (ga, wt) = self.fdc_weights(combine_ok);
        self.fdc.set(ga, &wt);
        self.w = self.w_target;
        (-(self.an.n as f64 / 2.0) / (fs * self.avg_s.max(0.05))).exp()
    }

    /// One sample of A and of B' (aligned, drift-corrected) into the combiner, and what it puts out into the analyser.
    fn put(&mut self, a: C32, b: C32, t: f64, lambda: f64, fs: f64, out: &mut dyn FnMut(&Out)) {
        // the analyser takes them as the combiner puts them out: A, B' and what is heard, delayed alike, so the
        // meters show what is heard as measured, not as the weights say it should be
        let mut frames = 0u32;
        let an = &mut self.an;
        self.fdc.push(a, b, t, &mut |a, b, y, t| {
            out(&Out { a, b, y, t });
            if t.is_finite() && an.push(a, b, Some(y), lambda) {
                frames += 1;
            }
        });
        for _ in 0..frames {
            self.frame_done(fs);
        }
    }

    /// A recording's samples (A and B' as they were combined: `KDIV_DUMP`) through the combiner, the analyser and
    /// the weights, as live ones go: for `combtest`. Needs the listening slice told (`NetMsg::Slice`) and `no_ref`.
    pub fn feed_aligned(&mut self, ab: &[(C32, C32)], t0: f64, out: &mut dyn FnMut(&Out)) {
        let fs = self.streams[LISTEN_A].fs_nom;
        let lambda = self.prepare(fs);
        for (i, &(a, b)) in ab.iter().enumerate() {
            self.put(a, b, t0 + i as f64, lambda, fs, out);
        }
    }
    /// The combiner's coefficients as `prepare` will set them now: A's, and B's per bin.
    pub fn combiner_weights(&self) -> (f32, Vec<C64>) {
        self.fdc_weights(self.verdict().ok())
    }

    /// After each analyser frame: the automatic weight, and now and then the delay.
    fn frame_done(&mut self, fs: f64) {
        if self.y_restart.is_some_and(|at| self.an.frames >= at) {
            self.y_restart = None;
            self.an.restart_y();
        }
        let fc = self.streams[LISTEN_A].fc;
        let (lo, hi) = (self.band.0 - fc, self.band.1 - fc);
        // a fresh connection: B at A's level once the passband has been measured (~0.2 s), unless already set
        if !self.touched && hi > lo && self.an.frames >= 20 && self.auto == Auto::Off {
            self.reset_weight();
            self.touched = true;
        }
        if hi > lo && self.an.frames >= 4 && !self.paused {
            let peak = match self.auto {
                Auto::Off => None,
                Auto::Null => Some(false),
                Auto::Peak => Some(true),
            };
            if let Some((one, wk)) = peak.and_then(|p| self.weights_for(p)) {
                self.use_weights(one, wk);
            }
        }
        // the delay: every ~2 s of frames (from a fresh average each time), unless one Kiwi stands for both; only
        // while the reference is good (before that B's phase isn't settled)
        if !self.loopback && (!self.verdict().ok() || !(self.drift.on || self.no_ref)) {
            self.an.clear_delay();
            return;
        }
        let per = ((fs * 2.0) / (self.an.n as f64 / 2.0)) as u32;
        if !self.loopback && self.an.g_frames >= per.max(8) {
            self.t_delay += 1;
            let d = self.an.delay(0.4);
            self.delay = d;
            self.an.clear_delay();
            if let (Some((d, sd, _)), Some(link)) = (d, self.link.as_mut()) {
                // apply only a sure measurement (standard error under 0.05 sample: a few degrees at the band's edge):
                // all of it the first time. Later ('keep lined up', for slow drift between the receivers' clocks), not
                // one measurement but the median of 6 or more since the last correction, and only when it stands
                // clear of how much they actually scatter (receivers whose antennas or front ends differ give
                // measurements that wander more than each one's own error says: acting on each would chase that);
                // then half of it.
                // A gross offset is another matter: two UberSDRs' clocks were found 0.2 to 0.6 ms apart (40 to 120
                // samples at 192 kS/s), a different figure each session. Left in, 100 samples turn the phase between
                // A and B a full circle every 2 kHz, which no one weight can follow, and even per-bin weights nulled
                // 20 dB less. On fading short-wave stations each measurement of it is only good to a few samples
                // (-100, -101, -108, -99, -107, -88, ...: each station's paths add their own delay), so never 'sure'.
                // So an offset of 50 µs or more is applied whole, whenever it shows, once the median of the last five
                // to nine measurements (each good to 60 µs: on the 16 m band they came as -390 ± 5 to 40 µs) stands
                // five times clear of their own scatter. Less than that is left alone: per-bin weights take it up
                // (50 µs is 0.015 rad across a bin), a band's noise and its stations can differ by 10 µs in what they
                // say, and once lined up the 31 m band's measurements still scatter by 25 µs.
                let tps_a = self.streams[LISTEN_A].tps;
                let first = !link.refined;
                let mut apply = 0.0;
                let within = d.abs() <= fs * 0.004;
                let mut gross = None;
                if within && sd <= 60e-6 * fs {
                    self.delay_all.push_back(d);
                    if self.delay_all.len() > 9 {
                        self.delay_all.pop_front();
                    }
                    if self.delay_all.len() >= 5 && (first || self.keep_aligned) {
                        let mut v: Vec<f64> = self.delay_all.iter().copied().collect();
                        v.sort_by(f64::total_cmp);
                        let med = v[v.len() / 2];
                        let mut dev: Vec<f64> = v.iter().map(|x| (x - med).abs()).collect();
                        dev.sort_by(f64::total_cmp);
                        let se = 1.4826 * dev[dev.len() / 2] / (v.len() as f64).sqrt();
                        if med.abs() >= 50e-6 * fs && med.abs() > 5.0 * se {
                            gross = Some(med);
                        }
                    }
                }
                // (the first measurement: also one that stands eight times clear of its own error, if that is small)
                let clear = within && sd <= 0.5 && d.abs() >= 8.0 * sd;
                let by_first = first && (sd <= 0.05 || clear) && within;
                if by_first {
                    apply = d;
                } else if let Some(g) = gross {
                    apply = g;
                    self.log.push(format!("A and B were {:+.1} µs apart ({g:+.1} samples): lined up", g / fs * 1e6));
                } else if sd <= 0.05 && within && !first && self.keep_aligned {
                    self.delay_hist.push_back(d);
                    if self.delay_hist.len() >= 6 {
                        let mut v: Vec<f64> = self.delay_hist.iter().copied().collect();
                        v.sort_by(f64::total_cmp);
                        let med = v[v.len() / 2];
                        let mut dev: Vec<f64> = v.iter().map(|x| (x - med).abs()).collect();
                        dev.sort_by(f64::total_cmp);
                        let se = 1.4826 * dev[dev.len() / 2] / (v.len() as f64).sqrt();
                        if med.abs() > (3.0 * se).max(0.01) {
                            apply = 0.5 * med;
                        } else if self.delay_hist.len() > 12 {
                            self.delay_hist.pop_front();
                        }
                    }
                }
                if sd <= 0.05 && within {
                    self.delay_recent.push_back(d / fs);
                    if self.delay_recent.len() > 10 {
                        self.delay_recent.pop_front();
                    }
                }
                if apply != 0.0 {
                    link.b0 += apply * tps_a * link.alpha;
                    link.refined = true;
                    self.delay_applied_s += apply / fs;
                    self.delay_all.clear();
                    self.delay_hist.clear();
                    // (a move that turns the passband's phase by more than a few degrees: a weight set once was worked
                    // out for the old alignment. One kept adjusted follows by itself)
                    let f_pb = (self.band.0 + self.band.1) / 2.0 - self.streams[LISTEN_A].fc;
                    if (TWO_PI * f_pb * apply / fs).abs() > 0.05 {
                        self.stale = true;
                    }
                    if by_first {
                        let msg = format!("lined A and B up by correlation: B moved {:+.3} µs (± {:.3} µs)", apply / fs * 1e6, sd / fs * 1e6);
                        self.log.push(msg);
                    }
                }
            }
        }
    }

    /// The analyser's noise floors (per bin: the 20th percentile of its bins across the slice) for A and B.
    fn floors(&self) -> (f64, f64) {
        let n = self.an.n as i64;
        let kmax = (0.4 * self.an.n as f64) as i64;
        let pct = |v: &[f64]| -> f64 {
            let mut all: Vec<f64> = (-kmax..=kmax).map(|k| v[k.rem_euclid(n) as usize]).collect();
            all.sort_by(f64::total_cmp);
            all[all.len() / 5].max(1e-30)
        };
        (pct(&self.an.saa), pct(&self.an.sbb))
    }
    /// The noise as A and B have it together, per analyser bin: (N_A, N_B, N_AB) averaged over the slice's quiet
    /// bins (both below their own 30th percentile). N_AB says how much of the noise is the same at both: on one
    /// antenna the band's noise comes down the same cable, |N_AB|^2 near N_A N_B; on two, each its own, N_AB near 0.
    fn noise_cov(&self) -> (f64, f64, C64) {
        let n = self.an.n as i64;
        let kmax = (0.4 * self.an.n as f64) as i64;
        let pct = |v: &[f64], q: f64| -> f64 {
            let mut all: Vec<f64> = (-kmax..=kmax).map(|k| v[k.rem_euclid(n) as usize]).collect();
            all.sort_by(f64::total_cmp);
            all[((all.len() as f64 * q) as usize).min(all.len() - 1)]
        };
        let (qa, qb) = (pct(&self.an.saa, 0.3), pct(&self.an.sbb, 0.3));
        let (mut a, mut b, mut c, mut m) = (0.0, 0.0, C64::new(0.0, 0.0), 0usize);
        for k in -kmax..=kmax {
            let i = k.rem_euclid(n) as usize;
            if self.an.saa[i] <= qa && self.an.sbb[i] <= qb {
                a += self.an.saa[i];
                b += self.an.sbb[i];
                c += self.an.sab[i];
                m += 1;
            }
        }
        if m == 0 {
            let (fa, fb) = self.floors();
            return (fa, fb, C64::new(0.0, 0.0));
        }
        (a / m as f64, b / m as f64, c / m as f64)
    }
    /// Peak's weight: the maximum-SNR combiner. With X = (A, B), R_x their covariance in the passband (signal and
    /// noise) and R_n the noise's (`noise_cov`, scaled to the same bins), the weights v maximising
    /// (v^H R_x v) / (v^H R_n v) (the largest generalised eigenvector) give the best signal against noise there is.
    /// That is maximal-ratio combining when the two noises are each receiver's own, close to the cleaner receiver alone
    /// when they share their noise (one antenna: adding the other then adds only its own extra noise), and it steers
    /// away from a noise that reaches the antennas differently from the signal. Returned as B's weight against A's.
    /// With it, the eigenvalue: the combined signal-plus-noise against the noise, 1 where there is only noise.
    fn max_snr_of(aa: f64, bb: f64, ab: C64, na: f64, nb: f64, nab: C64) -> Option<(C64, f64)> {
        // R_x = [[aa, ab], [ab*, bb]], R_n likewise; M = R_n^-1 R_x
        let det = na * nb - nab.norm_sqr();
        if !(det > 0.0) || aa <= 0.0 || bb <= 0.0 {
            return None;
        }
        let (rx11, rx12, rx21, rx22) = (C64::new(aa, 0.0), ab, ab.conj(), C64::new(bb, 0.0));
        let (i11, i12, i21, i22) = (C64::new(nb / det, 0.0), -nab / det, -nab.conj() / det, C64::new(na / det, 0.0));
        let m11 = i11 * rx11 + i12 * rx21;
        let m12 = i11 * rx12 + i12 * rx22;
        let m21 = i21 * rx11 + i22 * rx21;
        let m22 = i21 * rx12 + i22 * rx22;
        // the larger eigenvalue of M, and its eigenvector
        let tr = m11 + m22;
        let disc = ((m11 - m22) * (m11 - m22) + m12 * m21 * 4.0).sqrt();
        let l1 = (tr + disc) * 0.5;
        let l2 = (tr - disc) * 0.5;
        let l = if l1.re >= l2.re { l1 } else { l2 };
        let v = if m12.norm() > (l - m11).norm() * 1e-12 && m12.norm() > 0.0 { (m12, l - m11) } else { (l - m22, m21) };
        // y = v^H X = conj(v0) A + conj(v1) B: B's weight against A's is conj(v1 / v0)
        if v.0.norm() <= 0.0 {
            return None;
        }
        let w = (v.1 / v.0).conj();
        w.is_finite().then_some((w, l.re))
    }

    /// The combiner's bin of an analyser bin.
    fn cbin(&self, i: usize) -> usize {
        let na = self.an.n as i64;
        let k = if i as i64 >= na / 2 { i as i64 - na } else { i as i64 };
        // (the nearest: rounding towards zero took each bin's weight from the spectrum half a bin further out than
        // where the filter applies it, which cost a null about 2 dB)
        (2 * k * self.fdc.n as i64 + na).div_euclid(2 * na).rem_euclid(self.fdc.n as i64) as usize
    }
    /// A null's weight (Wiener: what leaves the least of what B shares with A) from sums of the spectra.
    fn null_of(_aa: f64, bb: f64, ab: C64) -> Option<C64> {
        (bb > 0.0).then(|| -ab / bb)
    }
    /// The weights for the passband: the one figure, and per combiner bin (the bins over the passband, a bin either
    /// side, get their own; the rest the one figure). `peak` false: null.
    fn weights_for(&self, peak: bool) -> Option<(C64, Vec<C64>)> {
        let (fs, fc) = self.listen();
        let (lo, hi) = (self.band.0 - fc, self.band.1 - fc);
        if hi <= lo || fs <= 0.0 {
            return None;
        }
        let (fa, fb) = self.floors();
        let (aa, bb, ab) = self.an.band(lo, hi, fs);
        let width = ((hi - lo) / fs * self.an.n as f64).round().max(1.0) + 1.0;
        let (nna, nnb, nnab) = self.noise_cov();
        let one = if peak { Self::max_snr_of(aa, bb, ab, nna * width, nnb * width, nnab * width)?.0 } else { Self::null_of(aa, bb, ab)? };
        let _ = (fa, fb);
        // per combiner bin: the analyser's bins summed into it
        let nc = self.fdc.n;
        let mut sum = vec![(0.0f64, 0.0f64, C64::new(0.0, 0.0), 0usize); nc];
        for i in 0..self.an.n {
            let j = self.cbin(i);
            sum[j].0 += self.an.saa[i];
            sum[j].1 += self.an.sbb[i];
            sum[j].2 += self.an.sab[i];
            sum[j].3 += 1;
        }
        let df = fs / nc as f64;
        let mut wk = vec![one; nc];
        let mut inside = vec![false; nc];
        for (j, w) in wk.iter_mut().enumerate() {
            let k = if j >= nc / 2 { j as f64 - nc as f64 } else { j as f64 };
            let f = k * df;
            if f < lo - df || f > hi + df {
                continue;
            }
            inside[j] = true;
            // (with its neighbours, for a steadier estimate)
            let (mut a, mut b, mut c, mut m) = (0.0, 0.0, C64::new(0.0, 0.0), 0usize);
            for d in [nc - 1, 0, 1] {
                let x = sum[(j + d) % nc];
                a += x.0;
                b += x.1;
                c += x.2;
                m += x.3;
            }
            let coh = (c.norm_sqr() / (a * b).max(1e-300)).clamp(0.0, 1.0);
            // a null: as far as this bin holds a signal both share (its coherence), its own weight; the rest, the
            // passband's one. Where there's only noise there's nothing to cancel, and leaving its estimate (near 0) in
            // would make the weights spike round a lone carrier: a spike needs a long filter, and the combiner's
            // half-frame one would smear it (a carrier's null fell from -46 to -22 dB that way).
            // A peak: as far as this bin holds a signal at all, at either receiver (its combined SNR r, from the
            // eigenvalue: r / (1 + r)). Coherence is the wrong measure there: where the signal has faded out of one
            // receiver the two aren't alike, and that is just where the bin needs its own weight (the other receiver's).
            // On fading broadcast stations this gave 0.1 to 0.6 dB more SNR, 0.2 to 1.2 dB in the deepest fades.
            let got = if peak {
                Self::max_snr_of(a, b, c, nna * m as f64, nnb * m as f64, nnab * m as f64).map(|(v, l)| {
                    let r = (l - 1.0).max(0.0);
                    (v, r / (1.0 + r))
                })
            } else {
                Self::null_of(a, b, c).map(|v| (v, coh))
            };
            if let Some((v, g)) = got {
                *w = v * g + one * (1.0 - g);
            }
        }
        // outside the passband: from the passband's top edge round (through fs/2) to its bottom edge, linearly. A
        // step in the weights (to one figure outside, say) would need a long filter, and the half-frame one the
        // combiner can run would smear it into the passband: continuous weights it follows closely
        let ins: Vec<usize> = (0..nc).filter(|&j| inside[j]).collect();
        if let (Some(&first), Some(&last)) = (ins.iter().min_by_key(|&&j| (j + nc / 2) % nc), ins.iter().max_by_key(|&&j| (j + nc / 2) % nc)) {
            // (in signed-frequency order: `first` the lowest, `last` the highest)
            let (w_hi, w_lo) = (wk[last], wk[first]);
            let gap = (first + nc - last) % nc; // bins from the top edge round to the bottom one
            for step in 1..gap {
                let j = (last + step) % nc;
                let t = step as f64 / gap as f64;
                wk[j] = w_hi * (1.0 - t) + w_lo * t;
            }
        }
        Some((one, wk))
    }
    /// The weights Null or Peak worked out, put to use: the passband's one figure and the per-bin ones.
    fn use_weights(&mut self, one: C64, wk: Vec<C64>) {
        self.w_target = one;
        self.wk_eff = Some(self.fdc.effective(&wk));
        self.wk = Some(wk);
        self.stale = false;
    }
    /// The weight at an analyser bin, as the combiner applies it.
    fn weight_at(&self, i: usize) -> C64 {
        match (&self.wk, &self.wk_eff) {
            (Some(_), Some(v)) if v.len() == self.fdc.n => v[self.cbin(i)],
            _ => self.w_target,
        }
    }
    /// The combiner's weights now: A's coefficient and B's per bin, for what's chosen.
    fn fdc_weights(&self, combine_ok: bool) -> (f32, Vec<C64>) {
        let n = self.fdc.n;
        let zero = C64::new(0.0, 0.0);
        match self.source {
            Source::A | Source::Stereo => (1.0, vec![zero; n]),
            Source::B => (0.0, vec![C64::new(1.0, 0.0); n]),
            Source::Diversity if !combine_ok => (1.0, vec![zero; n]),
            Source::Diversity => {
                // (B weighted above A: the sum scaled down by that weight, so the stronger part stays at its own level
                // and nothing runs past full scale: Peak on a noisier A weights B by up to x100)
                let g = self.out_scale();
                match &self.wk {
                    Some(v) if v.len() == n => (g as f32, v.iter().map(|w| w * g).collect()),
                    _ => (g as f32, vec![self.w_target * g; n]),
                }
            }
        }
    }
    /// What A + w B' is scaled by: 1, or 1 / |w| when B's weight is above 1.
    pub fn out_scale(&self) -> f64 {
        1.0 / self.w_target.norm().max(1.0)
    }
    /// What you hear at analyser bin i, as power. With Null's or Peak's per-bin weights: measured from the combiner's
    /// output (averaged as A's and B's spectra are), so a null reads as deep as it is. Worked out from the weights it
    /// read up to 20 dB deeper than what was heard: the weights were fitted to the very spectra they were then judged
    /// on, and the filter is smoother than its bins. With one weight (set by hand, or A or B alone) it is worked out:
    /// that is exact, and follows the sliders at once.
    fn yy(&self, i: usize) -> f64 {
        if self.wk.is_some() && self.source == Source::Diversity && !self.paused && self.an.y_frames > 0 {
            return self.an.syy[i];
        }
        self.yy_from_weights(i)
    }
    /// What the weights now set would give at analyser bin i (from the cross-spectra and the weight there).
    fn yy_from_weights(&self, i: usize) -> f64 {
        let w = self.weight_at(i);
        match self.source {
            Source::A | Source::Stereo => self.an.saa[i],
            Source::B => self.an.sbb[i],
            Source::Diversity if self.paused => self.an.saa[i],
            Source::Diversity => {
                let g = self.out_scale();
                (g * g * (self.an.saa[i] + w.norm_sqr() * self.an.sbb[i] + 2.0 * (w.conj() * self.an.sab[i]).re)).max(0.0)
            }
        }
    }
    /// What the weight pad draws: the passband's sums, and where Null and Peak would put B's one weight now.
    pub fn pad(&self) -> Option<Pad> {
        let (fs, fc) = self.listen();
        let (lo, hi) = (self.band.0 - fc, self.band.1 - fc);
        if self.an.frames < 2 || hi <= lo || fs <= 0.0 {
            return None;
        }
        let (aa, bb, ab) = self.an.band(lo, hi, fs);
        if aa <= 0.0 || bb <= 0.0 {
            return None;
        }
        let width = ((hi - lo) / fs * self.an.n as f64).round().max(1.0) + 1.0;
        let (na, nb, nab) = self.noise_cov();
        Some(Pad { aa, bb, ab, null: Self::null_of(aa, bb, ab), peak: Self::max_snr_of(aa, bb, ab, na * width, nb * width, nab * width).map(|x| x.0) })
    }
    /// The passband's levels (dBFS): A, B' and the output with the weight now, and the coherence of A and B' (0..1).
    pub fn meters(&self) -> Option<(f64, f64, f64, f64)> {
        let (fs, fc) = self.listen();
        let (lo, hi) = (self.band.0 - fc, self.band.1 - fc);
        if self.an.frames < 2 || hi <= lo || fs <= 0.0 {
            return None;
        }
        let (aa, bb, ab) = self.an.band(lo, hi, fs);
        let n = self.an.n as i64;
        let (k0, k1) = ((lo / fs * self.an.n as f64).round() as i64, (hi / fs * self.an.n as f64).round() as i64);
        let yy: f64 = (k0.min(k1)..=k0.max(k1)).map(|k| self.yy(k.rem_euclid(n) as usize)).sum();
        Some((db(aa), db(bb), db(yy), ab.norm_sqr() / (aa * bb).max(1e-30)))
    }
    /// The SNR (dB) in the passband of A, B and what you hear, all measured the same way, from the averaged spectra:
    /// the passband's power against the slice's noise floor (the 20th percentile of its bins, times the passband's
    /// width). What you hear is A + w B', whose spectrum follows from the cross-spectra. When A and B hear the same
    /// noise (one antenna, or a noise both share), combining gains nothing here; when their noise differs, Peak gains
    /// up to 3 dB; while one of them fades, more.
    pub fn snrs(&self) -> Option<(f64, f64, f64)> {
        let (fs, fc) = self.listen();
        let (lo, hi) = (self.band.0 - fc, self.band.1 - fc);
        if self.an.frames < 4 || hi <= lo || fs <= 0.0 {
            return None;
        }
        let n = self.an.n as i64;
        let kmax = (0.4 * self.an.n as f64) as i64;
        if self.source == Source::B {
            return None;
        }
        let yy = |i: usize| self.yy(i);
        let one = |f: &dyn Fn(usize) -> f64| -> f64 {
            let mut all: Vec<f64> = (-kmax..=kmax).map(|k| f(k.rem_euclid(n) as usize)).collect();
            all.sort_by(f64::total_cmp);
            let floor = all[all.len() / 5].max(1e-30);
            let (k0, k1) = ((lo / fs * self.an.n as f64).round() as i64, (hi / fs * self.an.n as f64).round() as i64);
            let band: f64 = (k0..=k1).map(|k| f(k.rem_euclid(n) as usize)).sum();
            let noise = floor * (k1 - k0 + 1) as f64;
            db(((band - noise) / noise).max(1e-6))
        };
        Some((one(&|i| self.an.saa[i]), one(&|i| self.an.sbb[i]), one(&yy)))
    }

    /// How deep the output is below A across the passband (dB, from the averaged spectra), in `step` Hz bands: a
    /// single weight cancels exactly at one frequency; how flat this is says how well it does across the rest.
    pub fn null_profile(&self, step: f64) -> Vec<(f64, f64)> {
        let (fs, fc) = self.listen();
        let (lo, hi) = (self.band.0 - fc, self.band.1 - fc);
        let n = self.an.n as i64;
        let mut v = Vec::new();
        let mut f = lo;
        while f < hi - 1.0 {
            let (k0, k1) = ((f / fs * self.an.n as f64).round() as i64, ((f + step) / fs * self.an.n as f64).round() as i64);
            let (mut a, mut y) = (0.0, 0.0);
            for k in k0..k1.max(k0 + 1) {
                let i = k.rem_euclid(n) as usize;
                a += self.an.saa[i];
                y += self.yy(i);
            }
            // (Hz from the slice centre)
            v.push((f + step / 2.0, db(y) - db(a)));
            f += step;
        }
        v
    }

    /// Across the whole slice (its usable 80 %), what you hear against A (dB), and the worst 1 kHz band of it: a weight
    /// running away anywhere shows here, in or out of the passband.
    pub fn slice_gain(&self) -> Option<(f64, f64)> {
        let (fs, _) = self.listen();
        if self.an.frames < 2 || fs <= 0.0 {
            return None;
        }
        let n = self.an.n as i64;
        let kmax = (0.4 * self.an.n as f64) as i64;
        let per = ((1000.0 / fs * self.an.n as f64).round() as i64).max(1);
        let (mut ta, mut ty, mut worst) = (0.0, 0.0, f64::MIN);
        let mut k = -kmax;
        while k < kmax {
            let (mut a, mut y) = (0.0, 0.0);
            for j in k..(k + per).min(kmax) {
                let i = j.rem_euclid(n) as usize;
                a += self.an.saa[i];
                y += self.yy(i);
            }
            ta += a;
            ty += y;
            worst = worst.max(db(y) - db(a));
            k += per;
        }
        Some((db(ty) - db(ta), worst))
    }

    /// How alike A and B are across the passband, in `step` Hz bands: 1 - coherence (dB), the deepest any weight there
    /// could null.
    pub fn coherence_profile(&self, step: f64) -> Vec<(f64, f64)> {
        let (fs, fc) = self.listen();
        let (lo, hi) = (self.band.0 - fc, self.band.1 - fc);
        let n = self.an.n as i64;
        let mut v = Vec::new();
        let mut f = lo;
        while f < hi - 1.0 {
            let (k0, k1) = ((f / fs * self.an.n as f64).round() as i64, ((f + step) / fs * self.an.n as f64).round() as i64);
            let mut worst: f64 = 0.0;
            for k in k0..k1.max(k0 + 1) {
                let i = k.rem_euclid(n) as usize;
                let g = self.an.sab[i].norm_sqr() / (self.an.saa[i] * self.an.sbb[i]).max(1e-300);
                worst = worst.max(1.0 - g.min(1.0));
            }
            v.push((f + step / 2.0, db(worst.max(1e-9))));
            f += step;
        }
        v
    }

    /// Set the weights to null or peak the passband now (one shot): per bin across it.
    pub fn null_now(&mut self) -> bool {
        self.set_weights(false)
    }
    pub fn peak_now(&mut self) -> bool {
        self.set_weights(true)
    }
    fn set_weights(&mut self, peak: bool) -> bool {
        if !self.verdict().ok() || self.an.frames < 4 {
            return false;
        }
        match self.weights_for(peak) {
            Some((one, wk)) => {
                self.use_weights(one, wk);
                self.touched = true;
                // (0.3 s: the combiner's delay and its glide to the new weights)
                let fs = self.listen().0;
                self.y_restart = Some(self.an.frames + (0.3 * fs / (self.an.n as f64 / 2.0)).ceil() as u64);
                true
            }
            None => false,
        }
    }
    /// B at A's level (as measured in the passband: two kinds of receiver can differ by tens of dB in scale), in phase
    /// as it comes: the starting point for adjusting by hand.
    pub fn reset_weight(&mut self) {
        let (fs, fc) = self.listen();
        let (aa, bb, _) = self.an.band(self.band.0 - fc, self.band.1 - fc, fs);
        let g = if self.an.frames >= 2 && aa > 0.0 && bb > 0.0 { (aa / bb).sqrt() } else { 1.0 };
        self.w_target = C64::new(g, 0.0);
        self.wk = None;
        self.wk_eff = None;
        self.auto = Auto::Off;
        self.touched = true;
    }
}

fn time_src(m: &TimeMap) -> &'static str {
    match m.src {
        ko_proto::TimeSource::Gps => "GPS time",
        ko_proto::TimeSource::SystemClock => "NTP time",
        _ => "no time",
    }
}

// ------------------------------------------------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use ko_proto::TimeSource;

    /// Made-up receivers: each samples the same RF (a reference carrier, a "noise" carrier both antennas hear, and its
    /// own noise) with its own clock, as the model says. A source's ticks run at C_true (true ticks per second; nominally
    /// C_nom), sample k of a segment starting at tick `rtick` sits `tps` ticks per sample after it, and its NCO advances
    /// f / C_assumed cycles per tick from an arbitrary start. A Kiwi: ADC ticks (66.6666 MHz), 2R per sample, tuning with
    /// a GPS-corrected clock; UberSDR: nanoseconds (1e9), 1e9 / rate per sample, a GPSDO-locked ADC.
    struct SimKiwi {
        c_nom: f64,
        c_true: f64,
        c_assumed: f64,
        /// True time of the segments' start tick (s).
        t_seg: f64,
        nco0: [f64; 2],
        rtick: u64,
        r: [u32; 2],
        tps: [f64; 2],
        fs: [f64; 2],
        fc: [f64; 2],
        next: [u64; 2],
        seed: u64,
        /// How much of the common "noise" carrier this antenna gets (complex gain).
        g: C64,
        /// The reference's amplitude here.
        ref_amp: f64,
        /// Its own noise (uniform, per I and Q).
        noise: f64,
        tick_bits: u32,
        uber: bool,
        /// 0: receiver A, 1: B.
        id: u32,
    }
    const C_NOM: f64 = 66_666_600.0;
    #[derive(Clone, Copy, PartialEq)]
    enum Kind {
        Kiwi,
        Uber,
    }
    impl SimKiwi {
        /// kind, clock error and tuning correction (ppm), NCO starts, segment start time, gain of the common carrier.
        fn new(kind: Kind, f: [f64; 2], c_err_ppm: f64, assumed_ppm: f64, nco: [f64; 2], t_seg: f64, g: C64, seed: u64) -> SimKiwi {
            let (c_nom, rtick, r, fs, bits) = match kind {
                Kind::Kiwi => {
                    let r = [511u32, 174u32];
                    (C_NOM, 1_000_000 + seed * 4_000_000, r, [C_NOM / (2.0 * r[0] as f64), C_NOM / (2.0 * r[1] as f64)], 48)
                }
                // (nanoseconds since 1970: a 64-bit count)
                Kind::Uber => (1e9, 1_800_000_000_000_000_000 + seed * 77_777, [0, 0], [12_000.0, 192_000.0], 64),
            };
            SimKiwi {
                c_nom,
                c_true: c_nom * (1.0 + c_err_ppm * 1e-6),
                c_assumed: c_nom * (1.0 + assumed_ppm * 1e-6),
                t_seg,
                nco0: nco,
                rtick,
                r,
                tps: [c_nom / fs[0], c_nom / fs[1]],
                fs,
                fc: f,
                next: [0, 0],
                seed,
                g,
                ref_amp: 0.0,
                noise: 2e-4,
                tick_bits: bits,
                uber: kind == Kind::Uber,
                id: (seed - 1) as u32,
            }
        }
        fn rnd(&mut self) -> f64 {
            self.seed = self.seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((self.seed >> 11) as f64 / (1u64 << 53) as f64) - 0.5
        }
        /// RF at true time t: the reference at f_ref (a fixed level), a carrier at f_n (gain g), noise.
        #[allow(clippy::too_many_arguments)]
        fn samples(&mut self, which: usize, n: usize, f_ref: f64, f_n: f64, f_sig: f64, sig: f64, tones: &[(f64, f64, f64)]) -> (u64, Vec<[i16; 2]>) {
            let mut v = Vec::with_capacity(n);
            let start = self.next[which];
            // the band's other signals (listening slice only), by recursion: each tone's phasor at the first sample, and
            // its turn per sample (its RF frequency times the true sample spacing); `dir` is the station's own phase at
            // this antenna (its direction), `self.g` its gain here
            let dt = self.tps[which] / self.c_true;
            let t_first = self.t_seg + self.tps[which] * start as f64 / self.c_true;
            let mut ph: Vec<(C64, C64)> = if which == 1 {
                tones
                    .iter()
                    .map(|&(f, a, dir)| {
                        let d = if self.id == 1 { dir } else { 0.0 };
                        (self.g * C64::from_polar(a, wrap(TWO_PI * (f * t_first).fract() + d)), C64::from_polar(1.0, wrap(TWO_PI * (f * dt).fract())))
                    })
                    .collect()
            } else {
                Vec::new()
            };
            for i in 0..n {
                let k = start + i as u64;
                let tick = self.tps[which] * k as f64; // (from the segment's start)
                let t = self.t_seg + tick / self.c_true;
                let nco = self.nco0[which] + TWO_PI * (self.fc[which] / self.c_assumed * tick).fract();
                let mut z = C64::from_polar(self.ref_amp, wrap(TWO_PI * (f_ref * t).fract() - nco));
                z += self.g * C64::from_polar(0.02, wrap(TWO_PI * (f_n * t).fract() - nco));
                // a wanted signal only antenna A hears strongly (sig = its amplitude here)
                z += C64::from_polar(sig, wrap(TWO_PI * (f_sig * t).fract() - nco));
                if !ph.is_empty() {
                    let mut acc = C64::new(0.0, 0.0);
                    for (p, r) in ph.iter_mut() {
                        acc += *p;
                        *p *= *r;
                    }
                    z += acc * C64::from_polar(1.0, -wrap(nco));
                }
                let nz = self.noise;
                z += C64::new(self.rnd(), self.rnd()) * nz;
                v.push([(z.re * 32768.0) as i16, (z.im * 32768.0) as i16]);
            }
            self.next[which] += n as u64;
            (start, v)
        }
    }
    /// The source's tick -> UTC map, `err_s` out. A Kiwi's from GPS (its measured clock); UberSDR's ticks are its
    /// (GPS-disciplined) host's nanoseconds.
    fn map_for(k: &SimKiwi, err_s: f64) -> TimeMap {
        TimeMap { src: TimeSource::Gps, map_ticks: k.rtick, map_utc: 1.8e9 + k.t_seg + err_s, adc_hz: if k.uber { 1e9 } else { k.c_true }, age_s: 0.0, t_off_c0: 0.0, t_off_c1: 0.0, seq: 1 }
    }

    /// Two Kiwis 0.05 ppm apart in clock and with tuning corrections that differ: after a null on a carrier both
    /// antennas hear, the null holds (the drift is taken out); without the reference it doesn't.
    /// Returns the rejection just after the null and the worst after it, and the link's time error at the end (s).
    fn run(drift_on: bool, clock_ppm_b: f64, map_err_b: f64, tones: &[(f64, f64, f64)], secs: f64) -> (f64, f64, f64) {
        let (a, b, c, _) = run_ref(drift_on, clock_ppm_b, map_err_b, tones, secs, [0.01, 0.01]);
        (a, b, c)
    }
    /// As `run`, with the reference's amplitude at each Kiwi; also returns the core at the end.
    fn run_ref(drift_on: bool, clock_ppm_b: f64, map_err_b: f64, tones: &[(f64, f64, f64)], secs: f64, ref_amp: [f64; 2]) -> (f64, f64, f64, Core) {
        run_kinds([Kind::Kiwi, Kind::Kiwi], drift_on, [-3.70, clock_ppm_b], [-3.72, clock_ppm_b + 0.04], map_err_b, tones, secs, ref_amp)
    }
    #[allow(clippy::too_many_arguments)]
    fn run_kinds(kinds: [Kind; 2], drift_on: bool, clock_ppm: [f64; 2], assumed_ppm: [f64; 2], map_err_b: f64, tones: &[(f64, f64, f64)], secs: f64, ref_amp: [f64; 2]) -> (f64, f64, f64, Core) {
        let (f_ref, f_l) = (25_000_000.0, 14_100_000.0);
        let mut ka = SimKiwi::new(kinds[0], [f_ref, f_l], clock_ppm[0], assumed_ppm[0], [0.3, 1.1], 0.015, C64::new(1.0, 0.0), 1);
        let mut kb = SimKiwi::new(kinds[1], [f_ref, f_l], clock_ppm[1], assumed_ppm[1], [2.0, -0.7], 0.075_123_4, C64::from_polar(0.7, 1.0), 2);
        ka.ref_amp = ref_amp[0];
        kb.ref_amp = ref_amp[1];
        let mut core = Core::new();
        core.drift_on = drift_on;
        for (k, sk) in [(0usize, &ka), (1, &kb)] {
            core.net(NetMsg::Clock { kiwi: k, tick_bits: sk.tick_bits, kind: if sk.uber { "UberSDR" } else { "KiwiSDR" } });
            if !sk.uber {
                let mut info: KiwiInfo = serde_json::from_str(r#"{"kiwi_offload":1}"#).unwrap();
                info.gps = Some(ko_proto::Gps { tuning_ppm: (sk.c_assumed / sk.c_nom - 1.0) * 1e6, ..Default::default() });
                core.net(NetMsg::Info { kiwi: k, info: Box::new(info) });
            }
            core.net(NetMsg::Time { kiwi: k, map: map_for(sk, if k == 1 { map_err_b } else { 0.0 }) });
            for j in 0..2 {
                core.net(NetMsg::Slice { stream: 2 * k + j, fs_nom: sk.fs[j], fc: sk.fc[j], r: sk.r[j], tps: sk.tps[j] });
                core.net(NetMsg::Segment { stream: 2 * k + j, rtick: sk.rtick, r: sk.r[j] });
            }
        }
        let f_n = f_l + 5_000.0; // the carrier to null: 5 kHz above the centre
        let f_sig = f_l + 5_100.0; // a weak wanted signal 100 Hz above it, mostly on A
        core.band = (f_n - 300.0, f_n + 300.0);
        let chunk = 0.05;
        let mut rej = Vec::new();
        let mut t = 0.0;
        let mut nulled = false;
        let mut due = [[0.0f64; 2]; 2];
        while t < secs {
            t += chunk;
            for (k, sk) in [(0usize, &mut ka), (1, &mut kb)] {
                for j in 0..2 {
                    // (whole samples up to t, so streams of any rate keep pace)
                    let n = (t * sk.fs[j] - due[k][j]).floor().max(0.0);
                    due[k][j] += n;
                    let (idx, iq) = sk.samples(j, n as usize, f_ref, f_n, f_sig, if k == 0 { 1e-4 } else { 0.0 }, tones);
                    core.net(NetMsg::Samples { stream: 2 * k + j, index: idx, iq });
                }
            }
            core.process(&mut |_| {});
            if !nulled && t >= 8.0 {
                if !core.null_now() {
                    return (0.0, 0.0, f64::NAN, core);
                }
                nulled = true;
            }
            if nulled && t >= 9.0 {
                let (a, _, y, _) = core.meters().unwrap();
                rej.push(y - a);
            }
        }
        let first = rej[rej.len() / 10];
        let worst = rej.iter().copied().fold(f64::MIN, f64::max);
        // the link against the truth: A's last listening sample's tick (from its segment start), and the B tick of the
        // same true instant
        let l = core.link.unwrap();
        let ta_rel = ka.tps[1] * ka.next[1] as f64;
        let t_true = ka.t_seg + ta_rel / ka.c_true;
        let tb_true = (t_true - kb.t_seg) * kb.c_true;
        let err = (l.map(ta_rel) - tb_true) / kb.c_true;
        eprintln!(
            "{}+{}: drift {drift_on}, clocks {clock_ppm:?} ppm, B's map {:+.1} µs off: rejection at first {first:.1} dB, worst after {worst:.1} dB; time error at the end {:+.4} µs; delay {:?}, alpha {:?} ppm, drift {:?}",
            ka.uber as u8, kb.uber as u8,
            map_err_b * 1e6,
            err * 1e6,
            core.delay,
            core.alpha_ppm(),
            core.drift_hz()
        );
        eprintln!("  verdict {:?}; reference SNR now A {:?} B {:?} dB in 1 Hz", core.verdict(), core.ref_snr_now(0), core.ref_snr_now(1));
        for l in &core.log {
            eprintln!("  {l}");
        }
        (first, worst, err, core)
    }

    /// The band's other signals: three noise-like stations (6, 9 and 12 kHz wide, each dense random-phase tones 40 Hz
    /// apart) both antennas hear, each from its own direction (its own phase between the antennas: 0.3, 2.1, -1.4 rad).
    fn band_tones(f_l: f64) -> Vec<(f64, f64, f64)> {
        let mut v = Vec::new();
        let mut seed = 99u64;
        // (clear of the carrier at +5 kHz that the tests null: one weight can't cancel two signals from two directions)
        for &(c, w, dir) in &[(-52_000.0, 6_000.0, 0.3), (24_000.0, 9_000.0, 2.1), (52_000.0, 12_000.0, -1.4)] {
            let m = (w / 40.0) as usize;
            for i in 0..m {
                seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
                let ph = (seed >> 11) as f64 / (1u64 << 53) as f64 * TWO_PI;
                v.push((f_l + c - w / 2.0 + i as f64 * 40.0 + ph * 1e-3, 0.0006, dir));
            }
        }
        v
    }

    /// Two UberSDRs (nanosecond ticks, a 12 kHz reference slice, 192 kHz listening; GPSDO-locked ADCs a few parts in
    /// 1e10 apart) with 50 µs between their host clocks' captures: lined up by correlation, the null held.
    #[test]
    fn two_ubersdrs() {
        let f_l = 14_100_000.0;
        let tones = band_tones(f_l);
        let (first, worst, err, _) = run_kinds([Kind::Uber, Kind::Uber], true, [0.0002, -0.0003], [0.0, 0.0], 50e-6, &tones, 20.0, [0.01, 0.01]);
        assert!(first < -40.0 && worst < -35.0, "null {first:.1} / {worst:.1} dB");
        assert!(err.abs() < 0.1e-6, "time error {:.4} µs", err * 1e6); // (the fit's own error: ~0.02 µs)
    }

    /// A Kiwi (A: 191.6 kS/s, ADC ticks) with an UberSDR (B: 192 kS/s, nanoseconds): different rates and clocks; B
    /// is interpolated at A's instants, the Kiwi's drift taken out by the reference.
    #[test]
    fn a_kiwi_with_an_ubersdr() {
        let f_l = 14_100_000.0;
        let tones = band_tones(f_l);
        let (first, worst, err, _) = run_kinds([Kind::Kiwi, Kind::Uber], true, [-3.70, 0.0002], [-3.72, 0.0], 20e-6, &tones, 20.0, [0.01, 0.01]);
        assert!(first < -40.0 && worst < -35.0, "null {first:.1} / {worst:.1} dB");
        assert!(err.abs() < 0.1e-6, "time error {:.4} µs", err * 1e6); // (the fit's own error: ~0.02 µs)
    }

    #[test]
    fn the_reference_holds_the_null() {
        let (first, worst, err) = run(true, -3.65, 0.0, &[], 40.0);
        assert!(first < -40.0, "null {first:.1} dB");
        assert!(worst < -40.0, "the null drifted to {worst:.1} dB");
        assert!(err.abs() < 0.3e-6, "time error {err}");
        // without the correction the same setting loses the null within a second (0.06 ppm at 14.1 MHz: 0.85 Hz)
        let (_, worst_off, _) = run(false, -3.65, 0.0, &[], 20.0);
        assert!(worst_off > -10.0, "without the reference the null still held ({worst_off:.1} dB)?");
    }

    /// The live SNR (from the carrier's phase noise) agrees with the search's (from its FFT), on a reference weak
    /// enough for noise to matter; at ~50 dB in 1 Hz it's still "good".
    #[test]
    fn reference_quality_is_measured() {
        let (first, _, _, core) = run_ref(true, -3.65, 0.0, &[], 12.0, [1e-4, 1e-4]);
        for k in 0..2 {
            let (now, found) = (core.ref_snr_now(k).unwrap(), core.pilots[k].snr_db);
            assert!((now - found).abs() < 3.0, "Kiwi {k}: SNR now {now:.1}, at the search {found:.1}");
        }
        assert!(matches!(core.verdict(), Verdict::Good(..)), "{:?}", core.verdict());
        assert!(first < -35.0, "null {first:.1} dB");
    }

    /// A reference too weak at one Kiwi: A + B is paused (A alone), Null refuses, and the window is told why.
    #[test]
    fn a_weak_reference_stops_the_combining() {
        let (_, _, err, core) = run_ref(true, -3.65, 0.0, &[], 10.0, [0.01, 1.5e-6]);
        assert!(err.is_nan(), "Null was allowed");
        match core.verdict() {
            Verdict::Bad(why) => assert!(why.starts_with("B:"), "{why}"),
            v => panic!("verdict {v:?}"),
        }
        assert!(core.paused);
        let (a, _, y, _) = core.meters().unwrap();
        assert!((a - y).abs() < 1e-9, "out {y} is not A {a}");
    }

    /// B's time map 5 µs out (NTP-like): the correlation of signals common to both antennas, spread over the band,
    /// finds it and the Kiwis end up lined up to a few nanoseconds; the null holds meanwhile.
    #[test]
    fn correlation_lines_the_kiwis_up() {
        let f_l = 14_100_000.0;
        let tones = band_tones(f_l);
        let (_, worst, err) = run(true, -3.65, 5e-6, &tones, 16.0);
        assert!(err.abs() < 0.1e-6, "time error {:.4} µs", err * 1e6); // (the fit's own error: ~0.02 µs)
        assert!(worst < -35.0, "null {worst:.1} dB");
    }

    #[test]
    fn interpolator_is_flat_and_exact_on_a_tone() {
        let it = Interp::new();
        let fs = 1.0;
        for f in [0.01, 0.2, 0.4] {
            let buf: VecDeque<C32> = (0..400).map(|k| C32::from_polar(1.0, (TWO_PI * f * k as f64 / fs) as f32)).collect();
            let mut worst: f64 = 0.0;
            for i in 0..200 {
                let pos = 100.0 + i as f64 * 0.37;
                let v = it.at(&buf, 0, pos).unwrap();
                let want = C64::from_polar(1.0, TWO_PI * f * pos);
                worst = worst.max((C64::new(v.re as f64, v.im as f64) - want).norm());
            }
            // -60 dB: a null at least that deep
            assert!(worst < 1e-3, "f {f}: error {worst}");
        }
    }

    #[test]
    fn delay_is_measured_to_a_fraction_of_a_sample() {
        let mut an = Analyser::new(4096);
        let mut seed = 7u64;
        let mut rnd = || {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((seed >> 11) as f64 / (1u64 << 53) as f64) - 0.5
        };
        // white noise, B = A delayed by 3.3 samples (a band-limited delay through the interpolator)
        let n = 4096 * 20;
        let a: VecDeque<C32> = (0..n + 64).map(|_| C32::new(rnd() as f32, rnd() as f32)).collect();
        let it = Interp::new();
        for k in 40..n {
            let b = it.at(&a, 0, k as f64 - 3.3).unwrap();
            an.push(a[k], b, None, 0.9);
        }
        let (d, sd, s) = an.delay(0.4).unwrap();
        assert!((d - 3.3).abs() < 0.02, "delay {d} ± {sd}");
        assert!(sd < 0.01 && s > 0.5, "standard error {sd}, strength {s}");
    }

    /// A pair for the combiner's tests: two Kiwis (the usual clocks), a wide noise-like station both hear, at B with a
    /// phase difference that bends across it (`bend` radians at its edges: two antennas and receivers that don't
    /// respond alike across a passband), B's own noise `noise_b`. Runs `secs`, calls `act` at 8 s, and returns the core.
    fn pair(bend: f64, noise_b: f64, band: (f64, f64), secs: f64, act: &dyn Fn(&mut Core)) -> Core {
        let (f_ref, f_l) = (25_000_000.0, 14_100_000.0);
        let st = f_l + 20_000.0; // the station's centre
        let mut seed = 5u64;
        let tones: Vec<(f64, f64, f64)> = (0..200)
            .map(|i| {
                seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
                let f = st - 4_000.0 + i as f64 * 40.0 + (seed >> 11) as f64 / (1u64 << 53) as f64 * 1e-3;
                (f, 0.0006, bend * ((f - st) / 4_000.0).powi(2))
            })
            .collect();
        let mut ka = SimKiwi::new(Kind::Kiwi, [f_ref, f_l], -3.70, -3.72, [0.3, 1.1], 0.015, C64::new(1.0, 0.0), 1);
        let mut kb = SimKiwi::new(Kind::Kiwi, [f_ref, f_l], -3.65, -3.61, [2.0, -0.7], 0.075_123_4, C64::from_polar(0.7, 1.0), 2);
        ka.ref_amp = 0.01;
        kb.ref_amp = 0.01;
        kb.noise = noise_b;
        let mut core = Core::new();
        for (k, sk) in [(0usize, &ka), (1, &kb)] {
            core.net(NetMsg::Clock { kiwi: k, tick_bits: sk.tick_bits, kind: "KiwiSDR" });
            let mut info: KiwiInfo = serde_json::from_str(r#"{"kiwi_offload":1}"#).unwrap();
            info.gps = Some(ko_proto::Gps { tuning_ppm: (sk.c_assumed / sk.c_nom - 1.0) * 1e6, ..Default::default() });
            core.net(NetMsg::Info { kiwi: k, info: Box::new(info) });
            core.net(NetMsg::Time { kiwi: k, map: map_for(sk, 0.0) });
            for j in 0..2 {
                core.net(NetMsg::Slice { stream: 2 * k + j, fs_nom: sk.fs[j], fc: sk.fc[j], r: sk.r[j], tps: sk.tps[j] });
                core.net(NetMsg::Segment { stream: 2 * k + j, rtick: sk.rtick, r: sk.r[j] });
            }
        }
        core.band = (st + band.0, st + band.1);
        let mut due = [[0.0f64; 2]; 2];
        let mut t = 0.0;
        let mut acted = false;
        while t < secs {
            t += 0.05;
            for (k, sk) in [(0usize, &mut ka), (1, &mut kb)] {
                for j in 0..2 {
                    let n = (t * sk.fs[j] - due[k][j]).floor().max(0.0);
                    due[k][j] += n;
                    let (idx, iq) = sk.samples(j, n as usize, f_ref, f_l + 5_000.0, f_l + 5_100.0, 0.0, &tones);
                    core.net(NetMsg::Samples { stream: 2 * k + j, index: idx, iq });
                }
            }
            core.process(&mut |_| {});
            if !acted && t >= 8.0 {
                act(&mut core);
                acted = true;
            }
        }
        core
    }

    /// The combiner reproduces A exactly with B weighted 0, applies a weight exactly, and delays all three alike.
    #[test]
    fn combiner_is_exact() {
        let mut f = Fdc::new(512);
        let mut seed = 3u64;
        let mut rnd = || {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((seed >> 11) as f64 / (1u64 << 53) as f64 - 0.5) as f32
        };
        let x: Vec<(C32, C32)> = (0..20_000).map(|_| (C32::new(rnd(), rnd()), C32::new(rnd(), rnd()))).collect();
        let w = C64::from_polar(0.8, 0.6);
        f.set(1.0, &vec![w; 512]);
        // (let the glide finish on silence first)
        for _ in 0..512 * 20 {
            f.push(C32::new(0.0, 0.0), C32::new(0.0, 0.0), 0.0, &mut |_, _, _, _| {});
        }
        let mut got = Vec::new();
        for &(a, b) in &x {
            f.push(a, b, 0.0, &mut |a, b, y, _| got.push((a, b, y)));
        }
        let wf = C32::new(w.re as f32, w.im as f32);
        let mut worst = 0f32;
        let mut matched = 0;
        for (a, b, y) in &got {
            if a.norm() == 0.0 && b.norm() == 0.0 {
                continue; // (the silence before)
            }
            worst = worst.max((*y - (*a + wf * *b)).norm());
            matched += 1;
        }
        assert!(matched > 18_000, "{matched}");
        assert!(worst < 1e-5, "error {worst}");
    }

    /// The maximum-SNR weight in the three cases: each receiver's own noise (maximal-ratio: B ten times noisier counts
    /// a tenth, A's level), noise shared on one antenna (the cleaner one alone, nearly), and an interferer reaching the
    /// antennas differently from the signal (steered away from: the output's SNR far above either's).
    #[test]
    fn max_snr_weights_in_the_three_cases() {
        let out_snr = |w: C64, s: f64, h: C64, na: f64, nb: f64, nab: C64| -> f64 {
            // y = A + w B with A = s + nA, B = h s + nB
            let g = C64::new(1.0, 0.0) + w * h;
            let sig = s * g.norm_sqr();
            let noise = na + w.norm_sqr() * nb + 2.0 * (w * nab.conj()).re;
            10.0 * (sig / noise).log10()
        };
        let cov = |s: f64, h: C64, na: f64, nb: f64, nab: C64| (s + na, s * h.norm_sqr() + nb, h.conj() * s + nab);
        let h = C64::from_polar(1.0, 0.7);
        // 1. own noises, B ten times noisier
        let (na, nb, nab) = (1.0, 10.0, C64::new(0.0, 0.0));
        let (aa, bb, ab) = cov(100.0, h, na, nb, nab);
        let w = Core::max_snr_of(aa, bb, ab, na, nb, nab).unwrap().0;
        let (sa, sb, sy): (f64, f64, f64) = (20.0, 10.0, out_snr(w, 100.0, h, na, nb, nab));
        assert!(sy >= sa.max(sb) - 0.01 && sy < 20.5, "own noises: {sy:.2} dB");
        // 2. one antenna: the band's noise (10) common, each receiver's own on top (A 0.1, B 1.0)
        let common = 10.0;
        let (na, nb, nab) = (common + 0.1, common + 1.0, h.conj() * common);
        let (aa, bb, ab) = cov(1000.0, h, na, nb, nab);
        let w = Core::max_snr_of(aa, bb, ab, na, nb, nab).unwrap().0;
        let sy = out_snr(w, 1000.0, h, na, nb, nab);
        let (sa, sb) = (10.0 * (1000.0 / na).log10(), 10.0 * (1000.0 * h.norm_sqr() / nb).log10());
        eprintln!("one antenna: A {sa:.2} B {sb:.2} out {sy:.2} dB (w {:.3})", w.norm());
        assert!(sy >= sa.max(sb) - 0.05, "worse than the better one: {sy:.2} against {:.2}", sa.max(sb));
        // 3. an interferer (100) from elsewhere (its own path g), and each receiver's own noise (1)
        let gi = C64::from_polar(1.0, -2.0);
        let (na, nb, nab) = (100.0 + 1.0, 100.0 + 1.0, gi.conj() * 100.0);
        let (aa, bb, ab) = cov(10.0, h, na, nb, nab);
        let w = Core::max_snr_of(aa, bb, ab, na, nb, nab).unwrap().0;
        let sy = out_snr(w, 10.0, h, na, nb, nab);
        eprintln!("interferer: A {:.1} dB, out {sy:.1} dB", 10.0 * (10.0f64 / na).log10());
        assert!(sy > 5.0, "the interferer wasn't steered away from: {sy:.1} dB");
    }

    /// One antenna: everything in the band, noise included, is the same at A and B. Peak's weights stay at B lined up
    /// with A at most (its level ratio here), nowhere tens of dB, and what you hear stays at A's level.
    #[test]
    fn peak_on_one_antenna_stays_sane() {
        let mut c = Core::new();
        let fs = 192_000.0;
        c.net(NetMsg::Slice { stream: LISTEN_A, fs_nom: fs, fc: 909_000.0, r: 0, tps: 1e9 / fs });
        c.band = (904_000.0, 914_000.0);
        c.fdc = Fdc::new(Fdc::size_for(fs));
        // the band: a strong station across +-4 kHz, and the band's noise floor everywhere, both common to A and B
        // (B = A turned 40 degrees and 3 dB weaker, plus a little noise of its own)
        let n = c.an.n;
        let h = C64::from_polar(0.7, 40f64.to_radians());
        for i in 0..n {
            let k = if i >= n / 2 { i as f64 - n as f64 } else { i as f64 };
            let f = k * fs / n as f64;
            let p = if f.abs() < 4_000.0 { 1e-4 } else { 1e-10 };
            c.an.saa[i] = p;
            c.an.sbb[i] = p * h.norm_sqr() + 1e-12;
            c.an.sab[i] = h.conj() * p;
        }
        c.an.frames = 100;
        let (one, wk) = c.weights_for(true).unwrap();
        let worst = wk.iter().map(|w| w.norm()).fold(0.0, f64::max);
        eprintln!("Peak: one {:.2} at {:.1} deg, largest per-bin {:.2}", one.norm(), one.arg().to_degrees(), worst);
        assert!(worst < 3.0, "a bin's weight ran away: {worst:.1}");
        c.use_weights(one, wk);
        let (a, _, y, _) = c.meters().unwrap();
        // (everything here is the same at both, noise included: B can add nothing to the SNR, so the maximum-SNR
        // combiner keeps A, near enough; nothing runs away whatever the bins hold)
        assert!(y - a > -0.5 && y - a < 3.5, "out {:.1} dB vs A", y - a);
    }

    /// The cleaner receiver as B (A ten times noisier): Peak weights B well above A, and what you hear stays at about
    /// the level of the stronger, never far above it (it ran 20 dB over full scale and clipped).
    #[test]
    fn peak_with_the_cleaner_one_as_b_stays_in_range() {
        let mut c = Core::new();
        let fs = 192_000.0;
        c.net(NetMsg::Slice { stream: LISTEN_A, fs_nom: fs, fc: 909_000.0, r: 0, tps: 1e9 / fs });
        c.band = (904_000.0, 914_000.0);
        c.fdc = Fdc::new(Fdc::size_for(fs));
        let n = c.an.n;
        for i in 0..n {
            let k = if i >= n / 2 { i as f64 - n as f64 } else { i as f64 };
            let p = if (k * fs / n as f64).abs() < 4_000.0 { 1e-4 } else { 0.0 };
            c.an.saa[i] = p + 1e-9; // (A's own noise ten times B's)
            c.an.sbb[i] = p + 1e-10;
            c.an.sab[i] = C64::new(p, 0.0);
        }
        c.an.frames = 100;
        c.no_ref = true; // (no reference in this test: nothing to wait for)
        assert!(c.peak_now());
        let (a, b, y, _) = c.meters().unwrap();
        eprintln!("A {a:.1} B {b:.1} out {y:.1} dBFS, B's weight {:.1} dB", 20.0 * c.w_target.norm().log10());
        assert!(c.w_target.norm() > 3.0, "B should count for more here");
        assert!(y < a.max(b) + 7.0, "out {y:.1} dBFS runs far above A {a:.1} and B {b:.1}");
        let (ga, w) = c.fdc_weights(true);
        let wmax = w.iter().map(|x| x.norm()).fold(0.0, f64::max);
        assert!(ga <= 1.0 && wmax < 1.5, "the combiner's coefficients run away: A {ga}, B up to {wmax:.1}");
    }

    /// Per-bin weights that vary across the band: the output is exactly A delayed plus B through the filter they
    /// make (direct linear convolution): no echo wrapping from one frame into the next.
    #[test]
    fn combiner_filters_exactly() {
        let n = 512;
        let mut f = Fdc::new(n);
        // weights: a bending phase and a tilt across the band
        let w: Vec<C64> = (0..n)
            .map(|k| {
                let x = if k >= n / 2 { k as f64 - n as f64 } else { k as f64 } / n as f64;
                C64::from_polar(0.7 + 0.5 * x, 1.0 + 6.0 * x * x + 3.0 * x)
            })
            .collect();
        f.set(1.0, &w);
        let h = f.taps(&w);
        // (let the glide settle on silence)
        for _ in 0..n * 40 {
            f.push(C32::new(0.0, 0.0), C32::new(0.0, 0.0), 0.0, &mut |_, _, _, _| {});
        }
        let mut seed = 11u64;
        let mut rnd = || {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            ((seed >> 11) as f64 / (1u64 << 53) as f64 - 0.5) as f32
        };
        let m = 20_000;
        let a: Vec<C32> = (0..m).map(|_| C32::new(rnd(), rnd())).collect();
        let b: Vec<C32> = (0..m).map(|_| C32::new(rnd(), rnd())).collect();
        let mut y = Vec::new();
        for i in 0..m {
            f.push(a[i], b[i], 0.0, &mut |_, _, v, _| y.push(v));
        }
        let l = n / 4;
        let mut worst = 0f32;
        for (i, &yi) in y.iter().enumerate().skip(n) {
            let mut want = a[i - l];
            for (t, &ht) in h.iter().enumerate() {
                if t <= i {
                    want += ht * b[i - t];
                }
            }
            worst = worst.max((yi - want).norm());
        }
        assert!(y.len() > m - n, "{} out", y.len());
        assert!(worst < 1e-4, "error {worst}");
    }

    /// Two antennas whose phase difference bends 0.6 rad across a wide station: one weight nulls it only near the
    /// middle; per-bin weights null it across the passband.
    #[test]
    fn the_null_holds_across_the_passband() {
        let core = pair(0.6, 2e-4, (-3_500.0, 3_500.0), 14.0, &|c| assert!(c.null_now()));
        let per_bin: Vec<f64> = core.null_profile(500.0).iter().map(|x| x.1).collect();
        // (what one weight would give: worked out from the spectra, not what was heard)
        let one = Core { wk: None, wk_eff: None, ..core };
        let single: Vec<f64> = one.null_profile(500.0).iter().map(|x| x.1).collect();
        let worst = |v: &[f64]| v.iter().copied().fold(f64::MIN, f64::max);
        eprintln!("per bin: {per_bin:.0?}\none weight: {single:.0?}");
        assert!(worst(&per_bin) < -30.0, "per-bin null only {:.1} dB at its worst", worst(&per_bin));
        assert!(worst(&single) > worst(&per_bin) + 10.0, "one weight did as well?");
    }

    /// B ten times noisier than A: Peak (maximal-ratio) is never worse than A alone; equal gain would have been.
    #[test]
    fn peak_is_never_worse_than_the_better() {
        let core = pair(0.0, 2e-3, (-3_500.0, 3_500.0), 12.0, &|c| assert!(c.peak_now()));
        let (sa, sb, sy) = core.snrs().unwrap();
        // what equal gain (B at A's level, in phase) would have given
        let fs = core.listen().0;
        let fc = core.listen().1;
        let (aa, bb, ab) = core.an.band(core.band.0 - fc, core.band.1 - fc, fs);
        let mut egc = Core { wk: None, wk_eff: None, ..core }; // (one weight: worked out from the spectra)
        egc.w_target = ab / ab.norm() * (aa / bb).sqrt();
        let (_, _, se) = egc.snrs().unwrap();
        eprintln!("SNR A {sa:.1} B {sb:.1}: maximal-ratio {sy:.1}, equal gain {se:.1} dB");
        assert!(sy >= sa.max(sb) - 0.5, "Peak made it worse: {sy:.1} against {:.1}", sa.max(sb));
        assert!(se < sy - 3.0, "equal gain should have lost here");
    }
}
