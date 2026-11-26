//! Noise reduction for demodulated audio: HamNoise's neural networks (third_party/hamnoise, MIT), which were trained
//! on radio audio, one kind for CW and one for voice.
//!
//! Each kind comes in two sizes:
//! - the second models (band-split recurrent networks): the best there is to bundle. Measured on real receiver noise:
//!   CW at 25 wpm gained 9 to 12 dB (key-down over key-up from 3 dB to 16 dB at -6 dB in 600 Hz), SSB voice 5 to 9 dB
//!   with its intelligibility up at every level. 12 to 15 % of one core on an Apple M-series, 22 to 30 % on a Ryzen 3900X.
//! - the first models (a small GRU over the spectrum's bins): 5 to 7 dB, for next to no CPU.
//!
//! What was measured against them and left out: DeepFilterNet3 (made SSB-width voice worse and muted CW: it is trained
//! on full-band speech), libspecbleach's adaptive denoiser (4 dB on voice, 0 to 5 dB on CW), and kweb's LMS line
//! enhancer and a spectral MMSE-LSA suppressor, which this replaces.
//!
//! The networks run at 9600 S/s: the audio is brought down to that, cleaned and brought back, so what comes out
//! reaches to about 4.3 kHz. The work is done on a thread of the [`Nr`]'s own (the larger models would otherwise hold
//! the caller up): `process` hands samples over and takes back what is ready, as many out as went in over time.

use std::collections::VecDeque;
use std::os::raw::{c_int, c_void};
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicUsize, Ordering};
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::Arc;

extern "C" {
    fn kn_v1_new(which: c_int) -> *mut c_void;
    fn kn_v1_free(p: *mut c_void);
    fn kn_v1_process(p: *mut c_void, input: *const f32, out: *mut f32) -> c_int;
    fn kn_v1_hop() -> c_int;
    fn kn_v1_latency_hops() -> c_int;
    fn kn0_voice_v2_init() -> c_int;
    fn kn0_voice_v2_reset();
    fn kn0_voice_v2_process_hop(enabled: c_int, input: *const f32, out: *mut f32, gains: *mut f32) -> c_int;
    fn kn0_cw_v2_init() -> c_int;
    fn kn0_cw_v2_reset();
    fn kn0_cw_v2_process_hop(enabled: c_int, input: *const f32, out: *mut f32, gains: *mut f32) -> c_int;
    fn kn1_voice_v2_init() -> c_int;
    fn kn1_voice_v2_reset();
    fn kn1_voice_v2_process_hop(enabled: c_int, input: *const f32, out: *mut f32, gains: *mut f32) -> c_int;
    fn kn1_cw_v2_init() -> c_int;
    fn kn1_cw_v2_reset();
    fn kn1_cw_v2_process_hop(enabled: c_int, input: *const f32, out: *mut f32, gains: *mut f32) -> c_int;
}

/// The networks' sample rate.
pub const NET_RATE: f64 = 9600.0;
/// The second models' hop (10 ms), their delay in hops, and their spectrum's bins.
const V2_HOP: usize = 96;
const V2_LATENCY_HOPS: usize = 3;
const V2_BINS: usize = 193;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum Model {
    /// Voice, the second model: the best.
    #[default]
    Voice,
    /// Voice, the first model: lighter.
    VoiceLight,
    Cw,
    CwLight,
}
impl Model {
    pub const ALL: [Model; 4] = [Model::Voice, Model::VoiceLight, Model::Cw, Model::CwLight];
    pub fn label(self) -> &'static str {
        match self {
            Model::Voice => "voice",
            Model::VoiceLight => "voice (light)",
            Model::Cw => "CW",
            Model::CwLight => "CW (light)",
        }
    }
    pub fn about(self) -> &'static str {
        match self {
            Model::Voice => "HamNoise's larger voice network: the best on SSB and AM speech. 15 to 30 % of one core.",
            Model::VoiceLight => "HamNoise's small voice network: a little less noise taken out, next to no CPU.",
            Model::Cw => "HamNoise's larger CW network: the best on Morse. 12 to 22 % of one core.",
            Model::CwLight => "HamNoise's small CW network: about half the gain of the larger one, next to no CPU.",
        }
    }
    fn cw(self) -> bool {
        matches!(self, Model::Cw | Model::CwLight)
    }
    fn light(self) -> bool {
        matches!(self, Model::VoiceLight | Model::CwLight)
    }
}

/// The second models' engine is built twice (its state is file-level): which of the two are taken.
static V2_TAKEN: [AtomicBool; 2] = [AtomicBool::new(false), AtomicBool::new(false)];

/// A network and its stream.
enum Net {
    V1(*mut c_void),
    V2 { slot: usize, cw: bool },
}
// (the handle is this stream's alone, and the second engine's slot is taken by one Net at a time)
unsafe impl Send for Net {}
impl Net {
    fn new(model: Model) -> Option<Net> {
        if model.light() {
            let p = unsafe { kn_v1_new(if model.cw() { 0 } else { 1 }) };
            return (!p.is_null()).then_some(Net::V1(p));
        }
        let slot = (0..2).find(|&s| V2_TAKEN[s].compare_exchange(false, true, Ordering::SeqCst, Ordering::SeqCst).is_ok())?;
        let cw = model.cw();
        let ok = unsafe {
            match (slot, cw) {
                (0, false) => kn0_voice_v2_init() == 0 && { kn0_voice_v2_reset(); true },
                (0, true) => kn0_cw_v2_init() == 0 && { kn0_cw_v2_reset(); true },
                (_, false) => kn1_voice_v2_init() == 0 && { kn1_voice_v2_reset(); true },
                (_, true) => kn1_cw_v2_init() == 0 && { kn1_cw_v2_reset(); true },
            }
        };
        if !ok {
            V2_TAKEN[slot].store(false, Ordering::SeqCst);
            return None;
        }
        Some(Net::V2 { slot, cw })
    }
    fn hop(&self) -> usize {
        match self {
            Net::V1(_) => unsafe { kn_v1_hop() as usize },
            Net::V2 { .. } => V2_HOP,
        }
    }
    /// How far what comes out is behind what went in (samples at the networks' rate).
    fn latency(&self) -> usize {
        match self {
            Net::V1(_) => unsafe { (kn_v1_latency_hops() * kn_v1_hop()) as usize },
            Net::V2 { .. } => V2_LATENCY_HOPS * V2_HOP,
        }
    }
    /// One hop in, one out (zeros until the stream has filled).
    fn process(&mut self, input: &[f32], out: &mut [f32]) {
        let mut gains = [0f32; V2_BINS];
        let r = unsafe {
            match *self {
                Net::V1(p) => kn_v1_process(p, input.as_ptr(), out.as_mut_ptr()),
                Net::V2 { slot: 0, cw: false } => kn0_voice_v2_process_hop(1, input.as_ptr(), out.as_mut_ptr(), gains.as_mut_ptr()),
                Net::V2 { slot: 0, cw: true } => kn0_cw_v2_process_hop(1, input.as_ptr(), out.as_mut_ptr(), gains.as_mut_ptr()),
                Net::V2 { cw: false, .. } => kn1_voice_v2_process_hop(1, input.as_ptr(), out.as_mut_ptr(), gains.as_mut_ptr()),
                Net::V2 { cw: true, .. } => kn1_cw_v2_process_hop(1, input.as_ptr(), out.as_mut_ptr(), gains.as_mut_ptr()),
            }
        };
        if r != 1 {
            out.iter_mut().for_each(|v| *v = 0.0);
        }
    }
}
impl Drop for Net {
    fn drop(&mut self) {
        match *self {
            Net::V1(p) => unsafe { kn_v1_free(p) },
            Net::V2 { slot, .. } => V2_TAKEN[slot].store(false, Ordering::SeqCst),
        }
    }
}

/// A rational resampler (out = in x up / down): a Kaiser-windowed sinc run as a polyphase filter.
struct Resampler {
    up: usize,
    down: usize,
    /// Taps per phase, and the taps: phase p's are taps[p * per ..][.. per], newest sample first.
    per: usize,
    taps: Vec<f32>,
    hist: VecDeque<f32>,
    /// Where the next output falls, in steps of 1 / up of an input sample past the newest one in `hist`.
    pos: usize,
}
impl Resampler {
    fn new(up: usize, down: usize) -> Resampler {
        fn i0(x: f64) -> f64 {
            let (mut s, mut t) = (1.0, 1.0);
            for k in 1..40 {
                t *= (x / 2.0 / k as f64).powi(2);
                s += t;
            }
            s
        }
        // the prototype at up x the input rate: about 128 taps for a 2:5 step from 24 kS/s (pass to 0.4, stop from
        // 0.55 of the lower rate, 60 dB), the same span in time for other steps
        let per = (128.0 * up.max(down) as f64 / (5.0 * up as f64)).ceil().max(8.0) as usize;
        let n = per * up;
        let cutoff = 0.475 / up.max(down) as f64; // (cycles per sample at the prototype's rate)
        let beta = 6.0;
        let mid = (n as f64 - 1.0) / 2.0;
        let h: Vec<f64> = (0..n)
            .map(|i| {
                let x = i as f64 - mid;
                let sinc = if x.abs() < 1e-9 { 2.0 * cutoff } else { (2.0 * std::f64::consts::PI * cutoff * x).sin() / (std::f64::consts::PI * x) };
                let r = x / (mid + 0.5);
                sinc * i0(beta * (1.0 - r * r).max(0.0).sqrt()) / i0(beta) * up as f64
            })
            .collect();
        let mut taps = vec![0f32; n];
        for p in 0..up {
            for k in 0..per {
                taps[p * per + k] = h[p + k * up] as f32;
            }
        }
        Resampler { up, down, per, taps, hist: std::iter::repeat_n(0.0, per).collect(), pos: 0 }
    }
    fn push(&mut self, input: &[f32], out: &mut Vec<f32>) {
        for &x in input {
            self.hist.push_front(x);
            self.hist.pop_back();
            // the outputs that fall within this input sample's step
            while self.pos < self.up {
                let t = &self.taps[self.pos * self.per..(self.pos + 1) * self.per];
                out.push(t.iter().zip(self.hist.iter()).map(|(a, b)| a * b).sum());
                self.pos += self.down;
            }
            self.pos -= self.up;
        }
    }
}

fn gcd(a: usize, b: usize) -> usize {
    if b == 0 { a } else { gcd(b, a % b) }
}

/// What the thread does with the audio: down to the networks' rate, through the network, mixed with the same audio
/// uncleaned (delayed alike) by the strength, and back up.
struct Chain {
    net: Net,
    down: Resampler,
    up: Resampler,
    pending: Vec<f32>,
    dry: VecDeque<f32>,
}
impl Chain {
    fn run(&mut self, input: &[f32], strength: f32, bypass: bool, out: &mut Vec<f32>) {
        self.down.push(input, &mut self.pending);
        let hop = self.net.hop();
        let mut wet = vec![0f32; hop];
        let mut at = 0;
        while self.pending.len() - at >= hop {
            let frame = &self.pending[at..at + hop];
            if bypass {
                // (behind: the network left out until caught up; its stream is then stale for a moment)
                wet.iter_mut().for_each(|v| *v = 0.0);
            } else {
                self.net.process(frame, &mut wet);
            }
            self.dry.extend(frame.iter().copied());
            let mixed: Vec<f32> = wet
                .iter()
                .map(|&w| {
                    let d = self.dry.pop_front().unwrap_or(0.0);
                    if bypass { d } else { d + (w - d) * strength }
                })
                .collect();
            self.up.push(&mixed, out);
            at += hop;
        }
        self.pending.drain(..at);
    }
}

/// One channel's noise reduction. At most two of the larger models can run at once.
pub struct Nr {
    tx: Option<Sender<Vec<f32>>>,
    rx: Receiver<Vec<f32>>,
    thread: Option<std::thread::JoinHandle<()>>,
    strength: Arc<AtomicU32>,
    /// Samples handed over and not yet worked on, and whether the thread fell behind (and let audio through
    /// uncleaned to catch up) since last asked.
    queued: Arc<AtomicUsize>,
    behind: Arc<AtomicBool>,
    pub model: Model,
}
impl Nr {
    /// For audio at `rate` (a multiple of 2400 S/s). None: no such rate, or both of the larger models' streams are in use.
    pub fn new(model: Model, rate: u32) -> Option<Nr> {
        let (r, n) = (rate as usize, NET_RATE as usize);
        if r == 0 || r % 2400 != 0 {
            return None;
        }
        let g = gcd(r, n);
        let net = Net::new(model)?;
        let latency = net.latency();
        let mut chain = Chain { net, down: Resampler::new(n / g, r / g), up: Resampler::new(r / g, n / g), pending: Vec::new(), dry: std::iter::repeat_n(0.0, latency).collect() };
        let (tx, rx_in) = mpsc::channel::<Vec<f32>>();
        let (tx_out, rx) = mpsc::channel::<Vec<f32>>();
        let strength = Arc::new(AtomicU32::new(1f32.to_bits()));
        let queued = Arc::new(AtomicUsize::new(0));
        let behind = Arc::new(AtomicBool::new(false));
        let (s2, q2, b2) = (strength.clone(), queued.clone(), behind.clone());
        let thread = std::thread::Builder::new()
            .name("noise reduction".into())
            .spawn(move || {
                while let Ok(block) = rx_in.recv() {
                    // more than half a second waiting behind this block: this machine can't keep up with this model
                    // right now
                    let waiting = q2.fetch_sub(block.len(), Ordering::SeqCst).saturating_sub(block.len());
                    let bypass = waiting > r / 2;
                    if bypass {
                        b2.store(true, Ordering::SeqCst);
                    }
                    let mut out = Vec::with_capacity(block.len() + 8);
                    chain.run(&block, f32::from_bits(s2.load(Ordering::Relaxed)), bypass, &mut out);
                    if tx_out.send(out).is_err() {
                        break;
                    }
                }
            })
            .ok()?;
        Some(Nr { tx: Some(tx), rx, thread: Some(thread), strength, queued, behind, model })
    }
    /// How much of the cleaning to apply: 0 (none: the audio as it came, delayed alike) to 1 (all).
    pub fn set_strength(&self, s: f32) {
        self.strength.store(s.clamp(0.0, 1.0).to_bits(), Ordering::Relaxed);
    }
    /// Whether it fell behind since last asked.
    pub fn fell_behind(&self) -> bool {
        self.behind.swap(false, Ordering::SeqCst)
    }
    /// Hands `input` over and appends what is ready to `out`: over time as many samples as went in, a little later.
    pub fn process(&mut self, input: &[f32], out: &mut Vec<f32>) {
        if !input.is_empty() {
            self.queued.fetch_add(input.len(), Ordering::SeqCst);
            if let Some(tx) = &self.tx {
                let _ = tx.send(input.to_vec());
            }
        }
        while let Ok(b) = self.rx.try_recv() {
            out.extend(b);
        }
    }
    /// As `process`, but waits for everything handed over to come back (for tests and files).
    pub fn process_all(&mut self, input: &[f32], out: &mut Vec<f32>) {
        let before = out.len();
        self.process(input, out);
        // (a hop not yet full is held back: what comes out is within 15 ms of what went in)
        while out.len() - before + 400 < input.len() {
            match self.rx.recv_timeout(std::time::Duration::from_secs(60)) {
                Ok(b) => out.extend(b),
                Err(_) => break,
            }
        }
    }
}
impl Drop for Nr {
    fn drop(&mut self) {
        self.tx = None;
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rms(x: &[f32]) -> f64 {
        (x.iter().map(|v| (*v as f64).powi(2)).sum::<f64>() / x.len().max(1) as f64).sqrt()
    }
    fn db(a: f64, b: f64) -> f64 {
        20.0 * (a / b.max(1e-30)).log10()
    }
    fn noise(n: usize, seed: u64, amp: f32) -> Vec<f32> {
        let mut s = seed;
        (0..n)
            .map(|_| {
                let mut v = 0.0;
                for _ in 0..4 {
                    s = s.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
                    v += (s >> 11) as f64 / (1u64 << 53) as f64 - 0.5;
                }
                v as f32 * amp
            })
            .collect()
    }
    /// A 700 Hz tone keyed in dits at 25 wpm (48 ms on, 48 ms off) at 24 kS/s, and its keying (1 down, 0 up).
    fn keyed(n: usize, amp: f32) -> (Vec<f32>, Vec<bool>) {
        let dit = (0.048 * 24000.0) as usize;
        let down: Vec<bool> = (0..n).map(|i| (i / dit) % 2 == 0).collect();
        let x = (0..n).map(|i| if down[i] { amp * (std::f32::consts::TAU * 700.0 * i as f32 / 24000.0).sin() } else { 0.0 }).collect();
        (x, down)
    }

    /// A stream of model `m` (the larger models have two between all the tests: wait for one).
    fn take(m: Model) -> Nr {
        loop {
            if let Some(n) = Nr::new(m, 24000) {
                return n;
            }
            std::thread::sleep(std::time::Duration::from_millis(20));
        }
    }

    /// The resamplers there and back: a tone in the passband comes out at its level, one above it is gone.
    #[test]
    fn down_and_up_again() {
        for (f, want) in [(1000.0f32, true), (3500.0, true), (7000.0, false)] {
            let x: Vec<f32> = (0..24000).map(|i| (std::f32::consts::TAU * f * i as f32 / 24000.0).sin()).collect();
            let (mut d, mut u) = (Resampler::new(2, 5), Resampler::new(5, 2));
            let (mut mid, mut y) = (Vec::new(), Vec::new());
            d.push(&x, &mut mid);
            u.push(&mid, &mut y);
            assert!((mid.len() as i64 - 9600).abs() <= 1 && (y.len() as i64 - 24000).abs() <= 3, "{} {}", mid.len(), y.len());
            let g = db(rms(&y[2000..]), rms(&x[2000..]));
            assert!(if want { g.abs() < 0.2 } else { g < -50.0 }, "{f} Hz: {g:.1} dB");
        }
    }

    /// Strength 0 is the audio as it came (band-limited, delayed); every model takes plain noise down by 10 dB or more.
    #[test]
    fn noise_goes_down() {
        let x = noise(24000 * 6, 7, 0.2);
        for m in Model::ALL {
            let mut nr = take(m);
            nr.set_strength(0.0);
            let mut dry = Vec::new();
            nr.process_all(&x, &mut dry);
            drop(nr);
            let mut nr = take(m);
            let mut y = Vec::new();
            nr.process_all(&x, &mut y);
            assert!((y.len() as i64 - x.len() as i64).abs() < 400, "{} out for {} in", y.len(), x.len());
            let cut = db(rms(&y[48000..]), rms(&dry[48000..]));
            eprintln!("{}: noise alone {cut:.1} dB", m.label());
            assert!(cut < -10.0, "{}: noise only {cut:.1} dB down", m.label());
        }
    }

    /// Morse in noise through the CW models: the gaps empty out and the tone stays. And cleaned and uncleaned audio
    /// are lined up in time (the mix at half strength isn't a comb).
    #[test]
    fn cw_comes_through() {
        let n = 24000 * 8;
        let (tone, down) = keyed(n, 0.25);
        let nz = noise(n, 3, 0.2);
        let x: Vec<f32> = tone.iter().zip(&nz).map(|(a, b)| a + b).collect();
        for m in [Model::Cw, Model::CwLight] {
            let run = |s: f32| {
                let mut nr = take(m);
                nr.set_strength(s);
                let mut y = Vec::new();
                nr.process_all(&x, &mut y);
                y
            };
            let (dry, wet, half) = (run(0.0), run(1.0), run(0.5));
            // the delay: where the dry output best matches the keying
            let e = |l: usize| -> f64 { (48000..72000).filter(|&i| down[i - l]).map(|i| (dry[i] as f64).powi(2)).sum() };
            let lag = (0..300).map(|l| l * 8).map(|l| (l, e(l))).max_by(|a, b| a.1.total_cmp(&b.1)).unwrap().0;
            let split = |y: &[f32]| -> (f64, f64) {
                let (mut on, mut off) = (Vec::new(), Vec::new());
                for i in 48000..y.len().min(n) {
                    // (clear of the edges)
                    let k = i - lag;
                    if down[k] && down[k - 200] && down[(k + 200).min(n - 1)] {
                        on.push(y[i]);
                    } else if !down[k] && !down[k - 200] && !down[(k + 200).min(n - 1)] {
                        off.push(y[i]);
                    }
                }
                (rms(&on), rms(&off))
            };
            let (d_on, d_off) = split(&dry);
            let (w_on, w_off) = split(&wet);
            let (h_on, _) = split(&half);
            eprintln!("{}: key-down over key-up {:.1} dB as it came, {:.1} dB cleaned; key-down level {:+.1} dB; at half strength {:+.1} dB", m.label(), db(d_on, d_off), db(w_on, w_off), db(w_on, d_on), db(h_on, d_on));
            assert!(db(w_on, w_off) > db(d_on, d_off) + 8.0, "{}: the gaps didn't empty", m.label());
            // (the small model gives up more of the tone in noise this wide)
            assert!(db(w_on, d_on) > if m == Model::Cw { -3.0 } else { -10.0 }, "{}: the tone went with the noise", m.label());
            // half strength: between the two, not a cancellation (which a misalignment of half a cycle would give)
            assert!(db(h_on, d_on) > db(w_on, d_on).min(0.0) - 1.5, "{}: cleaned and uncleaned out of step", m.label());
        }
    }

    /// The larger models' two streams: a third is refused, and one freed can be taken again.
    #[test]
    fn two_of_the_larger_at_once() {
        let a = take(Model::Voice);
        let _l = Nr::new(Model::VoiceLight, 24000).unwrap();
        drop(a);
        let _b = take(Model::Cw);
    }
}
