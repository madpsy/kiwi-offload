//! The DSP thread: the Kiwis' connections in, [`Core`] in the middle, kweb's demodulator (ko-dsp), the waterfall's FFT
//! and the sound card out. The window talks to it with [`Cmd`]s and reads [`Status`].

use crate::core::{Auto, Core, Out, PilotState, Source, Verdict};
use crate::decode::{self, DMode, LdIn};
use crate::net::{self, NetCmd, NetMsg};
use ko_dsp::{Engine, Meter, Row, VfoSettings};
use ko_gui::audio::{Mixer, Pan, Resampler};
use ko_gui::spectrum::Spectrum;
use rustfft::num_complex::Complex64 as C64;
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, Sender};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum View {
    /// What you hear (the combination).
    #[default]
    Out,
    A,
    B,
}

/// What a receiver is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum Kind {
    #[default]
    Kiwi,
    Uber,
}
impl Kind {
    pub fn label(self) -> &'static str {
        match self {
            Kind::Kiwi => "KiwiSDR",
            Kind::Uber => "UberSDR",
        }
    }
}
/// A receiver: what it is, where, and (UberSDR) its password, if it needs one.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct Spec {
    pub kind: Kind,
    pub host: String,
    pub password: String,
}
impl Spec {
    /// "uber:host[:port]" or "host[:port]" (a Kiwi).
    pub fn parse(s: &str) -> Spec {
        match s.strip_prefix("uber:") {
            Some(h) => Spec { kind: Kind::Uber, host: h.to_string(), password: String::new() },
            None => Spec { kind: Kind::Kiwi, host: s.to_string(), password: String::new() },
        }
    }
}

pub enum Cmd {
    /// Connect to Kiwi A and Kiwi B (B empty or the same as A: one Kiwi stands in for both, a test of the chain).
    /// `as_two`: with one Kiwi, treat it as two separate Kiwis all the same (a test of the whole two-Kiwi path: the
    /// reference, the alignment, the drift correction, on real signals).
    /// `no_ref`: no reference (both receivers' clocks GPSDO-locked): its slices aren't asked for, and A + B runs without.
    Connect { a: Spec, b: Spec, ref_hz: f64, center_hz: f64, width_hz: f64, as_two: bool, no_ref: bool },
    Disconnect,
    Listen { center_hz: f64, width_hz: f64 },
    Vfo(VfoSettings),
    Source(Source),
    /// The weight, set by hand (gain as a factor, phase in radians).
    Weight(C64),
    Auto(Auto),
    Average(f64),
    Null,
    Peak,
    /// B at A's level, phase 0.
    Reset,
    KeepAligned(bool),
    Drift(bool),
    TrackHz(f64),
    Fft(usize),
    View(View),
    Volume(f32),
    /// The noise reduction on what is heard (ko_gui::nr).
    Nr(ko_gui::nr::NrChoice),
    /// Decode what you hear at the receiver's dial in this mode (None: off).
    Decode(Option<DMode>),
    /// Decode A and B too (each on its own, B lined up as it's combined), to compare with what you hear.
    DecodeCompare(bool),
    /// Decode A + B through the decoders' own combiner (a weight per signal: `digi`) rather than as you hear it.
    DecodeDigi(bool),
}

#[derive(Clone, Default)]
pub struct PilotView {
    pub state: PilotState,
    pub offset_hz: f64,
    pub level_db: f64,
    /// At the search (from its FFT), and now (from its measured phase noise).
    pub snr_db: f64,
    pub snr_now: Option<f64>,
    pub fade_db: f64,
    /// The carrier's picture: (offset from the slice centre Hz, dBFS).
    pub view: Vec<(f64, f32)>,
}

#[derive(Clone, Default)]
pub struct KiwiView {
    pub ok: bool,
    pub text: String,
    pub info: Option<ko_proto::KiwiInfo>,
    pub time_src: Option<ko_proto::TimeSource>,
    pub pilot: PilotView,
    pub ref_refused: Option<String>,
    pub listen_refused: Option<String>,
    pub lost: u64,
    pub kind: &'static str,
}

#[derive(Clone, Default)]
pub struct Status {
    pub loopback: bool,
    pub no_ref: bool,
    pub kiwis: [KiwiView; 2],
    /// The listening slice (A's): rate and centre (0: not yet).
    pub fs: f64,
    pub fc: f64,
    pub ref_fc: f64,
    pub verdict: Verdict,
    pub paused: bool,
    pub w: C64,
    /// The passband for the weight pad (Core::pad).
    pub pad: Option<crate::core::Pad>,
    pub auto: Auto,
    pub stale: bool,
    /// The passband's levels A, B, out (dBFS) and the coherence of A and B (0..1).
    pub meters: Option<(f64, f64, f64, f64)>,
    pub meter: Meter,
    /// The SNR (dB) in the passband for A, B and what you hear (Core::snrs).
    pub snr: Option<(f64, f64, f64)>,
    /// The null's depth across the passband: (Hz from the centre, dB below A).
    pub profile: Vec<(f64, f64)>,
    /// 1 - coherence across the passband (dB): the deepest null possible there.
    pub coh_profile: Vec<(f64, f64)>,
    /// Across the whole slice: what you hear against A (dB), and its worst 1 kHz band.
    pub slice_gain: Option<(f64, f64)>,
    pub drift_on: bool,
    /// The drift between the Kiwis: at the reference and at the listening slice (Hz).
    pub drift_hz: Option<(f64, f64)>,
    pub alpha_ppm: Option<f64>,
    pub linked: bool,
    pub refined: bool,
    pub delay: Option<(f64, f64, f64)>,
    pub delay_applied_us: f64,
    pub b_missing: u64,
    /// How much the recent delay measurements scatter (s, robust: 1.48 x their median deviation), and how many.
    pub delay_scatter: Option<(f64, usize)>,
    pub log: Vec<String>,
}

pub struct Shared {
    /// The live decodes (krec's live decoder), under the name "kdiversity".
    pub spots: decode::LiveSpots,
    /// When the three decoders ran together (comparing A, B and what you hear).
    pub runs: Vec<crate::compare::Run>,
    /// The decoders' combiner, while it runs: what it's doing.
    pub digi: Option<crate::digi::DigiStats>,
    /// How decoding is being done: Some(true) digital diversity (A, B and both combined streams), Some(false) what you
    /// hear, None not decoding.
    pub dec_way: Option<bool>,
    /// Audio blocks the decoders never got (their thread behind, its queue full).
    pub dec_dropped: u64,
    pub status: Status,
    /// New waterfall rows since the window last took them.
    pub rows: Vec<Row>,
}

pub fn spawn(mixer: Arc<Mixer>) -> (Sender<Cmd>, Arc<Mutex<Shared>>) {
    let (tx, rx) = mpsc::channel();
    let (ld, spots) = decode::spawn_live_decoder();
    let sh = Arc::new(Mutex::new(Shared { spots, runs: Vec::new(), digi: None, dec_way: None, dec_dropped: 0, status: Status::default(), rows: Vec::new() }));
    let sh2 = sh.clone();
    std::thread::Builder::new().name("kdiversity dsp".into()).spawn(move || run(rx, sh2, mixer, ld)).unwrap();
    (tx, sh)
}

const VOICE_L: u32 = 1;
const VOICE_R: u32 = 2;
const VFO: i32 = 1;

struct Out16 {
    /// What you hear, for the decoder, and A's tick of its first sample (NaN: none yet).
    dec: Vec<Vec<[i16; 2]>>,
    dec_t0: Vec<f64>,
    main: Vec<[i16; 2]>,
    right: Vec<[i16; 2]>,
    view: Vec<[i16; 2]>,
}
fn to16(c: rustfft::num_complex::Complex32) -> [i16; 2] {
    [(c.re * 32768.0).round().clamp(-32768.0, 32767.0) as i16, (c.im * 32768.0).round().clamp(-32768.0, 32767.0) as i16]
}

/// The decodes as the window and `check` show them: A + B's (with digital diversity A's, B's and the combined
/// streams' merged; else what you hear's), A's and B's alone, the UTC every decoder has passed (a period ending
/// before it is complete in all), and the dial and whether decoding is on.
#[derive(Clone, Debug, Default)]
pub struct Lists {
    pub y: Vec<decode::Spot>,
    pub a: Vec<decode::Spot>,
    pub b: Vec<decode::Spot>,
    /// The combined streams' own (diversity decoding: A with B added in, B with A), merged; None otherwise.
    pub c: Option<Vec<decode::Spot>>,
    pub done: f64,
    pub dial: Option<f64>,
    pub on: bool,
    pub digi: bool,
}
impl Shared {
    pub fn lists(&self) -> Lists {
        let m = self.spots.lock().unwrap();
        let get = |n: &str| m.get(n).cloned().unwrap_or_default();
        let (a, b) = (get(DECODE_NAME_A), get(DECODE_NAME_B));
        let digi = self.dec_way == Some(true);
        let y = if digi { get(DECODE_NAME_AB) } else { get(DECODE_NAME) };
        let (ys, done) = if digi {
            (crate::compare::merge(&[&a.spots, &b.spots, &y.spots]), y.utc.min(a.utc).min(b.utc))
        } else {
            (y.spots.clone(), if a.on || b.on { y.utc.min(a.utc).min(b.utc) } else { y.utc })
        };
        let c = digi.then(|| crate::compare::merge(&[&y.spots]));
        Lists { y: ys, a: a.spots, b: b.spots, c, done: done - 0.5, dial: y.dials.first().map(|d| d.1), on: y.on, digi }
    }
}

/// The decoders' name for what you hear (krec's live decoder keys its decodes by band name).
pub const DECODE_NAME: &str = "kdiversity";
/// The decoders' names for A and B alone, and for the two combined streams (A with B added in, B with A).
pub const DECODE_NAME_A: &str = "kdiversity A";
pub const DECODE_NAME_B: &str = "kdiversity B";
pub const DECODE_NAME_AB: &str = "kdiversity A+B";

/// What a decoder is fed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum DecSrc {
    /// What you hear (A + B as Null / Peak combine it).
    Heard,
    A,
    B,
    /// A with B added in, B with A (the decoders' combiner, `digi`).
    RefA,
    RefB,
}

/// The decoders for a way of decoding: with two receivers, digital diversity decodes A, B and the two combined
/// streams (their decodes together are what A + B decoded: never fewer than A's and B's, and what combining adds);
/// otherwise what you hear, with A and B beside it when comparing.
fn dec_plan(digi: bool, compare: bool, two: bool) -> Vec<(DecSrc, &'static str)> {
    if two && digi {
        vec![(DecSrc::A, DECODE_NAME_A), (DecSrc::B, DECODE_NAME_B), (DecSrc::RefA, DECODE_NAME_AB), (DecSrc::RefB, DECODE_NAME_AB)]
    } else if two && compare {
        vec![(DecSrc::Heard, DECODE_NAME), (DecSrc::A, DECODE_NAME_A), (DecSrc::B, DECODE_NAME_B)]
    } else {
        vec![(DecSrc::Heard, DECODE_NAME)]
    }
}
const DEC_VFO: i32 = 1;

fn run(rx: Receiver<Cmd>, sh: Arc<Mutex<Shared>>, mixer: Arc<Mixer>, ld: std::sync::mpsc::SyncSender<LdIn>) {
    let mut core = Core::new();
    let (ntx, nrx) = mpsc::channel::<NetMsg>();
    let mut links: Vec<net::Link> = Vec::new();
    let mut vfo: Option<VfoSettings> = None;
    let mut volume = 0.6f32;
    // the noise reduction on what is heard (ko_gui::nr)
    let mut nr = ko_gui::nr::NrAudio::new(ko_dsp::out_rate());
    let mut view = View::Out;
    let mut fft = ko_gui::spectrum::DEFAULT_SIZE;
    let mut spec: Option<Spectrum> = None;
    let mut eng = Engine::new();
    let mut eng_r = Engine::new();

    let mut input: (f64, f64) = (0.0, 0.0);
    let mut rs = Resampler::new(ko_dsp::out_rate(), mixer.rate().max(48000));
    let mut o = Out16 { dec: vec![Vec::new(); 4], dec_t0: vec![f64::NAN; 4], main: Vec::new(), right: Vec::new(), view: Vec::new() };
    // decoding: a demodulator of its own on what you hear (as krec sets a dial's: USB, the decoder's passband, no
    // AGC), started at a known UTC so the decoder cuts its periods where they are; what's decoding now
    let mut dec: Option<DMode> = None;
    let mut compare = false;
    let mut dec_digi = true;
    // the decoders' combiner, one a combined stream (A with B, B with A)
    let mut digi: [Option<crate::digi::DigiComb>; 2] = [None, None];
    let mut eng_dec = [Engine::new(), Engine::new(), Engine::new(), Engine::new()];
    // (mode, dial, fs, fc in Hz, digital diversity, comparing), as started; and its decoders
    let mut dec_on: Option<(DMode, i64, i64, i64, bool, bool)> = None;
    let mut plan: Vec<(DecSrc, &'static str)> = Vec::new();
    // each decoder's start (UTC of its first sample: a combined stream starts later, by the combiner's delay) and the
    // end of the audio it has had
    let mut dec_utc0: [Option<f64>; 4] = [None; 4];
    let mut dec_end = [0.0f64; 4];
    // each decoder's level (its audio at RMS ~1000, as ubersdr-skimmer's)
    let mut dec_lvl = [crate::digi::Leveller::default(); 4];
    // each decoder's audio made as ubersdr-skimmer makes it (IQ at a multiple of 12 kS/s: every UberSDR rate); else
    // kweb's demodulator (krec's way: a Kiwi's rates)
    let mut dec_fe: [Option<crate::ftaudio::FtAudio>; 4] = [None, None, None, None];
    let mut run_open = false;
    // (KDIV_DUMP=file: A and B' as combined, with each sample's UTC, for trying the decoders' combiner offline)
    let mut dump: Option<std::io::BufWriter<std::fs::File>> = None;
    let dump_path = std::env::var("KDIV_DUMP").ok();
    let mut t_status = Instant::now();
    // KDIV_AUDIO=file: the demodulator's audio (raw s16le, 24 kS/s) for the developer's checks
    let mut tap: Option<std::fs::File> = std::env::var_os("KDIV_AUDIO").and_then(|p| std::fs::File::create(p).ok());
    // (stereo: each ear's audio not yet paired with the other's)
    let mut stereo_q: (std::collections::VecDeque<f32>, std::collections::VecDeque<f32>) = Default::default();
    loop {
        // commands
        loop {
            let c = match rx.try_recv() {
                Ok(c) => c,
                Err(mpsc::TryRecvError::Empty) => break,
                Err(mpsc::TryRecvError::Disconnected) => {
                    for l in &links {
                        l.stop.store(true, std::sync::atomic::Ordering::Relaxed);
                    }
                    return;
                }
            };
            match c {
                Cmd::Connect { a, b, ref_hz, center_hz, width_hz, as_two, no_ref } => {
                    for l in links.drain(..) {
                        l.stop.store(true, std::sync::atomic::Ordering::Relaxed);
                    }
                    while nrx.try_recv().is_ok() {}
                    // (the weight isn't kept: its phase means nothing on a new connection; it starts level-matched)
                    let keep = (core.auto, core.source, core.drift_on, core.track_hz, core.avg_s, core.keep_aligned, core.band);
                    core = Core::new();
                    (core.auto, core.source, core.drift_on, core.track_hz, core.avg_s, core.keep_aligned, core.band) = keep;
                    // B empty: A again (a Kiwi: one connection for both, the loopback test, unless as_two; an
                    // UberSDR: a second session on it, the same antenna twice)
                    let b = if b.host.trim().is_empty() { a.clone() } else { b };
                    let one_kiwi = a.kind == Kind::Kiwi && b.kind == Kind::Kiwi && net::split_host(&a.host) == net::split_host(&b.host);
                    core.loopback = one_kiwi && !as_two;
                    core.no_ref = no_ref && !core.loopback;
                    let ref_hz = (!core.no_ref).then_some(ref_hz);
                    if one_kiwi {
                        links.push(net::spawn(a.host.clone(), vec![0, 1], (center_hz, width_hz), ref_hz, ntx.clone()));
                        core.log.push(if as_two {
                            "one Kiwi, treated as two: the whole two-receiver path on the same antenna".into()
                        } else {
                            "one Kiwi for both A and B: a test of the chain (the null should be deep and stay)".into()
                        });
                    } else {
                        for (k, sp) in [(0usize, &a), (1, &b)] {
                            links.push(match sp.kind {
                                Kind::Kiwi => net::spawn(sp.host.clone(), vec![k], (center_hz, width_hz), ref_hz, ntx.clone()),
                                Kind::Uber => crate::uber::spawn(sp.host.clone(), sp.password.clone(), k, (center_hz, width_hz), ref_hz, ntx.clone()),
                            });
                        }
                    }
                    input = (0.0, 0.0);
                }
                Cmd::Disconnect => {
                    for l in links.drain(..) {
                        l.stop.store(true, std::sync::atomic::Ordering::Relaxed);
                    }
                    mixer.clear(VOICE_L);
                    mixer.clear(VOICE_R);
                    let keep = (core.w_target, core.auto, core.source, core.drift_on, core.track_hz, core.avg_s, core.keep_aligned, core.band);
                    core = Core::new();
                    (core.w_target, core.auto, core.source, core.drift_on, core.track_hz, core.avg_s, core.keep_aligned, core.band) = keep;
                    core.w = core.w_target;
                }
                Cmd::Listen { center_hz, width_hz } => {
                    for l in &links {
                        let _ = l.cmd.send(NetCmd::Listen { center_hz, width_hz });
                    }
                }
                Cmd::Vfo(v) => {
                    core.band = (v.f_hz + v.lo.min(v.hi), v.f_hz + v.lo.max(v.hi));
                    eng.set_vfo(VFO, &v);
                    eng_r.set_vfo(VFO, &v);

                    vfo = Some(v);
                }
                Cmd::Source(s) => {
                    if (s == Source::Stereo) != (core.source == Source::Stereo) {
                        // (a fresh start for the ears: nothing queued from before)
                        mixer.clear(VOICE_L);
                        mixer.clear(VOICE_R);
                        stereo_q.0.clear();
                        stereo_q.1.clear();
                        let _ = (eng.take_audio(), eng_r.take_audio());
                    }
                    core.source = s;
                }
                Cmd::Weight(w) => {
                    core.w_target = w;
                    core.wk = None; // (by hand: one gain and phase across the band)
                    core.auto = Auto::Off;
                    core.touched = true;
                }
                Cmd::Auto(a) => {
                    core.auto = a;
                    core.touched |= a != Auto::Off;
                }
                Cmd::Average(s) => core.avg_s = s,
                Cmd::Null => {
                    core.auto = Auto::Off;
                    if !core.null_now() {
                        core.log.push("nothing to null yet (no signal in the passband from both Kiwis)".into());
                    }
                }
                Cmd::Peak => {
                    core.auto = Auto::Off;
                    if !core.peak_now() {
                        core.log.push("nothing to peak on yet (no signal in the passband from both Kiwis)".into());
                    }
                }
                Cmd::Reset => core.reset_weight(),
                Cmd::KeepAligned(on) => core.keep_aligned = on,
                Cmd::Drift(on) => core.drift_on = on,
                Cmd::TrackHz(h) => core.track_hz = h,
                Cmd::Fft(n) => {
                    fft = n;
                    spec = None;
                }
                Cmd::View(v) => {
                    view = v;
                    spec = None;
                }
                Cmd::Volume(v) => volume = v,
                Cmd::Nr(c) => nr.set(c),
                Cmd::Decode(m) => dec = m,
                Cmd::DecodeCompare(c) => compare = c,
                Cmd::DecodeDigi(d) => dec_digi = d,
            }
        }
        // the network
        match nrx.recv_timeout(Duration::from_millis(20)) {
            Ok(m) => {
                core.net(m);
                while let Ok(m) = nrx.try_recv() {
                    core.net(m);
                }
            }
            Err(RecvTimeoutError::Timeout) => {}
            Err(RecvTimeoutError::Disconnected) => return,
        }
        // the listening slice's rate and centre: the demodulators and the waterfall restart with them
        let (fs, fc) = core.listen();
        if fs > 0.0 && (fs, fc) != input {
            input = (fs, fc);
            eng.set_input(fs, fc);
            eng_r.set_input(fs, fc);

            if let Some(v) = &vfo {
                eng.set_vfo(VFO, v);
                eng_r.set_vfo(VFO, v);

            }
            spec = None;
        }
        // process
        o.main.clear();
        o.right.clear();
        o.view.clear();
        o.dec.iter_mut().for_each(Vec::clear);
        o.dec_t0.iter_mut().for_each(|t| *t = f64::NAN);
        let stereo = core.source == Source::Stereo;
        if dump.is_none() && fs > 0.0 {
            if let (Some(p), Some(v)) = (&dump_path, vfo) {
                if let Ok(f) = std::fs::File::create(p) {
                    use std::io::Write;
                    let mut w = std::io::BufWriter::new(f);
                    let _ = writeln!(w, "KDIVDUMP fs={fs} fc={fc} dial={}", v.f_hz);
                    dump = Some(w);
                }
            }
        }
        let utc_map = core.utc_of(0.0).zip(core.utc_of(1e9)).map(|(u0, u1)| (u0, (u1 - u0) / 1e9));
        core.process(&mut |x: &Out| {
            if let (Some(w), Some((u0, k))) = (dump.as_mut(), utc_map) {
                if x.t.is_finite() {
                    use std::io::Write;
                    let mut buf = [0u8; 24];
                    for (i, v) in [x.a.re, x.a.im, x.b.re, x.b.im].iter().enumerate() {
                        buf[i * 4..i * 4 + 4].copy_from_slice(&v.to_le_bytes());
                    }
                    buf[16..24].copy_from_slice(&(u0 + x.t * k).to_le_bytes());
                    let _ = w.write_all(&buf);
                }
            }
            o.main.push(to16(if stereo { x.a } else { x.y }));
            // each decoder's audio, with the tick of its first sample
            for (band, (src, _)) in plan.iter().enumerate() {
                let (dec, t0) = (&mut o.dec[band], &mut o.dec_t0[band]);
                let g = dec_lvl[band].gain;
                let mut put = |v: rustfft::num_complex::Complex32, t: f64| {
                    if t.is_finite() {
                        if dec.is_empty() {
                            *t0 = t;
                        }
                        dec.push(to16(v * g));
                    }
                };
                match src {
                    DecSrc::Heard => put(x.y, x.t),
                    DecSrc::A => put(x.a, x.t),
                    DecSrc::B => put(x.b, x.t),
                    DecSrc::RefA | DecSrc::RefB => {
                        if let Some(d) = digi[(*src == DecSrc::RefB) as usize].as_mut() {
                            d.push(x.a, x.b, x.t, &mut put);
                        }
                    }
                }
            }
            // (B's demodulator is fed all the time, its audio used only in stereo: so it has the same history as
            // the main one and their audio lines up frame for frame whenever stereo is chosen)
            o.right.push(to16(x.b));
            o.view.push(to16(match view {
                View::Out => x.y,
                View::A => x.a,
                View::B => x.b,
            }));
        });
        let mut new_rows = Vec::new();
        if !o.view.is_empty() && fs > 0.0 {
            let s = spec.get_or_insert_with(|| Spectrum::new(fft, fs, fc));
            s.push(&o.view, &mut new_rows);
        }
        // audio
        let rate = mixer.rate();
        if rate != 0 && rate != rs.to {
            rs = Resampler::new(ko_dsp::out_rate(), rate);
        }
        if !o.right.is_empty() {
            eng_r.push(&o.right);
        }
        if stereo {
            // A in the left ear, B in the right, through one voice: one queue, one resampler, so the ears stay in
            // step. The two demodulators run the same settings on the same samples since the input began, so their
            // audio comes out frame for frame.
            if !o.main.is_empty() {
                eng.push(&o.main);
                let (la, lb) = (eng.take_audio(), eng_r.take_audio());
                let mono = |blks: Vec<ko_dsp::AudioBlock>| -> Vec<f32> {
                    blks.into_iter()
                        .flat_map(|b| {
                            let ch = b.channels.max(1);
                            b.pcm.chunks(ch).map(|f| (f[0] as f32 + f[ch - 1] as f32) / 65536.0).collect::<Vec<_>>()
                        })
                        .collect()
                };
                let (l, r) = (mono(la), mono(lb));
                // (the two sides may come a few samples apart from their demodulators: paired as they come)
                stereo_q.0.extend(l);
                stereo_q.1.extend(r);
                let n = stereo_q.0.len().min(stereo_q.1.len());
                let (l, r): (Vec<f32>, Vec<f32>) = (stereo_q.0.drain(..n).collect(), stereo_q.1.drain(..n).collect());
                let mut frames = Vec::with_capacity(n);
                nr.process(&l, Some(&r), &mut frames);
                let mut out = Vec::with_capacity(frames.len() * 2);
                for [l, r] in frames {
                    rs.push([l * volume, r * volume], &mut out);
                }
                if rate != 0 && !out.is_empty() {
                    mixer.push(VOICE_L, &out, (rate as f64 * 0.4) as usize);
                }
            }
        } else {
            let _ = eng_r.take_audio();
            if !o.main.is_empty() {
                eng.push(&o.main);
                play(&mut eng, &mut rs, &mixer, VOICE_L, Pan::Both, volume, rate, &mut tap, &mut nr);
            }
        }
        // decoding: (re)start on a new mode, dial, slice or way; each decoder fed from a sample whose UTC is known
        let two = !core.loopback;
        let want = match (dec, vfo) {
            (Some(m), Some(v)) if fs > 0.0 => Some((m, v.f_hz.round() as i64, fs.round() as i64, fc.round() as i64, dec_digi && two, compare && two)),
            _ => None,
        };
        if want != dec_on {
            if dec_on.is_some() {
                for band in 0..plan.len() {
                    let _ = ld.try_send(LdIn::Stop { band });
                }
                // (a comparison's run ends where the audio every decoder had did)
                if run_open {
                    let end = dec_end[..plan.len()].iter().copied().fold(f64::INFINITY, f64::min);
                    if let Some(r) = sh.lock().unwrap().runs.last_mut().filter(|r| r.to.is_infinite()) {
                        r.to = end;
                    }
                }
            }
            dec_on = want;
            plan = want.map_or(Vec::new(), |w| dec_plan(w.4, w.5, two));
            dec_utc0 = [None; 4];
            dec_end = [0.0; 4];
            dec_lvl = [crate::digi::Leveller::default(); 4];
            run_open = false;
            digi = [None, None];
            dec_fe = [None, None, None, None];
            if let Some((m, dial, _, _, _, _)) = want {
                for e in &mut eng_dec[..plan.len()] {
                    e.set_input(fs, fc);
                    e.set_vfo(DEC_VFO, &decode::dial_vfo(m, dial as f64));
                }
                if crate::ftaudio::FtAudio::supports(fs) {
                    let width = if m == DMode::Wspr { 2400.0 } else { 3200.0 };
                    for fe in dec_fe.iter_mut().take(plan.len()) {
                        *fe = Some(crate::ftaudio::FtAudio::new(fs, dial as f64 - fc, width));
                    }
                }
                // (the decoder's audio, as offsets from the slice's centre)
                let (lo, hi) = if m == DMode::Wspr { (1250.0, 1750.0) } else { (100.0, 3300.0) };
                let off = dial as f64 - fc;
                for (k, r) in [crate::digi::Policy::RefA, crate::digi::Policy::RefB].into_iter().enumerate() {
                    if plan.iter().any(|p| p.0 == if k == 0 { DecSrc::RefA } else { DecSrc::RefB }) {
                        digi[k] = Some(crate::digi::DigiComb::new(fs, off + lo, off + hi, crate::digi::Tuning { policy: r, ..crate::digi::Tuning::for_mode(m) }));
                    }
                }
            }
            {
                let mut s = sh.lock().unwrap();
                s.digi = None;
                s.dec_way = want.map(|w| w.4);
            }
            // (this block's samples weren't kept for the decoders as now set: they start on the next)
            o.dec.iter_mut().for_each(Vec::clear);
        }
        if let Some((m, dial, _, _, _, _)) = dec_on {
            let n = plan.len();
            for band in 0..n {
                if o.dec[band].is_empty() {
                    continue;
                }
                let Some(u) = core.utc_of(o.dec_t0[band]) else { continue };
                if dec_utc0[band].is_none() {
                    dec_utc0[band] = Some(u);
                    let _ = ld.try_send(LdIn::Start { band, name: plan[band].1.into(), fs, utc0: u, dials: vec![(m, dial as f64)] });
                }
                dec_end[band] = u + o.dec[band].len() as f64 / fs;
                if let Some(fe) = dec_fe[band].as_mut() {
                    // (its own level: the IQ as it is, 16-bit units back to full scale +-1)
                    let iq: Vec<rustfft::num_complex::Complex32> = o.dec[band].iter().map(|s| rustfft::num_complex::Complex32::new(s[0] as f32 / 32768.0, s[1] as f32 / 32768.0)).collect();
                    let mut audio = Vec::with_capacity(iq.len() / 4 + 1);
                    if let Some(t_in) = fe.push(&iq, &mut audio) {
                        if ld.try_send(LdIn::Audio12 { band, k: 0, t_in, audio }).is_err() {
                            sh.lock().unwrap().dec_dropped += 1;
                        }
                    }
                    continue;
                }
                eng_dec[band].push(&o.dec[band]);
                for blk in eng_dec[band].take_audio() {
                    let secs = blk.pcm.len() as f64 / blk.channels.max(1) as f64 / ko_dsp::out_rate();
                    dec_lvl[band].update(&blk.pcm, secs);
                    if ld.try_send(LdIn::Audio { band, k: 0, t_in: blk.t_in, pcm: blk.pcm, ch: blk.channels }).is_err() {
                        // (the decoder's thread behind: its queue full, this audio lost)
                        sh.lock().unwrap().dec_dropped += 1;
                    }
                }
                let _ = eng_dec[band].take_rows();
            }
            // comparing (or decoding A and B anyway): a run from when every decoder has started
            if n >= 3 && !run_open && dec_utc0[..n].iter().all(Option::is_some) {
                let from = dec_utc0[..n].iter().flatten().copied().fold(f64::MIN, f64::max);
                let mut s = sh.lock().unwrap();
                s.runs.push(crate::compare::Run { from, to: f64::INFINITY, mode: m, dial: dial as f64 });
                if s.runs.len() > 200 {
                    s.runs.remove(0);
                }
                run_open = true;
            }
            let st: Vec<crate::digi::DigiStats> = digi.iter().flatten().map(|d| d.stats).collect();
            if !st.is_empty() {
                let k = st.len() as f32;
                let avg = st.iter().fold(crate::digi::DigiStats::default(), |a, s| crate::digi::DigiStats { combined: a.combined + s.combined / k, chosen: a.chosen + s.chosen / k, blended: a.blended + s.blended / k, gain_db: a.gain_db + s.gain_db / k });
                sh.lock().unwrap().digi = Some(avg);
            }
        }
        let _ = eng.take_rows();
        let _ = eng_r.take_rows();

        // the window's view
        let due = t_status.elapsed() >= Duration::from_millis(100);
        if !new_rows.is_empty() || due {
            let mut g = sh.lock().unwrap();
            g.rows.extend(new_rows);
            if g.rows.len() > 400 {
                let n = g.rows.len() - 400;
                g.rows.drain(..n);
            }
            if due {
                t_status = Instant::now();
                let mut log = std::mem::take(&mut g.status.log);
                log.append(&mut core.log);
                if log.len() > 200 {
                    log.drain(..log.len() - 200);
                }
                g.status = status(&core, eng.meter(VFO).unwrap_or_default(), log);
                g.status.snr = core.snrs();
                g.status.profile = core.null_profile(500.0);
                g.status.coh_profile = core.coherence_profile(500.0);
                g.status.slice_gain = core.slice_gain();
            }
        }
    }
}

fn play(e: &mut Engine, rs: &mut Resampler, mixer: &Mixer, voice: u32, pan: Pan, volume: f32, rate: u32, tap: &mut Option<std::fs::File>, nr: &mut ko_gui::nr::NrAudio) {
    let mut out = Vec::new();
    // the audio, left and right (the same in a mono mode)
    let (mut l, mut r, mut stereo) = (Vec::new(), Vec::new(), false);
    for blk in e.take_audio() {
        let ch = blk.channels.max(1);
        stereo |= ch > 1;
        if let Some(f) = tap.as_mut() {
            // (the developer's tap: the demodulator's audio as raw 16-bit, 24 kS/s, first channel)
            use std::io::Write;
            let b: Vec<u8> = blk.pcm.chunks(ch).flat_map(|x| x[0].to_le_bytes()).collect();
            let _ = f.write_all(&b);
        }
        for f in blk.pcm.chunks(ch) {
            l.push(f[0] as f32 / 32768.0);
            r.push(f[ch - 1] as f32 / 32768.0);
        }
    }
    // the noise reduction (each channel its own; a mono mode's once)
    let mut frames = Vec::with_capacity(l.len());
    nr.process(&l, stereo.then_some(&r[..]), &mut frames);
    for [a, b] in frames {
        rs.push(pan.route(a, b, volume), &mut out);
    }
    if rate != 0 && !out.is_empty() {
        mixer.push(voice, &out, (rate as f64 * 0.4) as usize);
    }
}

fn status(c: &Core, meter: Meter, log: Vec<String>) -> Status {
    let (fs, fc) = c.listen();
    let kv = |k: usize| {
        let kw = &c.kiwis[k];
        let p = &c.pilots[k];
        KiwiView {
            ok: kw.link_ok,
            text: kw.link_text.clone(),
            info: kw.info.clone(),
            time_src: kw.map.map(|m| m.src),
            pilot: PilotView { state: p.state, offset_hz: p.f_det, level_db: p.level_db, snr_db: p.snr_db, snr_now: c.ref_snr_now(k), fade_db: p.fade_db, view: p.view.clone() },
            ref_refused: c.refused(2 * k).map(String::from),
            listen_refused: c.refused(2 * k + 1).map(String::from),
            lost: kw.lost,
            kind: kw.kind,
        }
    };
    Status {
        loopback: c.loopback,
        no_ref: c.no_ref,
        kiwis: [kv(0), kv(1)],
        fs,
        fc,
        ref_fc: c.ref_fc(),
        verdict: c.verdict(),
        paused: c.paused,
        w: c.w_target,
        pad: c.pad(),
        auto: c.auto,
        stale: c.stale,
        meters: c.meters(),
        meter,
        snr: None,
        profile: Vec::new(),
        coh_profile: Vec::new(),
        slice_gain: None,
        drift_on: c.drift.on,
        drift_hz: c.drift_hz(),
        alpha_ppm: c.alpha_ppm(),
        linked: c.link.is_some(),
        refined: c.link.is_some_and(|l| l.refined),
        delay: c.delay,
        delay_applied_us: c.delay_applied_s * 1e6,
        b_missing: c.b_missing,
        delay_scatter: (c.delay_recent.len() >= 3).then(|| {
            let mut v: Vec<f64> = c.delay_recent.iter().copied().collect();
            v.sort_by(f64::total_cmp);
            let med = v[v.len() / 2];
            let mut dev: Vec<f64> = v.iter().map(|x| (x - med).abs()).collect();
            dev.sort_by(f64::total_cmp);
            (1.4826 * dev[dev.len() / 2], v.len())
        }),
        log,
    }
}

#[cfg(test)]
mod tests {
    use ko_dsp::{Engine, Mode, VfoSettings};

    /// Two demodulators with the same settings, fed the same samples from the same start, give audio frame for frame;
    /// draining both at the moment stereo is chosen (as the DSP thread does) keeps them in step after it. (A second
    /// demodulator started only then would lag by the first's own buffering: what made the ears sound apart.)
    #[test]
    fn the_ears_line_up() {
        let (fs, fc) = (192_000.0, 909_000.0);
        let mut e1 = Engine::new();
        let mut e2 = Engine::new();
        for e in [&mut e1, &mut e2] {
            e.set_input(fs, fc);
            e.set_vfo(1, &VfoSettings::new(fc, Mode::Am));
        }
        // AM: a carrier with a chirp on it, so a lag would show
        let sig: Vec<[i16; 2]> = (0..(fs * 6.0) as usize)
            .map(|k| {
                let t = k as f64 / fs;
                let m = 0.5 * (std::f64::consts::TAU * (300.0 + 200.0 * t) * t).sin();
                let a = 8000.0 * (1.0 + m);
                [a as i16, 0]
            })
            .collect();
        let chunk = 4096;
        let mut l: Vec<f64> = Vec::new();
        let mut r: Vec<f64> = Vec::new();
        for (i, c) in sig.chunks(chunk).enumerate() {
            e1.push(c);
            e2.push(c);
            let (a, b) = (e1.take_audio(), e2.take_audio());
            if i * chunk < (fs * 2.0) as usize {
                continue; // (mono until here: both drained alike)
            }
            l.extend(a.iter().flat_map(|b| b.pcm.iter().map(|&s| s as f64)));
            r.extend(b.iter().flat_map(|b| b.pcm.iter().map(|&s| s as f64)));
        }
        let n = l.len().min(r.len()) - 200;
        let mut best = (0i64, f64::MIN);
        for lag in -100i64..=100 {
            let c: f64 = (100..n).map(|i| l[i] * r[(i as i64 + lag) as usize]).sum();
            if c > best.1 {
                best = (lag, c);
            }
        }
        assert_eq!(l.len(), r.len(), "different amounts of audio");
        assert_eq!(best.0, 0, "the ears are {} frames apart", best.0);
    }
}
