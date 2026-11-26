//! Decoding: FT8, FT4 and WSPR from recordings (ubersdr_wsprd's decoders, FT8 with its neural network), and the CW
//! decoder of UberSDR's morse panel on a VFO's audio, live or playing (the CW neural network). ko-decode has the
//! decoders; this is where their audio comes from and where the results go.
//!
//! A recording is decoded on every FT8 / FT4 / WSPR dial inside it: kweb's Engine demodulates each dial (USB, no AGC)
//! at 24 kS/s, brought to the decoders' 12 kS/s, and cut into periods on the recording's own time (the GPS time of
//! its samples), so each decode has the UTC it was sent. Spots are kept beside the recording
//! (`KO_..._IQ.kiq.spots.json`): decoded once, shown on the timeline and searched by callsign.

use ko_decode::{FtDecoder, FtMode, FtSettings};
use ko_dsp::{Agc, Engine, Mode, VfoSettings};
use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, OnceLock};

// ---------------------------------------------------------------- the networks

/// ONNX Runtime's library as krec ships it: inside the .app (macOS), beside krec.exe (Windows), in krec's lib folder
/// (the .deb, the AppImage) or beside the program; KREC_ORT_LIB names another. None: the system's search path.
pub fn ort_library() -> Option<PathBuf> {
    if let Some(p) = std::env::var_os("KREC_ORT_LIB") {
        return Some(PathBuf::from(p));
    }
    let exe = std::env::current_exe().ok()?;
    let dir = exe.parent()?.to_path_buf();
    let name = if cfg!(windows) {
        "onnxruntime.dll"
    } else if cfg!(target_os = "macos") {
        "libonnxruntime.dylib"
    } else {
        "libonnxruntime.so.1"
    };
    // (kdiversity shares this: its .deb's lib folder is its own)
    let mut c = vec![dir.join(name), dir.join("../Frameworks").join(name), dir.join("../lib/krec").join(name), dir.join("../lib/kdiversity").join(name), dir.join("../lib").join(name)];
    if let Some(a) = std::env::var_os("APPDIR") {
        c.push(PathBuf::from(a).join("usr/lib").join(name));
    }
    c.into_iter().find(|p| p.exists())
}

/// How the networks loaded (for the GUI and the log).
#[derive(Clone, Debug, Default)]
pub struct Networks {
    /// FT8's: None loaded, else Err(why).
    pub ft8: Option<Result<(), String>>,
    /// CW's: Ok(true) through ONNX Runtime, Ok(false) its built-in forward pass.
    pub cw: Option<Result<bool, String>>,
    pub library: Option<PathBuf>,
}
static NETS: OnceLock<Mutex<Networks>> = OnceLock::new();
fn nets() -> &'static Mutex<Networks> {
    NETS.get_or_init(|| Mutex::new(Networks::default()))
}
/// Load both networks (once; the first caller waits, about a second).
pub fn ensure_networks() -> Networks {
    let mut n = nets().lock().unwrap();
    if n.ft8.is_none() {
        let lib = ort_library();
        n.library = lib.clone();
        n.ft8 = Some(ko_decode::load_nn(lib.as_deref()));
        n.cw = Some(ko_decode::load_cw(lib.as_deref()).map(|e| e == ko_decode::CwEngine::OnnxRuntime));
        match (&n.ft8, &n.cw) {
            (Some(Ok(())), Some(Ok(true))) => {}
            (a, b) => eprintln!("krec: neural networks: FT8 {a:?}, CW {b:?} (ONNX Runtime: {:?})", n.library),
        }
    }
    n.clone()
}
/// Load them in the background (the GUI at start).
pub fn preload_networks() {
    std::thread::Builder::new().name("krec nets".into()).spawn(|| drop(ensure_networks())).ok();
}
pub fn networks() -> Networks {
    nets().lock().map(|n| n.clone()).unwrap_or_default()
}

// ---------------------------------------------------------------- dials

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum DMode {
    Ft8,
    Ft4,
    Wspr,
}
impl DMode {
    pub fn label(self) -> &'static str {
        match self {
            DMode::Ft8 => "FT8",
            DMode::Ft4 => "FT4",
            DMode::Wspr => "WSPR",
        }
    }
    /// The period (s).
    pub fn period(self) -> f64 {
        match self {
            DMode::Ft8 => 15.0,
            DMode::Ft4 => 7.5,
            DMode::Wspr => 120.0,
        }
    }
    /// The audio the decoder reads (Hz above the dial), and the VFO's passband for it.
    fn passband(self) -> (f64, f64) {
        match self {
            DMode::Ft8 | DMode::Ft4 => (100.0, 3300.0),
            DMode::Wspr => (1250.0, 1750.0), // (wsprd's wide search, +-150 Hz round 1500, and the slot's 100 Hz either side)
        }
    }
    /// The samples (12 kS/s) a period's decode reads: FT8 and FT4 the whole period (as WSJT-X live), WSPR 114 s.
    fn take(self) -> usize {
        match self {
            DMode::Ft8 => 180_000,
            DMode::Ft4 => 90_000,
            DMode::Wspr => 114 * 12_000,
        }
    }
}

/// The usual dials (USB, Hz): WSJT-X's defaults, the IARU regions' alike.
pub const DIALS: &[(DMode, f64)] = &[
    (DMode::Wspr, 136_000.0),
    (DMode::Wspr, 474_200.0),
    (DMode::Ft8, 1_840_000.0),
    (DMode::Wspr, 1_836_600.0),
    (DMode::Ft8, 3_573_000.0),
    (DMode::Ft4, 3_575_000.0),
    (DMode::Wspr, 3_568_600.0),
    (DMode::Ft8, 5_357_000.0),
    (DMode::Wspr, 5_364_700.0),
    (DMode::Ft8, 7_074_000.0),
    (DMode::Ft4, 7_047_500.0),
    (DMode::Wspr, 7_038_600.0),
    (DMode::Ft8, 10_136_000.0),
    (DMode::Ft4, 10_140_000.0),
    (DMode::Wspr, 10_138_700.0),
    (DMode::Ft8, 14_074_000.0),
    (DMode::Ft4, 14_080_000.0),
    (DMode::Wspr, 14_095_600.0),
    (DMode::Ft8, 18_100_000.0),
    (DMode::Ft4, 18_104_000.0),
    (DMode::Wspr, 18_104_600.0),
    (DMode::Ft8, 21_074_000.0),
    (DMode::Ft4, 21_140_000.0),
    (DMode::Wspr, 21_094_600.0),
    (DMode::Ft8, 24_915_000.0),
    (DMode::Ft4, 24_919_000.0),
    (DMode::Wspr, 24_924_600.0),
    (DMode::Ft8, 28_074_000.0),
    (DMode::Ft4, 28_180_000.0),
    (DMode::Wspr, 28_124_600.0),
    (DMode::Ft8, 50_313_000.0), // (6 m: a FlyDog reaches it)
    (DMode::Ft4, 50_318_000.0),
    (DMode::Wspr, 50_293_000.0),
];

/// The dials whose decoder's audio lies inside the span (the recording's usable 80 %).
pub fn dials_in(span: (f64, f64)) -> Vec<(DMode, f64)> {
    DIALS
        .iter()
        .copied()
        .filter(|(m, f)| {
            let (lo, hi) = m.passband();
            f + lo >= span.0 && f + hi <= span.1
        })
        .collect()
}

// ---------------------------------------------------------------- spots

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Spot {
    /// The period's start (UTC s); the signal starts dt after it.
    pub utc: f64,
    pub mode: DMode,
    pub dial_hz: f64,
    /// The signal's RF frequency (Hz).
    pub freq_hz: f64,
    pub snr: i32,
    pub dt: f32,
    pub msg: String,
}
impl Spot {
    /// The callsigns in its message (words shaped like one: letters and a digit, maybe with a /), <...> hashes out.
    pub fn calls(&self) -> Vec<&str> {
        self.msg.split_whitespace().map(|w| w.trim_matches(|c| c == '<' || c == '>')).filter(|w| call_shaped(w)).collect()
    }
}
pub fn call_shaped(w: &str) -> bool {
    let core = w.split('/').max_by_key(|p| p.len()).unwrap_or(w);
    core.len() >= 3
        && core.len() <= 10
        && core.chars().all(|c| c.is_ascii_alphanumeric())
        && core.chars().any(|c| c.is_ascii_digit())
        && core.chars().any(|c| c.is_ascii_alphabetic())
        && !(core.len() == 4 && core[..2].chars().all(|c| c.is_ascii_uppercase()) && core[2..].chars().all(|c| c.is_ascii_digit())) // a locator
}

/// What is kept beside a recording.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Decoded {
    /// The decoders and settings these came from (decoded again when they change).
    pub version: String,
    /// The periods decoded, per dial: (mode, dial, period start).
    pub periods: Vec<(DMode, f64, f64)>,
    pub spots: Vec<Spot>,
    /// The recording finished when decoded (else a recording in progress: decoded as far as it went).
    pub complete: bool,
}
pub const VERSION: &str = "3: ubersdr_wsprd FT8/FT4 depth 2 nn 1, WSPR -C 500 -o 4 -d -w; +60 dB";

pub fn sidecar(rec: &Path) -> PathBuf {
    let mut s = rec.as_os_str().to_owned();
    s.push(".spots.json");
    PathBuf::from(s)
}
pub fn load(rec: &Path) -> Option<Decoded> {
    let d: Decoded = serde_json::from_str(&std::fs::read_to_string(sidecar(rec)).ok()?).ok()?;
    (d.version == VERSION).then_some(d)
}
fn save(rec: &Path, d: &Decoded) {
    let p = sidecar(rec);
    let tmp = p.with_extension("json.tmp");
    if let Ok(t) = serde_json::to_string(d) {
        if std::fs::write(&tmp, t).is_ok() {
            let _ = std::fs::rename(&tmp, &p);
        }
    }
}

// ---------------------------------------------------------------- 24 -> 12 kS/s

/// Halves the rate: a 63-tap windowed-sinc low-pass at 5.4 kHz (the decoders read up to 3.3 kHz), every second
/// sample kept.
struct Half {
    h: Vec<f32>,
    z: Vec<f32>,
    i: usize,
    odd: bool,
}
impl Half {
    fn new() -> Half {
        const N: usize = 63;
        let fc = 5400.0 / 24000.0;
        let mut h: Vec<f32> = (0..N)
            .map(|k| {
                let x = k as f64 - (N - 1) as f64 / 2.0;
                let sinc = if x == 0.0 { 2.0 * fc } else { (2.0 * std::f64::consts::PI * fc * x).sin() / (std::f64::consts::PI * x) };
                let w = 0.42 - 0.5 * (2.0 * std::f64::consts::PI * k as f64 / (N - 1) as f64).cos() + 0.08 * (4.0 * std::f64::consts::PI * k as f64 / (N - 1) as f64).cos();
                (sinc * w) as f32
            })
            .collect();
        let s: f32 = h.iter().sum();
        h.iter_mut().for_each(|x| *x /= s);
        Half { z: vec![0.0; N], h, i: 0, odd: false }
    }
    fn push(&mut self, x: f32, out: &mut Vec<f32>) {
        let n = self.h.len();
        self.z[self.i] = x;
        self.i = (self.i + 1) % n;
        self.odd = !self.odd;
        if self.odd {
            return;
        }
        let mut acc = 0.0;
        for (k, &c) in self.h.iter().enumerate() {
            acc += c * self.z[(self.i + k) % n];
        }
        out.push(acc);
    }
}

// ---------------------------------------------------------------- busy (the cards' spinner)

/// Dials whose decoder is running now, or ran within the last moment (so a 0.3 s decode is seen): by the dial (Hz).
static BUSY: OnceLock<Mutex<std::collections::HashMap<i64, (u32, std::time::Instant)>>> = OnceLock::new();
fn busy_map() -> &'static Mutex<std::collections::HashMap<i64, (u32, std::time::Instant)>> {
    BUSY.get_or_init(Default::default)
}
fn set_busy(dial: f64, on: bool) {
    let mut m = busy_map().lock().unwrap();
    let e = m.entry(dial.round() as i64).or_insert((0, std::time::Instant::now()));
    if on {
        e.0 += 1;
    } else {
        e.0 = e.0.saturating_sub(1);
    }
    e.1 = std::time::Instant::now();
}
/// A dial's decoder is decoding (or just was: within 0.4 s).
pub fn busy(dial: f64) -> bool {
    busy_map().lock().unwrap().get(&(dial.round() as i64)).is_some_and(|e| e.0 > 0 || e.1.elapsed().as_secs_f32() < 0.4)
}

// ---------------------------------------------------------------- decoding a recording

/// One dial's audio on its way to its decoder: 12 kS/s from `t0` (UTC of its first sample).
struct DialRun {
    mode: DMode,
    dial: f64,
    half: Half,
    t0: Option<f64>,
    audio: Vec<f32>,
    ft: Option<FtDecoder>,
    wspr: Option<ko_decode::WsprDecoder>,
}

/// A dial's demodulator: USB with the decoder's passband, no AGC (the decoders measure their own levels; AGC would
/// pump between signals), nothing else in the way.
pub fn dial_vfo(mode: DMode, dial: f64) -> VfoSettings {
    let (lo, hi) = mode.passband();
    let mut v = VfoSettings::new(dial, Mode::Usb);
    (v.lo, v.hi) = (lo, hi);
    v.agc = Agc::Manual;
    // +60 dB: the band's noise at a few units of the 16-bit audio in WSPR's narrow passband (20 m, 438 kS/s: RMS 4).
    // At the +30 dB this had, it was under one unit there: rounded to silence, WSPR decoded nothing on 20 m and 15 m, and
    // FT8 / FT4 lost a fifth of their decodes (a real 20 m recording: WSPR 0 -> 14, FT8 827 -> 1008, FT4 195 -> 270;
    // 40 m: WSPR 23 -> 36). The loudest seen then is 1,791 of 32,767: ~25 dB to spare. (KREC_DEBUG_LEVELS=1 prints each
    // period's levels.)
    v.manual_gain_db = 60.0;
    (v.nb, v.anf, v.nr, v.deemph) = (false, false, false, false);
    v
}

impl DialRun {
    fn new(mode: DMode, dial: f64) -> DialRun {
        DialRun {
            mode,
            dial,
            half: Half::new(),
            t0: None,
            audio: Vec::new(),
            ft: match mode {
                DMode::Ft8 => Some(FtDecoder::new(FtMode::Ft8)),
                DMode::Ft4 => Some(FtDecoder::new(FtMode::Ft4)),
                DMode::Wspr => None,
            },
            wspr: (mode == DMode::Wspr).then(ko_decode::WsprDecoder::new),
        }
    }
    /// A block of the dial's audio (kweb's 24 kS/s, 16-bit, `ch` channels), its first frame at UTC `t` (the input
    /// sample it came from: the demodulator's delay is counted).
    fn feed(&mut self, pcm: &[i16], ch: usize, t: f64) {
        let ch = ch.max(1);
        let mut out = Vec::with_capacity(pcm.len() / ch / 2 + 1);
        for f in pcm.chunks(ch) {
            self.half.push(f[0] as f32, &mut out);
        }
        self.feed12(&out, t);
    }
    /// The dial's audio at the decoders' 12 kS/s already (16-bit units), its first sample at UTC `t`.
    fn feed12(&mut self, out: &[f32], t: f64) {
        if self.t0.is_none() {
            self.t0 = Some(t);
        }
        // placed by its own time, not by counting: audio that never came (a block the live thread dropped while
        // the PC was busy) is silence where it was, so the periods after it are still cut where they start
        let t0 = self.t0.unwrap();
        let expected = t0 + self.audio.len() as f64 / 12_000.0;
        let gap = ((t - expected) * 12_000.0).round();
        let mut skip = 0usize;
        if gap >= 2.0 {
            self.audio.resize(self.audio.len() + gap as usize, 0.0);
        } else if gap <= -2.0 {
            skip = (-gap) as usize; // (overlaps what is there: its start is dropped)
        }
        self.audio.extend_from_slice(&out[skip.min(out.len())..]);
    }
}

// ---------------------------------------------------------------- decoding live

/// From the Live tab's thread to the live decoder: a band starts (its stream's rate, centre, the UTC of its first
/// sample, and the dials decoded), a dial's audio, a band stops.
pub enum LdIn {
    Start { band: usize, name: String, fs: f64, utc0: f64, dials: Vec<(DMode, f64)> },
    /// Dial `k`'s audio, its first frame `t_in` input samples after the band's start.
    Audio { band: usize, k: usize, t_in: f64, pcm: Vec<i16>, ch: usize },
    /// Dial `k`'s audio made at the decoders' 12 kS/s already (16-bit units), its first sample `t_in` input samples
    /// after the band's start. (kdiversity's: its decoders' audio made as ubersdr-skimmer makes it)
    #[allow(dead_code)]
    Audio12 { band: usize, k: usize, t_in: f64, audio: Vec<f32> },
    Stop { band: usize },
}

/// The live decodes, by band name: its dials, and the spots (the last few thousand).
#[derive(Clone, Debug, Default)]
pub struct LiveBand {
    pub dials: Vec<(DMode, f64)>,
    pub spots: Vec<Spot>,
    /// The latest UTC its audio has reached (for the "latest period" mark).
    pub utc: f64,
    pub on: bool,
}
pub type LiveSpots = Arc<Mutex<std::collections::HashMap<String, LiveBand>>>;

/// The FT8 network's level for live decoding: 1 (the skimmer's default: about 9 % more decodes than none for 1.7x
/// the CPU) or 2 (about 1 % more again for 2.4x).
static NN_LEVEL: std::sync::atomic::AtomicU8 = std::sync::atomic::AtomicU8::new(1);
#[allow(dead_code)] // (kdiversity's setting; krec keeps the default)
pub fn set_nn_level(level: u8) {
    NN_LEVEL.store(level.clamp(1, 2), Ordering::Relaxed);
}
/// FT8's and FT4's depth for live decoding: 1 fast, 2 normal (the default), 3 deep (as WSJT-X's and the skimmer's
/// --ft8-depth).
static DEPTH: std::sync::atomic::AtomicU8 = std::sync::atomic::AtomicU8::new(2);
#[allow(dead_code)] // (kdiversity's setting; krec keeps the default)
pub fn set_depth(depth: u8) {
    DEPTH.store(depth.clamp(1, 3), Ordering::Relaxed);
}

/// The live decoder: its own thread (a period's decode takes a fraction of a second: never on the sound's thread).
pub fn spawn_live_decoder() -> (std::sync::mpsc::SyncSender<LdIn>, LiveSpots) {
    let (tx, rx) = std::sync::mpsc::sync_channel::<LdIn>(8192);
    let st: LiveSpots = Default::default();
    let st2 = st.clone();
    std::thread::Builder::new()
        .name("krec live decode".into())
        .spawn(move || {
            struct B {
                name: String,
                fs: f64,
                utc0: f64,
                runs: Vec<DialRun>,
                prev: Decoded,
            }
            let mut bands: std::collections::HashMap<usize, B> = Default::default();
            let mut fresh = Vec::new();
            let mut settings: Option<FtSettings> = None;
            for m in rx {
                match m {
                    LdIn::Start { band, name, fs, utc0, dials } => {
                        let runs = dials.iter().map(|&(md, d)| DialRun::new(md, d)).collect();
                        let mut s = st2.lock().unwrap();
                        let e = s.entry(name.clone()).or_default();
                        e.dials = dials;
                        e.on = true;
                        drop(s);
                        bands.insert(band, B { name, fs, utc0, runs, prev: Decoded::default() });
                    }
                    LdIn::Stop { band } => {
                        if let Some(b) = bands.remove(&band) {
                            if let Some(e) = st2.lock().unwrap().get_mut(&b.name) {
                                e.on = false;
                            }
                        }
                    }
                    LdIn::Audio { band, k, t_in, .. } | LdIn::Audio12 { band, k, t_in, .. } => {
                        let Some(b) = bands.get_mut(&band) else { continue };
                        let Some(r) = b.runs.get_mut(k) else { continue };
                        let t = b.utc0 + t_in / b.fs;
                        // (kweb's 24 kS/s demodulated, or 12 kS/s made already; its length, s)
                        let secs = match &m {
                            LdIn::Audio { pcm, ch, .. } => {
                                r.feed(pcm, *ch, t);
                                pcm.len() as f64 / (*ch).max(1) as f64 / ko_dsp::out_rate()
                            }
                            LdIn::Audio12 { audio, .. } => {
                                r.feed12(audio, t);
                                audio.len() as f64 / 12_000.0
                            }
                            _ => 0.0,
                        };
                        let mut settings = *settings.get_or_insert_with(|| {
                            let n = ensure_networks();
                            FtSettings { nn_level: if matches!(n.ft8, Some(Ok(()))) { 1 } else { 0 }, ..FtSettings::default() }
                        });
                        // (the network's level as set: 1, or 2; none if it didn't load; and the depth as set)
                        if settings.nn_level > 0 {
                            settings.nn_level = NN_LEVEL.load(Ordering::Relaxed);
                        }
                        settings.depth = DEPTH.load(Ordering::Relaxed);
                        finish(r, f64::INFINITY, false, None, &mut b.prev, &mut fresh, &settings);
                        // (the periods decoded: only the last hour's are kept)
                        if b.prev.periods.len() > 2000 {
                            b.prev.periods.drain(..1000);
                        }
                        let mut s = st2.lock().unwrap();
                        let e = s.entry(b.name.clone()).or_default();
                        e.utc = e.utc.max(t + secs);
                        if !fresh.is_empty() {
                            e.spots.append(&mut fresh);
                            if e.spots.len() > 5000 {
                                e.spots.drain(..1000);
                            }
                        }
                    }
                }
            }
        })
        .ok();
    (tx, st)
}

/// Progress of a decode (for the GUI): fraction done, spots so far, finished (with an error if one).
#[derive(Clone, Debug, Default)]
pub struct Progress {
    pub file: PathBuf,
    pub frac: f32,
    pub spots: usize,
    /// The spots found so far in this job, with their file (shown as they come).
    pub found: Vec<(PathBuf, Spot)>,
    /// Files done / to do.
    pub files_done: usize,
    pub files: usize,
    pub done: Option<Result<(), String>>,
}

fn hhmmss(t: f64) -> u32 {
    let (_, _, _, h, mi, s, _) = ko_wav::civil(t);
    h as u32 * 10000 + mi as u32 * 100 + s as u32
}

/// Decode a recording (or what there is of one being recorded) on every dial in it: all of it, or the periods that
/// start within `range` (UTC; the Play tab's window round the play position). New spots go to `on_spot` as they
/// are found, the whole set to the sidecar file (every 10 s, and at the end). Periods decoded before are skipped.
pub fn decode_file(rec: &Path, range: Option<(f64, f64)>, stop: &AtomicBool, progress: &Arc<Mutex<Progress>>, mut on_spot: impl FnMut(&Spot)) -> Result<Decoded, String> {
    let mut file = ko_wav::IqFile::open(rec).map_err(|e| format!("{}: {e}", rec.display()))?;
    let meta = file.meta().clone();
    let (fs, fc, t_start) = (meta.sample_rate, meta.center_hz, meta.start_utc);
    let span = (fc - 0.4 * fs, fc + 0.4 * fs);
    let dials = dials_in(span);
    let mut prev = load(rec).unwrap_or_else(|| Decoded { version: VERSION.into(), ..Default::default() });
    // finished: closed by the recorder (its stop time written); else still being recorded, decoded as far as it goes
    let complete = meta.stop_utc > 0.0;
    if dials.is_empty() {
        prev.complete = complete;
        save(rec, &prev);
        return Ok(prev);
    }
    let nets = ensure_networks();
    let nn = matches!(nets.ft8, Some(Ok(())));
    let settings = FtSettings { nn_level: if nn { 1 } else { 0 }, ..FtSettings::default() };

    let mut engine = Engine::new();
    engine.set_input(fs, fc);
    let mut runs: Vec<DialRun> = Vec::new();
    for (k, &(mode, dial)) in dials.iter().enumerate() {
        engine.set_vfo(k as i32 + 1, &dial_vfo(mode, dial));
        runs.push(DialRun::new(mode, dial));
    }
    let total = file.frames();
    let mut buf = vec![[0i16; 2]; 65536];
    // a window: read from a second before its first period (the filters settle) to the end of its last (WSPR's 114 s)
    let (first, last) = match range {
        Some((a, b)) => (((a - 1.0 - t_start) * fs).max(0.0) as u64, (((b + 121.0 - t_start) * fs).max(0.0) as u64).min(total)),
        None => (0, total),
    };
    let mut pos = first;
    let total = last;
    let mut fresh: Vec<Spot> = Vec::new();
    let mut since_save = std::time::Instant::now();
    {
        let mut p = progress.lock().unwrap();
        p.file = rec.to_path_buf();
        p.frac = 0.0;
        p.spots = prev.spots.len();
    }
    while pos < total && !stop.load(Ordering::Relaxed) {
        let n = file.read_at(pos, &mut buf).map_err(|e| e.to_string())?;
        if n == 0 {
            break;
        }
        engine.push(&buf[..n]);
        pos += n as u64;
        let _ = engine.take_rows();
        for blk in engine.take_audio() {
            let k = (blk.vfo - 1) as usize;
            let Some(r) = runs.get_mut(k) else { continue };
            // (t_in counts from the frame the demodulator started at)
            r.feed(&blk.pcm, blk.channels, t_start + (first as f64 + blk.t_in) / fs);
        }
        let upto = t_start + pos as f64 / fs;
        for r in runs.iter_mut() {
            finish(r, upto, false, range, &mut prev, &mut fresh, &settings);
        }
        for s in fresh.drain(..) {
            on_spot(&s);
            prev.spots.push(s);
        }
        {
            let mut p = progress.lock().unwrap();
            p.frac = ((pos - first) as f64 / (total - first).max(1) as f64) as f32;
            p.spots = prev.spots.len();
        }
        if since_save.elapsed().as_secs() >= 10 {
            save(rec, &prev);
            since_save = std::time::Instant::now();
        }
    }
    if !stop.load(Ordering::Relaxed) {
        // the end: of the recording (a last period nearly all there is decoded), or of the window
        let at_end = last >= file.frames();
        for r in runs.iter_mut() {
            finish(r, if at_end { f64::INFINITY } else { t_start + pos as f64 / fs }, at_end, range, &mut prev, &mut fresh, &settings);
        }
        for s in fresh.drain(..) {
            on_spot(&s);
            prev.spots.push(s);
        }
        if range.is_none() {
            prev.complete = complete;
        }
    }
    prev.spots.sort_by(|a, b| a.utc.total_cmp(&b.utc).then(a.freq_hz.total_cmp(&b.freq_hz)));
    save(rec, &prev);
    Ok(prev)
}

/// Decode a dial's periods whose audio has all arrived (up to `upto`, UTC): from its start to its end (WSPR: the
/// 114 s wsprd reads). `flush`: the recording has ended, and a last period at least 80 % there is decoded with the
/// rest zero-filled. A period the recording starts less than a second into is decoded too (its signals start later).
fn finish(r: &mut DialRun, upto: f64, flush: bool, range: Option<(f64, f64)>, prev: &mut Decoded, fresh: &mut Vec<Spot>, settings: &FtSettings) {
    let per = r.mode.period();
    let need = r.mode.take();
    let need_s = need as f64 / 12_000.0;
    loop {
        let Some(t0) = r.t0 else { return };
        let mut p0 = (t0 / per - 1e-9).ceil() * per;
        if t0 - (p0 - per) < 1.0 {
            p0 -= per;
        }
        let have_to = t0 + r.audio.len() as f64 / 12_000.0;
        if p0 + need_s > have_to.min(upto) + 1e-6 && !(flush && have_to - p0 >= 0.8 * need_s) {
            return;
        }
        let at = ((p0 - t0) * 12_000.0).round() as i64;
        let chunk: Vec<f32> = (0..need as i64)
            .map(|i| {
                let j = at + i;
                if j >= 0 && (j as usize) < r.audio.len() {
                    r.audio[j as usize]
                } else {
                    0.0
                }
            })
            .collect();
        let wanted = range.is_none_or(|(a, b)| p0 >= a - per - 0.01 && p0 < b);
        if wanted && !prev.periods.iter().any(|&(m, d, t)| m == r.mode && d == r.dial && (t - p0).abs() < 0.01) {
            if std::env::var_os("KREC_DEBUG_LEVELS").is_some() {
                let pk = chunk.iter().fold(0f32, |m, x| m.max(x.abs()));
                let rms = (chunk.iter().map(|x| x * x).sum::<f32>() / chunk.len().max(1) as f32).sqrt();
                let clip = chunk.iter().filter(|x| x.abs() >= 32000.0).count();
                eprintln!("level {} {:.4} MHz {}: peak {pk:.0} rms {rms:.0} clipped {clip}", r.mode.label(), r.dial / 1e6, hhmmss(p0));
            }
            set_busy(r.dial, true);
            let took = std::time::Instant::now();
            let found = fresh.len();
            match r.mode {
                DMode::Ft8 | DMode::Ft4 => {
                    for d in r.ft.as_mut().unwrap().period(&chunk, hhmmss(p0), settings) {
                        fresh.push(Spot { utc: p0, mode: r.mode, dial_hz: r.dial, freq_hz: r.dial + d.freq as f64, snr: d.snr, dt: d.dt, msg: d.message });
                    }
                }
                DMode::Wspr => {
                    for d in r.wspr.as_mut().unwrap().period(&chunk, r.dial, p0) {
                        fresh.push(Spot { utc: p0, mode: r.mode, dial_hz: r.dial, freq_hz: d.freq_hz, snr: d.snr.round() as i32, dt: d.dt, msg: d.message });
                    }
                }
            }
            prev.periods.push((r.mode, r.dial, p0));
            set_busy(r.dial, false);
            if std::env::var_os("KREC_DEBUG_LEVELS").is_some() {
                let now = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0.0, |d| d.as_secs_f64());
                eprintln!("decoded {} {:.4} MHz {}: {} decodes in {:.2} s, done {:.1} s after the period's end", r.mode.label(), r.dial / 1e6, hhmmss(p0), fresh.len() - found, took.elapsed().as_secs_f64(), now - (p0 + per));
            }
        }
        // on to the next period: the audio before it is let go
        let next = p0 + per;
        let cut = (((next - t0) * 12_000.0).round().max(0.0) as usize).min(r.audio.len());
        r.audio.drain(..cut);
        r.t0 = Some(t0 + cut as f64 / 12_000.0); // (the time of the next sample, kept or to come)
        if r.audio.is_empty() {
            return;
        }
    }
}

/// A decode in the background (the GUI): its progress, and a stop.
pub struct DecodeJob {
    pub progress: Arc<Mutex<Progress>>,
    stop: Arc<AtomicBool>,
    handle: Option<std::thread::JoinHandle<()>>,
}
impl DecodeJob {
    /// Decode files, whole (`range` None) or the periods starting in `range` (UTC).
    pub fn start(files: Vec<PathBuf>, range: Option<(f64, f64)>, ctx: Option<eframe::egui::Context>) -> DecodeJob {
        let progress = Arc::new(Mutex::new(Progress::default()));
        let stop = Arc::new(AtomicBool::new(false));
        let (p2, s2) = (progress.clone(), stop.clone());
        let handle = std::thread::Builder::new()
            .name("krec decode".into())
            .spawn(move || {
                let mut res = Ok(());
                p2.lock().unwrap().files = files.len();
                for f in files {
                    if s2.load(Ordering::Relaxed) {
                        break;
                    }
                    if !(range.is_none() && load(&f).is_some_and(|d| d.complete)) {
                        let p3 = p2.clone();
                        let f2 = f.clone();
                        if let Err(e) = decode_file(&f, range, &s2, &p2, |s| {
                            p3.lock().unwrap().found.push((f2.clone(), s.clone()));
                            if let Some(c) = &ctx {
                                c.request_repaint();
                            }
                        }) {
                            res = Err(e);
                        }
                    }
                    p2.lock().unwrap().files_done += 1;
                }
                p2.lock().unwrap().done = Some(res);
                if let Some(c) = &ctx {
                    c.request_repaint();
                }
            })
            .ok();
        DecodeJob { progress, stop, handle }
    }
    pub fn stop(&self) {
        self.stop.store(true, Ordering::Relaxed);
    }
    pub fn finished(&self) -> bool {
        self.handle.as_ref().is_none_or(|h| h.is_finished())
    }
}
impl Drop for DecodeJob {
    fn drop(&mut self) {
        self.stop();
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}

// ---------------------------------------------------------------- CW on a VFO

/// The CW decoder's text for one VFO (the GUI shows it like UberSDR's morse panel).
#[derive(Clone, Debug, Default)]
pub struct CwState {
    /// Settled text, in runs (newest last), with how sure: kept to the last few thousand characters.
    pub runs: Vec<ko_decode::CwText>,
    pub pending: String,
    pub pitch_hz: f64,
    pub wpm: f64,
    /// Why there is no decoder (the network couldn't load).
    pub error: Option<String>,
}
impl CwState {
    pub fn clear(&mut self) {
        self.runs.clear();
        self.pending.clear();
    }
    fn add(&mut self, r: Vec<ko_decode::CwText>) {
        for x in r {
            match self.runs.last_mut() {
                Some(l) if l.confidence == x.confidence => l.text.push_str(&x.text),
                _ => self.runs.push(x),
            }
        }
        let total: usize = self.runs.iter().map(|r| r.text.len()).sum();
        if total > 6000 {
            let mut cut = total - 4000;
            while cut > 0 && !self.runs.is_empty() {
                let l = self.runs[0].text.len();
                if l <= cut {
                    cut -= l;
                    self.runs.remove(0);
                } else {
                    let mut b = cut;
                    while !self.runs[0].text.is_char_boundary(b) {
                        b += 1;
                    }
                    self.runs[0].text.drain(..b);
                    cut = 0;
                }
            }
        }
    }
}

enum CwIn {
    Audio(Vec<f32>),
    Reset,
}

/// A CW decoder on its own thread (the network runs every two seconds for a fraction of one: never on the audio
/// path), fed a VFO's audio (mono, ±1.0, at kweb's 24 kS/s).
pub struct CwTap {
    tx: std::sync::mpsc::SyncSender<CwIn>,
    pub state: Arc<Mutex<CwState>>,
}
impl CwTap {
    pub fn new(ctx: Option<eframe::egui::Context>) -> CwTap {
        let (tx, rx) = std::sync::mpsc::sync_channel::<CwIn>(256);
        let state = Arc::new(Mutex::new(CwState::default()));
        let st = state.clone();
        std::thread::Builder::new()
            .name("krec cw".into())
            .spawn(move || {
                let n = ensure_networks();
                let Some(mut cw) = ko_decode::CwDecoder::new(ko_dsp::out_rate(), None) else {
                    st.lock().unwrap().error = Some(match n.cw {
                        Some(Err(e)) => format!("the CW network couldn't load: {e}"),
                        _ => "the CW network couldn't load".into(),
                    });
                    return;
                };
                let mut fed = 0usize;
                let mut since_stats = 0usize;
                for m in rx {
                    match m {
                        CwIn::Audio(x) => {
                            let r = cw.push(&x);
                            fed += x.len();
                            since_stats += x.len();
                            let mut s = st.lock().unwrap();
                            let changed = !r.is_empty();
                            s.add(r);
                            let p = cw.pending();
                            let pchanged = p != s.pending;
                            s.pending = p;
                            if since_stats as f64 >= ko_dsp::out_rate() {
                                since_stats = 0;
                                (s.pitch_hz, s.wpm) = cw.stats();
                            }
                            drop(s);
                            if changed || pchanged {
                                if let Some(c) = &ctx {
                                    c.request_repaint();
                                }
                            }
                        }
                        CwIn::Reset => {
                            cw.reset();
                            let mut s = st.lock().unwrap();
                            s.pending.clear();
                            (s.pitch_hz, s.wpm) = (0.0, 0.0);
                        }
                    }
                }
                let _ = fed;
            })
            .ok();
        CwTap { tx, state }
    }
    /// A block of the VFO's audio (interleaved, `ch` channels, 16-bit): never blocks (dropped if the decoder is
    /// behind).
    pub fn feed(&self, pcm: &[i16], ch: usize) {
        let ch = ch.max(1);
        let x: Vec<f32> = pcm.chunks(ch).map(|f| f[0] as f32 / 32768.0).collect();
        let _ = self.tx.try_send(CwIn::Audio(x));
    }
    /// Another station (a retune, a seek): the network starts afresh.
    pub fn reset(&self) {
        let _ = self.tx.try_send(CwIn::Reset);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use rustfft::num_complex::Complex32;

    /// A 16-bit mono WAV's samples.
    fn wav(p: &Path) -> Vec<f32> {
        let d = std::fs::read(p).unwrap();
        let mut i = 12;
        while i + 8 <= d.len() {
            let n = u32::from_le_bytes(d[i + 4..i + 8].try_into().unwrap()) as usize;
            if &d[i..i + 4] == b"data" {
                return d[i + 8..(i + 8 + n).min(d.len())].chunks_exact(2).map(|c| i16::from_le_bytes([c[0], c[1]]) as f32).collect();
            }
            i += 8 + n + (n & 1);
        }
        panic!("no data")
    }

    /// An I/Q recording (krec's WAV, 24 kS/s) of 12 kS/s USB audio heard on `dial`, the dial 6 kHz below the centre,
    /// its first sample at `start` (UTC): the audio as the analytic signal, brought to 24 kS/s and shifted.
    fn iq_recording(dir: &Path, audio: &[f32], dial: f64, start: f64) -> PathBuf {
        let n = audio.len().next_power_of_two() * 2; // (24 kS/s: twice the samples, zero-stuffed in frequency)
        let mut planner = rustfft::FftPlanner::<f32>::new();
        let mut a: Vec<Complex32> = audio.iter().map(|&x| Complex32::new(x, 0.0)).collect();
        a.resize(n / 2, Complex32::new(0.0, 0.0));
        planner.plan_fft_forward(n / 2).process(&mut a);
        // analytic (positive frequencies only, doubled), then the spectrum placed at -6 kHz in a 24 kS/s one
        let mut b = vec![Complex32::new(0.0, 0.0); n];
        let bin_hz = 12_000.0 / (n / 2) as f64;
        let shift = (-6_000.0 / bin_hz).round() as i64;
        for (k, v) in a.iter().enumerate().take(n / 4) {
            let j = (k as i64 + shift).rem_euclid(n as i64) as usize;
            b[j] = v * 2.0;
        }
        planner.plan_fft_inverse(n).process(&mut b);
        let take = audio.len() * 2;
        let peak = b[..take].iter().map(|c| c.re.abs().max(c.im.abs())).fold(1e-9, f32::max);
        // at a Kiwi's own level (a real 20 m band: I/Q RMS 117, peak 847), not full scale: the decoders' gain is set for it
        let iq: Vec<[i16; 2]> = b[..take].iter().map(|c| [(c.re / peak * 600.0) as i16, (c.im / peak * 600.0) as i16]).collect();
        let meta = ko_wav::Meta {
            band: "test".into(),
            center_hz: dial + 6_000.0,
            sample_rate: 24_000.0,
            bits_received: 16,
            start_utc: start,
            time_source: "test".into(),
            ..Default::default()
        };
        let mut w = ko_wav::WavWriter::create(dir, meta).unwrap();
        w.write(&iq).unwrap();
        w.finish(start + take as f64 / 24_000.0).unwrap()
    }

    fn tmpdir(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("krec-decode-test-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&d);
        std::fs::create_dir_all(&d).unwrap();
        d
    }

    /// WSPR through the whole path (demodulator, 12 kS/s, the period cut on the recording's time): ubersdr_wsprd's
    /// 40 m period recorded as I/Q decodes as wsprd decoded the audio (the same three, the same frequencies).
    #[test]
    fn wspr_from_an_iq_recording() {
        let src = PathBuf::from(std::env::var("HOME").unwrap()).join("repos/ubersdr_wsprd/recordings/40m-wspr-20261010-1914/261010_1914.wav");
        if !src.exists() {
            return;
        }
        let dir = tmpdir("wspr");
        // the period starts at 19:14:00; the recording a little before (the decoder must find the period's start)
        let t = 1_791_659_640.0;
        let mut audio = vec![0.0f32; 6_000]; // (0.5 s before the period)
        audio.extend(wav(&src));
        let rec = iq_recording(&dir, &audio, 7_038_600.0, t - 0.5);
        let d = decode_file(&rec, None, &AtomicBool::new(false), &Arc::new(Mutex::new(Progress::default())), |_| {}).unwrap();
        let msgs: Vec<String> = d.spots.iter().filter(|s| s.mode == DMode::Wspr).map(|s| format!("{} {:.6}", s.msg, s.freq_hz / 1e6)).collect();
        eprintln!("{msgs:?} (periods {:?})", d.periods);
        for want in ["GM8HHC IO85 23 7.040093", "IU0JJD JN61 23 7.040155"] {
            assert!(msgs.iter().any(|m| m == want), "missing {want}: {msgs:?}");
        }
        assert!(d.spots.iter().all(|s| (s.utc - t).abs() < 0.01), "a spot in the wrong period");
        assert!(d.complete);
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// WSPR from a receiver whose clock is off (an uncorrected Kiwi: ~3.8 ppm, 80 Hz on 15 m): the same period with
    /// every signal 80 Hz high decodes what wsprd's wide search (+-150 Hz) still reaches. Its normal +-110 Hz found 1 of
    /// the 3; the third (1595 Hz) is then at 1675 Hz, past even the wide search: kbridge keeps its clock for that.
    #[test]
    fn wspr_with_a_frequency_offset() {
        let src = PathBuf::from(std::env::var("HOME").unwrap()).join("repos/ubersdr_wsprd/recordings/40m-wspr-20261010-1914/261010_1914.wav");
        if !src.exists() {
            return;
        }
        let dir = tmpdir("wspr-offset");
        let t = 1_791_659_640.0;
        let mut audio = vec![0.0f32; 6_000];
        audio.extend(wav(&src));
        // the recording's frequencies 80 Hz off: each signal written 80 Hz above where its frequency label puts it (the
        // dial decoded, 7.0386 MHz, then hears it 80 Hz high, as an uncorrected 3.8 ppm low clock does on 15 m)
        let rec = iq_recording(&dir, &audio, 7_038_600.0 + 80.0, t - 0.5);
        let d = decode_file(&rec, None, &AtomicBool::new(false), &Arc::new(Mutex::new(Progress::default())), |_| {}).unwrap();
        let msgs: Vec<&str> = d.spots.iter().filter(|s| s.mode == DMode::Wspr).map(|s| s.msg.as_str()).collect();
        eprintln!("80 Hz off: {msgs:?}");
        for want in ["GM8HHC IO85 23", "IU0JJD JN61 23"] {
            assert!(msgs.contains(&want), "missing {want} with the receiver 80 Hz off");
        }
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// FT8 through the whole path: ubersdr_wsprd's real 40 m period recorded as I/Q, starting 3 s before the period
    /// and with the period's own 15 s: the decodes jt9 makes of the audio (all but the weakest), at their times.
    #[test]
    fn ft8_from_an_iq_recording() {
        let src = PathBuf::from(std::env::var("HOME").unwrap()).join("repos/ubersdr_wsprd/recordings/ft8-real/210703_133430.wav");
        if !src.exists() {
            return;
        }
        let dir = tmpdir("ft8");
        let t = 1_625_319_270.0; // 2021-07-03 13:34:30
        let mut audio = vec![0.0f32; 36_000];
        audio.extend(wav(&src));
        audio.resize(36_000 + 180_000 + 12_000, 0.0);
        let rec = iq_recording(&dir, &audio, 7_074_000.0, t - 3.0);
        let d = decode_file(&rec, None, &AtomicBool::new(false), &Arc::new(Mutex::new(Progress::default())), |_| {}).unwrap();
        let ft8: Vec<&Spot> = d.spots.iter().filter(|s| s.mode == DMode::Ft8).collect();
        for s in &ft8 {
            eprintln!("{:3} {:4.1} {:7.0} {}", s.snr, s.dt, s.freq_hz - s.dial_hz, s.msg);
        }
        for want in ["W1FC F5BZB -08", "WM3PEN EA6VQ -09", "CQ F5RXL IN94", "K1JT HA0DU KN07", "CQ DX DL8YHR JO41"] {
            assert!(ft8.iter().any(|s| s.msg == want), "missing {want}");
        }
        assert!(ft8.len() >= 18, "only {} decodes", ft8.len());
        assert!(ft8.iter().all(|s| (s.utc - t).abs() < 0.01 && s.dt.abs() < 1.5));
        let w1fc = ft8.iter().find(|s| s.msg == "W1FC F5BZB -08").unwrap();
        assert!((w1fc.freq_hz - 7_074_000.0 - 2571.0).abs() < 3.0, "frequency {}", w1fc.freq_hz);
        // a window that starts inside the file (the Play tab's, round the play position): the same decodes, at the
        // same time (the demodulator's clock counts from where it started)
        let _ = std::fs::remove_file(sidecar(&rec));
        let w = decode_file(&rec, Some((t, t + 15.0)), &AtomicBool::new(false), &Arc::new(Mutex::new(Progress::default())), |_| {}).unwrap();
        let wft8: Vec<&Spot> = w.spots.iter().filter(|s| s.mode == DMode::Ft8).collect();
        assert_eq!(wft8.len(), ft8.len(), "a window decodes as the whole file does");
        for (a, b) in wft8.iter().zip(&ft8) {
            assert_eq!((a.utc, &a.msg, a.snr), (b.utc, &b.msg, b.snr));
            assert!((a.dt - b.dt).abs() < 0.11 && (a.freq_hz - b.freq_hz).abs() < 1.0);
        }
        assert!(!w.complete, "a window doesn't make the recording decoded");

        // live: the same I/Q through a demodulator in small blocks, as the Live tab's thread sends them, to the live
        // decoder: the same decodes, at the same time
        let mut f = ko_wav::IqFile::open(&rec).unwrap();
        let (fs, fc, t_start) = (f.meta().sample_rate, f.meta().center_hz, f.meta().start_utc);
        let dials = dials_in((fc - 0.4 * fs, fc + 0.4 * fs));
        let (tx, spots) = spawn_live_decoder();
        tx.send(LdIn::Start { band: 3, name: "test".into(), fs, utc0: t_start, dials: dials.clone() }).unwrap();
        let mut eng = Engine::new();
        eng.set_input(fs, fc);
        for (i, &(md, d)) in dials.iter().enumerate() {
            eng.set_vfo(0x4000_0000 + i as i32, &dial_vfo(md, d));
        }
        let mut buf = vec![[0i16; 2]; 2048];
        let mut pos = 0;
        while pos < f.frames() {
            let n = f.read_at(pos, &mut buf).unwrap();
            pos += n as u64;
            eng.push(&buf[..n]);
            let _ = eng.take_rows();
            for b in eng.take_audio() {
                tx.send(LdIn::Audio { band: 3, k: (b.vfo - 0x4000_0000) as usize, t_in: b.t_in, pcm: b.pcm, ch: b.channels }).unwrap();
            }
        }
        let t0 = std::time::Instant::now();
        let live = loop {
            let n = spots.lock().unwrap().get("test").map_or(0, |b| b.spots.iter().filter(|s| s.mode == DMode::Ft8).count());
            if n >= ft8.len() || t0.elapsed().as_secs() > 20 {
                break spots.lock().unwrap().get("test").cloned().unwrap_or_default();
            }
            std::thread::sleep(std::time::Duration::from_millis(100));
        };
        let mut lft8: Vec<&Spot> = live.spots.iter().filter(|s| s.mode == DMode::Ft8).collect();
        lft8.sort_by(|a, b| a.utc.total_cmp(&b.utc).then(a.freq_hz.total_cmp(&b.freq_hz)));
        assert_eq!(lft8.len(), ft8.len(), "live decodes as the recording does");
        for (a, b) in lft8.iter().zip(&ft8) {
            assert_eq!((a.utc, &a.msg), (b.utc, &b.msg));
        }
        let _ = std::fs::remove_dir_all(&dir);
    }
}

#[cfg(test)]
mod live_wspr {
    use super::*;
    /// A real recording (KREC_LIVE_TEST=FILE) through the live decoder, in blocks as the Live tab sends them:
    /// what it decodes, by mode, against the recording decoder.
    #[test]
    fn live_matches_recording() {
        let Some(path) = std::env::var_os("KREC_LIVE_TEST") else { return };
        let rec = PathBuf::from(path);
        let mut f = ko_wav::IqFile::open(&rec).unwrap();
        let (fs, fc, t_start) = (f.meta().sample_rate, f.meta().center_hz, f.meta().start_utc);
        let dials = dials_in((fc - 0.4 * fs, fc + 0.4 * fs));
        eprintln!("dials {dials:?}");
        let (tx, spots) = spawn_live_decoder();
        tx.send(LdIn::Start { band: 0, name: "t".into(), fs, utc0: t_start, dials: dials.clone() }).unwrap();
        let mut eng = Engine::new();
        eng.set_input(fs, fc);
        for (i, &(md, d)) in dials.iter().enumerate() {
            eng.set_vfo(0x4000_0000 + i as i32, &dial_vfo(md, d));
        }
        let mut buf = vec![[0i16; 2]; 4096];
        let mut pos = 0;
        let mut sent = 0usize;
        while pos < f.frames() {
            let n = f.read_at(pos, &mut buf).unwrap();
            pos += n as u64;
            eng.push(&buf[..n]);
            let _ = eng.take_rows();
            for b in eng.take_audio() {
                sent += 1;
                // KREC_LIVE_DROP=N: drop every Nth block, as a busy PC's live thread would
                if std::env::var("KREC_LIVE_DROP").ok().and_then(|v| v.parse::<usize>().ok()).is_some_and(|n| n > 0 && sent % n == 0) {
                    continue;
                }
                tx.send(LdIn::Audio { band: 0, k: (b.vfo - 0x4000_0000) as usize, t_in: b.t_in, pcm: b.pcm, ch: b.channels }).unwrap();
            }
        }
        std::thread::sleep(std::time::Duration::from_secs(15));
        let lb = spots.lock().unwrap().get("t").cloned().unwrap_or_default();
        let count = |m: DMode| lb.spots.iter().filter(|s| s.mode == m).count();
        eprintln!("live: {sent} blocks; FT8 {} FT4 {} WSPR {}; audio to {:.1} s", count(DMode::Ft8), count(DMode::Ft4), count(DMode::Wspr), lb.utc - t_start);
        let d = load(&rec).unwrap_or_default();
        let rc = |m: DMode| d.spots.iter().filter(|s| s.mode == m).count();
        eprintln!("recording: FT8 {} FT4 {} WSPR {}", rc(DMode::Ft8), rc(DMode::Ft4), rc(DMode::Wspr));
    }
}
