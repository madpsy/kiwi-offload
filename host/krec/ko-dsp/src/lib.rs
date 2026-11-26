//! kweb's DSP for krec's player: the same demodulators (USB, LSB, CW, AM, AM narrow, SAM and its upper / lower /
//! stereo forms, NFM, IQ), channel filters, AGC, noise blanker, auto-notch, noise reduction and squelch that kweb's
//! listeners hear, compiled from `kweb/src/dsp.hpp` unchanged. Input: 16-bit I/Q at the recording's rate (65 kS/s
//! to ~630 kS/s); output: 24 kS/s audio per VFO, and narrow-waterfall rows (0.5 dB codes) of the whole recording.

use std::ffi::{c_char, c_int, c_void, CStr};

#[repr(C)]
struct KodVfo {
    f_hz: f64,
    lo: f64,
    hi: f64,
    mode: c_int,
    agc: c_int,
    agc_max_gain_db: f32,
    manual_gain_db: f32,
    agc_hang: c_int,
    nb: c_int,
    nb_k: f32,
    anf: c_int,
    nr: c_int,
    sq_type: c_int,
    sq_thr: f32,
    deemph: c_int,
    cw_pitch: f32,
}
#[repr(C)]
#[derive(Default)]
struct KodMeter {
    level_db: f32,
    noise_db: f32,
    snr_db: f32,
    in_window: c_int,
    sq_open: c_int,
    channels: c_int,
}
type AudioCb = extern "C" fn(*mut c_void, c_int, *const i16, c_int, c_int, f64);
type RowCb = extern "C" fn(*mut c_void, *const u8, c_int, f64, f64);
extern "C" {
    fn kod_new(user: *mut c_void, audio: AudioCb, row: RowCb) -> *mut c_void;
    fn kod_free(p: *mut c_void);
    fn kod_set_input(p: *mut c_void, fs: f64, fc: f64);
    fn kod_push(p: *mut c_void, iq: *const i16, n: usize);
    fn kod_set_vfo(p: *mut c_void, id: c_int, s: *const KodVfo);
    fn kod_remove_vfo(p: *mut c_void, id: c_int);
    fn kod_meter_get(p: *mut c_void, id: c_int, m: *mut KodMeter) -> c_int;
    fn kod_mode_name(m: c_int) -> *const c_char;
    fn kod_mode_passband(m: c_int, lo: *mut f64, hi: *mut f64);
    fn kod_out_rate() -> f64;
    fn kod_sharp_ssb(on: c_int);
    fn kod_narrow_cw(on: c_int);
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Mode {
    #[default]
    Usb = 0,
    Lsb,
    Cw,
    Am,
    AmNarrow,
    Sam,
    SamUpper,
    SamLower,
    SamStereo,
    Nfm,
    Iq,
}
impl Mode {
    pub const ALL: [Mode; 11] = [
        Mode::Usb,
        Mode::Lsb,
        Mode::Cw,
        Mode::Am,
        Mode::AmNarrow,
        Mode::Sam,
        Mode::SamUpper,
        Mode::SamLower,
        Mode::SamStereo,
        Mode::Nfm,
        Mode::Iq,
    ];
    pub fn label(self) -> &'static str {
        match self {
            Mode::Usb => "USB",
            Mode::Lsb => "LSB",
            Mode::Cw => "CW",
            Mode::Am => "AM",
            Mode::AmNarrow => "AM narrow",
            Mode::Sam => "SAM",
            Mode::SamUpper => "SAM upper",
            Mode::SamLower => "SAM lower",
            Mode::SamStereo => "SAM stereo",
            Mode::Nfm => "NFM",
            Mode::Iq => "IQ",
        }
    }
    /// kweb's short name ("usb", "sau" ...).
    pub fn kweb_name(self) -> String {
        unsafe { CStr::from_ptr(kod_mode_name(self as c_int)) }.to_string_lossy().into_owned()
    }
    /// kweb's default passband (Hz relative to the dial).
    pub fn default_passband(self) -> (f64, f64) {
        let (mut lo, mut hi) = (0.0, 0.0);
        unsafe { kod_mode_passband(self as c_int, &mut lo, &mut hi) };
        (lo, hi)
    }
    /// The modes whose signal lies evenly about the dial (a carrier with both sidebands, FM, CW centred on its tone,
    /// IQ): their passband is kept symmetric, the two edges moving together. Not the single-sideband ones, SAM upper
    /// and lower among them.
    pub fn symmetric(self) -> bool {
        matches!(self, Mode::Cw | Mode::Am | Mode::AmNarrow | Mode::Sam | Mode::SamStereo | Mode::Nfm | Mode::Iq)
    }
    pub fn stereo(self) -> bool {
        matches!(self, Mode::SamStereo | Mode::Iq)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Agc {
    #[default]
    Slow,
    Fast,
    Manual,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Squelch {
    #[default]
    Off,
    /// Threshold in dBFS.
    Level,
    /// Threshold in dB of noise.
    Noise,
    /// Threshold in dB SNR.
    Snr,
}

/// One VFO's settings (kweb's defaults from [`VfoSettings::new`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VfoSettings {
    /// Dial frequency, absolute Hz.
    pub f_hz: f64,
    pub mode: Mode,
    /// Passband relative to the dial, Hz.
    pub lo: f64,
    pub hi: f64,
    pub agc: Agc,
    pub agc_max_gain_db: f32,
    pub manual_gain_db: f32,
    pub agc_hang: bool,
    pub nb: bool,
    pub nb_k: f32,
    pub anf: bool,
    pub nr: bool,
    pub squelch: Squelch,
    pub sq_thr: f32,
    pub deemph: bool,
    pub cw_pitch: f32,
}
impl VfoSettings {
    pub fn new(f_hz: f64, mode: Mode) -> Self {
        let (lo, hi) = mode.default_passband();
        VfoSettings {
            f_hz,
            mode,
            lo,
            hi,
            agc: Agc::Slow,
            agc_max_gain_db: 70.0,
            manual_gain_db: 40.0,
            agc_hang: true,
            nb: false,
            nb_k: 8.0,
            anf: false,
            nr: false,
            squelch: Squelch::Off,
            sq_thr: 6.0,
            deemph: true,
            cw_pitch: 600.0,
        }
    }
    fn ffi(&self) -> KodVfo {
        KodVfo {
            f_hz: self.f_hz,
            lo: self.lo,
            hi: self.hi,
            mode: self.mode as c_int,
            agc: self.agc as c_int,
            agc_max_gain_db: self.agc_max_gain_db,
            manual_gain_db: self.manual_gain_db,
            agc_hang: self.agc_hang as c_int,
            nb: self.nb as c_int,
            nb_k: self.nb_k,
            anf: self.anf as c_int,
            nr: self.nr as c_int,
            sq_type: self.squelch as c_int,
            sq_thr: self.sq_thr,
            deemph: self.deemph as c_int,
            cw_pitch: self.cw_pitch,
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Meter {
    pub level_db: f32,
    pub noise_db: f32,
    pub snr_db: f32,
    /// The VFO and its passband lie inside the recording's usable span (else it is muted).
    pub in_window: bool,
    pub sq_open: bool,
    pub channels: usize,
}

/// Audio of one VFO: `pcm` interleaved, `channels` per frame, at [`out_rate`].
pub struct AudioBlock {
    pub vfo: i32,
    pub channels: usize,
    pub pcm: Vec<i16>,
    /// Input-sample time of the first frame (samples since `set_input`, fractional): place it in the recording.
    pub t_in: f64,
}
/// One narrow-waterfall row of the whole recording: `codes[k]` = (dBFS + 140) * 2, bins from f0 to f1 (Hz).
pub struct Row {
    pub codes: Vec<u8>,
    pub f0: f64,
    pub f1: f64,
}

#[derive(Default)]
struct Sink {
    audio: Vec<AudioBlock>,
    rows: Vec<Row>,
}
extern "C" fn audio_cb(user: *mut c_void, vfo: c_int, pcm: *const i16, frames: c_int, ch: c_int, t_in: f64) {
    let s = unsafe { &mut *(user as *mut Sink) };
    let pcm = unsafe { std::slice::from_raw_parts(pcm, (frames * ch) as usize) }.to_vec();
    s.audio.push(AudioBlock { vfo, channels: ch as usize, pcm, t_in });
}
extern "C" fn row_cb(user: *mut c_void, codes: *const u8, n: c_int, f0: f64, f1: f64) {
    let s = unsafe { &mut *(user as *mut Sink) };
    if s.rows.len() >= 64 {
        s.rows.remove(0);
    }
    let codes = unsafe { std::slice::from_raw_parts(codes, n as usize) }.to_vec();
    s.rows.push(Row { codes, f0, f1 });
}

pub fn out_rate() -> f64 {
    unsafe { kod_out_rate() }
}
/// kweb's `sharp_ssb_filters` (on by default): a second, sharper filter stage for SSB/CW on wide recordings.
pub fn set_sharp_ssb(on: bool) {
    unsafe { kod_sharp_ssb(on as c_int) }
}
/// kweb's stage 3 for narrow CW (passbands under 1 kHz: a sharp band-pass on the audio, edges ~+-25 Hz where stage 2's
/// are +-265). Off in kweb (not yet measured on the Beagle); krec turns it on. Takes effect as VFOs are (re)set.
pub fn set_narrow_cw(on: bool) {
    unsafe { kod_narrow_cw(on as c_int) }
}

/// kweb's Engine: one recording in, any number of VFOs out.
pub struct Engine {
    p: *mut c_void,
    sink: Box<Sink>,
}
// The engine is used from one thread at a time (it owns its buffers; no shared state besides the sharp_ssb flag).
unsafe impl Send for Engine {}

impl Default for Engine {
    fn default() -> Self {
        Self::new()
    }
}

impl Engine {
    pub fn new() -> Engine {
        let mut sink = Box::<Sink>::default();
        let p = unsafe { kod_new(&mut *sink as *mut Sink as *mut c_void, audio_cb, row_cb) };
        Engine { p, sink }
    }
    /// A new recording (or a jump in one): its sample rate and centre frequency. Restarts every VFO's filters.
    pub fn set_input(&mut self, fs: f64, fc: f64) {
        unsafe { kod_set_input(self.p, fs, fc) }
    }
    /// Add or change VFO `id`.
    pub fn set_vfo(&mut self, id: i32, s: &VfoSettings) {
        let f = s.ffi();
        unsafe { kod_set_vfo(self.p, id, &f) }
    }
    pub fn remove_vfo(&mut self, id: i32) {
        unsafe { kod_remove_vfo(self.p, id) }
    }
    pub fn push(&mut self, iq: &[[i16; 2]]) {
        unsafe { kod_push(self.p, iq.as_ptr() as *const i16, iq.len()) }
    }
    pub fn take_audio(&mut self) -> Vec<AudioBlock> {
        std::mem::take(&mut self.sink.audio)
    }
    pub fn take_rows(&mut self) -> Vec<Row> {
        std::mem::take(&mut self.sink.rows)
    }
    pub fn meter(&self, id: i32) -> Option<Meter> {
        let mut m = KodMeter::default();
        (unsafe { kod_meter_get(self.p, id, &mut m) } != 0).then(|| Meter {
            level_db: m.level_db,
            noise_db: m.noise_db,
            snr_db: m.snr_db,
            in_window: m.in_window != 0,
            sq_open: m.sq_open != 0,
            channels: m.channels as usize,
        })
    }
}
impl Drop for Engine {
    fn drop(&mut self) {
        unsafe { kod_free(self.p) }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn goertzel_db(x: &[f64], f: f64, fs: f64) -> f64 {
        let (mut re, mut im) = (0.0, 0.0);
        for (n, v) in x.iter().enumerate() {
            let p = 2.0 * std::f64::consts::PI * f * n as f64 / fs;
            re += v * p.cos();
            im += v * p.sin();
        }
        10.0 * (2.0 * (re * re + im * im) / (x.len() as f64 * x.len() as f64) + 1e-12).log10()
    }
    fn total_db(x: &[f64]) -> f64 {
        10.0 * (x.iter().map(|v| v * v).sum::<f64>() / x.len() as f64 + 1e-12).log10()
    }

    /// A tone 1 kHz above the dial through USB at a wide recording's rate comes out as a clean 1 kHz tone (as
    /// kweb/test/vfo_modes.cpp), and the narrow waterfall shows the recording's span.
    #[test]
    fn usb_tone_through_kwebs_engine() {
        let (fs, fc) = (438_596.1, 14_175_000.0);
        let dial = fc + 0.137 * fs;
        let mut e = Engine::new();
        e.set_input(fs, fc);
        let mut v = VfoSettings::new(dial, Mode::Usb);
        v.agc = Agc::Manual;
        v.manual_gain_db = 20.0;
        e.set_vfo(1, &v);
        let n = (fs * 2.0) as usize;
        let w = 2.0 * std::f64::consts::PI * (dial + 1000.0 - fc) / fs;
        let iq: Vec<[i16; 2]> =
            (0..n).map(|k| [(2000.0 * (w * k as f64).cos()) as i16, (2000.0 * (w * k as f64).sin()) as i16]).collect();
        for ch in iq.chunks(4096) {
            e.push(ch);
        }
        let audio: Vec<f64> = e.take_audio().iter().flat_map(|b| b.pcm.iter().map(|&s| s as f64)).collect();
        assert!((audio.len() as f64 - 2.0 * out_rate()).abs() < 0.05 * out_rate(), "{} samples", audio.len());
        let half = &audio[audio.len() / 2..];
        let purity = goertzel_db(half, 1000.0, out_rate()) - total_db(half);
        assert!(purity > -0.5, "purity {purity} dB");
        let rows = e.take_rows();
        assert!(!rows.is_empty());
        assert!((rows[0].f0 - (fc - fs / 2.0)).abs() < 1.0 && (rows[0].f1 - (fc + fs / 2.0)).abs() < 1.0);
        assert!(e.meter(1).unwrap().in_window);
    }

    #[test]
    fn modes_match_kweb() {
        let names: Vec<String> = Mode::ALL.iter().map(|m| m.kweb_name()).collect();
        assert_eq!(names, ["usb", "lsb", "cw", "am", "amn", "sam", "sau", "sal", "sas", "nfm", "iq"]);
        assert_eq!(out_rate(), 24000.0);
        let (lo, hi) = Mode::Usb.default_passband();
        assert!(lo >= 0.0 && hi > lo);
    }
}

#[cfg(test)]
mod cw_filter_tests {
    use super::*;
    /// A CW VFO at -120 .. 120 Hz, AGC on (as heard): the audio level (dBFS) of a strong carrier `off` Hz from the dial
    /// with nothing else there (the AGC then raises whatever leaks), and of the same carrier on the dial.
    fn heard(fs: f64, off: f64, narrow: bool) -> f64 {
        set_narrow_cw(narrow);
        let fc = 14_175_000.0;
        let dial = fc + 20_000.0;
        let mut e = Engine::new();
        e.set_input(fs, fc);
        let mut v = VfoSettings::new(dial, Mode::Cw);
        (v.lo, v.hi) = (-120.0, 120.0);
        e.set_vfo(1, &v);
        let n = (fs * 4.0) as usize;
        let w = 2.0 * std::f64::consts::PI * (dial - fc + off) / fs;
        // the carrier strong (-20 dBFS), with a little noise (so an empty passband has something for the AGC)
        let mut seed = 1u32;
        let mut noise = || {
            seed = seed.wrapping_mul(1664525).wrapping_add(1013904223);
            (seed >> 16) as f64 / 65536.0 - 0.5
        };
        let iq: Vec<[i16; 2]> = (0..n).map(|i| [((w * i as f64).cos() * 3300.0 + noise() * 4.0) as i16, ((w * i as f64).sin() * 3300.0 + noise() * 4.0) as i16]).collect();
        let mut audio = Vec::new();
        for c in iq.chunks(8192) {
            e.push(c);
            for b in e.take_audio() {
                audio.extend(b.pcm.iter().map(|&s| s as f64));
            }
        }
        // the carrier's own tone in the audio (at the pitch + its offset), by a Goertzel over the last two seconds: the
        // AGC raises the noise of an empty passband, so the plain level would measure that, not the carrier
        let tail = &audio[audio.len() / 2..];
        let f = (600.0 + off).abs() / out_rate();
        let (mut s1, mut s2) = (0.0f64, 0.0f64);
        let c = 2.0 * (2.0 * std::f64::consts::PI * f).cos();
        for &x in tail {
            let s0 = x + c * s1 - s2;
            s2 = s1;
            s1 = s0;
        }
        let p = s1 * s1 + s2 * s2 - c * s1 * s2;
        10.0 * (p / (tail.len() as f64 * tail.len() as f64) / (32768.0 * 32768.0) + 1e-20).log10()
    }
    #[test]
    fn narrow_cw_rejects_outside_the_passband() {
        for fs in [250_000.0, 438_596.0] {
            for narrow in [false, true] {
                let r: Vec<String> = [0.0, 80.0, 150.0, 200.0, 300.0, 500.0, -500.0, 1000.0].iter().map(|&o| format!("{o:+.0} Hz {:.0}", heard(fs, o, narrow))).collect();
                eprintln!("{:.0} kS/s stage 3 {}: {}", fs / 1e3, if narrow { "on " } else { "off" }, r.join(" | "));
            }
        }
        // with stage 3 (edges about +-50 Hz), even with the AGC raising an empty passband: a carrier 200 Hz off (80 Hz
        // past the edge) 30 dB under one on the dial, 300 Hz off 70 dB, 500 Hz off 100 dB (before: 0, 0 and 24 dB)
        for fs in [250_000.0, 438_596.0] {
            let on = heard(fs, 0.0, true);
            for (off, down) in [(200.0, 30.0), (-200.0, 30.0), (300.0, 70.0), (500.0, 100.0), (-500.0, 100.0)] {
                assert!(heard(fs, off, true) < on - down, "{fs}: {off} Hz off is heard");
            }
            assert!(heard(fs, 80.0, true) > on - 3.0, "{fs}: inside the passband is lost");
        }
        set_narrow_cw(true);
    }
}
