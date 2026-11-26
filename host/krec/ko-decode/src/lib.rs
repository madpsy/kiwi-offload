//! The decoders krec builds in (copied by sync.sh; UPSTREAM says from which commits):
//! - ubersdr_wsprd's FT8, FT4 and FT2 on 12 kS/s audio, with FT8's neural network;
//! - UberSDR's morse panel's CW decoder (ubersdr-skimmer's cw-decoder): the CW neural network reading the audio of
//!   the station listened to, as it comes.
//! Both networks run through ONNX Runtime (its library loaded at run time from the one krec ships; the models built
//! in).

use std::ffi::{c_char, c_int, c_void, CStr, CString};

/// The FT8 network's model (ubersdr_wsprd's models/ft8nn-jt9.onnx).
pub static FT8_MODEL: &[u8] = include_bytes!("../models/ft8nn-jt9.onnx");
/// The CW network's wide model (ubersdr-skimmer's data/cw-nn-wide.onnx: any note from 400 to 1200 Hz).
pub static CW_MODEL: &[u8] = include_bytes!("../models/cw-nn-wide.onnx");

#[repr(C)]
#[derive(Clone, Copy)]
struct RawDecode {
    snr: c_int,
    dt: f32,
    freq: f32,
    nap: c_int,
    qual: f32,
    msg: [c_char; 40],
}

extern "C" {
    fn kd_nn_load(lib: *const c_char, model: *const c_void, size: usize, err: *mut c_char, errlen: c_int) -> c_int;
    fn kd_nn_ready() -> c_int;
    fn kd_cw_load(lib: *const c_char, model: *const c_void, size: usize, err: *mut c_char, errlen: c_int) -> c_int;
    fn kd_cw_new(rate: f64, pitch: f64) -> *mut c_void;
    fn kd_cw_free(h: *mut c_void);
    fn kd_cw_push(h: *mut c_void, x: *const f32, n: usize, out: *mut c_char, sure: *mut c_char, len: c_int) -> c_int;
    fn kd_cw_finish(h: *mut c_void, out: *mut c_char, sure: *mut c_char, len: c_int) -> c_int;
    fn kd_cw_pending(h: *mut c_void, out: *mut c_char, len: c_int);
    fn kd_cw_signal(h: *mut c_void, pitch: *mut f64, wpm: *mut f64);
    fn kd_cw_reset(h: *mut c_void);
    fn kd_wspr_new(osd: c_int) -> *mut c_void;
    fn kd_wspr_free(h: *mut c_void);
    fn kd_wspr_period(h: *mut c_void, s: *const f32, n: usize, dial_hz: f64, date: *const c_char, hhmm: *const c_char, out: *mut RawWspr, max: c_int) -> c_int;
    fn kd_ft_new(mode: c_int) -> *mut c_void;
    fn kd_ft_free(h: *mut c_void);
    fn kd_ft_period(h: *mut c_void, s: *const f32, n: usize, nutc: c_int, depth: c_int, fa: c_int, fb: c_int, use_nn: c_int, take: usize, out: *mut RawDecode, max: c_int) -> c_int;
}

/// Load FT8's network: ONNX Runtime's library at `lib` (None: beside the program, then the system's). Once.
pub fn load_nn(lib: Option<&std::path::Path>) -> Result<(), String> {
    let l = CString::new(lib.map(|p| p.display().to_string()).unwrap_or_default()).map_err(|e| e.to_string())?;
    let mut err = [0 as c_char; 512];
    let ok = unsafe { kd_nn_load(l.as_ptr(), FT8_MODEL.as_ptr().cast(), FT8_MODEL.len(), err.as_mut_ptr(), err.len() as c_int) };
    if ok == 1 {
        Ok(())
    } else {
        Err(unsafe { CStr::from_ptr(err.as_ptr()) }.to_string_lossy().into_owned())
    }
}
pub fn nn_ready() -> bool {
    unsafe { kd_nn_ready() == 1 }
}

#[repr(C)]
#[derive(Clone, Copy)]
struct RawWspr {
    snr: f32,
    dt: f32,
    freq_hz: f64,
    drift: f32,
    msg: [c_char; 48],
}

#[derive(Clone, Debug, PartialEq)]
pub struct WsprDecode {
    pub snr: f32,
    pub dt: f32,
    /// The signal's RF frequency, Hz.
    pub freq_hz: f64,
    /// Hz a minute.
    pub drift: f32,
    pub message: String,
}

/// wsprd's decoder (WSPR-2) at the skimmer's depth (-C 500 -o 4 -d). It keeps its hash table between periods, so
/// hashed calls resolve over a recording: decode one band's periods in order.
pub struct WsprDecoder {
    h: *mut c_void,
}
unsafe impl Send for WsprDecoder {}
impl Default for WsprDecoder {
    fn default() -> Self {
        Self::new()
    }
}
impl WsprDecoder {
    pub fn new() -> WsprDecoder {
        Self::with_osd(4)
    }
    /// With another OSD depth (wsprd -o: 0-5, -1 none).
    pub fn with_osd(osd: i32) -> WsprDecoder {
        WsprDecoder { h: unsafe { kd_wspr_new(osd) } }
    }
    /// One period of 12 kS/s audio (16-bit units) from its start (an even minute, UTC `utc`), the dial in Hz.
    pub fn period(&mut self, audio: &[f32], dial_hz: f64, utc: f64) -> Vec<WsprDecode> {
        let secs = utc.floor() as i64;
        let days = secs.div_euclid(86400);
        let (y, m, d) = civil_from_days(days);
        let sod = secs.rem_euclid(86400);
        let date = CString::new(format!("{:02}{:02}{:02}", y % 100, m, d)).unwrap();
        let hhmm = CString::new(format!("{:02}{:02}", sod / 3600, sod % 3600 / 60)).unwrap();
        let mut out = vec![RawWspr { snr: 0.0, dt: 0.0, freq_hz: 0.0, drift: 0.0, msg: [0; 48] }; 200];
        let n = unsafe { kd_wspr_period(self.h, audio.as_ptr(), audio.len(), dial_hz, date.as_ptr(), hhmm.as_ptr(), out.as_mut_ptr(), out.len() as c_int) };
        out[..n.max(0) as usize]
            .iter()
            .map(|r| WsprDecode {
                snr: r.snr,
                dt: r.dt,
                freq_hz: r.freq_hz,
                drift: r.drift,
                message: unsafe { CStr::from_ptr(r.msg.as_ptr()) }.to_string_lossy().trim().to_string(),
            })
            .collect()
    }
}
impl Drop for WsprDecoder {
    fn drop(&mut self) {
        unsafe { kd_wspr_free(self.h) }
    }
}
/// Days since 1970-01-01 -> (year, month, day) (Howard Hinnant's algorithm).
fn civil_from_days(z: i64) -> (i64, u32, u32) {
    let z = z + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146_096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let m = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    (if m <= 2 { y + 1 } else { y }, m, d)
}

/// How the CW network runs.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum CwEngine {
    OnnxRuntime,
    /// The model's forward pass built in (the same text, more CPU): ONNX Runtime couldn't be loaded, for this reason.
    BuiltIn(String),
}
/// Load the CW network: through ONNX Runtime (its library at `lib`, as load_nn), else built in. Once.
pub fn load_cw(lib: Option<&std::path::Path>) -> Result<CwEngine, String> {
    let l = CString::new(lib.map(|p| p.display().to_string()).unwrap_or_default()).map_err(|e| e.to_string())?;
    let mut err = [0 as c_char; 512];
    let r = unsafe { kd_cw_load(l.as_ptr(), CW_MODEL.as_ptr().cast(), CW_MODEL.len(), err.as_mut_ptr(), err.len() as c_int) };
    let why = unsafe { CStr::from_ptr(err.as_ptr()) }.to_string_lossy().into_owned();
    match r {
        1 => Ok(CwEngine::OnnxRuntime),
        2 => Ok(CwEngine::BuiltIn(why)),
        _ => Err(why),
    }
}

/// How sure the network was of some text: UberSDR's panel's buckets (by the least sure character).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Confidence {
    High,
    Medium,
    Low,
    Poor,
}
impl Confidence {
    /// From a character's digit ('0' under 10% .. '9' 90% or more), as cw-decoder: cost = 1 - p at the tenth's middle;
    /// high under 0.15, medium under 0.35, low under 0.6.
    pub fn of(sure: u8) -> Confidence {
        let cost = 1.0 - ((sure.saturating_sub(b'0')) as f64 + 0.5) / 10.0;
        if cost < 0.15 {
            Confidence::High
        } else if cost < 0.35 {
            Confidence::Medium
        } else if cost < 0.6 {
            Confidence::Low
        } else {
            Confidence::Poor
        }
    }
}

/// Settled CW text, in runs of words as sure as each other.
#[derive(Clone, Debug, PartialEq)]
pub struct CwText {
    pub text: String,
    pub confidence: Confidence,
}

/// UberSDR's morse panel's CW decoder on one station's audio: settled text as it comes, what follows it so far, the
/// note and the speed. One per VFO.
pub struct CwDecoder {
    h: *mut c_void,
    rate: f64,
    fed: f64,
    read_at: f64,
    speeds: Vec<f64>,
}
unsafe impl Send for CwDecoder {}
impl CwDecoder {
    /// Audio at `rate` Hz (3200 or more); `pitch`: only a note there (about ±100 Hz), None: any from 400 to 1200 Hz.
    /// None if the network isn't loaded (load_cw).
    pub fn new(rate: f64, pitch: Option<f64>) -> Option<CwDecoder> {
        let h = unsafe { kd_cw_new(rate, pitch.unwrap_or(0.0)) };
        (!h.is_null()).then_some(CwDecoder { h, rate, fed: 0.0, read_at: -1e9, speeds: Vec::new() })
    }
    fn runs(text: &str, sure: &str) -> Vec<CwText> {
        // split where the words' confidence changes (each word: its least sure character's), as cw-decoder
        let (tb, sb) = (text.as_bytes(), sure.as_bytes());
        let mut out: Vec<CwText> = Vec::new();
        let mut i = 0;
        while i < tb.len() {
            let mut j = i;
            while j < tb.len() && tb[j] == b' ' {
                j += 1;
            }
            while j < tb.len() && tb[j] != b' ' {
                j += 1;
            }
            let least = (i..j).filter(|&k| tb[k] != b' ').map(|k| *sb.get(k).unwrap_or(&b'9')).min().unwrap_or(b'9');
            let c = Confidence::of(least);
            let w = &text[i..j];
            match out.last_mut() {
                Some(r) if r.confidence == c => r.text.push_str(w),
                _ => out.push(CwText { text: w.to_string(), confidence: c }),
            }
            i = j;
        }
        out
    }
    /// More audio (±1.0): the text it settles.
    pub fn push(&mut self, x: &[f32]) -> Vec<CwText> {
        let mut out = vec![0 as c_char; 4096];
        let mut sure = vec![0 as c_char; 4096];
        let n = unsafe { kd_cw_push(self.h, x.as_ptr(), x.len(), out.as_mut_ptr(), sure.as_mut_ptr(), 4096) };
        self.fed += x.len() as f64 / self.rate;
        if n > 0 {
            self.read_at = self.fed;
        }
        let (t, s) = unsafe { (CStr::from_ptr(out.as_ptr()).to_string_lossy().into_owned(), CStr::from_ptr(sure.as_ptr()).to_string_lossy().into_owned()) };
        Self::runs(&t, &s)
    }
    /// The audio has ended: the rest, settled.
    pub fn finish(&mut self) -> Vec<CwText> {
        let mut out = vec![0 as c_char; 4096];
        let mut sure = vec![0 as c_char; 4096];
        unsafe { kd_cw_finish(self.h, out.as_mut_ptr(), sure.as_mut_ptr(), 4096) };
        let (t, s) = unsafe { (CStr::from_ptr(out.as_ptr()).to_string_lossy().into_owned(), CStr::from_ptr(sure.as_ptr()).to_string_lossy().into_owned()) };
        Self::runs(&t, &s)
    }
    /// What follows the settled text as it now reads (may still change).
    pub fn pending(&self) -> String {
        let mut out = vec![0 as c_char; 1024];
        unsafe { kd_cw_pending(self.h, out.as_mut_ptr(), 1024) };
        unsafe { CStr::from_ptr(out.as_ptr()) }.to_string_lossy().into_owned()
    }
    /// The note (Hz in the audio) and speed (WPM), as cw-decoder reports them each second: only while text is being
    /// read (in the last 8 s), the speed the median of the last seven measured. Call about once a second.
    pub fn stats(&mut self) -> (f64, f64) {
        let (mut pitch, mut wpm) = (0.0, 0.0);
        unsafe { kd_cw_signal(self.h, &mut pitch, &mut wpm) };
        if wpm > 0.0 {
            self.speeds.push(wpm);
            if self.speeds.len() > 7 {
                self.speeds.remove(0);
            }
        }
        let mut s = self.speeds.clone();
        s.sort_by(f64::total_cmp);
        let reading = self.fed - self.read_at < 8.0;
        let p = if reading { pitch } else { 0.0 };
        let w = if reading && s.len() >= 3 && wpm > 0.0 { s[s.len() / 2] } else { 0.0 };
        (p, w)
    }
    /// Afresh (another station).
    pub fn reset(&mut self) {
        unsafe { kd_cw_reset(self.h) };
        self.speeds.clear();
        self.read_at = -1e9;
    }
}
impl Drop for CwDecoder {
    fn drop(&mut self) {
        unsafe { kd_cw_free(self.h) }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FtMode {
    Ft8,
    Ft4,
    Ft2,
}
impl FtMode {
    /// The period, seconds.
    pub fn period(self) -> f64 {
        match self {
            FtMode::Ft8 => 15.0,
            FtMode::Ft4 => 7.5,
            FtMode::Ft2 => 3.75,
        }
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Decode {
    pub snr: i32,
    /// Seconds from the period's start.
    pub dt: f32,
    /// Audio frequency, Hz.
    pub freq: f32,
    pub message: String,
    /// 0: a plain decode; else the a-priori pass that found it.
    pub nap: i32,
    pub qual: f32,
}

/// How hard to decode: the skimmer's defaults (depth 2, "normal"; FT8's network on, at level 1).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FtSettings {
    /// 1 fast, 2 normal, 3 deep.
    pub depth: u8,
    /// FT8's network: 0 off, 1 (about 9% more decodes for 1.7x the CPU), 2 (about 1% more again for 2.4x).
    pub nn_level: u8,
    /// The audio searched, Hz.
    pub fa: u32,
    pub fb: u32,
}
impl Default for FtSettings {
    fn default() -> Self {
        FtSettings { depth: 2, nn_level: 1, fa: 100, fb: 3200 }
    }
}

/// An FT8, FT4 or FT2 decoder (it keeps state between periods, as jt9 does: decode one band's periods in order).
pub struct FtDecoder {
    h: *mut c_void,
    pub mode: FtMode,
}
unsafe impl Send for FtDecoder {}
impl FtDecoder {
    pub fn new(mode: FtMode) -> FtDecoder {
        let m = match mode {
            FtMode::Ft8 => 0,
            FtMode::Ft4 => 1,
            FtMode::Ft2 => 2,
        };
        FtDecoder { h: unsafe { kd_ft_new(m) }, mode }
    }
    /// One period of 12 kS/s audio (in 16-bit units: a sample of full scale is ±32767) that starts on its boundary,
    /// at UTC `hhmmss`. FT8's network is used if loaded (load_nn) and the settings ask for it.
    pub fn period(&mut self, audio: &[f32], hhmmss: u32, s: &FtSettings) -> Vec<Decode> {
        self.period_take(audio, hhmmss, s, 0)
    }
    /// As `period`, reading `take` samples (0: the whole period, as WSJT-X live; jt9 -8's file mode reads 172,800).
    pub fn period_take(&mut self, audio: &[f32], hhmmss: u32, s: &FtSettings, take: usize) -> Vec<Decode> {
        let (depth, fa, fb, nn) = (s.depth, s.fa, s.fb, s.nn_level);
        let mut out = vec![RawDecode { snr: 0, dt: 0.0, freq: 0.0, nap: 0, qual: 0.0, msg: [0; 40] }; 300];
        let n = unsafe {
            kd_ft_period(self.h, audio.as_ptr(), audio.len(), hhmmss as c_int, depth as c_int, fa as c_int, fb as c_int, nn as c_int, take, out.as_mut_ptr(), out.len() as c_int)
        };
        out[..n.max(0) as usize]
            .iter()
            .map(|r| Decode {
                snr: r.snr,
                dt: r.dt,
                freq: r.freq,
                message: unsafe { CStr::from_ptr(r.msg.as_ptr()) }.to_string_lossy().trim().to_string(),
                nap: r.nap,
                qual: r.qual,
            })
            .collect()
    }
}
impl Drop for FtDecoder {
    fn drop(&mut self) {
        unsafe { kd_ft_free(self.h) }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    pub(crate) fn wav_pub(p: &std::path::Path) -> Vec<f32> {
        wav(p)
    }
    /// A 16-bit mono WAV's samples (as 16-bit units).
    fn wav(p: &std::path::Path) -> Vec<f32> {
        let d = std::fs::read(p).unwrap();
        let mut i = 12;
        while i + 8 <= d.len() {
            let n = u32::from_le_bytes(d[i + 4..i + 8].try_into().unwrap()) as usize;
            if &d[i..i + 4] == b"data" {
                return d[i + 8..(i + 8 + n).min(d.len())].chunks_exact(2).map(|c| i16::from_le_bytes([c[0], c[1]]) as f32).collect();
            }
            i += 8 + n + (n & 1);
        }
        panic!("no data chunk")
    }
    /// ubersdr_wsprd's real FT8 recording decodes as its jt9 -8 -d 3 does (its test case's stdout), message for
    /// message, with the same SNR, DT and frequency.
    #[test]
    fn ft8_as_jt9() {
        let repo = std::path::PathBuf::from(std::env::var("HOME").unwrap()).join("repos/ubersdr_wsprd");
        let rec = repo.join("recordings/ft8-real/210703_133430.wav");
        if !rec.exists() {
            eprintln!("skipped: no {}", rec.display());
            return;
        }
        let want: Vec<String> = std::fs::read_to_string(repo.join("tests/data/ft8/cases/sample-210703_133430/jt9-d3/stdout.txt"))
            .unwrap()
            .lines()
            .filter(|l| !l.starts_with('<'))
            .map(|l| l.trim_end().to_string())
            .collect();
        let mut d = FtDecoder::new(FtMode::Ft8);
        let got: Vec<String> = d
            .period_take(&wav(&rec), 133430, &FtSettings { depth: 3, nn_level: 0, ..Default::default() }, 50 * 3456)
            .iter()
            .map(|x| format!("{:06} {:3} {:4.1} {:4} ~  {}", 133430, x.snr, x.dt, x.freq.round() as i32, x.message))
            .collect();
        let norm = |v: &[String]| -> Vec<String> { v.iter().map(|l| l.split_whitespace().collect::<Vec<_>>().join(" ")).collect() };
        assert_eq!(norm(&got), norm(&want), "\ngot:\n{}\nwant:\n{}", got.join("\n"), want.join("\n"));
    }
}

#[cfg(test)]
mod nn_tests {
    use super::*;
    /// FT8's network through ONNX Runtime (the build's, beside the test; or KO_ORT_LIB), at the skimmer's settings (depth 2, level
    /// 1): it loads, and finds at least what the plain decoder does at the same depth. Prints the decodes, for comparing with ubersdr_wsprd's jt9 --nn.
    #[test]
    fn ft8_with_nn() {
        // ONNX Runtime: KO_ORT_LIB, else the one the build put beside the test program
        let lib = std::env::var_os("KO_ORT_LIB");
        let rec = std::path::PathBuf::from(std::env::var("HOME").unwrap()).join("repos/ubersdr_wsprd/recordings/ft8-real/210703_133430.wav");
        if !rec.exists() {
            return;
        }
        load_nn(lib.as_deref().map(std::path::Path::new)).expect("network loads");
        assert!(nn_ready());
        let audio = super::tests::wav_pub(&rec);
        let plain = FtDecoder::new(FtMode::Ft8).period_take(&audio, 133430, &FtSettings { nn_level: 0, ..Default::default() }, 50 * 3456);
        let t = std::time::Instant::now();
        let nn = FtDecoder::new(FtMode::Ft8).period_take(&audio, 133430, &FtSettings::default(), 50 * 3456);
        eprintln!("plain {} decodes, with the network {} ({:.2} s)", plain.len(), nn.len(), t.elapsed().as_secs_f64());
        for x in &nn {
            eprintln!("NN {:3} {:4.1} {:4} {}", x.snr, x.dt, x.freq.round() as i32, x.message);
        }
        for p in &plain {
            assert!(nn.iter().any(|x| x.message == p.message), "the network lost {}", p.message);
        }
    }
}

#[cfg(test)]
mod cw_tests {
    use super::*;
    /// The CW network's test signals (ubersdr-skimmer's tests/data/cw-nn: 3200 Hz audio, the note at 800 Hz), read as
    /// UberSDR's morse panel reads a station: KO_CW_DIR holds them (strong.f32 ...), KO_ORT_LIB ONNX Runtime.
    #[test]
    fn cw_reads_its_cases() {
        let Some(dir) = std::env::var_os("KO_CW_DIR") else {
            eprintln!("skipped: set KO_CW_DIR");
            return;
        };
        let lib = std::env::var_os("KO_ORT_LIB").map(std::path::PathBuf::from);
        let eng = load_cw(lib.as_deref()).expect("the CW network loads");
        assert_eq!(eng, CwEngine::OnnxRuntime, "the CW network runs through ONNX Runtime");
        eprintln!("engine: {eng:?}");
        for (name, sent) in [("strong", "CQ TEST G0ATG"), ("medium", "CQ HK1MK HK1MK"), ("weak", "CQ TEST K6GEP K6GEP")] {
            let d = std::fs::read(std::path::Path::new(&dir).join(format!("{name}.f32"))).unwrap();
            let x: Vec<f32> = d.chunks_exact(4).map(|c| f32::from_le_bytes(c.try_into().unwrap())).collect();
            let mut cw = CwDecoder::new(3200.0, None).unwrap();
            let mut text = String::new();
            let mut stats = (0.0f64, 0.0f64);
            for (i, chunk) in x.chunks(320).enumerate() {
                for r in cw.push(chunk) {
                    text.push_str(&r.text);
                }
                if i % 10 == 9 {
                    let s = cw.stats(); // (once a second, as cw-decoder)
                    if s.1 > 0.0 {
                        stats = s;
                    }
                }
            }
            // a second of silence, as an over ends on the air, then the end
            for _ in 0..10 {
                for r in cw.push(&[0.0; 320]) {
                    text.push_str(&r.text);
                }
            }
            let runs = cw.finish();
            for r in &runs {
                text.push_str(&r.text);
            }
            eprintln!("{name:7} sent {sent:22} read {:24} pitch {:.0} Hz, {:.0} WPM", text.trim(), stats.0, stats.1);
            assert!(text.contains(sent), "{name}: read {text:?}, sent {sent:?}");
        }
    }
}

#[cfg(test)]
mod wspr_tests {
    use super::*;
    /// ubersdr_wsprd's 40 m WSPR period decodes as its wsprd -C 500 -o 3 -d does (the test case's stdout).
    #[test]
    fn wspr_as_wsprd() {
        let repo = std::path::PathBuf::from(std::env::var("HOME").unwrap()).join("repos/ubersdr_wsprd");
        let rec = repo.join("recordings/40m-wspr-20261010-1914/261010_1914.wav");
        if !rec.exists() {
            return;
        }
        let want: Vec<String> = std::fs::read_to_string(repo.join("tests/data/wsprd/cases/40m-1914/skim-o3/stdout.1.txt"))
            .unwrap()
            .lines()
            .filter(|l| l.starts_with("1914"))
            .map(|l| l.split_whitespace().collect::<Vec<_>>().join(" "))
            .collect();
        let audio = super::tests::wav_pub(&rec);
        // 2026-10-10 19:14 UTC
        let t = 1_791_659_640.0;
        let got: Vec<String> = WsprDecoder::with_osd(3)
            .period(&audio, 7_038_600.0, t)
            .iter()
            .map(|d| format!("1914 {:.0} {:.1} {:.6} {:.0} {}", d.snr, d.dt, d.freq_hz / 1e6, d.drift, d.message))
            .collect();
        eprintln!("got:\n{}\nwant:\n{}", got.join("\n"), want.join("\n"));
        assert_eq!(got, want);
    }
}
