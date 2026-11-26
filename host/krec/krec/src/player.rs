//! Playing recordings: a WAV through kweb's Engine (ko-dsp) -> 24 kS/s audio and narrow-waterfall rows. The file's
//! metadata gives the centre frequency (so the dial reads in absolute Hz) and the first sample's UTC (so the play
//! position reads as the time it was received).

use ko_dsp::{AudioBlock, Engine, Mode, Row, VfoSettings};
use ko_wav::IqFile;
use std::collections::HashMap;
use std::io::{self, Write};
use std::path::Path;

pub const VFO: i32 = 1;

pub struct Playback {
    pub file: IqFile,
    pub engine: Engine,
    pub vfo: VfoSettings,
    /// The next frame to read.
    pub pos: u64,
    buf: Vec<[i16; 2]>,
    /// The waterfall's FFT (its size: the user's choice).
    pub spec: crate::spectrum::Spectrum,
}

impl Playback {
    pub fn open(path: &Path) -> io::Result<Playback> {
        let file = IqFile::open(path)?;
        if file.meta().sample_rate < 20_000.0 {
            return Err(io::Error::new(io::ErrorKind::InvalidData, "sample rate too low for an I/Q recording"));
        }
        let mut engine = Engine::new();
        engine.set_input(file.meta().sample_rate, file.meta().center_hz);
        let mut vfo = VfoSettings::new(file.meta().center_hz, Mode::Usb);
        if file.meta().center_hz == 0.0 {
            vfo.f_hz = 0.0;
        }
        engine.set_vfo(VFO, &vfo);
        let spec = crate::spectrum::Spectrum::new(crate::spectrum::DEFAULT_SIZE, file.meta().sample_rate, file.meta().center_hz);
        Ok(Playback { file, engine, vfo, pos: 0, buf: vec![[0; 2]; 8192], spec })
    }
    pub fn fs(&self) -> f64 {
        self.file.meta().sample_rate
    }
    pub fn fc(&self) -> f64 {
        self.file.meta().center_hz
    }
    /// The usable span (the inner 80 %) a VFO can tune in.
    pub fn span(&self) -> (f64, f64) {
        (self.fc() - 0.4 * self.fs(), self.fc() + 0.4 * self.fs())
    }
    pub fn set_vfo(&mut self, v: VfoSettings) {
        self.vfo = v;
        self.engine.set_vfo(VFO, &v);
    }
    /// Jump to a frame: the filters restart there.
    pub fn seek(&mut self, frame: u64) {
        self.pos = frame.min(self.file.frames());
        self.engine.set_input(self.fs(), self.fc());
        self.engine.set_vfo(VFO, &self.vfo);
    }
    pub fn at_end(&self) -> bool {
        self.pos >= self.file.frames()
    }
    /// Feed up to `frames` input frames; returns the audio and waterfall rows they made.
    pub fn set_fft(&mut self, n: usize) {
        if n != self.spec.size() {
            self.spec = crate::spectrum::Spectrum::new(n, self.fs(), self.fc());
        }
    }
    pub fn step(&mut self, frames: usize) -> io::Result<(Vec<AudioBlock>, Vec<Row>)> {
        let mut rows = Vec::new();
        let mut left = frames;
        while left > 0 && !self.at_end() {
            let k = left.min(self.buf.len());
            let n = self.file.read_at(self.pos, &mut self.buf[..k])?;
            if n == 0 {
                break;
            }
            self.engine.push(&self.buf[..n]);
            self.spec.push(&self.buf[..n], &mut rows);
            self.pos += n as u64;
            left -= n;
        }
        let _ = self.engine.take_rows(); // (kweb's own 2048-bin rows: the waterfall uses krec's FFT)
        Ok((self.engine.take_audio(), rows))
    }
}

pub fn fmt_utc(t: f64) -> String {
    let (y, mo, d, h, mi, s, ms) = ko_wav::civil(t);
    format!("{y:04}-{mo:02}-{d:02} {h:02}:{mi:02}:{s:02}.{ms:03} UTC")
}
pub use ko_gui::fmt_freq;

fn mode_of(s: &str) -> Option<Mode> {
    Mode::ALL.iter().copied().find(|m| m.kweb_name() == s.to_ascii_lowercase() || m.label().eq_ignore_ascii_case(s))
}

/// `krec play`: render a recording's demodulated audio to a 24 kS/s WAV (headless).
pub fn render(o: &HashMap<String, String>, path: &Path) -> io::Result<()> {
    let mut p = Playback::open(path)?;
    let m = p.file.meta().clone();
    eprintln!(
        "{}: {} {} centre {}, {:.1} kS/s, {}-bit received, {:.1} s, starts {} ({}), {} samples zero-filled",
        path.display(),
        if m.band.is_empty() { "(no krec metadata)" } else { &m.band },
        m.format,
        fmt_freq(m.center_hz),
        m.sample_rate / 1e3,
        m.bits_received,
        p.file.duration_s(),
        fmt_utc(m.start_utc),
        m.time_source,
        m.gap_samples
    );
    let mode = o.get("mode").map_or(Some(Mode::Usb), |s| mode_of(s)).ok_or_else(|| io::Error::other("unknown mode"))?;
    let f = o.get("freq").and_then(|f| f.parse::<f64>().ok()).unwrap_or(p.fc());
    let (lo, hi) = p.span();
    if f < lo || f > hi {
        return Err(io::Error::other(format!("{} is outside the recording ({} to {})", fmt_freq(f), fmt_freq(lo), fmt_freq(hi))));
    }
    let mut v = VfoSettings::new(f, mode);
    v.agc = ko_dsp::Agc::Slow;
    p.set_vfo(v);
    let secs = o.get("secs").and_then(|s| s.parse::<f64>().ok()).unwrap_or(f64::INFINITY);
    let max_frames = (secs * p.fs()).min(p.file.frames() as f64) as u64;
    let ch = if mode.stereo() { 2 } else { 1 };
    let mut pcm: Vec<i16> = Vec::new();
    let (mut rows, mut peak) = (0usize, 0i32);
    // --cw: the CW decoder on the audio, its text printed as it settles (with the recording's time)
    let mut cw = if o.contains_key("cw") {
        let n = crate::decode::ensure_networks();
        if let Some(Err(e)) = &n.cw {
            eprintln!("krec: the CW network didn't load: {e}");
        }
        ko_decode::CwDecoder::new(ko_dsp::out_rate(), None)
    } else {
        None
    };
    let mut line = String::new();
    let mut cw_t = 0.0f64;
    while p.pos < max_frames {
        let (audio, r) = p.step(65536.min((max_frames - p.pos) as usize))?;
        rows += r.len();
        if let Some(c) = cw.as_mut() {
            for b in &audio {
                let ch = b.channels.max(1);
                let x: Vec<f32> = b.pcm.chunks(ch).map(|f| f[0] as f32 / 32768.0).collect();
                for t in c.push(&x) {
                    if line.is_empty() {
                        cw_t = m.start_utc + b.t_in / p.fs();
                    }
                    line.push_str(&t.text);
                }
            }
            if line.len() >= 60 || (!line.is_empty() && c.pending().is_empty()) {
                println!("{}  {}", fmt_utc(cw_t).get(11..19).unwrap_or(""), line.trim());
                line.clear();
            }
        }
        for b in audio {
            for &s in &b.pcm {
                peak = peak.max((s as i32).abs());
            }
            pcm.extend_from_slice(&b.pcm);
        }
    }
    if let Some(c) = cw.as_mut() {
        for t in c.finish() {
            line.push_str(&t.text);
        }
        if !line.trim().is_empty() {
            println!("{}  {}", fmt_utc(cw_t).get(11..19).unwrap_or(""), line.trim());
        }
        let (pitch, wpm) = c.stats();
        eprintln!("krec: CW at {pitch:.0} Hz, {wpm:.0} WPM");
    }
    let out = o.get("out").cloned().unwrap_or_else(|| "audio.wav".into());
    let mut w = io::BufWriter::new(std::fs::File::create(&out)?);
    let rate = ko_dsp::out_rate() as u32;
    let data = (pcm.len() * 2) as u32;
    w.write_all(b"RIFF")?;
    w.write_all(&(36 + data).to_le_bytes())?;
    w.write_all(b"WAVEfmt ")?;
    w.write_all(&16u32.to_le_bytes())?;
    w.write_all(&1u16.to_le_bytes())?;
    w.write_all(&(ch as u16).to_le_bytes())?;
    w.write_all(&rate.to_le_bytes())?;
    w.write_all(&(rate * 2 * ch as u32).to_le_bytes())?;
    w.write_all(&(2 * ch as u16).to_le_bytes())?;
    w.write_all(&16u16.to_le_bytes())?;
    w.write_all(b"data")?;
    w.write_all(&data.to_le_bytes())?;
    for s in &pcm {
        w.write_all(&s.to_le_bytes())?;
    }
    w.flush()?;
    let m = p.engine.meter(VFO).unwrap_or_default();
    eprintln!(
        "{} at {}: {:.1} s of audio -> {out}, peak {:.1} dBFS, signal {:.1} dBFS, SNR {:.1} dB, {rows} waterfall rows",
        mode.label(),
        fmt_freq(f),
        pcm.len() as f64 / ch as f64 / rate as f64,
        20.0 * (peak.max(1) as f64 / 32768.0).log10(),
        m.level_db,
        m.snr_db
    );
    Ok(())
}
