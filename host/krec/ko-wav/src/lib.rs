//! I/Q recordings as WAV: 16-bit stereo (left I, right Q) at the slice's own sample rate, so nothing is resampled and
//! no bandwidth is wasted. The Kiwi's block-floating-point samples (a mantissa of 8-16 bits and a per-group exponent)
//! are exact in 16 bits, so the files are lossless. Past 4 GB a file becomes RF64 (EBU Tech 3306).
//!
//! Chunks: `fmt ` (PCM), `auxi` (the SpectraVue / SDR# / HDSDR layout: start and stop time, centre frequency, rate,
//! so other SDR programs show the frequency), `kofl` (everything else, JSON: see [`Meta`]), `data`. The header is
//! rewritten every few seconds while recording, so a file cut short (a crash, a power cut) still opens.
//!
//! File names carry the essentials too: `KO_20261129_081530Z_14175000Hz_20m_12b_IQ.wav` (start UTC, centre
//! frequency in Hz, band, the bit depth received), close to the SDR# / SDRuno patterns those programs parse.

use serde::{Deserialize, Serialize};
use std::fs::File;
use std::io::{self, BufWriter, Read, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

/// Everything a recording knows about itself (the `kofl` chunk, JSON).
#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
pub struct Meta {
    pub format: String,
    pub app: String,
    /// The band's name ("20 m").
    pub band: String,
    /// Centre frequency of the samples (DC), Hz.
    pub center_hz: f64,
    /// The band edges the user asked for, Hz.
    pub band_lo_hz: f64,
    pub band_hi_hz: f64,
    /// The exact sample rate: the measured ADC clock / 2R (the `fmt ` chunk holds it rounded to whole Hz).
    pub sample_rate: f64,
    pub decimation: u32,
    /// Mantissa bits on the Kiwi's links (the samples are exact in 16 bits whatever this is).
    pub bits_received: u8,
    pub gain_step: u32,
    pub adc_hz: f64,
    /// "gps", "system clock" or "none" (then `start_utc` is the PC's clock when the first sample arrived).
    pub time_source: String,
    /// UTC (Unix seconds) of the first sample: the moment the ADC saw it.
    pub start_utc: f64,
    /// The first sample's ADC tick (48-bit, fractional), if the stream was timed.
    pub start_tick: Option<f64>,
    pub kiwi: String,
    pub ddc: u8,
    pub lanes: bool,
    /// Samples written (including zero-filled gaps).
    pub samples: u64,
    /// Samples that never arrived and were written as zeros (so time stays exact): (first sample, count).
    pub gaps: Vec<(u64, u64)>,
    pub gap_samples: u64,
    pub stop_utc: f64,
}

pub const META_FORMAT: &str = "kiwi-offload iq 1";
const KOFL_RESERVE: usize = 16384;
/// Each open recording buffers this much before writing: large sequential writes, few IOPS (12 bands at 12 bits:
/// about three 4 MiB writes a second in all).
pub(crate) const BUF: usize = 4 << 20;
/// How often the header (sizes, metadata) is rewritten while recording: it forces the buffer out and a seek, so not
/// often. A file cut short loses nothing by it: readers take a krec recording's length from the file's size.
pub(crate) const HEADER_EVERY: Duration = Duration::from_secs(30);
/// RIFF + ds64/JUNK + fmt + auxi + kofl + the data chunk's header: the data always starts here.
const HEADER_LEN: u64 = 12 + (8 + 28) + (8 + 16) + (8 + 68) + (8 + KOFL_RESERVE as u64) + 8;
const GAPS_IN_HEADER: usize = 500;

fn chunk(w: &mut impl Write, id: &[u8; 4], body: &[u8]) -> io::Result<()> {
    w.write_all(id)?;
    w.write_all(&(body.len() as u32).to_le_bytes())?;
    w.write_all(body)?;
    if body.len() % 2 == 1 {
        w.write_all(&[0])?;
    }
    Ok(())
}

/// Unix seconds -> (year, month, day, hour, minute, second, millisecond), UTC (Howard Hinnant's civil_from_days).
pub fn civil(t: f64) -> (i64, u32, u32, u32, u32, u32, u32) {
    let secs = t.floor() as i64;
    let ms = ((t - t.floor()) * 1000.0).floor() as u32;
    let (days, sod) = (secs.div_euclid(86400), secs.rem_euclid(86400));
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let m = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    let y = yoe + era * 400 + i64::from(m <= 2);
    (y, m, d, (sod / 3600) as u32, (sod % 3600 / 60) as u32, (sod % 60) as u32, ms)
}
fn systemtime(t: f64) -> [u8; 16] {
    let (y, mo, d, h, mi, s, ms) = civil(t);
    let dow = ((t.floor() as i64).div_euclid(86400) + 4).rem_euclid(7); // 1970-01-01 was a Thursday
    let mut b = [0u8; 16];
    for (k, v) in [y as u16, mo as u16, dow as u16, d as u16, h as u16, mi as u16, s as u16, ms as u16].iter().enumerate() {
        b[2 * k..2 * k + 2].copy_from_slice(&v.to_le_bytes());
    }
    b
}

/// The day folder a recording starting at `utc` goes in: `<root>/YYYY/MM/DD` (UTC).
pub fn dated_dir(root: &Path, utc: f64) -> PathBuf {
    let (y, mo, d, ..) = civil(utc);
    root.join(format!("{y:04}")).join(format!("{mo:02}")).join(format!("{d:02}"))
}

/// `KO_20261129_081530Z_14175000Hz_20m_12b_IQ.wav`
pub fn file_name(m: &Meta) -> String {
    file_name_ext(m, "wav")
}
/// The same name with another extension (`.kiq`).
pub fn file_name_ext(m: &Meta, ext: &str) -> String {
    let (y, mo, d, h, mi, s, _) = civil(m.start_utc);
    let tag: String = m.band.chars().filter(|c| c.is_ascii_alphanumeric() || *c == '-').collect();
    format!("KO_{y:04}{mo:02}{d:02}_{h:02}{mi:02}{s:02}Z_{:.0}Hz_{tag}_{}b_IQ.{ext}", m.center_hz, m.bits_received)
}

/// A new file in `dir` named `name`, never over an existing one: a name taken gets "-2", "-3" ... before the
/// extension (KO_..._IQ-2.kiq).
pub(crate) fn create_unique(dir: &Path, name: &str) -> io::Result<(PathBuf, File)> {
    let (stem, ext) = name.rsplit_once('.').unwrap_or((name, ""));
    for n in 1..1000 {
        let file = if n == 1 { name.to_string() } else { format!("{stem}-{n}.{ext}") };
        let path = dir.join(file);
        match std::fs::OpenOptions::new().write(true).create_new(true).open(&path) {
            Ok(f) => return Ok((path, f)),
            Err(e) if e.kind() == io::ErrorKind::AlreadyExists => continue,
            Err(e) => return Err(e),
        }
    }
    Err(io::Error::new(io::ErrorKind::AlreadyExists, format!("{name}: too many files of that name")))
}

mod kiq;
pub use kiq::{KiqReader, KiqWriter, KIQ_FORMAT};

/// How recordings are stored.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum Format {
    /// 16-bit stereo WAV at the slice's rate: opens in any SDR program.
    Wav,
    /// The Kiwi's packed groups exactly as received: exact, and smaller at lower bit depths; krec reads it.
    #[default]
    Kiq,
}
impl Format {
    pub const ALL: [Format; 2] = [Format::Wav, Format::Kiq];
    pub fn label(self) -> &'static str {
        match self {
            Format::Wav => "WAV (16-bit, opens anywhere)",
            Format::Kiq => "KIQ (packed, exact, smaller)",
        }
    }
    /// Bytes on disk per complex sample at a mantissa width.
    pub fn bytes_per_sample(self, bits: u8) -> f64 {
        match self {
            Format::Wav => 4.0,
            Format::Kiq => ko_proto::bits_per_sample(bits) / 8.0,
        }
    }
}

/// A recording to read, whichever format: the player's and the browser's way in.
pub enum IqFile {
    Wav(WavReader),
    Kiq(KiqReader),
}
impl IqFile {
    pub fn open(path: &Path) -> io::Result<IqFile> {
        let mut m = [0u8; 4];
        File::open(path)?.read_exact(&mut m)?;
        if &m == b"KIQ1" {
            Ok(IqFile::Kiq(KiqReader::open(path)?))
        } else {
            Ok(IqFile::Wav(WavReader::open(path)?))
        }
    }
    pub fn meta(&self) -> &Meta {
        match self {
            IqFile::Wav(w) => &w.meta,
            IqFile::Kiq(k) => &k.meta,
        }
    }
    pub fn frames(&self) -> u64 {
        match self {
            IqFile::Wav(w) => w.frames,
            IqFile::Kiq(k) => k.frames,
        }
    }
    pub fn read_at(&mut self, at: u64, out: &mut [[i16; 2]]) -> io::Result<usize> {
        match self {
            IqFile::Wav(w) => w.read_at(at, out),
            IqFile::Kiq(k) => k.read_at(at, out),
        }
    }
    pub fn duration_s(&self) -> f64 {
        self.frames() as f64 / self.meta().sample_rate.max(1.0)
    }
    pub fn is_kiq(&self) -> bool {
        matches!(self, IqFile::Kiq(_))
    }
}
/// The extensions recordings use.
pub fn is_recording(p: &Path) -> bool {
    p.extension().is_some_and(|x| x.eq_ignore_ascii_case("wav") || x.eq_ignore_ascii_case("kiq"))
}

pub struct WavWriter {
    f: BufWriter<File>,
    path: PathBuf,
    pub meta: Meta,
    data_start: u64,
    frames: u64,
    t_header: Instant,
}

impl WavWriter {
    pub fn create(dir: &Path, mut meta: Meta) -> io::Result<WavWriter> {
        meta.format = META_FORMAT.into();
        if meta.app.is_empty() {
            meta.app = format!("krec {}", env!("CARGO_PKG_VERSION"));
        }
        let (path, f) = create_unique(dir, &file_name(&meta))?;
        let f = BufWriter::with_capacity(BUF, f);
        let mut w = WavWriter { f, path, meta, data_start: 0, frames: 0, t_header: Instant::now() };
        w.write_header(false)?;
        w.data_start = w.f.stream_position()?;
        Ok(w)
    }
    pub fn path(&self) -> &Path {
        &self.path
    }
    pub fn frames(&self) -> u64 {
        self.frames
    }
    pub fn bytes(&self) -> u64 {
        HEADER_LEN + self.frames * 4
    }

    fn write_header(&mut self, last: bool) -> io::Result<()> {
        let data_bytes = self.frames * 4;
        let rf64 = HEADER_LEN + data_bytes > u32::MAX as u64 - 1024;
        let riff_size = HEADER_LEN - 8 + data_bytes;
        let mut h: Vec<u8> = Vec::with_capacity(KOFL_RESERVE + 256);
        h.extend_from_slice(if rf64 { b"RF64" } else { b"RIFF" });
        h.extend_from_slice(&(if rf64 { u32::MAX } else { riff_size as u32 }).to_le_bytes());
        h.extend_from_slice(b"WAVE");
        // ds64 when RF64, else the same space as JUNK (so a file can grow into RF64 without moving its data)
        let mut ds64 = Vec::with_capacity(28);
        ds64.extend_from_slice(&riff_size.to_le_bytes());
        ds64.extend_from_slice(&data_bytes.to_le_bytes());
        ds64.extend_from_slice(&self.frames.to_le_bytes());
        ds64.extend_from_slice(&0u32.to_le_bytes());
        chunk(&mut h, if rf64 { b"ds64" } else { b"JUNK" }, &if rf64 { ds64 } else { vec![0; 28] })?;
        let rate = self.meta.sample_rate.round().max(1.0) as u32;
        let mut fmt = Vec::with_capacity(16);
        for v in [1u16, 2] {
            fmt.extend_from_slice(&v.to_le_bytes());
        }
        fmt.extend_from_slice(&rate.to_le_bytes());
        fmt.extend_from_slice(&(rate * 4).to_le_bytes());
        for v in [4u16, 16] {
            fmt.extend_from_slice(&v.to_le_bytes());
        }
        chunk(&mut h, b"fmt ", &fmt)?;
        let mut auxi = Vec::with_capacity(68);
        auxi.extend_from_slice(&systemtime(self.meta.start_utc));
        let stop = if self.meta.stop_utc > 0.0 { self.meta.stop_utc } else { self.meta.start_utc };
        auxi.extend_from_slice(&systemtime(stop));
        for v in [self.meta.center_hz.round() as u32, rate, 0, rate, 0, 0, 0, 0, 0] {
            auxi.extend_from_slice(&v.to_le_bytes());
        }
        chunk(&mut h, b"auxi", &auxi)?;
        // kofl: the metadata, padded to a fixed size so it can be rewritten in place
        self.meta.samples = self.frames;
        let mut m = self.meta.clone();
        if m.gaps.len() > GAPS_IN_HEADER {
            m.gaps.truncate(GAPS_IN_HEADER); // (gap_samples still counts them all)
        }
        let mut js = serde_json::to_vec(&m).map_err(io::Error::other)?;
        if js.len() > KOFL_RESERVE {
            m.gaps.clear();
            js = serde_json::to_vec(&m).map_err(io::Error::other)?;
        }
        js.resize(KOFL_RESERVE, b' ');
        chunk(&mut h, b"kofl", &js)?;
        h.extend_from_slice(b"data");
        h.extend_from_slice(&(if rf64 { u32::MAX } else { data_bytes as u32 }).to_le_bytes());
        debug_assert_eq!(h.len() as u64, HEADER_LEN);
        self.f.flush()?;
        let f = self.f.get_mut();
        let pos = f.stream_position()?;
        f.seek(SeekFrom::Start(0))?;
        f.write_all(&h)?;
        if self.data_start == 0 {
            return Ok(()); // (creating: stay at the data start)
        }
        f.seek(SeekFrom::Start(pos))?;
        if last {
            f.sync_all()?;
        }
        Ok(())
    }

    pub fn write(&mut self, iq: &[[i16; 2]]) -> io::Result<()> {
        let mut b = [0u8; 4 * 64];
        for ch in iq.chunks(64) {
            for (k, s) in ch.iter().enumerate() {
                b[4 * k..4 * k + 2].copy_from_slice(&s[0].to_le_bytes());
                b[4 * k + 2..4 * k + 4].copy_from_slice(&s[1].to_le_bytes());
            }
            self.f.write_all(&b[..4 * ch.len()])?;
        }
        self.frames += iq.len() as u64;
        if self.t_header.elapsed() >= HEADER_EVERY {
            self.t_header = Instant::now();
            self.write_header(false)?;
        }
        Ok(())
    }
    /// Samples that never arrived: written as zeros, so every later sample stays at its true time.
    pub fn gap(&mut self, n: u64) -> io::Result<()> {
        self.meta.gaps.push((self.frames, n));
        self.meta.gap_samples += n;
        let z = [[0i16; 2]; 1024];
        let mut left = n;
        while left > 0 {
            let k = left.min(1024) as usize;
            self.write(&z[..k])?;
            left -= k as u64;
        }
        Ok(())
    }
    pub fn finish(mut self, stop_utc: f64) -> io::Result<PathBuf> {
        self.meta.stop_utc = stop_utc;
        self.write_header(true)?;
        self.f.flush()?;
        Ok(self.path)
    }
}

/// An opened I/Q WAV: ours (with `kofl`), or another program's (centre frequency from `auxi` or the file name).
pub struct WavReader {
    f: File,
    pub path: PathBuf,
    pub meta: Meta,
    pub channels: u16,
    pub bits: u16,
    pub rate: u32,
    data_start: u64,
    pub frames: u64,
}

impl WavReader {
    pub fn open(path: &Path) -> io::Result<WavReader> {
        let mut f = File::open(path)?;
        let bad = |m: &str| io::Error::new(io::ErrorKind::InvalidData, format!("{}: {m}", path.display()));
        let mut hdr = [0u8; 12];
        f.read_exact(&mut hdr)?;
        let rf64 = &hdr[0..4] == b"RF64";
        if !(rf64 || &hdr[0..4] == b"RIFF") || &hdr[8..12] != b"WAVE" {
            return Err(bad("not a WAV file"));
        }
        let file_len = f.metadata()?.len();
        let (mut channels, mut bits, mut rate) = (0u16, 0u16, 0u32);
        let (mut data_start, mut data_len, mut ds64_data) = (0u64, 0u64, None);
        let mut meta: Option<Meta> = None;
        let (mut auxi_fc, mut auxi_t) = (None, None);
        loop {
            let mut ch = [0u8; 8];
            if f.read_exact(&mut ch).is_err() {
                break;
            }
            let id = [ch[0], ch[1], ch[2], ch[3]];
            let len = u32::from_le_bytes(ch[4..8].try_into().unwrap()) as u64;
            let body_at = f.stream_position()?;
            match &id {
                b"data" => {
                    data_start = body_at;
                    data_len = if len == u32::MAX as u64 || rf64 {
                        ds64_data.unwrap_or(file_len - body_at)
                    } else {
                        len
                    };
                    data_len = data_len.min(file_len - body_at); // (a recording cut short: what is there)
                    if meta.is_some() {
                        // krec's own WAV: the data runs to the end of the file (nothing follows it), so a header
                        // that fell behind (a crash between its rewrites) doesn't hide the latest samples
                        data_len = (file_len - body_at) / 4 * 4;
                        break;
                    }
                    if data_start + data_len >= file_len {
                        break;
                    }
                    f.seek(SeekFrom::Start(body_at + data_len + (data_len & 1)))?;
                    continue;
                }
                b"ds64" | b"fmt " | b"auxi" | b"kofl" => {
                    let mut b = vec![0u8; len as usize];
                    f.read_exact(&mut b)?;
                    match &id {
                        b"ds64" if b.len() >= 16 => ds64_data = Some(u64::from_le_bytes(b[8..16].try_into().unwrap())),
                        b"fmt " if b.len() >= 16 => {
                            channels = u16::from_le_bytes([b[2], b[3]]);
                            rate = u32::from_le_bytes(b[4..8].try_into().unwrap());
                            bits = u16::from_le_bytes([b[14], b[15]]);
                        }
                        b"auxi" if b.len() >= 36 => {
                            auxi_fc = Some(u32::from_le_bytes(b[32..36].try_into().unwrap()) as f64);
                            let u = |k: usize| u16::from_le_bytes([b[2 * k], b[2 * k + 1]]) as i64;
                            auxi_t = Some((u(0), u(1), u(3), u(4), u(5), u(6)));
                        }
                        b"kofl" => meta = serde_json::from_slice(trim_spaces(&b)).ok(),
                        _ => {}
                    }
                }
                _ => {}
            }
            f.seek(SeekFrom::Start(body_at + len + (len & 1)))?;
        }
        if data_start == 0 {
            return Err(bad("no data chunk"));
        }
        if channels != 2 || bits != 16 {
            return Err(bad(&format!("{channels} channels of {bits} bits: I/Q recordings are 2 channels of 16 bits")));
        }
        let meta = meta.unwrap_or_else(|| {
            let mut m = Meta {
                format: "other".into(),
                sample_rate: rate as f64,
                center_hz: auxi_fc.or_else(|| freq_from_name(path)).unwrap_or(0.0),
                ..Default::default()
            };
            if let Some((y, mo, d, h, mi, s)) = auxi_t {
                m.start_utc = unix_of(y, mo as u32, d as u32, h as u32, mi as u32, s as u32);
            }
            m
        });
        Ok(WavReader { f, path: path.into(), meta, channels, bits, rate, data_start, frames: data_len / 4 })
    }
    /// Read up to `out.len()` frames starting at frame `at`; returns how many.
    pub fn read_at(&mut self, at: u64, out: &mut [[i16; 2]]) -> io::Result<usize> {
        if at >= self.frames {
            return Ok(0);
        }
        let n = (out.len() as u64).min(self.frames - at) as usize;
        self.f.seek(SeekFrom::Start(self.data_start + at * 4))?;
        let mut b = vec![0u8; n * 4];
        self.f.read_exact(&mut b)?;
        for (k, s) in out[..n].iter_mut().enumerate() {
            s[0] = i16::from_le_bytes([b[4 * k], b[4 * k + 1]]);
            s[1] = i16::from_le_bytes([b[4 * k + 2], b[4 * k + 3]]);
        }
        Ok(n)
    }
    pub fn duration_s(&self) -> f64 {
        self.frames as f64 / self.meta.sample_rate.max(1.0)
    }
}

fn trim_spaces(b: &[u8]) -> &[u8] {
    let end = b.iter().rposition(|&c| c != b' ' && c != 0).map_or(0, |k| k + 1);
    &b[..end]
}
fn unix_of(y: i64, m: u32, d: u32, h: u32, mi: u32, s: u32) -> f64 {
    let y2 = if m <= 2 { y - 1 } else { y };
    let era = y2.div_euclid(400);
    let yoe = y2 - era * 400;
    let mp = if m > 2 { m - 3 } else { m + 9 } as i64;
    let doy = (153 * mp + 2) / 5 + d as i64 - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    let days = era * 146_097 + doe - 719_468;
    (days * 86400 + h as i64 * 3600 + mi as i64 * 60 + s as i64) as f64
}
/// `..._14175000Hz_...` or `..._14175kHz_...` in a file name (SDR#, SDRuno, HDSDR and ours).
pub fn freq_from_name(path: &Path) -> Option<f64> {
    let name = path.file_stem()?.to_str()?;
    for part in name.split(['_', ' ', '-']) {
        let lower = part.to_ascii_lowercase();
        for (suffix, mult) in [("khz", 1e3), ("mhz", 1e6), ("hz", 1.0)] {
            if let Some(num) = lower.strip_suffix(suffix) {
                if let Ok(v) = num.parse::<f64>() {
                    return Some(v * mult);
                }
            }
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn civil_and_back() {
        let t = 1_795_940_130.25; // 2026-11-29 08:15:30.250 UTC
        assert_eq!(civil(t), (2026, 11, 29, 8, 15, 30, 250));
        assert_eq!(unix_of(2026, 11, 29, 8, 15, 30), t.floor());
        assert_eq!(civil(0.0), (1970, 1, 1, 0, 0, 0, 0));
    }

    #[test]
    fn names_and_frequencies() {
        let m = Meta { band: "20 m".into(), center_hz: 14_175_000.0, bits_received: 12, start_utc: 1_795_940_130.0, ..Default::default() };
        assert_eq!(file_name(&m), "KO_20261129_081530Z_14175000Hz_20m_12b_IQ.wav");
        assert_eq!(freq_from_name(Path::new(&file_name(&m))), Some(14_175_000.0));
        assert_eq!(freq_from_name(Path::new("HDSDR_20261129_081530Z_7100kHz_RF.wav")), Some(7_100_000.0));
        assert_eq!(freq_from_name(Path::new("SDRSharp_20261129_081530Z_3650000Hz_IQ.wav")), Some(3_650_000.0));
    }

    #[test]
    fn write_then_read() {
        let dir = std::env::temp_dir().join(format!("ko-wav-test-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let meta = Meta {
            band: "40 m".into(),
            center_hz: 7_100_000.0,
            sample_rate: 250_626.32,
            decimation: 133,
            bits_received: 10,
            time_source: "gps".into(),
            start_utc: 1_795_940_130.5,
            ..Default::default()
        };
        let mut w = WavWriter::create(&dir, meta.clone()).unwrap();
        let a: Vec<[i16; 2]> = (0..1000).map(|k| [k as i16, -(k as i16)]).collect();
        w.write(&a).unwrap();
        w.gap(50).unwrap();
        w.write(&a[..10]).unwrap();
        let path = w.finish(1_795_940_131.0).unwrap();
        let mut r = WavReader::open(&path).unwrap();
        assert_eq!(r.frames, 1060);
        assert_eq!(r.rate, 250_626);
        assert_eq!(r.meta.sample_rate, 250_626.32);
        assert_eq!(r.meta.gaps, vec![(1000, 50)]);
        assert_eq!(r.meta.samples, 1060);
        assert_eq!(r.meta.center_hz, 7_100_000.0);
        let mut b = [[0i16; 2]; 3];
        assert_eq!(r.read_at(999, &mut b).unwrap(), 3);
        assert_eq!(b, [[999, -999], [0, 0], [0, 0]]);
        // other programs see the centre frequency in auxi too
        let mut raw = Vec::new();
        File::open(&path).unwrap().read_to_end(&mut raw).unwrap();
        let k = raw.windows(4).position(|w| w == b"auxi").unwrap();
        assert_eq!(u32::from_le_bytes(raw[k + 8 + 32..k + 8 + 36].try_into().unwrap()), 7_100_000);
        std::fs::remove_dir_all(&dir).ok();
    }
}
