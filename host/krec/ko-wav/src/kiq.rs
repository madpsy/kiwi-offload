//! KIQ: a recording of the Kiwi's packed groups exactly as they arrive (gateware WB_PACK: 16 32-bit words, a header
//! byte of tag and exponent, then S samples of M-bit mantissas). Nothing is lost and nothing is added, so a file
//! costs what the band cost on the Kiwi's link: 24.4 bits per complex sample at 12 bits (76 % of 16-bit WAV), 20.5
//! at 10 (64 %), 16.5 at 8 (52 %).
//!
//! Layout (little-endian): "KIQ1", u32 header length (bytes before the groups: 8 + 16384), the metadata as JSON (the
//! same [`Meta`] as a WAV's kofl chunk) padded with spaces, then the groups, 64 bytes each. Every group holds the
//! same number of samples (the file's bit depth never changes), so sample n is in group n / S: seeking is a
//! multiplication. Samples that never arrived are groups of zeros (they decode to zeros), so time stays exact. The
//! header is rewritten every few seconds, and the length comes from the file's size, so a file cut short opens.

use crate::{file_name_ext, Meta};
use std::fs::File;
use std::io::{self, BufWriter, Read, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};
use std::time::Instant;

pub const KIQ_FORMAT: &str = "kiwi-offload kiq 1";
const RESERVE: usize = 16384;
const HEADER: u64 = 8 + RESERVE as u64;
const GROUP: u64 = 64;

pub struct KiqWriter {
    f: BufWriter<File>,
    path: PathBuf,
    pub meta: Meta,
    groups: u64,
    s: u64,
    t_header: Instant,
}

impl KiqWriter {
    pub fn create(dir: &Path, mut meta: Meta) -> io::Result<KiqWriter> {
        meta.format = KIQ_FORMAT.into();
        if meta.app.is_empty() {
            meta.app = format!("krec {}", env!("CARGO_PKG_VERSION"));
        }
        let (path, f) = crate::create_unique(dir, &file_name_ext(&meta, "kiq"))?;
        let f = BufWriter::with_capacity(crate::BUF, f);
        let s = ko_proto::samples_per_group(meta.bits_received) as u64;
        let mut w = KiqWriter { f, path, meta, groups: 0, s, t_header: Instant::now() };
        w.write_header()?;
        Ok(w)
    }
    pub fn path(&self) -> &Path {
        &self.path
    }
    pub fn frames(&self) -> u64 {
        self.groups * self.s
    }
    pub fn bytes(&self) -> u64 {
        HEADER + self.groups * GROUP
    }
    pub fn samples_per_group(&self) -> u64 {
        self.s
    }
    fn write_header(&mut self) -> io::Result<()> {
        self.meta.samples = self.frames();
        let mut m = self.meta.clone();
        if m.gaps.len() > 500 {
            m.gaps.truncate(500);
        }
        let mut js = serde_json::to_vec(&m).map_err(io::Error::other)?;
        if js.len() > RESERVE {
            m.gaps.clear();
            js = serde_json::to_vec(&m).map_err(io::Error::other)?;
        }
        js.resize(RESERVE, b' ');
        self.f.flush()?;
        let f = self.f.get_mut();
        let pos = f.stream_position()?;
        f.seek(SeekFrom::Start(0))?;
        f.write_all(b"KIQ1")?;
        f.write_all(&(HEADER as u32).to_le_bytes())?;
        f.write_all(&js)?;
        if pos > HEADER {
            f.seek(SeekFrom::Start(pos))?;
        }
        Ok(())
    }
    fn tick(&mut self) -> io::Result<()> {
        if self.t_header.elapsed() >= crate::HEADER_EVERY {
            self.t_header = Instant::now();
            self.write_header()?;
        }
        Ok(())
    }
    /// Groups as received (whole groups only: the file's samples stay in step with them).
    pub fn write_groups(&mut self, gs: &[[u32; 16]]) -> io::Result<()> {
        let mut b = [0u8; 64];
        for g in gs {
            for (k, w) in g.iter().enumerate() {
                b[4 * k..4 * k + 4].copy_from_slice(&w.to_le_bytes());
            }
            self.f.write_all(&b)?;
        }
        self.groups += gs.len() as u64;
        self.tick()
    }
    /// Samples that never arrived (a whole number of groups): zero groups, so every later sample keeps its time.
    pub fn gap(&mut self, samples: u64) -> io::Result<()> {
        let n = samples.div_ceil(self.s);
        self.meta.gaps.push((self.frames(), n * self.s));
        self.meta.gap_samples += n * self.s;
        let z = [0u8; 64];
        for _ in 0..n {
            self.f.write_all(&z)?;
        }
        self.groups += n;
        self.tick()
    }
    pub fn finish(mut self, stop_utc: f64) -> io::Result<PathBuf> {
        self.meta.stop_utc = stop_utc;
        self.write_header()?;
        self.f.flush()?;
        self.f.get_mut().sync_all()?;
        Ok(self.path)
    }
}

pub struct KiqReader {
    f: File,
    pub path: PathBuf,
    pub meta: Meta,
    pub frames: u64,
    s: u64,
    bits: u8,
    header: u64,
    raw: Vec<u8>,
    dec: Vec<[i16; 2]>,
}

impl KiqReader {
    pub fn open(path: &Path) -> io::Result<KiqReader> {
        let mut f = File::open(path)?;
        let bad = |m: &str| io::Error::new(io::ErrorKind::InvalidData, format!("{}: {m}", path.display()));
        let mut h = [0u8; 8];
        f.read_exact(&mut h)?;
        if &h[0..4] != b"KIQ1" {
            return Err(bad("not a KIQ recording"));
        }
        let header = u32::from_le_bytes(h[4..8].try_into().unwrap()) as u64;
        if header < 8 || header > 1 << 20 {
            return Err(bad("bad header length"));
        }
        let mut js = vec![0u8; (header - 8) as usize];
        f.read_exact(&mut js)?;
        let end = js.iter().rposition(|&c| c != b' ' && c != 0).map_or(0, |k| k + 1);
        let meta: Meta = serde_json::from_slice(&js[..end]).map_err(|e| bad(&format!("metadata: {e}")))?;
        let bits = meta.bits_received;
        let s = ko_proto::samples_per_group(bits) as u64;
        let len = f.metadata()?.len();
        let groups = len.saturating_sub(header) / GROUP;
        Ok(KiqReader { f, path: path.into(), meta, frames: groups * s, s, bits, header, raw: Vec::new(), dec: Vec::new() })
    }
    /// Read up to `out.len()` samples from sample `at`; returns how many.
    pub fn read_at(&mut self, at: u64, out: &mut [[i16; 2]]) -> io::Result<usize> {
        if at >= self.frames {
            return Ok(0);
        }
        let n = (out.len() as u64).min(self.frames - at) as usize;
        let (g0, skip) = (at / self.s, (at % self.s) as usize);
        let g1 = (at + n as u64).div_ceil(self.s);
        let ng = (g1 - g0) as usize;
        self.raw.resize(ng * GROUP as usize, 0);
        self.f.seek(SeekFrom::Start(self.header + g0 * GROUP))?;
        self.f.read_exact(&mut self.raw)?;
        self.dec.clear();
        let mut g = [0u32; 16];
        for c in self.raw.chunks_exact(GROUP as usize) {
            for (k, w) in g.iter_mut().enumerate() {
                *w = u32::from_le_bytes(c[4 * k..4 * k + 4].try_into().unwrap());
            }
            ko_proto::unpack_group(&g, self.bits, &mut self.dec);
        }
        out[..n].copy_from_slice(&self.dec[skip..skip + n]);
        Ok(n)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::IqFile;

    /// A 10-bit group (25 samples) with exponent e, from (I, Q) mantissas: the gateware's packing.
    fn group(e: u32, iq: &[(i32, i32)]) -> [u32; 16] {
        let mut bits: Vec<bool> = Vec::new();
        for k in (0..8).rev() {
            bits.push((e >> k) & 1 != 0); // tag 0
        }
        for &(i, q) in iq {
            for v in [q, i] {
                for k in (0..10).rev() {
                    bits.push((v >> k) & 1 != 0);
                }
            }
        }
        let mut g = [0u32; 16];
        for (n, b) in bits.iter().enumerate() {
            if *b {
                g[n / 32] |= 1 << (31 - n % 32);
            }
        }
        g
    }

    #[test]
    fn write_read_seek_and_gaps() {
        let dir = std::env::temp_dir().join(format!("ko-kiq-test-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let meta = Meta { band: "40 m".into(), center_hz: 7_100_000.0, sample_rate: 250_626.3, bits_received: 10, start_utc: 1_795_940_130.0, ..Default::default() };
        let mut w = KiqWriter::create(&dir, meta).unwrap();
        let a: Vec<(i32, i32)> = (0..25).map(|k| (k * 10 - 100, 300 - k * 7)).collect();
        let g1 = group(2, &a);
        w.write_groups(&[g1, g1]).unwrap();
        w.gap(25).unwrap();
        w.write_groups(&[g1]).unwrap();
        let p = w.finish(1_795_940_131.0).unwrap();
        assert!(p.extension().unwrap() == "kiq");
        assert_eq!(std::fs::metadata(&p).unwrap().len(), HEADER + 4 * 64);
        let mut r = IqFile::open(&p).unwrap();
        assert!(r.is_kiq());
        assert_eq!(r.frames(), 100);
        assert_eq!(r.meta().gaps, vec![(50, 25)]);
        // sample 24 (the end of group 0) to 52 (into the zero group): exact values, scaled by 2^e
        let mut out = vec![[0i16; 2]; 28];
        assert_eq!(r.read_at(24, &mut out).unwrap(), 28);
        assert_eq!(out[0], [((24 * 10 - 100) * 4) as i16, ((300 - 24 * 7) * 4) as i16]);
        assert_eq!(out[1], [(-100 * 4) as i16, (300 * 4) as i16]); // group 1, sample 0
        assert_eq!(out[26], [0, 0]); // in the gap
        std::fs::remove_dir_all(&dir).ok();
    }
}
