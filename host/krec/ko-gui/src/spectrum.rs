//! The waterfall's own FFT, finer than kweb's (2048 bins across the band): a size the user picks, Hann-windowed,
//! 50 % overlap, power averaged to about 15 rows a second, coded like kweb's rows (0.5 dB steps, code = (dBFS +
//! 140) x 2, dBFS re a full-scale tone) so the waterfall draws either.

use ko_dsp::Row;
use rustfft::num_complex::Complex32;
use rustfft::{Fft, FftPlanner};
use std::sync::Arc;

pub const SIZES: [usize; 6] = [2048, 4096, 8192, 16384, 32768, 65536];
pub const DEFAULT_SIZE: usize = 16384;
const ROWS_PER_S: f64 = 15.0;

pub struct Spectrum {
    n: usize,
    fs: f64,
    fc: f64,
    fft: Arc<dyn Fft<f32>>,
    win: Vec<f32>,
    norm: f32,
    hist: Vec<[i16; 2]>,
    buf: Vec<Complex32>,
    scratch: Vec<Complex32>,
    acc: Vec<f32>,
    nacc: usize,
    per_row: usize,
}

impl Spectrum {
    pub fn new(n: usize, fs: f64, fc: f64) -> Spectrum {
        let n = n.clamp(256, 1 << 20);
        let fft = FftPlanner::<f32>::new().plan_fft_forward(n);
        let win: Vec<f32> = (0..n).map(|k| 0.5 - 0.5 * (2.0 * std::f32::consts::PI * k as f32 / n as f32).cos()).collect();
        let sum: f32 = win.iter().sum();
        let hop = n / 2;
        let per_row = ((fs / hop as f64 / ROWS_PER_S).round() as usize).max(1);
        Spectrum {
            n,
            fs,
            fc,
            scratch: vec![Complex32::default(); fft.get_inplace_scratch_len()],
            fft,
            win,
            norm: 32768.0 * sum,
            hist: Vec::with_capacity(2 * n),
            buf: vec![Complex32::default(); n],
            acc: vec![0.0; n],
            nacc: 0,
            per_row,
        }
    }
    pub fn size(&self) -> usize {
        self.n
    }
    /// Feed samples; finished rows are appended to `out`.
    pub fn push(&mut self, iq: &[[i16; 2]], out: &mut Vec<Row>) {
        self.hist.extend_from_slice(iq);
        let hop = self.n / 2;
        while self.hist.len() >= self.n {
            for (k, b) in self.buf.iter_mut().enumerate() {
                let s = self.hist[k];
                *b = Complex32::new(s[0] as f32 * self.win[k], s[1] as f32 * self.win[k]);
            }
            self.fft.process_with_scratch(&mut self.buf, &mut self.scratch);
            for (a, b) in self.acc.iter_mut().zip(&self.buf) {
                *a += b.norm_sqr();
            }
            self.nacc += 1;
            self.hist.drain(..hop);
            if self.nacc >= self.per_row {
                out.push(self.row());
            }
        }
    }
    fn row(&mut self) -> Row {
        let n = self.n;
        let scale = 1.0 / (self.nacc as f32 * self.norm * self.norm);
        let mut codes = vec![0u8; n];
        for (k, c) in codes.iter_mut().enumerate() {
            let p = self.acc[(k + n / 2) % n] * scale; // (FFT order -> lowest frequency first)
            let db = 10.0 * (p + 1e-20).log10();
            *c = ((db + 140.0) * 2.0).round().clamp(0.0, 255.0) as u8;
        }
        self.acc.iter_mut().for_each(|a| *a = 0.0);
        self.nacc = 0;
        Row { codes, f0: self.fc - self.fs / 2.0, f1: self.fc + self.fs / 2.0 }
    }
}

pub fn bin_hz(n: usize, fs: f64) -> f64 {
    fs / n as f64
}

#[cfg(test)]
mod tests {
    use super::*;
    /// A full-scale tone lands in the right bin at 0 dBFS (code 280 -> clamped 255; check a -40 dBFS tone instead).
    #[test]
    fn tone_in_its_bin() {
        let (fs, fc, n) = (65_536.0, 7_000_000.0, 4096);
        let mut s = Spectrum::new(n, fs, fc);
        let f = 1024.0; // 1024 Hz above the centre: 64 bins of 16 Hz -> bin n/2 + 64
        let a = 32768.0 * 0.01; // -40 dBFS
        let iq: Vec<[i16; 2]> = (0..fs as usize)
            .map(|k| {
                let p = 2.0 * std::f64::consts::PI * f * k as f64 / fs;
                [(a * p.cos()) as i16, (a * p.sin()) as i16]
            })
            .collect();
        let mut rows = Vec::new();
        s.push(&iq, &mut rows);
        assert!(!rows.is_empty());
        let r = &rows[0];
        let (k, &c) = r.codes.iter().enumerate().max_by_key(|(_, c)| **c).unwrap();
        assert_eq!(k, n / 2 + 64);
        let db = c as f64 / 2.0 - 140.0;
        assert!((db + 40.0).abs() < 1.0, "{db} dBFS");
        assert_eq!((r.f0, r.f1), (fc - fs / 2.0, fc + fs / 2.0));
    }
}
