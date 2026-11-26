//! `kdiversity combtest FILE ...`: a recording of A and B' (KDIV_DUMP) through the combiner as live samples go (the
//! analyser, Null's or Peak's weights, the filter), and what really came out measured from the output itself, not
//! from the meters: so a change to the weights or the filter is judged on real signals.
//!
//! - Null: the passband's power in what is heard against A's, beside what the meters said.
//! - Peak, with `--sig FILE2`: FILE holds a signal plus the band, FILE2 that signal alone (both receivers). The
//!   weights are worked out from FILE only; the same filters are run on FILE2, so the output's signal and noise are
//!   known apart, and its true SNR with them.

use crate::core::{Auto, Core, Fdc, Out};
use crate::net::{NetMsg, LISTEN_A};
use rustfft::num_complex::Complex32 as C32;
use rustfft::FftPlanner;
use std::time::Instant;

pub struct Opts {
    pub path: String,
    pub sig: Option<String>,
    /// The passband (Hz, absolute).
    pub band: (f64, f64),
    pub peak: bool,
    pub avg_s: f64,
    /// Press Null / Peak once at this time instead of adjusting all the time.
    pub once: Option<f64>,
}

struct Rec {
    fs: f64,
    fc: f64,
    ab: Vec<(C32, C32)>,
}

fn load(path: &str) -> Result<Rec, String> {
    let raw = std::fs::read(path).map_err(|e| format!("{path}: {e}"))?;
    let nl = raw.iter().position(|&c| c == b'\n').ok_or(format!("{path}: not a KDIV_DUMP recording"))?;
    let head = String::from_utf8_lossy(&raw[..nl]).to_string();
    let get = |k: &str| head.split_whitespace().find_map(|w| w.strip_prefix(k)).and_then(|v| v.parse::<f64>().ok()).unwrap_or(0.0);
    let (fs, fc) = (get("fs="), get("fc="));
    if !head.starts_with("KDIVDUMP") || fs <= 0.0 {
        return Err(format!("{path}: not a KDIV_DUMP recording"));
    }
    let body = &raw[nl + 1..];
    let f = |o: usize| f32::from_le_bytes(body[o..o + 4].try_into().unwrap());
    let ab = (0..body.len() / 24).map(|i| (C32::new(f(i * 24), f(i * 24 + 4)), C32::new(f(i * 24 + 8), f(i * 24 + 12)))).collect();
    Ok(Rec { fs, fc, ab })
}

const N: usize = 4096;

/// The power between lo and hi (Hz from the centre) of each frame of x (Hann, N long, every N/2).
fn band_power(x: &[C32], fs: f64, lo: f64, hi: f64) -> Vec<f64> {
    let fft = FftPlanner::<f32>::new().plan_fft_forward(N);
    let win: Vec<f32> = (0..N).map(|i| 0.5 - 0.5 * (std::f32::consts::TAU * i as f32 / N as f32).cos()).collect();
    let (k0, k1) = ((lo / fs * N as f64).round() as i64, (hi / fs * N as f64).round() as i64);
    let mut out = Vec::new();
    let mut i = 0;
    while i + N <= x.len() {
        let mut f: Vec<C32> = x[i..i + N].iter().zip(&win).map(|(v, w)| v * w).collect();
        fft.process(&mut f);
        out.push((k0..=k1).map(|k| f[k.rem_euclid(N as i64) as usize].norm_sqr() as f64).sum());
        i += N / 2;
    }
    out
}

fn db(x: f64) -> f64 {
    10.0 * x.max(1e-300).log10()
}
/// (mean, 10th percentile, median) of the blocks' ratios in dB, and the whole's.
fn blocks(num: &[f64], den: &[f64], per: usize) -> (f64, f64, f64, f64) {
    let mut v: Vec<f64> = num.chunks_exact(per).zip(den.chunks_exact(per)).map(|(a, b)| db(a.iter().sum::<f64>() / b.iter().sum::<f64>().max(1e-300))).collect();
    let mean = v.iter().sum::<f64>() / v.len().max(1) as f64;
    v.sort_by(f64::total_cmp);
    let at = |q: f64| v.get(((v.len() as f64 * q) as usize).min(v.len().saturating_sub(1))).copied().unwrap_or(f64::NAN);
    (mean, at(0.1), at(0.5), db(num.iter().sum::<f64>() / den.iter().sum::<f64>().max(1e-300)))
}

pub fn run(o: &Opts) -> i32 {
    let rec = match load(&o.path) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("{e}");
            return 1;
        }
    };
    let sig = match o.sig.as_deref().map(load) {
        Some(Ok(s)) if s.ab.len() == rec.ab.len() && s.fs == rec.fs => Some(s),
        Some(Ok(_)) => {
            eprintln!("--sig: not the same length and rate as the recording");
            return 1;
        }
        Some(Err(e)) => {
            eprintln!("{e}");
            return 1;
        }
        None => None,
    };
    let (fs, fc) = (rec.fs, rec.fc);
    let n = rec.ab.len();
    let (lo, hi) = (o.band.0 - fc, o.band.1 - fc);
    println!("{}: {:.0} s at {fs} S/s; {} the passband {:.3} to {:.3} kHz, averaging {} s{}", o.path, n as f64 / fs, if o.peak { "Peak on" } else { "Null on" }, o.band.0 / 1e3, o.band.1 / 1e3, o.avg_s, o.once.map_or(String::new(), |t| format!(", once at {t} s")));
    let mut core = Core::new();
    core.no_ref = true;
    core.net(NetMsg::Slice { stream: LISTEN_A, fs_nom: fs, fc, r: 0, tps: 1e9 / fs });
    core.band = o.band;
    core.avg_s = o.avg_s;
    if o.once.is_none() {
        core.auto = if o.peak { Auto::Peak } else { Auto::Null };
    }
    let mut fdc2 = Fdc::new(Fdc::size_for(fs));
    let (mut ya, mut yy, mut ys) = (Vec::with_capacity(n), Vec::with_capacity(n), Vec::with_capacity(n));
    let mut meter: Vec<f64> = Vec::new();
    let mut delays: Vec<(f64, f64)> = Vec::new();
    let mut last_delay = None;
    let mut pressed = false;
    let batch = 2048;
    let t0 = Instant::now();
    let mut i = 0;
    while i < n {
        let j = (i + batch).min(n);
        if let Some(t) = o.once {
            if !pressed && i as f64 / fs >= t {
                pressed = if o.peak { core.peak_now() } else { core.null_now() };
            }
        }
        // (an empty batch sets the combiner as the next one will find it, so the second filter gets the same)
        core.feed_aligned(&[], 0.0, &mut |_| {});
        if let Some(s) = &sig {
            let (ga, wt) = core.combiner_weights();
            if wt.len() != fdc2.n {
                fdc2 = Fdc::new(wt.len());
            }
            fdc2.set(ga, &wt);
            for &(a, b) in &s.ab[i..j] {
                fdc2.push(a, b, 0.0, &mut |_, _, y, _| ys.push(y));
            }
        }
        core.feed_aligned(&rec.ab[i..j], i as f64, &mut |x: &Out| {
            ya.push(x.a);
            yy.push(x.y);
        });
        if core.delay != last_delay {
            last_delay = core.delay;
            if let Some((d, sd, _)) = core.delay.filter(|x| x.1.is_finite()) {
                delays.push((d, sd));
            }
        }
        if (j as f64 / fs).floor() > (i as f64 / fs).floor() {
            if let Some((a, _, y, _)) = core.meters() {
                meter.push(y - a);
            }
        }
        i = j;
    }
    let took = t0.elapsed().as_secs_f64();
    println!("combiner of {} bins; {:.1} ms of work per second of signal", core.fdc.n, took / (n as f64 / fs) * 1e3);
    // (the median of the measurements, one every 2 s: the last one may be of the recording's ragged end)
    delays.sort_by(|a, b| a.0.total_cmp(&b.0));
    match delays.get(delays.len() / 2) {
        Some(&(d, sd)) => println!("the delay left between A and B': {:+.2} ± {:.2} µs ({d:+.2} ± {sd:.2} samples), the median of {} measurements", d / fs * 1e6, sd / fs * 1e6, delays.len()),
        None => println!("the delay left between A and B': not measurable"),
    }
    // from 6 s on (the weights have settled; after a single press, from a second after it)
    let from = (((o.once.unwrap_or(0.0) + 1.0).max(6.0)) * fs / (N as f64 / 2.0)) as usize;
    let per = (0.5 * fs / (N as f64 / 2.0)) as usize;
    let cut = |v: Vec<f64>| -> Vec<f64> { v.into_iter().skip(from).collect() };
    match &sig {
        None => {
            let (pa, py) = (cut(band_power(&ya, fs, lo, hi)), cut(band_power(&yy, fs, lo, hi)));
            let (mean, p10, med, all) = blocks(&py, &pa, per);
            meter.drain(..meter.len().min(6));
            meter.sort_by(f64::total_cmp);
            println!("heard against A in the passband: {all:+.1} dB over all; per 0.5 s: mean {mean:+.1}, median {med:+.1}, best tenth {p10:+.1} dB");
            println!("the meter's figure: median {:+.1} dB", meter.get(meter.len() / 2).copied().unwrap_or(f64::NAN));
        }
        Some(s) => {
            let sa: Vec<C32> = s.ab.iter().map(|x| x.0).collect();
            let sb: Vec<C32> = s.ab.iter().map(|x| x.1).collect();
            let na: Vec<C32> = rec.ab.iter().zip(&s.ab).map(|(m, s)| m.0 - s.0).collect();
            let nb: Vec<C32> = rec.ab.iter().zip(&s.ab).map(|(m, s)| m.1 - s.1).collect();
            let m = yy.len().min(ys.len());
            let yn: Vec<C32> = yy[..m].iter().zip(&ys[..m]).map(|(y, s)| y - s).collect();
            println!("signal to noise in the passband (dB)       over all   per 0.5 s: mean   lowest tenth   median");
            for (name, s, nn) in [("A alone", &sa[..], &na[..]), ("B alone", &sb[..], &nb[..]), ("what is heard", &ys[..m], &yn[..])] {
                let (ps, pn) = (cut(band_power(s, fs, lo, hi)), cut(band_power(nn, fs, lo, hi)));
                let (mean, p10, med, all) = blocks(&ps, &pn, per);
                println!("{name:42} {all:6.2}          {mean:6.2}      {p10:6.2}        {med:6.2}");
            }
        }
    }
    0
}
