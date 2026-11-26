//! `kdiversity uberprobe`: open a 12 kHz I/Q channel on an UberSDR at a frequency and say whether a carrier is
//! there (the reference): its offset, level and SNR, and how the stream's timing held up.

use crate::uber::{self, Item};
use rustfft::num_complex::Complex64 as C64;
use rustfft::FftPlanner;
use std::time::{Duration, Instant};

/// `mode`: the I/Q mode (iq, iq48 ... iq384); `scan`: list the span's strongest carriers too; `trace`: print every
/// packet whose timestamp strays from the sample count.
pub fn uber(host: &str, f_hz: f64, secs: f64, mode: &str, scan: bool, trace: bool) -> i32 {
    let mut last: Option<(u64, u64)> = None; // (ts, frames)
    let (h, port) = uber::split_host(host);
    let uuid = uber::uuid4();
    let adm = match uber::admit(&h, port, &uuid, "") {
        Ok(a) => a,
        Err(e) => {
            eprintln!("{h}:{port}: {e}");
            return 1;
        }
    };
    println!(
        "{h}:{port}: allowed (bypassed {}, wide I/Q {:?}, {} VFOs, client {}); {mode}, PCM v4 decoder: {}",
        adm.bypassed,
        adm.allowed_iq_modes.clone().unwrap_or_default(),
        adm.vfos.unwrap_or(1),
        adm.client_ip,
        crate::pcm4::simd_name()
    );
    let mut ch = match uber::Channel::open(&h, port, &uuid, "", mode, f_hz.round() as u64, 0) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("{h}:{port}: {e}");
            return 1;
        }
    };
    let mut agc_off_at = Some(Instant::now() + Duration::from_secs(2)); // (level for 2 s, then freeze: as the receiver does)
    let mut iq: Vec<C64> = Vec::new();
    let mut placer = uber::Placer::default();
    let (mut rate, mut packets, mut q) = (0u32, 0u64, (f32::NAN, f32::NAN));
    let mut texts = Vec::new();
    let t0 = Instant::now();
    while t0.elapsed() < Duration::from_secs_f64(secs) {
        if agc_off_at.is_some_and(|t| Instant::now() >= t) {
            agc_off_at = None;
            let _ = ch.agc(false);
        }
        match ch.next() {
            Ok(Some(Item::Packet(hd, s))) => {
                rate = hd.sample_rate;
                packets += 1;
                q = (hd.baseband_power, hd.noise);
                let frames = (s.len() / 2) as u64;
                if trace {
                    if let Some((lt, lf)) = last {
                        let expect = lt as f64 + lf as f64 * 1e9 / rate as f64;
                        let off = (hd.timestamp_ns as f64 - expect) * rate as f64 / 1e9;
                        if off.abs() > 0.5 && off.abs() < 1e6 {
                            println!("  packet {packets}: {frames} frames (prev {lf}), timestamp {:+.2} samples from the count (silent {}, escape {})", off, hd.silent, hd.escape);
                        }
                    }
                    last = Some((hd.timestamp_ns, frames));
                }
                let (at, _) = placer.place(hd.timestamp_ns, frames, rate as f64);
                if (at as usize) > iq.len() {
                    iq.resize(at as usize, C64::new(0.0, 0.0));
                }
                iq.truncate(at as usize);
                iq.extend(s.chunks_exact(2).map(|p| C64::new(p[0] as f64 / 32768.0, p[1] as f64 / 32768.0)));
            }
            Ok(Some(Item::Text(v))) => {
                if texts.len() < 4 {
                    texts.push(v.to_string());
                }
            }
            Ok(None) => {}
            Err(e) => {
                eprintln!("{h}:{port}: {e}");
                return 1;
            }
        }
    }
    ch.close();
    for t in &texts {
        println!("  text: {}", &t[..t.len().min(200)]);
    }
    let fs = rate as f64;
    println!("  {packets} packets, {} I/Q frames at {rate} S/s ({:.1} s); gaps {} ({} samples missing), re-anchors {}; header power {:.1} dBFS, noise {:.1} dBFS (SNR {:.1} dB)",
        iq.len(), iq.len() as f64 / fs.max(1.0), placer.gaps, placer.missing, placer.reanchors, q.0, q.1, q.0 - q.1);
    if fs <= 0.0 || iq.len() < 4096 {
        println!("  not enough data");
        return 1;
    }
    // the spectrum: Hann, 50 % overlap, ~0.7 Hz bins
    let n = 1usize << ((fs * 1.5).log2().floor() as u32);
    let win: Vec<f64> = (0..n).map(|i| 0.5 - 0.5 * (std::f64::consts::TAU * i as f64 / n as f64).cos()).collect();
    let fft = FftPlanner::<f64>::new().plan_fft_forward(n);
    let mut p = vec![0.0; n];
    let mut segs = 0;
    let mut st = 0;
    while st + n <= iq.len() {
        let mut x: Vec<C64> = (0..n).map(|i| iq[st + i] * win[i]).collect();
        fft.process(&mut x);
        for i in 0..n {
            p[i] += x[i].norm_sqr();
        }
        segs += 1;
        st += n / 2;
    }
    let wsum = n as f64 * 0.5;
    for v in p.iter_mut() {
        *v /= segs as f64 * wsum * wsum;
    }
    let df = fs / n as f64;
    if scan {
        // the strongest carriers across the span (local maxima, 2 kHz apart at least)
        let half = (0.45 * n as f64) as i64 / 2;
        let at = |k: i64| p[k.rem_euclid(n as i64) as usize];
        let mut pk: Vec<(i64, f64)> = (-half..half).filter(|&k| at(k) > at(k - 1) && at(k) >= at(k + 1)).map(|k| (k, at(k))).collect();
        pk.sort_by(|a, b| b.1.total_cmp(&a.1));
        let mut chosen: Vec<(i64, f64)> = Vec::new();
        for (k, v) in pk {
            if chosen.iter().all(|&(j, _)| ((k - j) as f64 * df).abs() > 2000.0) {
                chosen.push((k, v));
            }
            if chosen.len() == 8 {
                break;
            }
        }
        for (k, v) in chosen {
            println!("  carrier {:.3} kHz  {:.1} dBFS", (f_hz + k as f64 * df) / 1e3, 10.0 * v.max(1e-30).log10());
        }
    }
    let kmax = (600.0 / df) as i64;
    let at = |k: i64| p[k.rem_euclid(n as i64) as usize];
    let (bk, best) = (-kmax..=kmax).map(|k| (k, at(k))).fold((0, 0.0), |a, b| if b.1 > a.1 { b } else { a });
    let mut around: Vec<f64> = (-((5000.0 / df) as i64)..=((5000.0 / df) as i64)).map(at).collect();
    around.sort_by(f64::total_cmp);
    let noise = around[around.len() / 2];
    let (l, m, r) = (at(bk - 1).ln(), at(bk).ln(), at(bk + 1).ln());
    let fr = 0.5 * (l - r) / (l - 2.0 * m + r);
    let db = |x: f64| 10.0 * x.max(1e-30).log10();
    let snr = db(best / (noise / std::f64::consts::LN_2)) + db(1.5 * df);
    println!(
        "  strongest within ±600 Hz of {:.6} MHz: {:+.3} Hz, {:.1} dBFS, SNR {:.1} dB in 1 Hz -> {}",
        f_hz / 1e6,
        (bk as f64 + fr) * df,
        db(best),
        snr,
        if snr >= 40.0 { "good reference" } else if snr >= 30.0 { "usable" } else { "NOT usable as the reference" }
    );
    0
}
