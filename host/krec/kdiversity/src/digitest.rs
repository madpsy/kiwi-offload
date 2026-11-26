//! `kdiversity digitest FILE`: a recording of A and B' (KDIV_DUMP) decoded again and again: A alone, B alone, and
//! A + B through the decoders' combiner set different ways, each compared with A and B, so changes to the combiner
//! are judged on the same signals.

use crate::compare;
use crate::decode::{self, DMode, LdIn};
use crate::digi::{DigiComb, Policy, Tuning};
use ko_dsp::Engine;
use rustfft::num_complex::Complex;
use std::time::{Duration, Instant};

type C32 = Complex<f32>;

pub fn run(path: &str, mode: DMode, variants: &[(String, Option<Tuning>)]) -> i32 {
    let raw = match std::fs::read(path) {
        Ok(r) => r,
        Err(e) => {
            eprintln!("{path}: {e}");
            return 1;
        }
    };
    let nl = raw.iter().position(|&c| c == b'\n').unwrap_or(0);
    let head = String::from_utf8_lossy(&raw[..nl]).to_string();
    let get = |k: &str| head.split_whitespace().find_map(|w| w.strip_prefix(k)).and_then(|v| v.parse::<f64>().ok()).unwrap_or(0.0);
    let (fs, fc, dial) = (get("fs="), get("fc="), get("dial="));
    let body = &raw[nl + 1..];
    let n = body.len() / 24;
    let f32at = |o: usize| f32::from_le_bytes(body[o..o + 4].try_into().unwrap());
    let a: Vec<C32> = (0..n).map(|i| C32::new(f32at(i * 24), f32at(i * 24 + 4))).collect();
    let b: Vec<C32> = (0..n).map(|i| C32::new(f32at(i * 24 + 8), f32at(i * 24 + 12))).collect();
    let u: Vec<f64> = (0..n).map(|i| f64::from_le_bytes(body[i * 24 + 16..i * 24 + 24].try_into().unwrap())).collect();
    println!("{path}: {n} samples ({:.0} s) at {fs} S/s, centre {fc} Hz, dial {dial} Hz ({})", n as f64 / fs, mode.label());
    // every variant's stream: A, B, then each variant's A + B (with its UTC per sample)
    let mut streams: Vec<(String, Vec<C32>, Vec<f64>)> = vec![("A".into(), a.clone(), u.clone()), ("B".into(), b.clone(), u.clone())];
    let (lo, hi) = if mode == DMode::Wspr { (1250.0, 1750.0) } else { (100.0, 3300.0) };
    for (name, t) in variants {
        let Some(t) = t else { continue };
        let mut c = DigiComb::new(fs, dial - fc + lo, dial - fc + hi, *t);
        let (mut y, mut yu) = (Vec::with_capacity(n), Vec::with_capacity(n));
        for i in 0..n {
            c.push(a[i], b[i], i as f64, &mut |v, t| {
                if t.is_finite() {
                    y.push(v);
                    yu.push(u[t as usize]);
                }
            });
        }
        println!("  {name}: {:?} (last frame)", c.stats);
        // ("list|name": decoded into the list "list": two streams merged)
        let list = name.split('|').next().unwrap_or(name).to_string();
        streams.push((list, y, yu));
    }
    // decode them all (one live decoder, a band each; KDIV_NN_LEVEL=2 for the network's level 2)
    if let Some(l) = std::env::var("KDIV_NN_LEVEL").ok().and_then(|v| v.parse::<u8>().ok()) {
        decode::set_nn_level(l);
    }
    // (KDIV_DEPTH: FT8's depth, default deep as the window's)
    decode::set_depth(std::env::var("KDIV_DEPTH").ok().and_then(|v| v.parse::<u8>().ok()).unwrap_or(3));
    let (ld, spots) = decode::spawn_live_decoder();
    let to16 = |x: C32| [(x.re * 32768.0).clamp(-32768.0, 32767.0) as i16, (x.im * 32768.0).clamp(-32768.0, 32767.0) as i16];
    // A and B through ubersdr-skimmer's audio front end too (its own level), as bands after the rest
    let skim: Vec<(String, &Vec<C32>)> = vec![("A, skimmer's audio".into(), &a), ("B, skimmer's audio".into(), &b)];
    for (j, (name, x)) in skim.iter().enumerate() {
        let band = streams.len() + j;
        let mut fa = crate::ftaudio::FtAudio::new(fs, dial - fc, if mode == DMode::Wspr { 2400.0 } else { 3200.0 });
        let _ = ld.send(LdIn::Start { band, name: name.clone(), fs, utc0: u[0], dials: vec![(mode, dial)] });
        for ch in x.chunks(4800) {
            let mut out = Vec::new();
            if let Some(t_in) = fa.push(ch, &mut out) {
                let _ = ld.send(LdIn::Audio12 { band, k: 0, t_in, audio: out });
            }
        }
    }
    for (band, (name, y, yu)) in streams.iter().enumerate() {
        let mut e = Engine::new();
        e.set_input(fs, fc);
        e.set_vfo(1, &decode::dial_vfo(mode, dial));
        let _ = ld.send(LdIn::Start { band, name: name.clone(), fs, utc0: yu[0], dials: vec![(mode, dial)] });
        // (each decoder's level held as kdiversity holds it; KDIV_NO_LEVEL: krec's fixed gain alone)
        let mut lvl = crate::digi::Leveller::default();
        let level = std::env::var_os("KDIV_NO_LEVEL").is_none();
        for ch in y.chunks(4800) {
            let g = if level { lvl.gain } else { 1.0 };
            let pcm: Vec<[i16; 2]> = ch.iter().map(|&x| to16(x * g)).collect();
            e.push(&pcm);
            for blk in e.take_audio() {
                lvl.update(&blk.pcm, blk.pcm.len() as f64 / blk.channels.max(1) as f64 / ko_dsp::out_rate());
                let _ = ld.send(LdIn::Audio { band, k: 0, t_in: blk.t_in, pcm: blk.pcm, ch: blk.channels });
            }
            let _ = e.take_rows();
        }
    }
    // wait for the decodes to stop coming
    let mut last = (0usize, Instant::now());
    loop {
        std::thread::sleep(Duration::from_millis(500));
        let c: usize = spots.lock().unwrap().values().map(|b| b.spots.len()).sum();
        if c != last.0 {
            last = (c, Instant::now());
        } else if last.1.elapsed() > Duration::from_secs(4) {
            break;
        }
    }
    let m = spots.lock().unwrap().clone();
    let sp = |k: &str| m.get(k).map(|b| b.spots.clone()).unwrap_or_default();
    let (sa, sb) = (sp("A"), sp("B"));
    let run = compare::Run { from: u[0] + 1.0, to: *u.last().unwrap() - 1.0, mode, dial };
    let done = *u.last().unwrap();
    let nets = decode::networks();
    println!("FT8 neural network: {}", match &nets.ft8 { Some(Ok(())) => format!("on ({})", nets.library.as_ref().map_or("system".into(), |p| p.display().to_string())), Some(Err(e)) => format!("OFF: {e}"), None => "not loaded".into() });
    let base = compare::compare(&[], &sa, &sb, &[run], done);
    println!("cycles {} | A {} | B {} | A or B {}", base.total.periods, base.total.a, base.total.b, base.total.either);
    {
        let mut h = compare::History::default();
        h.absorb(&base);
        println!("callsigns | A {} | B {} | A or B {} (only A {}, only B {})", h.calls.a.len(), h.calls.b.len(), h.calls.either(), h.calls.only_a(), h.calls.only_b());
    }
    for name in ["A, skimmer's audio", "B, skimmer's audio"] {
        let c = compare::compare(&sp(name), &sa, &sb, &[run], done);
        let t = &c.total;
        println!("{name:>28}: {:>4} decodes | vs A (krec's audio) +{}/-{} | vs B +{}/-{}", t.y, t.y_not_a, t.a_not_y, t.y_not_b, t.b_not_y);
    }
    let mut shown: Vec<String> = Vec::new();
    for (name, _) in variants {
        let name = name.split('|').next().unwrap_or(name).to_string();
        if shown.contains(&name) {
            continue;
        }
        shown.push(name.clone());
        let y = sp(&name);
        let c = compare::compare_with(&y, &sa, &sb, Some(&y), &[run], done);
        // the callsigns: this stream's against A's and B's own decodes'
        let mut h = compare::History::default();
        h.absorb(&c);
        let k = &h.calls;
        println!(
            "{:>28}  callsigns {} vs A or B {} ({:+}): missing {} of A's / B's, {} new | decodes {} vs {} ({:+}), missing {}",
            "",
            k.c.len(),
            k.either(),
            k.c.len() as i64 - k.either() as i64,
            k.either_not_c(),
            k.c_only(),
            c.total.c,
            c.total.either,
            c.total.c as i64 - c.total.either as i64,
            c.total.either_not_c
        );
        let t = &c.total;
        let best = t.a.max(t.b) as i64;
        println!(
            "{name:>28}: {:>4} decodes ({:+} on the better, {:+} on A or B) | gained {} lost {} | vs A +{}/-{} vs B +{}/-{} | SNR {}",
            t.y,
            t.y as i64 - best,
            t.y as i64 - t.either as i64,
            t.gained,
            t.lost,
            t.y_not_a,
            t.a_not_y,
            t.y_not_b,
            t.b_not_y,
            c.median_gain_db().map_or("-".into(), |g| format!("{g:+.1} dB"))
        );
    }
    // (the decoder's thread ends with its channel, before the process does)
    drop(ld);
    std::thread::sleep(Duration::from_millis(300));
    0
}

/// The variants tried by default: the mode's own tuning, then each policy, finer and coarser, slower and faster.
pub fn default_variants(mode: DMode) -> Vec<(String, Option<Tuning>)> {
    let t = Tuning::for_mode(mode);
    let mut v: Vec<(String, Option<Tuning>)> = vec![("A through the chain".into(), Some(Tuning { policy: Policy::PassA, ..t }))];
    if std::env::var("KDIV_FOUR").is_ok() {
        // A, B and both combined streams decoded, all four merged
        for (k, tt) in [Tuning { policy: Policy::PassA, ..t }, Tuning { policy: Policy::RefB, cap: 0.0, ..t }, Tuning { policy: Policy::RefA, ..t }, Tuning { policy: Policy::RefB, ..t }].into_iter().enumerate() {
            v.push((format!("A + B (all four)|{k}"), Some(tt)));
        }
    }
    let sg = Tuning { policy: Policy::Single, cap: 4.0, b_only: 4.0, ..t };
    v.push(("single (as before)".into(), Some(sg)));
    v.push(("single, avg 3 s".into(), Some(Tuning { tau_s: 3.0, ..sg })));
    v.push(("single, avg 6 s".into(), Some(Tuning { tau_s: 6.0, ..sg })));
    v.push(("single, avg 3 s, trust low".into(), Some(Tuning { tau_s: 3.0, coh_lo: 0.01, coh_span: 0.05, snr_lo: 0.1, quiet: 0.1, ..sg })));
    v.push(("single, avg 6 s, trust low".into(), Some(Tuning { tau_s: 6.0, coh_lo: 0.005, coh_span: 0.03, snr_lo: 0.05, quiet: 0.05, ..sg })));
    v.push(("single, avg 6 s, trust low, smooth 8".into(), Some(Tuning { tau_s: 6.0, coh_lo: 0.005, coh_span: 0.03, snr_lo: 0.05, quiet: 0.05, smooth: 8, ..sg })));
    v
}
