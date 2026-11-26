//! `kdiversity check`: the chain without the window. Connects, waits for the reference and the alignment, nulls the
//! strongest carrier near the frequency given, then watches the null hold (or not) and reports, once a second, what
//! the window would show.

use crate::core::{Auto, Verdict};
use crate::dsp::{self, Cmd, Spec};
use ko_dsp::{Mode, VfoSettings};
use ko_gui::audio::Mixer;
use std::time::{Duration, Instant};

pub struct Opts {
    pub a: String,
    pub b: String,
    pub ref_hz: f64,
    pub freq_hz: f64,
    pub width_hz: f64,
    pub secs: f64,
    pub as_two: bool,
    pub auto: bool,
    /// Without the reference's drift correction (to see what it does).
    pub no_drift: bool,
    /// The passband: +-this many Hz round --freq.
    pub half_hz: f64,
    /// The averaging for Null, Peak and the meters (s).
    pub avg_s: f64,
    /// Line up once, then leave the alignment alone.
    pub no_keep: bool,
    /// No reference: the receivers' clocks taken as locked.
    pub no_ref: bool,
    /// Peak instead of null.
    pub peak: bool,
    /// Null (continuous) first, then peak (continuous) 15 s after it: as switching in the window.
    pub switch: bool,
    /// Decode what you hear in this mode, --freq the dial (USB, the decoder's passband), and print the decodes.
    pub decode: Option<crate::decode::DMode>,
    /// Decode A and B alone too and compare them with what you hear.
    pub compare: bool,
    /// Decode A + B as you hear it (Null / Peak), not through the decoders' own combiner.
    pub heard: bool,
    /// FT8's neural network level (1 or 2), and FT8's / FT4's depth (1-3).
    pub nn_level: u8,
    pub depth: u8,
}

pub fn run(o: Opts) -> i32 {
    let mixer = Mixer::new(); // (no sound card: nothing is played)
    let (tx, sh) = dsp::spawn(mixer);
    let mode = std::env::var("KDIV_MODE").ok().and_then(|m| Mode::ALL.iter().copied().find(|x| x.label().eq_ignore_ascii_case(&m))).unwrap_or(Mode::Cw);
    let mut v = VfoSettings::new(o.freq_hz, mode);
    (v.lo, v.hi) = (-o.half_hz, o.half_hz);
    crate::decode::set_nn_level(o.nn_level);
    crate::decode::set_depth(o.depth);
    if let Some(m) = o.decode {
        v.mode = Mode::Usb;
        (v.lo, v.hi) = if m == crate::decode::DMode::Wspr { (1250.0, 1750.0) } else { (100.0, 3300.0) };
        let _ = tx.send(Cmd::Decode(Some(m)));
        let _ = tx.send(Cmd::DecodeCompare(o.compare));
        let _ = tx.send(Cmd::DecodeDigi(!o.heard));
    }
    let mut last_dec = 0.0f64;
    let mut last_cmp = 0.0f64;
    let _ = tx.send(Cmd::Vfo(v));
    if o.no_drift {
        let _ = tx.send(Cmd::Drift(false));
    }
    let _ = tx.send(Cmd::Average(o.avg_s));
    if o.no_keep {
        let _ = tx.send(Cmd::KeepAligned(false));
    }
    let _ = tx.send(Cmd::Connect { a: Spec::parse(&o.a), b: Spec::parse(&o.b), ref_hz: o.ref_hz, center_hz: if o.decode.is_some() { (o.freq_hz / 1e3).round() * 1e3 + 2e3 } else { (o.freq_hz / 1e3).round() * 1e3 }, width_hz: o.width_hz, as_two: o.as_two, no_ref: o.no_ref });
    println!("kdiversity check: A {} B {} reference {:.6} MHz, null at {:.3} kHz ± {:.0} Hz", o.a, if o.b.is_empty() { "(= A)" } else { &o.b }, o.ref_hz / 1e6, o.freq_hz / 1e3, o.half_hz);
    let t0 = Instant::now();
    let mut nulled: Option<Instant> = None;
    let mut seen_log = 0usize;
    let mut rej: Vec<f64> = Vec::new();
    let mut last_print = Instant::now() - Duration::from_secs(5);
    let mut ready_since: Option<Instant> = None;
    let mut switched = false;
    while t0.elapsed().as_secs_f64() < o.secs {
        std::thread::sleep(Duration::from_millis(200));
        let st = sh.lock().unwrap().status.clone();
        for l in st.log.iter().skip(seen_log) {
            println!("  [{:5.1} s] {l}", t0.elapsed().as_secs_f64());
        }
        seen_log = st.log.len();
        if o.compare {
            let c = compared(&sh);
            let since = last_cmp;
            for p in c.periods.iter().rev().filter(|p| p.t0 > since) {
                let t = &p.tally;
                let s = p.t0.rem_euclid(86_400.0) as u64;
                println!("  compare {} {:02}:{:02}:{:02}: A {} B {} A+B {} | gained {} lost {} | vs A +{}/-{} vs B +{}/-{}", p.mode.label(), s / 3600, s / 60 % 60, s % 60, t.a, t.b, t.y, t.gained, t.lost, t.y_not_a, t.a_not_y, t.y_not_b, t.b_not_y);
                for r in p.rows.iter().filter(|r| r.class() != crate::compare::Class::All) {
                    println!("      {:?}: A {:?} B {:?} A+B {:?}  {}", r.class(), r.a, r.b, r.y, r.msg);
                }
                last_cmp = p.t0;
            }
        } else if o.decode.is_some() {
            // (a period once every decoder has finished it: with digital diversity, four decoders' lists merged)
            let l = sh.lock().unwrap().lists();
            let mut newest = last_dec;
            for sp in l.y.iter().filter(|sp| sp.utc > last_dec + 0.05 && sp.utc + sp.mode.period() <= l.done) {
                let s = sp.utc.rem_euclid(86_400.0);
                println!("  decode {:02}:{:02}:{:04.1} {} {:>4} dB {:>5.1} s {:>6.0} Hz  {}", (s / 3600.0) as u32, ((s % 3600.0) / 60.0) as u32, s % 60.0, sp.mode.label(), sp.snr, sp.dt, sp.freq_hz - sp.dial_hz, sp.msg);
                newest = newest.max(sp.utc);
            }
            last_dec = newest;
        }
        let ready = st.meters.is_some() && st.verdict.ok() && st.fs > 0.0;
        if ready && ready_since.is_none() {
            ready_since = Some(Instant::now());
        }
        // null once things have settled for 3 s (the averages full, the alignment measured)
        if nulled.is_none() && ready_since.is_some_and(|t| t.elapsed() > Duration::from_secs(3)) {
            let _ = tx.send(match (o.peak, o.auto) {
                (true, true) => Cmd::Auto(Auto::Peak),
                (true, false) => Cmd::Peak,
                (false, true) => Cmd::Auto(Auto::Null),
                (false, false) => Cmd::Null,
            });
            nulled = Some(Instant::now());
            println!("  [{:5.1} s] {}", t0.elapsed().as_secs_f64(), match (o.peak, o.auto) { (true, true) => "peak: continuous", (true, false) => "peak: set once, now left alone", (false, true) => "null: continuous", (false, false) => "null: set once, now left alone" });
        }
        if o.switch && nulled.is_some_and(|t| t.elapsed() >= Duration::from_secs(15)) && !switched {
            switched = true;
            let _ = tx.send(Cmd::Auto(Auto::Peak));
            println!("  [{:5.1} s] switched to peak: continuous", t0.elapsed().as_secs_f64());
        }
        if last_print.elapsed() >= Duration::from_secs(1) {
            last_print = Instant::now();
            let p = |k: usize| {
                let p = &st.kiwis[k].pilot;
                format!("{:?} {:.0} dBFS SNR {}", p.state, p.level_db, p.snr_now.map_or("-".into(), |s| format!("{s:.0}")))
            };
            let verdict = match &st.verdict {
                Verdict::NotNeeded => "not needed".to_string(),
                Verdict::Good(d, l) => format!("good {d:.2}° (null limit {l:.0} dB)"),
                Verdict::Marginal(d, l) => format!("marginal {d:.2}° (limit {l:.0} dB)"),
                Verdict::Bad(w) => format!("BAD: {w}"),
            };
            let m = st.meters.map_or("-".into(), |(a, b, y, c)| format!("A {a:.1} B {b:.1} out {y:.1} ({:+.1} dB) alike {:.1} %", y - a, c * 100.0));
            let w = format!("w {:+.2} dB {:+.1}°", 20.0 * st.w.norm().max(1e-12).log10(), st.w.arg().to_degrees());
            let worst = |v: &[(f64, f64)]| v.iter().map(|x| x.1).fold(f64::MIN, f64::max);
            // (the coherence's edge bands left out: the passband's edges are mostly noise)
            let inner = |v: &[(f64, f64)]| -> Vec<(f64, f64)> { if v.len() >= 3 { v[1..v.len() - 1].to_vec() } else { v.to_vec() } };
            let m = if st.profile.is_empty() || st.coh_profile.is_empty() { m } else { format!("{m} | bands: worst null {:.0} dB, limit {:.0} dB", worst(&st.profile), worst(&inner(&st.coh_profile))) };
            let m = match st.slice_gain {
                Some((g, w)) => format!("{m} | slice: out vs A {g:+.1} dB, worst 1 kHz {w:+.1} dB"),
                None => m,
            };
            let m = match st.snr {
                Some((a, b, y)) => format!("{m} | SNR A {a:.1} B {b:.1} out {y:.1} ({:+.1})", y - a.max(b)),
                None => m,
            };
            let drift = st.drift_hz.map_or("-".into(), |(_, l)| format!("{l:+.4} Hz"));
            let align = st.delay.map_or("-".into(), |(d, sd, _)| if sd.is_finite() && st.fs > 0.0 { format!("{:+.4}±{:.4} µs", d / st.fs * 1e6, sd / st.fs * 1e6) } else { "no common signal".into() });
            println!(
                "{:5.1} s | ref A {} | ref B {} | {verdict} | {m} | {w} | drift {drift} | align {align}{}",
                t0.elapsed().as_secs_f64(),
                p(0),
                if st.loopback { "(= A)".into() } else { p(1) },
                if st.paused { " | PAUSED" } else { "" }
            );
            if nulled.is_some_and(|t| t.elapsed() > Duration::from_secs(2)) {
                if let Some((a, _, y, _)) = st.meters {
                    rej.push(y - a);
                }
            }
        }
    }
    {
        let st = sh.lock().unwrap().status.clone();
        let fc = (o.freq_hz / 1e3).round() * 1e3;
        let p: Vec<String> = st.profile.iter().map(|&(f, d)| format!("{:+.2}k {d:+.0}", (f - (o.freq_hz - fc)) / 1e3)).collect();
        println!("null across the passband (kHz from the dial: dB vs A): {}", p.join(" | "));
        let c: Vec<String> = st.coh_profile.iter().map(|&(f, d)| format!("{:+.2}k {d:+.0}", (f - (o.freq_hz - fc)) / 1e3)).collect();
        println!("deepest possible (1 - coherence, worst bin of each band, dB): {}", c.join(" | "));
    }
    println!("audio blocks the decoders lost (their thread behind): {}", sh.lock().unwrap().dec_dropped);
    if let Some(d) = sh.lock().unwrap().digi {
        println!("decoders' combiner: bins combined {:.0} %, one receiver {:.0} %, blended {:.0} %; predicted gain where there's a signal {:+.1} dB", d.combined * 100.0, d.chosen * 100.0, d.blended * 100.0, d.gain_db);
    }
    // (KDIV_SPOTS=file: the decodes as JSON, {a, b, y}, for comparing with another decoder's)
    if let Some(p) = std::env::var_os("KDIV_SPOTS") {
        let l = sh.lock().unwrap().lists();
        let j = serde_json::json!({ "a": l.a, "b": l.b, "y": l.y, "done": l.done });
        let _ = std::fs::write(p, j.to_string());
    }
    if o.compare {
        let c = compared(&sh);
        // (the callsigns heard, over the compared periods)
        let mut h = crate::compare::History::default();
        h.absorb(&c);
        let k = &h.calls;
        println!(
            "callsigns heard: A {} B {} A or B {} A+B {} | only A {} only B {} only A+B {} | decodes only A {} only B {}",
            k.a.len(), k.b.len(), k.either(), k.y.len(), k.only_a(), k.only_b(), k.gained(), c.total.only_a, c.total.only_b
        );
        if c.has_c {
            println!(
                "each on its own (A or B): {} decodes, {} callsigns | combined streams alone: {} decodes, {} callsigns | combining heard {} calls A's / B's didn't, missed {} they heard",
                c.total.either, k.either(), c.total.c, k.c.len(), k.c_only(), k.either_not_c()
            );
        }
        let t = &c.total;
        println!(
            "compare total over {} periods: A {} B {} A+B {} A or B {} | gained {} lost {} | vs A +{}/-{} vs B +{}/-{} | SNR A+B vs the better: median {}",
            t.periods, t.a, t.b, t.y, t.either, t.gained, t.lost, t.y_not_a, t.a_not_y, t.y_not_b, t.b_not_y,
            c.median_gain_db().map_or("-".into(), |g| format!("{g:+.1} dB over {} messages", c.gains_db.len()))
        );
    }
    let _ = tx.send(Cmd::Disconnect);
    std::thread::sleep(Duration::from_millis(500));
    if rej.is_empty() {
        println!("result: never got as far as a null");
        return 1;
    }
    let mut r = rej.clone();
    r.sort_by(f64::total_cmp);
    println!(
        "result: out vs A after the null, over {} s: median {:.1} dB, worst {:.1} dB, best {:.1} dB",
        rej.len(),
        r[r.len() / 2],
        r[r.len() - 1],
        r[0]
    );
    0
}

/// The comparison so far (as the window makes it).
fn compared(sh: &std::sync::Arc<std::sync::Mutex<dsp::Shared>>) -> crate::compare::Comparison {
    let sh = sh.lock().unwrap();
    let l = sh.lists();
    crate::compare::compare_with(&l.y, &l.a, &l.b, l.c.as_deref(), &sh.runs, l.done)
}
