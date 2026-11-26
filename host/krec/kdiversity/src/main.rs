//! kdiversity: diversity reception with two kiwi-offload KiwiSDRs (two antennas at one place). See `core` for how it
//! works.

mod calls;
mod check;
mod combtest;
mod compare;
mod digi;
mod digitest;
mod ftaudio;
mod probe;
mod core;
// krec's decoding (FT8, FT4, WSPR live, with FT8's neural network): the same source, shared
#[path = "../../krec/src/decode.rs"]
#[allow(dead_code)]
mod decode;
mod dsp;
mod gui;
mod net;
mod pcm4;
mod uber;

fn usage() -> ! {
    eprintln!(
        "usage:\n  kdiversity                 the window\n  kdiversity --connect [A [B]]  the window, connecting at once (to these Kiwis, or the ones last used)\n  \
         kdiversity uberprobe HOST[:PORT] [KHZ] [SECS] [--mode iqNN] [--scan] [--trace]\n             \
         an UberSDR: is a carrier (the reference: 25000 kHz) there; --scan: the span's strongest carriers\n  \
         kdiversity check A [B] [--ref MHZ] [--freq KHZ] [--width KHZ] [--secs N] [--as-two] [--auto] [--no-drift] [--half KHZ] [--avg S] [--no-keep] [--no-ref] [--peak] [--decode ft8|ft4|wspr [--compare] [--heard] [--nn-level 1|2] [--depth 1|2|3]]\n             \
         the chain without the window: null near --freq, report once a second how it holds\n             \
         A, B: a Kiwi's host[:port], or uber:host[:port] for an UberSDR\n             \
         (B omitted: one Kiwi for both; --as-two: treat it as two Kiwis all the same; --auto: keep re-nulling)\n  \
         kdiversity combtest FILE --band LO_KHZ HI_KHZ [--peak] [--sig FILE2] [--avg S] [--once T]\n             \
         a KDIV_DUMP recording through the combiner: the null (or, with FILE2 the wanted signal alone, Peak's SNR) as it really came out"
    );
    std::process::exit(2)
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    match args.first().map(String::as_str) {
        None => gui::run(None),
        Some("--connect") => gui::run(Some((args.get(1).cloned(), args.get(2).cloned()))),
        Some("uberprobe") => {
            // kdiversity uberprobe HOST[:PORT] [KHZ] [SECS] [--mode iqNN] [--scan] [--trace]
            let mut pos = Vec::new();
            let (mut mode, mut scan, mut trace) = ("iq".to_string(), false, false);
            let mut i = 1;
            while i < args.len() {
                match args[i].as_str() {
                    "--mode" => {
                        mode = args.get(i + 1).cloned().unwrap_or_else(|| usage());
                        i += 1;
                    }
                    "--scan" => scan = true,
                    "--trace" => trace = true,
                    a if a.starts_with("--") => usage(),
                    a => pos.push(a.to_string()),
                }
                i += 1;
            }
            let host = pos.first().cloned().unwrap_or_else(|| usage());
            let f = pos.get(1).and_then(|v| v.parse::<f64>().ok()).unwrap_or(25_000.0) * 1e3;
            let secs = pos.get(2).and_then(|v| v.parse::<f64>().ok()).unwrap_or(10.0);
            std::process::exit(probe::uber(&host, f, secs, &mode, scan, trace));
        }
        Some("combtest") => {
            // kdiversity combtest FILE --band LO_KHZ HI_KHZ [--peak] [--sig FILE2] [--avg S] [--once T]
            let Some(path) = args.get(1).cloned() else { usage() };
            let mut o = combtest::Opts { path, sig: None, band: (0.0, 0.0), peak: false, avg_s: 0.5, once: None };
            let mut i = 2;
            while i < args.len() {
                let num = |i: usize| args.get(i).and_then(|v| v.parse::<f64>().ok()).unwrap_or_else(|| usage());
                match args[i].as_str() {
                    "--band" => { o.band = (num(i + 1) * 1e3, num(i + 2) * 1e3); i += 2; }
                    "--sig" => { o.sig = Some(args.get(i + 1).cloned().unwrap_or_else(|| usage())); i += 1; }
                    "--avg" => { o.avg_s = num(i + 1); i += 1; }
                    "--once" => { o.once = Some(num(i + 1)); i += 1; }
                    "--peak" => o.peak = true,
                    _ => usage(),
                }
                i += 1;
            }
            if o.band.1 <= o.band.0 {
                usage();
            }
            std::process::exit(combtest::run(&o));
        }
        Some("digitest") => {
            let Some(path) = args.get(1) else { usage() };
            let mode = match args.get(2).map(|s| s.to_ascii_lowercase()).as_deref() {
                Some("ft4") => decode::DMode::Ft4,
                Some("wspr") => decode::DMode::Wspr,
                _ => decode::DMode::Ft8,
            };
            std::process::exit(digitest::run(path, mode, &digitest::default_variants(mode)));
        }
        Some("check") => {
            let mut pos = Vec::new();
            let mut o = check::Opts { a: String::new(), b: String::new(), ref_hz: 25e6, freq_hz: 7_150_000.0, width_hz: 96e3, secs: 60.0, as_two: false, auto: false, no_drift: false, half_hz: 250.0, avg_s: 0.5, no_keep: false, no_ref: false, peak: false, switch: false, decode: None, compare: false, heard: false, nn_level: 1, depth: 3 };
            let mut i = 1;
            while i < args.len() {
                let num = |i: usize| args.get(i + 1).and_then(|v| v.parse::<f64>().ok()).unwrap_or_else(|| usage());
                match args[i].as_str() {
                    "--ref" => { o.ref_hz = num(i) * 1e6; i += 1; }
                    "--freq" => { o.freq_hz = num(i) * 1e3; i += 1; }
                    "--width" => { o.width_hz = num(i) * 1e3; i += 1; }
                    "--secs" => { o.secs = num(i); i += 1; }
                    "--as-two" => o.as_two = true,
                    "--auto" => o.auto = true,
                    "--no-drift" => o.no_drift = true,
                    "--no-keep" => o.no_keep = true,
                    "--no-ref" => o.no_ref = true,
                    "--peak" => o.peak = true,
                    "--switch" => o.switch = true,
                    "--compare" => o.compare = true,
                    "--heard" => o.heard = true,
                    "--depth" => {
                        o.depth = num(i) as u8;
                        i += 1;
                    }
                    "--nn-level" => {
                        o.nn_level = num(i) as u8;
                        i += 1;
                    }
                    "--decode" => {
                        o.decode = Some(match args.get(i + 1).map(|s| s.to_ascii_lowercase()).as_deref() {
                            Some("ft8") => decode::DMode::Ft8,
                            Some("ft4") => decode::DMode::Ft4,
                            Some("wspr") => decode::DMode::Wspr,
                            _ => usage(),
                        });
                        i += 1;
                    }
                    "--avg" => {
                        o.avg_s = num(i);
                        i += 1;
                    }
                    "--half" => {
                        o.half_hz = num(i) * 1e3;
                        i += 1;
                    }
                    a if a.starts_with("--") => usage(),
                    a => pos.push(a.to_string()),
                }
                i += 1;
            }
            if pos.is_empty() || pos.len() > 2 {
                usage();
            }
            o.a = pos[0].clone();
            o.b = pos.get(1).cloned().unwrap_or_default();
            std::process::exit(check::run(o));
        }
        _ => usage(),
    }
}
