//! krec: record amateur bands from a kiwi-offload KiwiSDR as I/Q WAV files, and play them back through kweb's own
//! demodulators. With no arguments it opens the GUI; the subcommands do the same headless:
//!
//!   krec configs                       the configurations saved in the GUI
//!   krec plan   [--config NAME|FILE] [--region 1|2|3] [--ten off|cw|ssb|lower] [--bands "20 m,40 m"] [--bits 12]
//!               [--band-bits "20 m=10"] [--cap 90]
//!   krec record [--config NAME|FILE] [--kiwi HOST] [--port 9073] [--dir DIR] [--secs N] [--split MIN]
//!               [--format kiq|wav] [--min-free-gb G] [--min-free-pct P] [--keep-standing] (+ the plan options)
//!   krec schedule [--list]             run the schedules saved in the GUI, headless (--list: show them)
//!   krec decode FILE... | --dir DIR [--again]   FT8, FT4 and WSPR in recordings, on every dial in each
//!   krec play   FILE [--freq HZ] [--mode usb|lsb|cw|am|amn|sam|sau|sal|sas|nfm|iq] [--secs N] [--out audio.wav] [--cw]
//!               (--cw: the CW decoder on the audio, its text printed)
//!
//! With --config, the saved configuration is the starting point (the Kiwi, folder, bands, bit depths, format,
//! limits) and any other option overrides it. `krec record` stops cleanly (every file closed) on Ctrl-C, SIGTERM
//! (systemctl stop) or SIGHUP; a second one quits at once.

// Windows: a GUI program (no console window when it is started from the Start menu or a shortcut); the commands
// attach to the console they were started from, so `krec record` still prints in Command Prompt or PowerShell
#![cfg_attr(windows, windows_subsystem = "windows")]

mod audio;
mod config;
mod decode;
mod gui;
mod library;
mod live;
mod player;
mod recorder;
mod schedule;
use ko_gui::spectrum;
mod timefmt;

use ko_plan::{band_plan, plan, Band, Limits, Problem, Region, SixMetres, TenMetres};
use std::collections::HashMap;
use std::path::PathBuf;
use std::time::Duration;

fn usage() -> ! {
    eprintln!(
        "usage:\n  krec                       the GUI\n  krec FILE                  the GUI, playing a recording\n  krec --start               the GUI, the Record tab's session started at once\n  krec configs               the configurations saved in the GUI\n  \
         krec plan   [--config NAME|FILE] [options]   what a set of bands costs, and whether the Kiwi takes it\n  \
         krec record [--config NAME|FILE] [--kiwi HOST] [--dir DIR] [--secs N] [--split MIN] [--format kiq|wav]\n              \
         [--min-free-gb G] [--min-free-pct P] [--keep-standing] [options]\n  \
         krec schedule [--list]     run the schedules saved in the GUI (--list: show them)\n  \
         krec decode FILE... | --dir DIR [--again]   FT8, FT4 and WSPR in recordings (spots kept beside each)\n  \
         krec play   FILE [--freq HZ] [--mode MODE] [--secs N] [--out audio.wav] [--cw]\n\
         options: --region 1|2|3  --ten off|cw|ssb|lower  --six off|cw|500  --bands \"20 m,40 m\"  --bits N  --band-bits \"20 m=10,40 m=8\"\n\
                  --cap MBITS  --board kiwisdr|flydog|web888\n\
         With --config, the saved configuration is the starting point and other options override it. plan and record ask\n\
         the Kiwi (--kiwi or the configuration's) for its board and limits; --board plans offline with a KiwiSDR's or a\n\
         FlyDog's (without either: a KiwiSDR's)."
    );
    std::process::exit(2)
}

/// Everything a recording needs: a saved configuration (if --config), then the options on top.
struct Setup {
    host: String,
    port: u16,
    dir: PathBuf,
    bands: Vec<Band>,
    limits: Limits,
    split: u32,
    keep_standing: bool,
    min_free_gb: f64,
    min_free_pct: f64,
    format: ko_wav::Format,
    from: Option<String>,
}
fn setup(o: &HashMap<String, String>) -> Result<Setup, String> {
    let mut st = match o.get("config") {
        Some(c) => {
            let (name, pr) = config::find(c)?;
            Setup {
                host: pr.host,
                port: pr.port,
                dir: PathBuf::from(pr.dir),
                bands: pr.bands,
                limits: Limits { user_cap_bps: pr.cap_mbps * 1e6, ..Limits::default() },
                split: pr.split_minutes,
                keep_standing: pr.keep_standing,
                min_free_gb: pr.min_free_gb,
                min_free_pct: pr.min_free_pct,
                format: pr.format,
                from: Some(name),
            }
        }
        None => Setup {
            host: String::new(),
            port: ko_proto::DEFAULT_PORT,
            dir: PathBuf::from("."),
            bands: band_plan(Region::R1, TenMetres::CwDigital, SixMetres::Off),
            limits: Limits::default(),
            split: 0,
            keep_standing: false,
            min_free_gb: 10.0,
            min_free_pct: 5.0,
            format: ko_wav::Format::Kiq,
            from: None,
        },
    };
    if st.from.is_none() || o.contains_key("region") || o.contains_key("ten") || o.contains_key("six") {
        st.bands = bands_from(o).0; // (a band plan, with --bands / --bits / --band-bits applied)
    } else {
        apply_band_options(o, &mut st.bands);
    }
    if let Some(h) = o.get("kiwi") {
        st.host = h.clone();
    }
    if let Some(p) = o.get("port").and_then(|p| p.parse().ok()) {
        st.port = p;
    }
    if let Some(d) = o.get("dir") {
        st.dir = PathBuf::from(d);
    }
    if let Some(b) = o.get("board") {
        st.limits = Limits { user_cap_bps: st.limits.user_cap_bps, ..Limits::for_board(board_named(b)?) };
    }
    if let Some(c) = o.get("cap").and_then(|c| c.parse::<f64>().ok()) {
        st.limits.user_cap_bps = c * 1e6;
    }
    if let Some(v) = o.get("split").and_then(|s| s.parse().ok()) {
        st.split = v;
    }
    if o.contains_key("keep-standing") {
        st.keep_standing = true;
    }
    if let Some(v) = o.get("min-free-gb").and_then(|s| s.parse().ok()) {
        st.min_free_gb = v;
    }
    if let Some(v) = o.get("min-free-pct").and_then(|s| s.parse().ok()) {
        st.min_free_pct = v;
    }
    if let Some(f) = o.get("format") {
        st.format = if f.eq_ignore_ascii_case("wav") { ko_wav::Format::Wav } else { ko_wav::Format::Kiq };
    }
    Ok(st)
}

fn board_named(b: &str) -> Result<ko_proto::Board, String> {
    match b.to_ascii_lowercase().as_str() {
        "kiwisdr" | "kiwi" | "beaglebone" => Ok(ko_proto::Board::KIWISDR),
        "flydog" | "rpi" => Ok(ko_proto::Board::FLYDOG),
        "web888" | "web-888" => Ok(ko_proto::Board::WEB888),
        _ => Err(format!("--board {b}: kiwisdr, flydog or web888")),
    }
}

/// The Kiwi's own board and limits (its kbridge's info), unless --board asked for a board's usual ones offline.
fn ask_the_kiwi(st: &mut Setup, o: &HashMap<String, String>) {
    if st.host.trim().is_empty() || o.contains_key("board") {
        return;
    }
    let host = st.host.trim();
    match ko_proto::probe(host, st.port, Duration::from_secs(3)) {
        Ok(i) => {
            st.limits = Limits::from_info(&i, st.limits.user_cap_bps);
            let b = st.limits.board;
            eprintln!(
                "krec: {host}:{} is a {}: ADC {:.4} MHz, 0–{:.1} MHz, R up to {} / {}, {} DDCs ({} for a PC)",
                st.port,
                b.name(),
                b.adc_hz / 1e6,
                b.max_center_hz() / 1e6,
                b.narrow_max_r,
                b.max_r,
                st.limits.ddcs,
                st.limits.host_ddcs
            );
        }
        Err(e) => eprintln!("krec: {host}:{}: {e}: planned with a {}'s usual limits", st.port, st.limits.board.name()),
    }
}

fn opts(args: &[String]) -> HashMap<String, String> {
    let mut m = HashMap::new();
    let mut i = 0;
    while i < args.len() {
        if let Some(k) = args[i].strip_prefix("--") {
            let v = if i + 1 < args.len() && !args[i + 1].starts_with("--") {
                i += 1;
                args[i].clone()
            } else {
                "1".into()
            };
            m.insert(k.to_string(), v);
        } else {
            m.insert("_".into(), args[i].clone());
        }
        i += 1;
    }
    m
}

fn bands_from(o: &HashMap<String, String>) -> (Vec<Band>, Limits) {
    let region = match o.get("region").map(String::as_str) {
        Some("2") => Region::R2,
        Some("3") => Region::R3,
        _ => Region::R1,
    };
    let ten = match o.get("ten").map(String::as_str) {
        Some("off") => TenMetres::Off,
        Some("ssb") => TenMetres::CwDigitalSsb,
        Some("lower") => TenMetres::Lower860,
        _ => TenMetres::CwDigital,
    };
    let six = match o.get("six").map(String::as_str) {
        Some("cw") => SixMetres::CwDigital,
        Some("500") | Some("lower") => SixMetres::Lower500,
        _ => SixMetres::Off,
    };
    let mut bands = band_plan(region, ten, six);
    apply_band_options(o, &mut bands);
    let mut lim = Limits::default();
    if let Some(cap) = o.get("cap").and_then(|c| c.parse::<f64>().ok()) {
        lim.user_cap_bps = cap * 1e6;
    }
    (bands, lim)
}

/// --bands, --bits, --band-bits on a band list.
fn apply_band_options(o: &HashMap<String, String>, bands: &mut [Band]) {
    let norm = |s: &str| s.to_ascii_lowercase().replace(' ', "");
    if let Some(sel) = o.get("bands") {
        let want: Vec<String> = sel.split(',').map(norm).collect();
        for b in bands.iter_mut() {
            b.enabled = want.iter().any(|w| norm(&b.name).starts_with(w.as_str()));
        }
    }
    if let Some(bits) = o.get("bits").and_then(|b| b.parse().ok()) {
        bands.iter_mut().for_each(|b| b.bits = bits);
    }
    if let Some(bb) = o.get("band-bits") {
        for e in bb.split(',') {
            if let Some((n, v)) = e.split_once('=') {
                if let (Some(b), Ok(v)) = (bands.iter_mut().find(|b| norm(&b.name) == norm(n)), v.trim().parse()) {
                    b.bits = v;
                }
            }
        }
    }
}

fn print_plan(bands: &[Band], lim: &Limits) -> bool {
    let p = plan(bands, lim);
    println!("{:<14} {:>9} {:>9} {:>5} {:>9} {:>4} {:>8} {:>5} {:>6}", "band", "from kHz", "to kHz", "R", "kS/s", "bits", "Mbit/s", "link", "DDC");
    for s in &p.slices {
        let b = &bands[s.band];
        println!(
            "{:<14} {:>9.1} {:>9.1} {:>5} {:>9.1} {:>4} {:>8.2} {:>5} {:>6}",
            b.name,
            b.lo_hz / 1e3,
            b.hi_hz / 1e3,
            s.r,
            s.fs / 1e3,
            b.bits,
            s.bps / 1e6,
            if s.lanes { "lanes" } else { "SPI" },
            s.ddc
        );
    }
    let lanes = if lim.lanes_available {
        format!("lanes {:.1} of {:.0}", p.lanes_bps / 1e6, lim.lanes_bps / 1e6)
    } else {
        "no lanes".into()
    };
    println!(
        "SPI {:.1} of {:.0} Mbit/s (incl. {:.1} for the full-band waterfall), {lanes}, total {:.1} (kbridge's limit {:.0}, yours {:.0})",
        p.spi_bps / 1e6,
        lim.spi_bps / 1e6,
        lim.snap_bps / 1e6,
        p.total_bps / 1e6,
        lim.total_bps / 1e6,
        lim.user_cap_bps / 1e6
    );
    println!(
        "{} DDCs, shared filter {}, disk as KIQ {:.1} MB/s ({:.0} GB/hour)",
        p.slices.len(),
        if p.fir_ok { "on time" } else { "LATE" },
        p.disk_bytes_per_s(bands, true) / 1e6,
        p.disk_bytes_per_s(bands, true) * 3600.0 / 1e9
    );
    for x in &p.problems {
        match x {
            Problem::Refused(s) => println!("REFUSED: {s}"),
            Problem::Warning(s) => println!("note: {s}"),
        }
    }
    p.fits()
}

/// Windows: a command's output goes to the console it was started from (a GUI program has none of its own).
#[cfg(windows)]
fn attach_console() {
    extern "system" {
        fn AttachConsole(process: u32) -> i32;
    }
    const ATTACH_PARENT_PROCESS: u32 = u32::MAX;
    unsafe {
        AttachConsole(ATTACH_PARENT_PROCESS);
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    ko_dsp::set_narrow_cw(true); // (kweb's stage 3: a CW filter as narrow as it is set)
    #[cfg(windows)]
    if !args.is_empty() {
        attach_console();
        println!();
    }
    let Some(cmd) = args.first() else {
        gui::run(None, false);
        return;
    };
    if args.len() == 1 && cmd == "--start" {
        gui::run(None, true);
        return;
    }
    // krec FILE: the window, with that recording open in Play
    let as_file = PathBuf::from(cmd);
    if args.len() == 1 && as_file.is_file() && ko_wav::is_recording(&as_file) {
        gui::run(Some(as_file), false);
        return;
    }
    let o = opts(&args[1..]);
    match cmd.as_str() {
        "configs" => {
            let names = config::config_names();
            println!("saved configurations ({}):", config::configs_dir().display());
            if names.is_empty() {
                println!("  none (save one on the GUI's Record tab)");
            }
            for n in names {
                match config::find(&n) {
                    Ok((_, pr)) => {
                        let on = pr.bands.iter().filter(|b| b.enabled).count();
                        let rec = pr.bands.iter().filter(|b| b.enabled && b.record).count();
                        println!("  {n:<24} {}:{}  {on} bands on, {rec} recorded, {:?}, into {}", pr.host, pr.port, pr.format, pr.dir);
                    }
                    Err(e) => println!("  {n:<24} ({e})"),
                }
            }
        }
        "plan" => {
            let mut st = setup(&o).unwrap_or_else(|e| {
                eprintln!("krec: {e}");
                std::process::exit(2)
            });
            ask_the_kiwi(&mut st, &o);
            std::process::exit(if print_plan(&st.bands, &st.limits) { 0 } else { 1 });
        }
        "record" => {
            let mut st = setup(&o).unwrap_or_else(|e| {
                eprintln!("krec: {e}");
                std::process::exit(2)
            });
            if st.host.trim().is_empty() {
                eprintln!("krec: no Kiwi: give --kiwi HOST or --config with one");
                usage();
            }
            ask_the_kiwi(&mut st, &o);
            if let Some(n) = &st.from {
                eprintln!("krec: configuration \"{n}\": {}:{}, {:?} into {}", st.host, st.port, st.format, st.dir.display());
            }
            if !print_plan(&st.bands, &st.limits) {
                std::process::exit(1);
            }
            let cfg = recorder::RecConfig {
                host: st.host.trim().to_string(),
                port: st.port,
                dir: st.dir,
                bands: st.bands,
                limits: st.limits,
                split_minutes: st.split,
                keep_standing: st.keep_standing,
                duration: o.get("secs").and_then(|s| s.parse::<f64>().ok()).map(Duration::from_secs_f64),
                live: None,
                min_free_gb: st.min_free_gb,
                min_free_pct: st.min_free_pct,
                format: st.format,
            };
            // Ctrl-C, SIGTERM (systemctl stop), SIGHUP: stop cleanly (every file closed); a second one quits at once
            let signalled = std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false));
            let sg = signalled.clone();
            let _ = ctrlc::set_handler(move || {
                if sg.swap(true, std::sync::atomic::Ordering::SeqCst) {
                    eprintln!("krec: quitting now");
                    std::process::exit(130);
                }
                eprintln!("krec: stopping (closing the files; again to quit at once)");
            });
            let mut r = recorder::Recorder::start(cfg);
            let mut asked = false;
            while !r.finished() {
                for _ in 0..20 {
                    std::thread::sleep(Duration::from_millis(100));
                    if signalled.load(std::sync::atomic::Ordering::SeqCst) && !asked {
                        asked = true;
                        r.stop();
                    }
                    if r.finished() {
                        break;
                    }
                }
                let st = r.status.lock().unwrap();
                let line: Vec<String> = st
                    .bands
                    .iter()
                    .map(|b| format!("{} {:.0}dB {:.0}s loss {:.2}%", b.name.replace(' ', ""), b.level_db, b.seconds, b.loss_pct))
                    .collect();
                eprintln!("[{:?}] {:.1} Mbit/s, time {}, lost {} | {}", st.phase, st.mbps, st.time_source, st.lost, line.join("  "));
            }
            r.join();
            let st = r.status.lock().unwrap();
            for b in &st.bands {
                println!(
                    "{:<14} {:?} {:.1} s, {:.1} MB, {} samples zero-filled, {}",
                    b.name,
                    b.state,
                    b.seconds,
                    b.bytes as f64 / 1e6,
                    b.gap_samples,
                    b.file.as_ref().map_or("-".into(), |p| p.display().to_string())
                );
            }
            std::process::exit(if st.phase == recorder::Phase::Done { 0 } else { 1 });
        }
        "schedule" => std::process::exit(schedule::run_headless(o.contains_key("list"))),
        "decode" => {
            // krec decode FILE... | --dir DIR [--again]: FT8, FT4 and WSPR on every dial in each recording
            let mut files: Vec<PathBuf> = args[1..].iter().filter(|a| !a.starts_with("--")).map(PathBuf::from).collect();
            if let Some(d) = o.get("dir") {
                files.retain(|f| f.as_os_str() != d.as_str());
                files.extend(library::Library::new().all(&PathBuf::from(d)).into_iter().map(|r| r.path));
            }
            if files.is_empty() {
                usage();
            }
            let n = decode::ensure_networks();
            eprintln!(
                "krec: networks: FT8 {}, CW {} (ONNX Runtime {})",
                if matches!(n.ft8, Some(Ok(()))) { "ok".to_string() } else { format!("{:?}", n.ft8) },
                match &n.cw {
                    Some(Ok(true)) => "ok".to_string(),
                    Some(Ok(false)) => "built-in".to_string(),
                    x => format!("{x:?}"),
                },
                n.library.as_ref().map_or("from the system".into(), |p| p.display().to_string())
            );
            let stop = std::sync::atomic::AtomicBool::new(false);
            let prog = std::sync::Arc::new(std::sync::Mutex::new(decode::Progress::default()));
            let mut bad = 0;
            for f in files {
                if o.contains_key("again") {
                    let _ = std::fs::remove_file(decode::sidecar(&f));
                }
                let t = std::time::Instant::now();
                let dials = ko_wav::IqFile::open(&f).map(|x| {
                    let m = x.meta();
                    decode::dials_in((m.center_hz - 0.4 * m.sample_rate, m.center_hz + 0.4 * m.sample_rate))
                });
                match decode::decode_file(&f, None, &stop, &prog, |s| {
                    println!(
                        "{} {:<4} {:>11.1} kHz {:>4} dB {:>5.1} s  {}",
                        player::fmt_utc(s.utc).get(11..19).unwrap_or(""),
                        s.mode.label(),
                        s.freq_hz / 1e3,
                        s.snr,
                        s.dt,
                        s.msg
                    )
                }) {
                    Ok(d) => eprintln!(
                        "krec: {}: {} spots, {} periods on {} dial(s) in {:.1} s",
                        f.display(),
                        d.spots.len(),
                        d.periods.len(),
                        dials.map_or(0, |d| d.len()),
                        t.elapsed().as_secs_f64()
                    ),
                    Err(e) => {
                        eprintln!("krec: {e}");
                        bad += 1;
                    }
                }
            }
            std::process::exit(if bad > 0 { 1 } else { 0 });
        }
        "play" => {
            let Some(file) = o.get("_").cloned() else { usage() };
            if let Err(e) = player::render(&o, &PathBuf::from(file)) {
                eprintln!("krec: {e}");
                std::process::exit(1);
            }
        }
        _ => usage(),
    }
}
