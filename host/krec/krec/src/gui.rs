//! krec's window: Record (bands, bit depths, the live link calculator, recording) and Play (a recording's waterfall,
//! tuning and kweb's demodulators). Settings persist between runs.

mod decode_ui;
mod schedule_ui;

use crate::audio::{self, AudioOut, PlayCmd, PlayState};
use crate::player::fmt_freq;
use crate::config::{config_file_name, config_names, configs_dir, read_profile, write_profile, Profile};
use crate::timefmt;
use crate::audio::{Mixer, Pan};
use crate::live::{LiveIn, LiveState, LiveTap, LiveVfo};

/// A live VFO and the band it belongs to by name (band indexes change between sessions).
#[derive(Clone)]
struct GVfo {
    lv: LiveVfo,
    band_name: String,
}
use crate::recorder::{BandState, Phase, RecConfig, Recorder};
use eframe::egui::{self, Align2, Color32, FontId, RichText, Sense, Stroke, Vec2};
use ko_dsp::{Mode, VfoSettings};
use ko_plan::{band_plan, plan, Band, Limits, Problem, Region, RoutePref, SixMetres, TenMetres, BIT_DEPTHS};
use serde::{Deserialize, Serialize};
use std::path::PathBuf;
use std::sync::mpsc::Sender;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};
use ko_proto::{KiwiInfo, ProbeError};
use ko_gui::waterfall::{demod_controls, tuner, Waterfall};

/// The Kiwi as last probed (kbridge's info line): refreshed when the address changes and every 10 s while idle.
#[derive(Default)]
struct ProbeState {
    key: (String, u16),
    at: Option<Instant>,
    running: bool,
    /// Ok: the info and this PC's clock minus the Kiwi's; Err: (reached but no info, why).
    result: Option<Result<(KiwiInfo, Option<f64>), (bool, String)>>,
}

/// The recordings on the bands shown that aren't being recorded (the ones a quick selection may tick).
fn shown_all<'a>(recs: &'a [crate::library::Rec], hidden: &'a std::collections::HashSet<String>, busy: &'a [PathBuf]) -> impl Iterator<Item = &'a crate::library::Rec> + 'a {
    recs.iter().filter(move |r| !hidden.contains(&r.band) && !busy.contains(&r.path))
}

/// A KIQ recording -> a 16-bit WAV beside it (same name, same metadata), in the background.
fn export_wav(src: PathBuf, st: Arc<Mutex<Option<(f32, String, bool)>>>, ctx: egui::Context) {
    *st.lock().unwrap() = Some((0.0, "exporting…".into(), false));
    std::thread::spawn(move || {
        let r = (|| -> std::io::Result<PathBuf> {
            let mut r = ko_wav::IqFile::open(&src)?;
            let meta = r.meta().clone();
            let stop = meta.stop_utc;
            let dir = src.parent().unwrap_or(std::path::Path::new(".")).to_path_buf();
            let mut w = ko_wav::WavWriter::create(&dir, ko_wav::Meta { format: String::new(), samples: 0, ..meta })?;
            let total = r.frames().max(1);
            let mut buf = vec![[0i16; 2]; 1 << 16];
            let mut at = 0u64;
            while at < r.frames() {
                let n = r.read_at(at, &mut buf)?;
                if n == 0 {
                    break;
                }
                w.write(&buf[..n])?;
                at += n as u64;
                *st.lock().unwrap() = Some((at as f32 / total as f32, format!("exporting… {:.0} %", at as f64 / total as f64 * 100.0), false));
                ctx.request_repaint();
            }
            w.finish(stop)
        })();
        *st.lock().unwrap() = Some(match r {
            Ok(p) => (1.0, format!("exported {}", p.file_name().map(|n| n.to_string_lossy().to_string()).unwrap_or_default()), true),
            Err(e) => (0.0, format!("export failed: {e}"), true),
        });
        ctx.request_repaint();
    });
}

fn fmt_bytes(b: u64) -> String {
    let b = b as f64;
    if b >= 1e12 {
        format!("{:.2} TB", b / 1e12)
    } else if b >= 1e9 {
        format!("{:.1} GB", b / 1e9)
    } else {
        format!("{:.0} MB", b / 1e6)
    }
}

fn open_url(url: &str) {
    let r = if cfg!(target_os = "macos") {
        std::process::Command::new("open").arg(url).spawn()
    } else if cfg!(target_os = "windows") {
        std::process::Command::new("cmd").args(["/C", "start", "", url]).spawn()
    } else {
        std::process::Command::new("xdg-open").arg(url).spawn()
    };
    if let Err(e) = r {
        eprintln!("krec: can't open {url}: {e}");
    }
}

/// kbridge's info in plain words: (colour, text) pieces for the status line.
fn kiwi_summary(i: &KiwiInfo, pc_off: Option<f64>, recording: bool, text: Color32) -> Vec<(Color32, String)> {
    let mut v = Vec::new();
    if i.host_attached && !recording {
        let who = if i.host_label.is_empty() { "another PC program".to_string() } else { i.host_label.clone() };
        let at = i.host.split(':').next().unwrap_or("").to_string();
        v.push((AMBER, format!("● In use by {who}{}: krec can record once it disconnects", if at.is_empty() { String::new() } else { format!(" ({at})") })));
    } else {
        v.push((GREEN, if recording { "● Recording".into() } else { "● Kiwi ready".into() }));
    }
    let mut r = format!("a PC may use {} of its {} receivers", i.host_ddcs, i.ddcs);
    if i.web_ddcs_in_use > 0 {
        r += &format!(", web listeners hold {} now (a recording takes them back if needed)", i.web_ddcs_in_use);
    }
    v.push((text, r));
    let hw = i.hardware();
    if hw.kind == ko_proto::BoardKind::FlyDog {
        v.push((text, format!("a {}: 0–{:.1} MHz, one SPI link of {:.0} Mbit/s", hw.name(), hw.max_center_hz() / 1e6, i.spi_max_bps / 1e6)));
    } else if hw.kind == ko_proto::BoardKind::Web888 {
        v.push((text, format!("a {}: 0–{:.1} MHz, up to {:.0} Mbit/s by Ethernet", hw.name(), hw.max_center_hz() / 1e6, i.total_max_bps / 1e6)));
    } else if i.lanes_max_bps <= 0.0 {
        v.push((AMBER, "lanes off: everything on SPI".into()));
    }
    if let Some(g) = &i.gps {
        let pps = if g.pps { ", 1 PPS on" } else { "" };
        let (col, t) = match g.state.as_str() {
            "fix" | "tracking" => (text, format!("GPS: {} satellite{}{pps}", g.tracking, if g.tracking == 1 { "" } else { "s" })),
            "acquiring" => (AMBER, "GPS: looking for satellites".into()),
            _ => (AMBER, "GPS: no signal".into()),
        };
        v.push((col, t));
        // what the tuning's clock is: corrected (GPS now, its last measurement, or set by hand), or not at all
        match g.tuning_clock.as_str() {
            "gps" => v.push((text, format!("tuning GPS-corrected ({:+.2} ppm)", g.tuning_ppm))),
            "saved" => v.push((text, format!("tuning corrected by GPS's last measurement ({:+.2} ppm) until GPS measures again", g.tuning_ppm))),
            "manual" => v.push((text, format!("tuning corrected by hand: adc_clock_ppm {:+.2}", g.tuning_ppm))),
            "nominal" => v.push((
                AMBER,
                "tuning uncorrected (no GPS measurement yet): frequencies off by the Kiwi's oscillator error, a few ppm (80 Hz on 15 m at 3.8 ppm): set adc_clock_ppm".into(),
            )),
            _ => {}
        }
    } else {
        v.push((AMBER, "no GPS".into()));
    }
    v.push(match i.time_source.as_str() {
        "gps" => (text, "times from GPS".into()),
        "system clock" => (AMBER, "times from the Kiwi's clock until GPS has the time".into()),
        _ => (AMBER, "no sample times (an older kbridge?)".into()),
    });
    if let Some(h) = &i.hw {
        if h.adc_overload_per_s >= 0.5 {
            v.push((RED, format!("ADC clipping {:.0}×/s: add attenuation", h.adc_overload_per_s)));
        } else {
            v.push((text, "ADC not clipping".into()));
        }
        if h.attenuator {
            v.push((text, format!("attenuator {:.0} dB", h.attenuator_db)));
        }
    }
    if i.utc > 0.0 {
        // the Kiwi's time now: this PC's clock less the offset measured at the last report (so it ticks every second
        // between reports, which come every 5-10 s)
        let now = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0.0, |d| d.as_secs_f64());
        let kiwi_now = pc_off.map_or(i.utc, |o| now - o);
        let mut t = format!("Kiwi clock {} {}", timefmt::hms(kiwi_now), timefmt::zone(kiwi_now));
        if let Some(o) = pc_off {
            t += &format!(" (this PC {o:+.2} s)");
            if o.abs() > 1.0 {
                v.push((text, t));
                v.push((AMBER, format!("this PC's clock is {:.1} s off: recordings use the Kiwi's time", o.abs())));
                return v;
            }
        }
        v.push((text, t));
    }
    v
}

const RED: Color32 = Color32::from_rgb(0xe0, 0x50, 0x40);
const AMBER: Color32 = Color32::from_rgb(0xe0, 0xa0, 0x30);
const GREEN: Color32 = Color32::from_rgb(0x50, 0xb0, 0x60);

#[derive(Serialize, Deserialize, Clone)]
#[serde(default)]
struct Settings {
    host: String,
    port: u16,
    dir: String,
    region: Region,
    ten: TenMetres,
    /// 6 m (a FlyDog reaches it).
    six: SixMetres,
    bands: Vec<Band>,
    cap_mbps: f64,
    split_minutes: u32,
    keep_standing: bool,
    volume: f32,
    last_file: Option<String>,
    /// The saved configuration last loaded or saved (shown in the list).
    config: String,
    /// The sound card ("": the system default).
    audio_device: String,
    play_pan: Pan,
    /// The waterfalls' FFT size.
    fft_size: usize,
    /// Show times in this computer's time zone (else UTC).
    local_time: bool,
    /// Stop recording below this much free disk (GB; 0: no limit) ...
    min_free_gb: f64,
    /// ... or below this percentage of the disk (0: no limit).
    min_free_pct: f64,
    /// How recordings are stored.
    format: ko_wav::Format,
    /// Run the scheduled recordings while this window is open.
    run_schedules: bool,
    /// Decode FT8 / FT4 / WSPR in a recording when it is opened in Play.
    auto_decode: bool,
    /// Show each period's decodes once playback has passed it.
    decodes_as_played: bool,
    /// The CW decoder on the Play tab's VFO.
    play_cw: bool,
    /// The noise reduction on the player's audio.
    play_nr: ko_gui::nr::NrChoice,
    /// The bands decoded live (FT8 / FT4 / WSPR), by name.
    live_decode: Vec<String>,
    /// The spectrum's share of the spectrum + waterfall height (the bar between them drags it).
    spec_frac: f32,
}
impl Default for Settings {
    fn default() -> Self {
        let dir = std::env::var_os("HOME")
            .or_else(|| std::env::var_os("USERPROFILE"))
            .map(|h| PathBuf::from(h).join("krec"))
            .unwrap_or_else(|| PathBuf::from("krec"));
        Settings {
            host: "kiwisdr.local".into(),
            port: ko_proto::DEFAULT_PORT,
            dir: dir.display().to_string(),
            region: Region::R1,
            ten: TenMetres::CwDigital,
            six: SixMetres::Off,
            bands: band_plan(Region::R1, TenMetres::CwDigital, SixMetres::Off),
            cap_mbps: 90.0,
            split_minutes: 0,
            keep_standing: false,
            volume: 0.5,
            last_file: None,
            config: String::new(),
            audio_device: String::new(),
            play_pan: Pan::Both,
            fft_size: crate::spectrum::DEFAULT_SIZE,
            local_time: false,
            min_free_gb: 10.0,
            min_free_pct: 5.0,
            format: ko_wav::Format::Kiq,
            run_schedules: true,
            auto_decode: true,
            decodes_as_played: true,
            play_cw: false,
            play_nr: Default::default(),
            live_decode: Vec::new(),
            spec_frac: 0.2,
        }
    }
}

impl Profile {
    fn of(s: &Settings) -> Profile {
        Profile {
            krec_config: 1,
            host: s.host.clone(),
            port: s.port,
            dir: s.dir.clone(),
            region: s.region,
            ten: s.ten,
            six: s.six,
            bands: s.bands.clone(),
            cap_mbps: s.cap_mbps,
            split_minutes: s.split_minutes,
            keep_standing: s.keep_standing,
            min_free_gb: s.min_free_gb,
            min_free_pct: s.min_free_pct,
            format: s.format,
        }
    }
    fn apply(self, s: &mut Settings) {
        (s.host, s.port, s.dir, s.region, s.ten, s.six, s.bands) = (self.host, self.port, self.dir, self.region, self.ten, self.six, self.bands);
        (s.cap_mbps, s.split_minutes, s.keep_standing) = (self.cap_mbps, self.split_minutes, self.keep_standing);
        (s.min_free_gb, s.min_free_pct, s.format) = (self.min_free_gb, self.min_free_pct, self.format);
    }
}


#[derive(PartialEq, Clone, Copy)]
enum Tab {
    Record,
    Live,
    Play,
}

/// Which recordings the "Manage recordings" window lists.
#[derive(Clone, Copy, PartialEq, Default)]
enum Period {
    #[default]
    All,
    Last7,
    Last30,
    /// Older than the "older than" number of days.
    Older,
}

/// The "Manage recordings" window.
#[derive(Default)]
struct Manage {
    open: bool,
    recs: Vec<crate::library::Rec>,
    scanned: Option<Instant>,
    sel: std::collections::HashSet<PathBuf>,
    period: Period,
    older_days: u32,
    hidden_bands: std::collections::HashSet<String>,
    expanded: std::collections::HashSet<crate::library::Day>,
    confirm: bool,
    permanent: bool,
    /// A delete in progress: (done, total, finished message).
    job: Option<Arc<Mutex<(usize, usize, Option<(String, bool)>)>>>,
    msg: Option<(String, bool)>,
}


pub struct App {
    s: Settings,
    tab: Tab,
    rec: Option<Recorder>,
    audio: Option<AudioOut>,
    audio_err: Option<String>,
    ptx: Sender<PlayCmd>,
    pst: Arc<Mutex<PlayState>>,
    wf: Waterfall,
    vfo: Option<VfoSettings>,
    playing: bool,
    seek: Option<f64>,
    live: LiveTap,
    live_st: Arc<Mutex<LiveState>>,
    live_wf: Waterfall,
    live_focus: Option<usize>,
    live_master: bool,
    vfos: Vec<GVfo>,
    sel_vfo: Option<u32>,
    next_vfo: u32,
    mixer: Arc<Mixer>,
    devices: Vec<String>,
    // the Play tab's browser
    lib: crate::library::Library,
    lib_days: Vec<crate::library::Day>,
    lib_day: Option<crate::library::Day>,
    lib_recs: Vec<crate::library::Rec>,
    lib_scanned: Option<Instant>,
    /// The timeline's view (UTC seconds); None: fit the day's recordings.
    tl_view: Option<(f64, f64)>,
    goto_time: String,
    goto_band: String,
    /// The recording disk's (free, total) bytes, and when it was last looked at.
    disk: Option<(u64, u64)>,
    /// An export to WAV in progress or done: (fraction, message, finished).
    export: Arc<Mutex<Option<(f32, String, bool)>>>,
    manage: Manage,
    disk_at: Option<Instant>,
    goto_msg: Option<(String, bool)>,
    configs: Vec<String>,
    probe: Arc<Mutex<ProbeState>>,
    /// When the address last changed (the probe waits until typing pauses).
    host_edited: Option<Instant>,
    cfg_name: String,
    /// The last configuration action's result (text, ok).
    cfg_msg: Option<(String, bool)>,
    sched: schedule_ui::SchedUi,
    dec: decode_ui::DecUi,
    /// The live bands decoded now (session indices) and the mask last sent.
    live_dec_idx: Vec<usize>,
    live_dec_sent: Option<u32>,
}

/// The window; `open`: a recording to open in Play (`krec FILE`); `start`: start the Record tab's session at once and
/// show Live (`krec --start`, e.g. at login).
pub fn run(open: Option<PathBuf>, start: bool) {
    let mut viewport = egui::ViewportBuilder::default().with_inner_size([1180.0, 820.0]).with_min_inner_size([640.0, 480.0]).with_title("krec");
    // the window's icon (title bar, taskbar, dock when not run from the .app): kweb's wave with a record dot
    if let Ok(icon) = eframe::icon_data::from_png_bytes(include_bytes!("../../packaging/icon.png")) {
        viewport = viewport.with_icon(Arc::new(icon));
    }
    let options = eframe::NativeOptions {
        viewport,
        ..Default::default()
    };
    if let Err(e) = eframe::run_native(
        "krec",
        options,
        Box::new(move |cc| {
            let mut app = App::new(cc);
            if let Some(p) = open {
                app.open_file(p);
                let _ = app.ptx.send(PlayCmd::Play);
            }
            if start {
                let lim = app.limits();
                if plan(&app.s.bands, &lim).fits() {
                    app.start_recording(lim, None);
                    app.tab = Tab::Live;
                }
            }
            Ok(Box::new(app))
        }),
    ) {
        eprintln!("krec: {e}");
        std::process::exit(1);
    }
}

impl App {
    fn new(cc: &eframe::CreationContext<'_>) -> App {
        let s: Settings = cc.storage.and_then(|st| eframe::get_value(st, eframe::APP_KEY)).unwrap_or_default();
        timefmt::set_local(s.local_time);
        let mixer = Mixer::new();
        let (audio, audio_err) = match AudioOut::open(&s.audio_device, mixer.clone()) {
            Ok(a) => (Some(a), None),
            Err(e) => (None, Some(e)),
        };
        let (ptx, pst) = audio::spawn_player(mixer.clone());
        let _ = ptx.send(PlayCmd::Volume(s.volume));
        let _ = ptx.send(PlayCmd::Pan(s.play_pan));
        let _ = ptx.send(PlayCmd::Nr(s.play_nr));
        let (live, live_st) = crate::live::spawn_live(mixer.clone());
        let fft = if crate::spectrum::SIZES.contains(&s.fft_size) { s.fft_size } else { crate::spectrum::DEFAULT_SIZE };
        let _ = ptx.send(PlayCmd::Fft(fft));
        let _ = live.tx.send(LiveIn::Fft(fft));
        let cfg_name = s.config.clone();
        crate::decode::preload_networks(); // (both neural networks, in the background: about a second)
        App {
            s,
            tab: Tab::Record,
            rec: None,
            audio,
            audio_err,
            ptx,
            pst,
            wf: Waterfall::new(),
            vfo: None,
            playing: false,
            seek: None,
            live,
            live_st,
            live_wf: Waterfall::new(),
            live_focus: None,
            live_master: true,
            vfos: Vec::new(),
            sel_vfo: None,
            next_vfo: 0,
            mixer,
            devices: audio::output_devices(),
            lib: crate::library::Library::new(),
            lib_days: Vec::new(),
            lib_day: None,
            lib_recs: Vec::new(),
            lib_scanned: None,
            tl_view: None,
            goto_time: String::new(),
            goto_band: String::new(),
            disk: None,
            disk_at: None,
            export: Arc::new(Mutex::new(None)),
            manage: Manage::default(),
            goto_msg: None,
            configs: config_names(),
            probe: Arc::new(Mutex::new(ProbeState::default())),
            host_edited: None,
            cfg_name,
            cfg_msg: None,
            sched: Default::default(),
            dec: Default::default(),
            live_dec_idx: Vec::new(),
            live_dec_sent: None,
        }
    }

    /// The Kiwi's own info: the running session's (fresh every 5 s), else the last probe of this address (never a
    /// finished session's: the Kiwi may have changed since)
    fn kiwi_info(&self) -> Option<KiwiInfo> {
        if self.recording() {
            if let Some(i) = self.rec.as_ref().and_then(|r| r.status.lock().unwrap().info.clone()) {
                return Some(i);
            }
        }
        let p = self.probe.lock().unwrap();
        match &p.result {
            Some(Ok((i, _))) if p.key == (self.s.host.trim().to_string(), self.s.port) => Some(i.clone()),
            _ => None,
        }
    }
    fn limits(&self) -> Limits {
        match self.kiwi_info() {
            Some(i) => Limits::from_info(&i, self.s.cap_mbps * 1e6),
            None => Limits { user_cap_bps: self.s.cap_mbps * 1e6, ..Limits::default() },
        }
    }
    /// Probe the Kiwi in the background: when the address changes (once typing pauses) and every 10 s.
    fn maybe_probe(&mut self, ctx: &egui::Context) {
        let key = (self.s.host.trim().to_string(), self.s.port);
        if key.0.is_empty() || self.recording() {
            return;
        }
        let mut p = self.probe.lock().unwrap();
        let changed = p.key != key;
        if changed {
            let t = *self.host_edited.get_or_insert_with(Instant::now);
            if t.elapsed() < Duration::from_millis(700) {
                ctx.request_repaint_after(Duration::from_millis(200));
                return;
            }
        }
        if p.running || !(changed || p.at.is_none_or(|t| t.elapsed() >= Duration::from_secs(10))) {
            return;
        }
        self.host_edited = None;
        p.running = true;
        if changed {
            p.result = None;
        }
        p.key = key.clone();
        drop(p);
        let (st, ctx) = (self.probe.clone(), ctx.clone());
        std::thread::spawn(move || {
            let r = ko_proto::probe(&key.0, key.1, Duration::from_secs(3));
            let now = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0.0, |d| d.as_secs_f64());
            let res = match r {
                Ok(i) => {
                    let off = (i.utc > 0.0).then(|| now - i.utc);
                    Ok((i, off))
                }
                Err(ProbeError::NoInfo) => Err((true, "no info".into())),
                Err(e) => Err((false, e.to_string())),
            };
            let mut p = st.lock().unwrap();
            if p.key == key {
                p.result = Some(res);
            }
            p.at = Some(Instant::now());
            p.running = false;
            ctx.request_repaint();
        });
    }
    fn kiwi_status(&mut self, ui: &mut egui::Ui) {
        let text = ui.visuals().text_color();
        let rec = self.rec.as_ref().map(|r| r.status.lock().unwrap().clone()).filter(|s| s.info.is_some() && self.recording());
        let pieces: Vec<(Color32, String)> = if let Some(st) = rec {
            kiwi_summary(st.info.as_ref().unwrap(), st.pc_clock_offset, true, text)
        } else {
            let p = self.probe.lock().unwrap();
            let host = format!("{}:{}", self.s.host.trim(), self.s.port);
            match (&p.result, p.key == (self.s.host.trim().to_string(), self.s.port)) {
                (Some(Ok((i, off))), true) => kiwi_summary(i, *off, false, text),
                (Some(Err((true, _))), true) => vec![(AMBER, format!("● Reached {host}, but its kbridge is older and doesn't describe itself: using standard limits (update kiwi-offload to see more here)"))],
                (Some(Err((false, e))), true) => vec![(RED, format!("● Can't reach {host}: {e}"))],
                _ => vec![(ui.visuals().weak_text_color(), format!("checking {host}…"))],
            }
        };
        let mut refresh = false;
        ui.horizontal_wrapped(|ui| {
            for (k, (c, t)) in pieces.iter().enumerate() {
                if k > 0 {
                    ui.label(RichText::new("·").weak());
                }
                ui.colored_label(*c, t);
            }
            let running = self.probe.lock().unwrap().running;
            refresh = ui
                .add_enabled(!running && !self.recording(), egui::Button::new("⟳ Refresh").small())
                .on_hover_text("Ask the Kiwi again now (after changing its configuration, restart kbridge first: it reads kiwi-offload.conf when it starts)")
                .clicked();
        });
        if refresh {
            self.probe.lock().unwrap().at = None; // (due now: maybe_probe asks on the next frame)
            ui.ctx().request_repaint();
        }
    }
    fn recording(&self) -> bool {
        self.rec.as_ref().is_some_and(|r| !r.finished())
    }
    fn rebuild_bands(&mut self) {
        let old = std::mem::take(&mut self.s.bands);
        self.s.bands = band_plan(self.s.region, self.s.ten, self.s.six)
            .into_iter()
            .map(|mut b| {
                if let Some(o) = old.iter().find(|o| o.name == b.name) {
                    b.enabled = o.enabled;
                    b.bits = o.bits;
                    b.route = o.route;
                }
                b
            })
            .collect();
    }
    fn open_file(&mut self, p: PathBuf) {
        self.s.last_file = Some(p.display().to_string());
        self.wf.clear();
        self.vfo = None;
        let _ = self.ptx.send(PlayCmd::Open(p));
        let _ = self.ptx.send(PlayCmd::Seek(0.0));
        self.tab = Tab::Play;
    }

    /// Saved configurations: pick one to load it; name and save the current one; delete; export / import a file.
    fn config_row(&mut self, ui: &mut egui::Ui, busy: bool) {
        ui.add_enabled_ui(!busy, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new("Configuration").strong());
                let shown = if self.s.config.is_empty() { "(unsaved)".to_string() } else { self.s.config.clone() };
                let mut pick: Option<String> = None;
                egui::ComboBox::from_id_salt("configs").width(200.0).selected_text(shown).show_ui(ui, |ui| {
                    if self.configs.is_empty() {
                        ui.label(RichText::new("none saved yet").weak());
                    }
                    for n in &self.configs {
                        if ui.selectable_label(*n == self.s.config, n).clicked() {
                            pick = Some(n.clone());
                        }
                    }
                });
                if let Some(n) = pick {
                    let path = configs_dir().join(format!("{n}.json"));
                    match read_profile(&path) {
                        Ok(pr) => {
                            pr.apply(&mut self.s);
                            self.s.config = n.clone();
                            self.cfg_name = n.clone();
                            self.cfg_msg = Some((format!("loaded \"{n}\""), true));
                        }
                        Err(e) => self.cfg_msg = Some((e, false)),
                    }
                }
                ui.add(egui::TextEdit::singleline(&mut self.cfg_name).desired_width(160.0).hint_text("name"));
                let name = config_file_name(&self.cfg_name);
                let exists = name.as_ref().is_some_and(|n| self.configs.contains(n));
                let save = egui::Button::new(if exists { "Save (replace)" } else { "Save" });
                if ui.add_enabled(name.is_some(), save).on_hover_text(format!("Save to {}", configs_dir().display())).clicked() {
                    let n = name.clone().unwrap();
                    match write_profile(&configs_dir().join(format!("{n}.json")), &Profile::of(&self.s)) {
                        Ok(()) => {
                            self.s.config = n.clone();
                            self.cfg_name = n.clone();
                            self.configs = config_names();
                            self.cfg_msg = Some((format!("saved \"{n}\""), true));
                        }
                        Err(e) => self.cfg_msg = Some((e, false)),
                    }
                }
                if ui.add_enabled(exists, egui::Button::new("Delete")).clicked() {
                    let n = name.clone().unwrap();
                    match std::fs::remove_file(configs_dir().join(format!("{n}.json"))) {
                        Ok(()) => {
                            if self.s.config == n {
                                self.s.config.clear();
                            }
                            self.configs = config_names();
                            self.cfg_msg = Some((format!("deleted \"{n}\""), true));
                        }
                        Err(e) => self.cfg_msg = Some((e.to_string(), false)),
                    }
                }
                ui.separator();
                if ui.button("Export…").on_hover_text("Save this configuration as a file to share").clicked() {
                    let suggested = format!("{}.json", name.clone().unwrap_or_else(|| "krec".into()));
                    if let Some(p) = rfd::FileDialog::new().add_filter("krec configuration", &["json"]).set_file_name(suggested).save_file() {
                        self.cfg_msg = Some(match write_profile(&p, &Profile::of(&self.s)) {
                            Ok(()) => (format!("exported to {}", p.display()), true),
                            Err(e) => (e, false),
                        });
                    }
                }
                if ui.button("Import…").on_hover_text("Load a configuration file and add it to the list").clicked() {
                    if let Some(p) = rfd::FileDialog::new().add_filter("krec configuration", &["json"]).pick_file() {
                        match read_profile(&p) {
                            Ok(pr) => {
                                let n = p.file_stem().and_then(|s| s.to_str()).and_then(config_file_name).unwrap_or_else(|| "imported".into());
                                let _ = write_profile(&configs_dir().join(format!("{n}.json")), &pr);
                                pr.apply(&mut self.s);
                                self.s.config = n.clone();
                                self.cfg_name = n.clone();
                                self.configs = config_names();
                                self.cfg_msg = Some((format!("imported \"{n}\""), true));
                            }
                            Err(e) => self.cfg_msg = Some((e, false)),
                        }
                    }
                }
                if let Some((m, ok)) = &self.cfg_msg {
                    ui.colored_label(if *ok { GREEN } else { RED }, m);
                }
            });
        });
    }

    // ---------------------------------------------------------------- Record
    fn record_tab(&mut self, ui: &mut egui::Ui) {
        let busy = self.recording();
        let rec_status = self.rec.as_ref().map(|r| r.status.lock().unwrap().clone());
        self.config_row(ui, busy);
        ui.separator();
        self.maybe_probe(&ui.ctx().clone());
        ui.horizontal_wrapped(|ui| {
            // the address and port are locked during a session; the admin page opens any time
            ui.add_enabled_ui(!busy, |ui| {
                ui.label("Kiwi");
                if ui.add(egui::TextEdit::singleline(&mut self.s.host).desired_width(180.0).hint_text("address")).changed() {
                    self.host_edited = Some(Instant::now());
                }
                ui.label("port");
                if ui.add(egui::DragValue::new(&mut self.s.port).range(1..=65535)).changed() {
                    self.host_edited = Some(Instant::now());
                }
            });
            if ui.button("Open admin").on_hover_text("kweb's admin page for this Kiwi, in your browser (it asks for kweb's admin password)").clicked() {
                open_url(&format!("http://{}:8073/admin.html", self.s.host.trim()));
            }
            ui.add_enabled_ui(!busy, |ui| {
                ui.separator();
                ui.label("Save to");
                ui.add(egui::TextEdit::singleline(&mut self.s.dir).desired_width(300.0));
                if ui.button("Choose…").clicked() {
                    if let Some(d) = rfd::FileDialog::new().set_directory(&self.s.dir).pick_folder() {
                        self.s.dir = d.display().to_string();
                    }
                }
            });
        });
        ui.add_enabled_ui(!busy, |ui| {
            ui.horizontal_wrapped(|ui| {
                let (mut region, mut ten) = (self.s.region, self.s.ten);
                egui::ComboBox::from_id_salt("region").selected_text(region.label()).show_ui(ui, |ui| {
                    for r in Region::ALL {
                        ui.selectable_value(&mut region, r, r.label());
                    }
                });
                ui.label("10 m:");
                egui::ComboBox::from_id_salt("ten").selected_text(ten.label()).width(230.0).show_ui(ui, |ui| {
                    for t in TenMetres::ALL {
                        ui.selectable_value(&mut ten, t, t.label());
                    }
                });
                // 6 m: offered when the board reaches it (a FlyDog), or to turn it off again
                let mut six = self.s.six;
                if six != SixMetres::Off || self.limits().board.rf_max_hz() >= 50.5e6 {
                    ui.label("6 m:");
                    egui::ComboBox::from_id_salt("six").selected_text(six.label()).width(230.0).show_ui(ui, |ui| {
                        for t in SixMetres::ALL {
                            ui.selectable_value(&mut six, t, t.label());
                        }
                    });
                }
                if region != self.s.region || ten != self.s.ten || six != self.s.six {
                    self.s.region = region;
                    self.s.ten = ten;
                    self.s.six = six;
                    self.rebuild_bands();
                }
                ui.separator();
                ui.label("Ceiling");
                ui.add(egui::DragValue::new(&mut self.s.cap_mbps).range(10.0..=200.0).speed(0.5).suffix(" Mbit/s"));
                ui.separator();
                if ui
                    .button("Reset to defaults")
                    .on_hover_text("Region 1, 10 m CW + digital, every band at its usual edges, 12 bits, links auto, 90 Mbit/s ceiling, no splitting.\nKeeps the Kiwi's address, the folder and the volume.")
                    .clicked()
                {
                    let d = Settings::default();
                    self.s = Settings { host: std::mem::take(&mut self.s.host), port: self.s.port, dir: std::mem::take(&mut self.s.dir), volume: self.s.volume, last_file: self.s.last_file.take(), ..d };
                    self.cfg_msg = Some(("reset to the defaults (not saved)".into(), true));
                }
            });
            ui.horizontal_wrapped(|ui| {
                ui.label("Bands:");
                if ui.small_button("All on").on_hover_text("Stream every band").clicked() {
                    self.s.bands.iter_mut().for_each(|b| b.enabled = true);
                }
                if ui.small_button("All off").clicked() {
                    self.s.bands.iter_mut().for_each(|b| b.enabled = false);
                }
                if ui.small_button("Record all").on_hover_text("Record every band that is on").clicked() {
                    self.s.bands.iter_mut().for_each(|b| b.record = true);
                }
                if ui.small_button("Record none").on_hover_text("Stream only: listen live, write nothing").clicked() {
                    self.s.bands.iter_mut().for_each(|b| b.record = false);
                }
                ui.separator();
                ui.label("All bands at");
                for b in BIT_DEPTHS {
                    if ui.small_button(format!("{b}")).clicked() {
                        self.s.bands.iter_mut().for_each(|x| x.bits = b);
                    }
                }
                ui.label("bits");
            });
        });
        self.kiwi_status(ui);
        ui.add_space(4.0);

        // the bands and the calculator
        let lim = self.limits();
        let p = plan(&self.s.bands, &lim);
        let planned = |i: usize| p.slices.iter().find(|s| s.band == i);
        // kbridge's highest centre (33.3 MHz on a KiwiSDR, 62.5 on a FlyDog) for the edges typed in; edges already
        // past it (6 m from a FlyDog's configuration, before the board has answered) are left for the plan to refuse
        let top_khz = lim.board.max_center_hz() / 1e3;
        let mut play: Option<PathBuf> = None;
        egui::ScrollArea::both().max_height(ui.available_height() * 0.55).show(ui, |ui| {
            egui::Grid::new("bands").striped(true).spacing([10.0, 3.0]).show(ui, |ui| {
                for (h, tip) in [
                    ("on", "Streamed from the Kiwi (you can listen to it on the Live tab)"),
                    ("rec", "Also recorded to disk"),
                    ("band", ""), ("from kHz", ""), ("to kHz", ""), ("bits", "Bits per sample on the Kiwi's links"), ("link", ""), ("R", "Decimation"),
                    ("kS/s", ""), ("Mbit/s", "What it costs on its link"), ("DDC", "The Kiwi's receiver"), ("level", ""), ("loss", ""), ("recorded", ""),
                ] {
                    let r = ui.label(RichText::new(h).strong());
                    if !tip.is_empty() {
                        r.on_hover_text(tip);
                    }
                }
                ui.end_row();
                for (i, b) in self.s.bands.iter_mut().enumerate() {
                    ui.add_enabled_ui(!busy, |ui| ui.checkbox(&mut b.enabled, "")).inner.on_hover_text("stream it");
                    ui.add_enabled_ui(!busy && b.enabled, |ui| ui.checkbox(&mut b.record, "")).inner.on_hover_text("record it too");
                    ui.label(&b.name);
                    ui.add_enabled_ui(!busy, |ui| {
                        let mut lo = b.lo_hz / 1e3;
                        if ui.add(egui::DragValue::new(&mut lo).speed(1.0).range(0.0..=top_khz).clamp_existing_to_range(false).max_decimals(1)).changed() {
                            b.lo_hz = lo * 1e3;
                        }
                    });
                    ui.add_enabled_ui(!busy, |ui| {
                        let mut hi = b.hi_hz / 1e3;
                        if ui.add(egui::DragValue::new(&mut hi).speed(1.0).range(0.0..=top_khz).clamp_existing_to_range(false).max_decimals(1)).changed() {
                            b.hi_hz = hi * 1e3;
                        }
                    });
                    ui.add_enabled_ui(!busy, |ui| {
                        egui::ComboBox::from_id_salt(("bits", i)).width(48.0).selected_text(b.bits.to_string()).show_ui(ui, |ui| {
                            for d in BIT_DEPTHS {
                                ui.selectable_value(&mut b.bits, d, d.to_string());
                            }
                        });
                    });
                    let ps = p.slices.iter().find(|s| s.band == i);
                    ui.add_enabled_ui(!busy, |ui| {
                        let shown = match (b.route, ps) {
                            (RoutePref::Auto, Some(s)) => format!("auto: {}", if s.lanes { "lanes" } else { "SPI" }),
                            (RoutePref::Auto, None) => "auto".into(),
                            (RoutePref::Spi, _) => "SPI".into(),
                            (RoutePref::Lanes, _) => "lanes".into(),
                        };
                        egui::ComboBox::from_id_salt(("route", i)).width(92.0).selected_text(shown).show_ui(ui, |ui| {
                            ui.selectable_value(&mut b.route, RoutePref::Auto, "auto");
                            ui.selectable_value(&mut b.route, RoutePref::Spi, "SPI");
                            ui.selectable_value(&mut b.route, RoutePref::Lanes, "lanes");
                        });
                    });
                    match ps {
                        Some(s) if b.enabled => {
                            ui.label(s.r.to_string());
                            ui.label(format!("{:.1}", s.fs / 1e3));
                            ui.label(format!("{:.2}", s.bps / 1e6));
                            ui.label(s.ddc.to_string());
                        }
                        _ => {
                            for _ in 0..4 {
                                ui.label("–");
                            }
                        }
                    }
                    let bs = rec_status.as_ref().and_then(|st| st.bands.iter().find(|x| x.name == b.name));
                    match bs {
                        Some(x) => {
                            let (txt, col) = match &x.state {
                                BandState::Recording => (format!("{:.0} dBFS", x.level_db), GREEN),
                                BandState::Refused(m) => (format!("refused: {m}"), RED),
                                BandState::Stopped(m) if m != "done" => (m.clone(), AMBER),
                                BandState::Requested => ("asking…".into(), AMBER),
                                _ => (format!("{:.0} dBFS", x.level_db), ui.visuals().text_color()),
                            };
                            ui.add_sized([110.0, 18.0], egui::Label::new(RichText::new(txt).color(col)).truncate());
                            if x.expected_samples > 0 || x.state == BandState::Recording {
                                let total_pct = if x.expected_samples > 0 { x.lost_samples as f64 / x.expected_samples as f64 * 100.0 } else { 0.0 };
                                let lc = if x.loss_pct == 0.0 && x.lost_samples == 0 {
                                    GREEN
                                } else if x.loss_pct < 0.1 {
                                    AMBER
                                } else {
                                    RED
                                };
                                let txt = if x.lost_samples == 0 {
                                    "none".to_string()
                                } else {
                                    format!("{:.2} % now · {:.3} % all", x.loss_pct, total_pct)
                                };
                                ui.add_sized([150.0, 18.0], egui::Label::new(RichText::new(txt).color(lc)).truncate()).on_hover_text(
                                    format!("Samples that never arrived (FPGA drops or lost datagrams), written as zeros so time stays exact.\nFirst figure: the last half second; then since the band started ({} samples in all).", x.lost_samples),
                                );
                            } else {
                                ui.label("");
                            }
                            // one line, fixed width (digits padded), so the cell doesn't wrap or jiggle as it grows
                            ui.horizontal(|ui| {
                                let t = format!("{:>6.0} s {:>7.1} MB{}", x.seconds, x.bytes as f64 / 1e6, if x.gap_samples > 0 { " gaps" } else { "" });
                                ui.add_sized([150.0, 18.0], egui::Label::new(RichText::new(t).monospace()));
                                if let Some(f) = &x.file {
                                    if ui.small_button("▶").on_hover_text(f.display().to_string()).clicked() {
                                        play = Some(f.clone());
                                    }
                                }
                            });
                        }
                        None => {
                            ui.label("");
                            ui.label("");
                            ui.label("");
                        }
                    }
                    ui.end_row();
                }
            });
        });
        let _ = planned;
        if let Some(f) = play {
            self.open_file(f);
            return;
        }

        ui.separator();
        let bar = |ui: &mut egui::Ui, label: &str, used: f64, max: f64, extra: &str| {
            ui.horizontal_wrapped(|ui| {
                ui.add_sized([70.0, 18.0], egui::Label::new(label));
                let frac = (used / max).clamp(0.0, 1.0) as f32;
                let col = if used > max { RED } else if used > 0.9 * max { AMBER } else { GREEN };
                ui.add(egui::ProgressBar::new(frac).desired_width(360.0).fill(col).text(format!("{:.1} of {:.0} Mbit/s{extra}", used / 1e6, max / 1e6)));
            });
        };
        let snap = format!(" (incl. {:.1} for the waterfall)", lim.snap_bps / 1e6);
        let none = String::new();
        let (spi_x, lanes_x) = if lim.snap_bps <= 0.0 { (&none, &none) } else if lim.snap_on_lanes { (&none, &snap) } else { (&snap, &none) };
        bar(ui, "SPI", p.spi_bps, lim.spi_bps, spi_x);
        if lim.lanes_available {
            bar(ui, "lanes", p.lanes_bps, lim.lanes_bps, lanes_x);
        }
        bar(ui, "total", p.total_bps, lim.total_bps.min(lim.user_cap_bps), if lim.user_cap_bps < lim.total_bps { " (your ceiling)" } else { " (kbridge's limit)" });
        ui.horizontal_wrapped(|ui| {
            ui.label(format!(
                "{} of {} receivers a PC may use · shared filter {} · disk {:.1} MB/s ({:.0} GB/hour)",
                p.slices.len(),
                lim.host_ddcs.min(lim.ddcs),
                if p.fir_ok { "on time" } else { "LATE" },
                p.disk_bytes_per_s(&self.s.bands, self.s.format == ko_wav::Format::Kiq) / 1e6,
                p.disk_bytes_per_s(&self.s.bands, self.s.format == ko_wav::Format::Kiq) * 3600.0 / 1e9
            ));
        });
        // the recording disk: free space, how long that lasts at this plan's rate, and when to stop
        if self.disk_at.is_none_or(|t| t.elapsed() >= Duration::from_secs(3)) {
            self.disk = crate::recorder::disk_space(&PathBuf::from(&self.s.dir));
            self.disk_at = Some(Instant::now());
        }
        ui.horizontal_wrapped(|ui| {
            match self.disk {
                Some((free, total)) => {
                    let limit = crate::recorder::min_free_bytes(total, self.s.min_free_gb, self.s.min_free_pct);
                    let rate = p.disk_bytes_per_s(&self.s.bands, self.s.format == ko_wav::Format::Kiq);
                    let usable = free.saturating_sub(limit) as f64;
                    let left = if rate > 0.0 {
                        let s = usable / rate;
                        if s >= 86400.0 * 2.0 { format!(" · ≈ {:.0} days of recording left", s / 86400.0) } else { format!(" · ≈ {} h {:02} m of recording left", (s / 3600.0) as u64, (s % 3600.0 / 60.0) as u64) }
                    } else {
                        " · nothing set to record".to_string()
                    };
                    let col = if limit > 0 && free < limit { RED } else if rate > 0.0 && usable / rate < 3600.0 { AMBER } else { ui.visuals().text_color() };
                    ui.colored_label(col, format!("Disk: {} free of {} ({:.0} %){left}", fmt_bytes(free), fmt_bytes(total), free as f64 / total.max(1) as f64 * 100.0));
                }
                None => {
                    ui.colored_label(AMBER, "Disk: can't read the free space for that folder");
                }
            }
            if ui.small_button("Manage recordings…").on_hover_text("free up space: select old or unwanted recordings and move them to the Trash").clicked() {
                self.open_manage();
            }
        });
        ui.add_enabled_ui(!busy, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.label("Stop recording when free space falls below");
                ui.add(egui::DragValue::new(&mut self.s.min_free_gb).range(0.0..=100000.0).speed(1.0).max_decimals(1).suffix(" GB"));
                ui.label("or");
                ui.add(egui::DragValue::new(&mut self.s.min_free_pct).range(0.0..=99.0).speed(0.5).max_decimals(1).suffix(" %"));
                ui.label(RichText::new("(0: no limit; whichever leaves more free wins)").weak());
            });
        });
        for x in &p.problems {
            match x {
                Problem::Refused(s) => ui.colored_label(RED, format!("✖ {s}")),
                Problem::Warning(s) => ui.colored_label(AMBER, format!("• {s}")),
            };
        }
        ui.add_enabled_ui(!busy, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.label("Save as");
                egui::ComboBox::from_id_salt("format").width(240.0).selected_text(self.s.format.label()).show_ui(ui, |ui| {
                    for f in ko_wav::Format::ALL {
                        ui.selectable_value(&mut self.s.format, f, f.label());
                    }
                })
                .response
                .on_hover_text("KIQ stores the Kiwi's packed samples exactly as received: nothing lost, and smaller the lower the bit depth (12-bit 76 %, 10-bit 64 %, 8-bit 52 % of WAV). Only krec plays it; Play has Export as WAV.\nWAV is 16-bit whatever the bit depth, and opens in any SDR program.");
                ui.separator();
                ui.label("New file every");
                ui.add(egui::DragValue::new(&mut self.s.split_minutes).range(0..=1440).suffix(" min"));
                ui.label("(0: one file per band)");
                ui.separator();
                ui.checkbox(&mut self.s.keep_standing, "keep kbridge's standing host slices");
            });
        });
        ui.add_space(6.0);

        ui.horizontal_wrapped(|ui| {
            self.session_buttons(ui, &p, lim);
            if let Some(st) = &rec_status {
                let col = match st.phase {
                    Phase::Failed => RED,
                    Phase::Recording => GREEN,
                    Phase::Reconnecting => AMBER,
                    _ => ui.visuals().text_color(),
                };
                if st.phase == Phase::Reconnecting {
                    ui.colored_label(AMBER, format!("⟳ {}", st.message));
                }
                if !st.outages.is_empty() {
                    let down: f64 = st.outages.iter().map(|o| o.1.unwrap_or_else(|| std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0.0, |d| d.as_secs_f64())) - o.0).sum();
                    ui.colored_label(AMBER, format!("{} outage(s), {:.0} s without the Kiwi", st.outages.len(), down)).on_hover_text(
                        st.outages.iter().map(|o| format!("{} – {}", timefmt::hms(o.0), o.1.map_or("now".to_string(), timefmt::hms))).collect::<Vec<_>>().join("\n"),
                    );
                }
                let total_mb: f64 = st.bands.iter().map(|b| b.bytes as f64).sum::<f64>() / 1e6;
                ui.colored_label(
                    col,
                    format!(
                        "{} · {:.1} Mbit/s from the Kiwi · time: {} · {:.0} MB · datagrams lost {} ({:.1}/s) of {} {}",
                        match st.phase {
                            Phase::Recording if !self.s.bands.iter().any(|b| b.enabled && b.record) => "Streaming".to_string(),
                            ph => format!("{ph:?}"),
                        },
                        st.mbps,
                        if st.time_source.is_empty() { "–" } else { &st.time_source },
                        total_mb,
                        st.lost,
                        st.lost_per_s,
                        st.datagrams,
                        if st.phase == Phase::Failed { &st.message } else { "" }
                    ),
                );
            }
        });
        self.schedule_line(ui);
        if let Some(st) = &rec_status {
            egui::CollapsingHeader::new("log").default_open(false).show(ui, |ui| {
                egui::ScrollArea::vertical().max_height(120.0).stick_to_bottom(true).show(ui, |ui| {
                    for l in &st.log {
                        ui.label(RichText::new(l).monospace().size(11.0));
                    }
                });
            });
        }
    }

    // ---------------------------------------------------------------- Play
    fn play_tab(&mut self, ui: &mut egui::Ui) {
        let (file, pos_s, meter, err, rows, playing) = {
            let mut s = self.pst.lock().unwrap();
            (s.file.clone(), s.pos_s, s.meter, s.error.clone(), std::mem::take(&mut s.rows), s.playing)
        };
        egui::CollapsingHeader::new(RichText::new("Recordings").strong()).default_open(true).show(ui, |ui| {
            self.browser(ui, file.as_ref().map(|f| (f.path.clone(), f.meta.start_utc + pos_s)));
        });
        ui.separator();
        self.playing = playing;
        for r in rows {
            self.wf.push(&r.codes, r.f0, r.f1);
        }
        ui.horizontal_wrapped(|ui| {
            if ui.button("Open recording…").clicked() {
                let mut d = rfd::FileDialog::new().add_filter("I/Q recordings", &["kiq", "wav"]);
                let start = self.s.last_file.as_ref().and_then(|f| PathBuf::from(f).parent().map(|p| p.to_path_buf()));
                d = d.set_directory(start.unwrap_or_else(|| PathBuf::from(&self.s.dir)));
                if let Some(f) = d.pick_file() {
                    self.open_file(f);
                }
            }
            if let Some(f) = &file {
                ui.label(RichText::new(f.path.file_name().map(|n| n.to_string_lossy().to_string()).unwrap_or_default()).strong());
                let is_kiq = f.path.extension().is_some_and(|x| x.eq_ignore_ascii_case("kiq"));
                let busy = self.export.lock().unwrap().as_ref().is_some_and(|e| !e.2);
                if is_kiq && ui.add_enabled(!busy, egui::Button::new("Export as WAV")).on_hover_text("a 16-bit WAV copy beside it, for other SDR programs").clicked() {
                    export_wav(f.path.clone(), self.export.clone(), ui.ctx().clone());
                }
            }
            if let Some((frac, msg, done)) = self.export.lock().unwrap().clone() {
                if done {
                    ui.label(RichText::new(msg).weak());
                } else {
                    ui.add(egui::ProgressBar::new(frac).desired_width(160.0).text(msg));
                }
            }
        });
        if let Some(e) = &err {
            ui.colored_label(RED, e);
        }
        if let Some(e) = &self.audio_err {
            ui.colored_label(AMBER, format!("no audio output: {e}"));
        }
        let Some(f) = file else {
            ui.add_space(20.0);
            ui.label("Open a recording (krec's, or another program's I/Q WAV) to play it with kweb's demodulators.");
            return;
        };
        let m = &f.meta;
        ui.label(format!(
            "{} · centre {} · {:.1} kS/s ({} kHz usable) · {}-bit received · {:.1} s · started {} ({}){}",
            if m.band.is_empty() { "I/Q" } else { &m.band },
            fmt_freq(m.center_hz),
            m.sample_rate / 1e3,
            ((f.span.1 - f.span.0) / 1e3).round(),
            if m.bits_received > 0 { m.bits_received.to_string() } else { "?".into() },
            f.duration_s,
            if m.start_utc > 0.0 { timefmt::datetime(m.start_utc) } else { "unknown".into() },
            if m.time_source.is_empty() { "no time" } else { &m.time_source },
            if m.gap_samples > 0 { format!(" · {} samples zero-filled", m.gap_samples) } else { String::new() }
        ));
        let mut v = self.vfo.or_else(|| self.pst.lock().unwrap().vfo).unwrap_or_else(|| VfoSettings::new(m.center_hz, Mode::Usb));
        let v0 = v;
        let fft0 = self.s.fft_size;
        tuner(ui, &mut self.wf, &mut v, f.span, (m.center_hz - m.sample_rate / 2.0, m.center_hz + m.sample_rate / 2.0), &[], &mut self.s.fft_size, m.sample_rate, &mut self.s.spec_frac);
        if self.s.fft_size != fft0 {
            let _ = self.ptx.send(PlayCmd::Fft(self.s.fft_size));
            let _ = self.live.tx.send(LiveIn::Fft(self.s.fft_size));
            let at = self.pst.lock().unwrap().pos_s;
            let _ = self.ptx.send(PlayCmd::Seek(at)); // (redraw the waterfall here at the new detail)
        }

        // transport
        ui.horizontal_wrapped(|ui| {
            let label = if playing { "⏸ Pause" } else { "▶ Play" };
            if ui.add(egui::Button::new(RichText::new(label).size(16.0))).clicked() {
                let _ = self.ptx.send(if playing { PlayCmd::Pause } else { PlayCmd::Play });
            }
            let mut p = self.seek.unwrap_or(pos_s);
            let r = ui.add(egui::Slider::new(&mut p, 0.0..=f.duration_s.max(0.1)).show_value(false));
            if r.dragged() {
                self.seek = Some(p);
            }
            if r.drag_stopped() || (r.changed() && !r.dragged()) {
                let _ = self.ptx.send(PlayCmd::Seek(p));
                self.seek = None;
            }
            let at = self.seek.unwrap_or(pos_s);
            ui.label(RichText::new(format!("{:>6.1} s  {}", at, if m.start_utc > 0.0 { timefmt::datetime(m.start_utc + at) } else { String::new() })).monospace());
            ui.separator();
            ui.label("output");
            let mut pan = self.s.play_pan;
            egui::ComboBox::from_id_salt("ppan").width(64.0).selected_text(pan.label()).show_ui(ui, |ui| {
                for x in Pan::ALL {
                    ui.selectable_value(&mut pan, x, x.label());
                }
            });
            if pan != self.s.play_pan {
                self.s.play_pan = pan;
                let _ = self.ptx.send(PlayCmd::Pan(pan));
            }
        });
        let nr0 = self.s.play_nr;
        if demod_controls(ui, &mut v, f.span, &mut self.s.volume, &meter, &mut self.s.play_nr) {
            let _ = self.ptx.send(PlayCmd::Volume(self.s.volume));
        }
        if self.s.play_nr != nr0 {
            let _ = self.ptx.send(PlayCmd::Nr(self.s.play_nr));
        }
        v.f_hz = v.f_hz.clamp(f.span.0, f.span.1);
        if v.mode != v0.mode && v.mode == Mode::Cw {
            self.s.play_cw = true; // (CW mode: its decoder on)
        }
        if v != v0 {
            let _ = self.ptx.send(PlayCmd::Vfo(v));
        }
        self.vfo = Some(v);
        ui.separator();
        self.play_decoders(ui, &f, pos_s);
        if playing {
            ui.ctx().request_repaint_after(Duration::from_millis(30));
        }
    }

    /// The recordings by day, as a timeline per band (like a CCTV recorder): pick a day, click a moment on a band's
    /// bar to play it from there. `now`: the file playing and the UTC time it is at (the playhead).
    fn browser(&mut self, ui: &mut egui::Ui, now: Option<(PathBuf, f64)>) {
        let root = PathBuf::from(&self.s.dir);
        if self.lib_scanned.is_none_or(|t| t.elapsed() >= Duration::from_secs(10)) {
            self.lib_days = self.lib.days(&root);
            if self.lib_day.is_none_or(|d| !self.lib_days.contains(&d)) {
                self.lib_day = self.lib_days.last().copied();
                self.tl_view = None;
            }
            self.lib_recs = self.lib_day.map(|d| self.lib.day(&root, d)).unwrap_or_default();
            self.lib_scanned = Some(Instant::now());
        }
        let mut day = self.lib_day;
        ui.horizontal_wrapped(|ui| {
            let i = day.and_then(|d| self.lib_days.iter().position(|x| *x == d));
            if ui.add_enabled(i.is_some_and(|i| i > 0), egui::Button::new("◀")).on_hover_text("the day before").clicked() {
                day = Some(self.lib_days[i.unwrap() - 1]);
            }
            let label = day.map_or("no recordings yet".to_string(), |(y, m, d)| format!("{y:04}-{m:02}-{d:02}"));
            egui::ComboBox::from_id_salt("lib_day").width(130.0).selected_text(label).show_ui(ui, |ui| {
                for d in self.lib_days.iter().rev() {
                    ui.selectable_value(&mut day, Some(*d), format!("{:04}-{:02}-{:02}", d.0, d.1, d.2));
                }
            });
            if ui.add_enabled(i.is_some_and(|i| i + 1 < self.lib_days.len()), egui::Button::new("▶")).on_hover_text("the day after").clicked() {
                day = Some(self.lib_days[i.unwrap() + 1]);
            }
            if ui.button("⟳").on_hover_text("look again (it also does every 10 s)").clicked() {
                self.lib_scanned = None;
            }
            if ui.button("Manage recordings…").on_hover_text("all your recordings: select unwanted ones (older than N days, a day, a band) and move them to the Trash").clicked() {
                self.open_manage();
            }
            ui.separator();
            if ui.add_enabled(day.is_some(), egui::Button::new("Whole day")).clicked() {
                self.tl_view = Some(crate::library::day_span(day.unwrap()));
            }
            if ui.add_enabled(self.tl_view.is_some(), egui::Button::new("Fit")).on_hover_text("fit the day's recordings").clicked() {
                self.tl_view = None;
            }
            ui.label(RichText::new(format!("{} recording(s) · in {}/YYYY/MM/DD · click a band's bar to play from that moment; wheel or pinch to zoom, drag to pan", self.lib_recs.len(), self.s.dir)).weak().size(11.0));
        });
        if day != self.lib_day {
            self.lib_day = day;
            self.tl_view = None;
            self.lib_recs = day.map(|d| self.lib.day(&root, d)).unwrap_or_default();
            self.dec.invalidate();
        }
        self.browser_decode_row(ui);
        let Some(dsel) = self.lib_day else { return };
        if self.lib_recs.is_empty() {
            return;
        }
        // rows: one per band, by frequency
        let mut bands: Vec<(String, f64)> = Vec::new();
        for r in &self.lib_recs {
            if !bands.iter().any(|b| b.0 == r.band) {
                bands.push((r.band.clone(), r.center_hz));
            }
        }
        bands.sort_by(|a, b| a.1.total_cmp(&b.1));
        let (d0, d1) = crate::library::day_span(dsel);
        let (t0, t1) = self.tl_view.unwrap_or_else(|| {
            let a = self.lib_recs.iter().map(|r| r.start).fold(f64::MAX, f64::min);
            let b = self.lib_recs.iter().map(|r| r.end()).fold(f64::MIN, f64::max);
            let pad = ((b - a) * 0.05).max(30.0);
            ((a - pad).max(d0), (b + pad).min(d1))
        });
        // switch band: the same moment on another band
        let playing_band = self.lib_recs.iter().find(|r| now.as_ref().is_some_and(|n| n.0 == r.path)).map(|r| r.band.clone());
        let mut switch: Option<String> = None;
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new("Listen to").strong());
            for (b, _) in &bands {
                if ui.add(egui::Button::selectable(playing_band.as_deref() == Some(b.as_str()), b)).on_hover_text("this band at the same moment").clicked() {
                    switch = Some(b.clone());
                }
            }
        });
        if let Some(b) = switch {
            let t = now.as_ref().map_or((t0 + t1) / 2.0, |n| n.1);
            self.goto_band = b.clone();
            self.play_from(&b, t, now.as_ref().map(|n| n.0.clone()));
        }
        let row_h = 18.0;
        let label_w = 110.0;
        let width = ui.available_width();
        let (rect, resp) = ui.allocate_exact_size(Vec2::new(width, 20.0 + row_h * bands.len() as f32), Sense::click_and_drag());
        let p = ui.painter_at(rect);
        let lane = egui::Rect::from_min_max(egui::pos2(rect.left() + label_w, rect.top() + 20.0), rect.max);
        let x_of = |t: f64| lane.left() + ((t - t0) / (t1 - t0)) as f32 * lane.width();
        let t_of = |x: f32| t0 + ((x - lane.left()) / lane.width()) as f64 * (t1 - t0);
        p.rect_filled(lane, 2.0, ui.visuals().extreme_bg_color);
        // time scale
        let span = t1 - t0;
        let step = [1.0, 2.0, 5.0, 10.0, 15.0, 30.0, 60.0, 120.0, 300.0, 600.0, 900.0, 1800.0, 3600.0, 7200.0, 10800.0, 21600.0]
            .into_iter()
            .find(|s| span / s <= 10.0)
            .unwrap_or(43200.0);
        let off = timefmt::offset(t0) as f64; // (ticks on the chosen zone's whole hours / minutes)
        let mut t = ((t0 + off) / step).ceil() * step - off;
        while t <= t1 {
            let x = x_of(t);
            let lbl = if step < 60.0 { timefmt::hms(t) } else { timefmt::hm(t) };
            p.line_segment([egui::pos2(x, rect.top() + 14.0), egui::pos2(x, rect.bottom())], Stroke::new(1.0, Color32::from_gray(70)));
            p.text(egui::pos2(x, rect.top()), Align2::CENTER_TOP, lbl, FontId::monospace(10.0), Color32::GRAY);
            t += step;
        }
        // bands and their recordings
        let mut hover: Option<usize> = None;
        let ptr = resp.hover_pos();
        for (bi, (name, _)) in bands.iter().enumerate() {
            let y = lane.top() + row_h * bi as f32;
            p.text(egui::pos2(rect.left() + 4.0, y + row_h / 2.0), Align2::LEFT_CENTER, name, FontId::proportional(12.0), ui.visuals().text_color());
            for (ri, r) in self.lib_recs.iter().enumerate().filter(|(_, r)| &r.band == name) {
                let (xa, xb) = (x_of(r.start).max(lane.left()), x_of(r.end()).min(lane.right()));
                if xb < lane.left() || xa > lane.right() {
                    continue;
                }
                let bar = egui::Rect::from_min_max(egui::pos2(xa, y + 3.0), egui::pos2(xb.max(xa + 3.0), y + row_h - 3.0));
                let playing = now.as_ref().is_some_and(|(f, _)| *f == r.path);
                let col = if playing { Color32::from_rgb(240, 120, 60) } else if r.gaps > 0 { AMBER } else { Color32::from_rgb(70, 150, 220) };
                p.rect_filled(bar, 2.0, col);
                // its decodes: a tick a period with any (FT8, FT4, WSPR)
                let mut last_x = f32::MIN;
                for t in self.dec.marks(&r.path) {
                    let x = x_of(t);
                    if x < bar.left() || x > bar.right() || x - last_x < 2.0 {
                        continue;
                    }
                    last_x = x;
                    p.line_segment([egui::pos2(x, bar.top()), egui::pos2(x, bar.top() + 4.0)], Stroke::new(1.0, Color32::from_white_alpha(200)));
                }
                if ptr.is_some_and(|q| bar.expand2(Vec2::new(2.0, 1.0)).contains(q)) {
                    hover = Some(ri);
                }
            }
        }
        // the playhead
        if let Some((_, tn)) = &now {
            if *tn >= t0 && *tn <= t1 {
                let x = x_of(*tn);
                p.line_segment([egui::pos2(x, lane.top()), egui::pos2(x, lane.bottom())], Stroke::new(1.5, Color32::from_rgb(255, 80, 80)));
            }
        }
        // zoom (wheel / pinch, around the pointer) and pan (drag)
        let clamp = |a: f64, b: f64| {
            let w = (b - a).clamp(10.0, d1 - d0);
            let c = ((a + b) / 2.0).clamp(d0 + w / 2.0, d1 - w / 2.0);
            (c - w / 2.0, c + w / 2.0)
        };
        if resp.hovered() {
            let (scroll, pinch) = ui.input(|i| (i.smooth_scroll_delta, i.zoom_delta()));
            let mut k = 1.0 / pinch as f64;
            if scroll.y.abs() > scroll.x.abs() {
                k *= (-scroll.y as f64 * 0.003).exp();
            }
            let at = ptr.map_or((t0 + t1) / 2.0, |q| t_of(q.x));
            if (k - 1.0).abs() > 1e-4 {
                self.tl_view = Some(clamp(at - (at - t0) * k, at + (t1 - at) * k));
            } else if scroll.x.abs() > 0.5 {
                let d = -scroll.x as f64 / lane.width() as f64 * (t1 - t0);
                self.tl_view = Some(clamp(t0 + d, t1 + d));
            }
        }
        if resp.dragged() {
            let d = -resp.drag_delta().x as f64 / lane.width() as f64 * (t1 - t0);
            self.tl_view = Some(clamp(t0 + d, t1 + d));
        }
        // a click on a band's row where it wasn't recording: play from the next recording on that band
        if resp.clicked() && hover.is_none() {
            if let Some(q) = ptr {
                let bi = ((q.y - lane.top()) / row_h).floor();
                if q.x >= lane.left() && bi >= 0.0 && (bi as usize) < bands.len() {
                    let band = bands[bi as usize].0.clone();
                    self.play_from(&band, t_of(q.x), now.as_ref().map(|n| n.0.clone()));
                }
            }
        }
        // go to a time (the chosen zone) on a band
        ui.horizontal_wrapped(|ui| {
            ui.label("Go to");
            ui.add(egui::TextEdit::singleline(&mut self.goto_time).desired_width(70.0).hint_text("HH:MM:SS"));
            ui.label(timefmt::zone(d0));
            if self.goto_band.is_empty() || !bands.iter().any(|b| b.0 == self.goto_band) {
                self.goto_band = self.lib_recs.iter().find(|r| now.as_ref().is_some_and(|n| n.0 == r.path)).map_or_else(|| bands[0].0.clone(), |r| r.band.clone());
            }
            let before = self.goto_band.clone();
            egui::ComboBox::from_id_salt("goto_band").width(110.0).selected_text(&self.goto_band).show_ui(ui, |ui| {
                for (b, _) in &bands {
                    ui.selectable_value(&mut self.goto_band, b.clone(), b);
                }
            });
            if self.goto_band != before {
                if let Some((f, t)) = now.clone() {
                    let b = self.goto_band.clone();
                    self.play_from(&b, t, Some(f)); // (playing: switch to that band at the same moment)
                }
            }
            let at = timefmt::parse_time(&self.goto_time);
            let go = ui.add_enabled(at.is_some(), egui::Button::new("▶ Play from")).on_hover_text("this day, at that time, on that band (or its next recording after it)").clicked()
                || (at.is_some() && ui.input(|i| i.key_pressed(egui::Key::Enter)) && ui.memory(|m| m.focused().is_none()));
            if go {
                let band = self.goto_band.clone();
                let t = d0 + at.unwrap();
                self.play_from(&band, t, now.as_ref().map(|n| n.0.clone()));
            }
            if let Some((m, ok)) = &self.goto_msg {
                ui.colored_label(if *ok { ui.visuals().weak_text_color() } else { AMBER }, m);
            }
        });
        if let (Some(ri), Some(q)) = (hover, ptr) {
            let r = &self.lib_recs[ri];
            let fmt = timefmt::hms;
            let tip = format!(
                "{} · {} · {}–{} {} ({:.0} s){}\nclick to play from {}",
                r.band,
                fmt_freq(r.center_hz),
                fmt(r.start),
                fmt(r.end()),
                timefmt::zone(r.start),
                r.dur,
                if r.gaps > 0 { format!(" · {} samples zero-filled", r.gaps) } else { String::new() },
                fmt(t_of(q.x).clamp(r.start, r.end()))
            );
            resp.clone().on_hover_text_at_pointer(tip);
            if resp.clicked() {
                let off = (t_of(q.x) - r.start).clamp(0.0, (r.dur - 0.5).max(0.0));
                let path = r.path.clone();
                if now.as_ref().is_none_or(|(f, _)| *f != path) {
                    self.open_file(path);
                }
                let _ = self.ptx.send(PlayCmd::Seek(off));
                let _ = self.ptx.send(PlayCmd::Play);
            }
        }
    }

    fn open_manage(&mut self) {
        let older = if self.manage.older_days == 0 { 30 } else { self.manage.older_days };
        self.manage = Manage { open: true, older_days: older, period: self.manage.period, ..Default::default() };
    }

    /// All the recordings, by day: select unwanted ones (older than N days, a day, a band, by hand) and move them to
    /// the Trash or delete them, after a confirmation that says what and how much. Recordings in progress can't be
    /// selected; the one playing is closed first.
    fn manage_window(&mut self, ctx: &egui::Context) {
        let root = PathBuf::from(&self.s.dir);
        if self.manage.scanned.is_none_or(|t| t.elapsed() >= Duration::from_secs(15)) && self.manage.job.is_none() {
            self.manage.recs = self.lib.all(&root);
            self.manage.scanned = Some(Instant::now());
        }
        let playing = self.pst.lock().unwrap().file.as_ref().map(|f| f.path.clone());
        let recording_now: Vec<PathBuf> = if self.recording() {
            self.rec.as_ref().map(|r| r.status.lock().unwrap().bands.iter().filter_map(|b| b.file.clone()).collect()).unwrap_or_default()
        } else {
            Vec::new()
        };
        let now = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0.0, |d| d.as_secs_f64());
        let day_of = |r: &crate::library::Rec| timefmt::date(r.start);
        let older_cut = now - self.manage.older_days as f64 * 86400.0;
        // what the list shows (the period and the bands); what is selected is the user's (it may include hidden ones)
        let shown: Vec<&crate::library::Rec> = self
            .manage
            .recs
            .iter()
            .filter(|r| !self.manage.hidden_bands.contains(&r.band))
            .filter(|r| match self.manage.period {
                Period::All => true,
                Period::Last7 => r.start >= now - 7.0 * 86400.0,
                Period::Last30 => r.start >= now - 30.0 * 86400.0,
                Period::Older => r.end() < older_cut,
            })
            .collect();
        let total_bytes: u64 = self.manage.recs.iter().map(|r| r.bytes).sum();
        let sel: Vec<&crate::library::Rec> = self.manage.recs.iter().filter(|r| self.manage.sel.contains(&r.path)).collect();
        let sel_bytes: u64 = sel.iter().map(|r| r.bytes).sum();
        let disk = crate::recorder::disk_space(&root);
        let mut bands: Vec<(String, f64)> = Vec::new();
        for r in &self.manage.recs {
            if !bands.iter().any(|b| b.0 == r.band) {
                bands.push((r.band.clone(), r.center_hz));
            }
        }
        bands.sort_by(|a, b| a.1.total_cmp(&b.1));
        let job = self.manage.job.clone();
        let mut close = false;
        let mut start_delete = false;
        let resp = egui::Modal::new(egui::Id::new("manage_recordings")).show(ctx, |ui| {
            ui.set_width(820.0f32.min(ctx.content_rect().width() - 60.0));
            ui.heading("Recordings");
            ui.label(format!(
                "{} recording{} · {}{}",
                self.manage.recs.len(),
                if self.manage.recs.len() == 1 { "" } else { "s" },
                fmt_bytes(total_bytes),
                disk.map_or(String::new(), |(f, t)| format!(" · disk: {} free of {}", fmt_bytes(f), fmt_bytes(t)))
            ));
            ui.label(RichText::new(format!("in {}", root.display())).weak().size(11.0));
            ui.separator();
            // a delete running: its progress only
            if let Some(j) = &job {
                let (done, total, fin) = j.lock().unwrap().clone();
                match fin {
                    None => {
                        ui.add(egui::ProgressBar::new(done as f32 / total.max(1) as f32).text(format!("{} {done} of {total}…", if self.manage.permanent { "deleting" } else { "moving to the Trash" })));
                        ctx.request_repaint_after(Duration::from_millis(100));
                    }
                    Some(m) => {
                        self.manage.msg = Some(m);
                        self.manage.job = None;
                        self.manage.sel.clear();
                        self.manage.scanned = None;
                        self.lib.forget();
                        self.lib_scanned = None;
                    }
                }
                return;
            }
            // the confirmation: what, how much, where it goes
            if self.manage.confirm {
                let n = sel.len();
                let (first, last) = sel.iter().fold((f64::MAX, f64::MIN), |(a, b), r| (a.min(r.start), b.max(r.start)));
                let (d1, d2) = (timefmt::date(first), timefmt::date(last));
                let span = if d1 == d2 { format!("{:04}-{:02}-{:02}", d1.0, d1.1, d1.2) } else { format!("{:04}-{:02}-{:02} to {:04}-{:02}-{:02}", d1.0, d1.1, d1.2, d2.0, d2.1, d2.2) };
                let verb = if self.manage.permanent { "Delete" } else { "Move" };
                ui.add_space(6.0);
                ui.label(RichText::new(format!("{verb} {n} recording{} ({}, {span}){}?", if n == 1 { "" } else { "s" }, fmt_bytes(sel_bytes), if self.manage.permanent { " permanently" } else { " to the Trash" })).size(17.0).strong());
                ui.add_space(4.0);
                if self.manage.permanent {
                    ui.colored_label(RED, "This can't be undone: the files are gone, and the space is free at once.");
                } else {
                    ui.label("You can put them back from the Trash (the Recycle Bin on Windows) until it is emptied.");
                    ui.label(RichText::new("The space is freed when the Trash is emptied.").weak());
                }
                if playing.as_ref().is_some_and(|p| self.manage.sel.contains(p)) {
                    ui.colored_label(AMBER, "The recording playing now is among them: it will be closed first.");
                }
                ui.add_space(4.0);
                ui.checkbox(&mut self.manage.permanent, "Delete permanently instead (frees the space now)");
                ui.add_space(8.0);
                ui.horizontal(|ui| {
                    let label = if self.manage.permanent { format!("Delete {n} permanently") } else { format!("Move {n} to the Trash") };
                    if ui.add(egui::Button::new(RichText::new(label).strong()).fill(RED)).clicked() {
                        start_delete = true;
                    }
                    if ui.button("Cancel").clicked() {
                        self.manage.confirm = false;
                    }
                });
                return;
            }
            // quick selections
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new("Select").strong());
                ui.add(egui::DragValue::new(&mut self.manage.older_days).range(1..=3650).suffix(" days"));
                if ui.button("older than that").on_hover_text("tick every recording that ended before then (on the bands shown)").clicked() {
                    self.manage.sel = shown_all(&self.manage.recs, &self.manage.hidden_bands, &recording_now).filter(|r| r.end() < older_cut).map(|r| r.path.clone()).collect();
                }
                if let Some(d) = self.lib_day {
                    if ui.button(format!("{:04}-{:02}-{:02}", d.0, d.1, d.2)).on_hover_text("the day open in the browser").clicked() {
                        self.manage.sel = shown_all(&self.manage.recs, &self.manage.hidden_bands, &recording_now).filter(|r| day_of(r) == d).map(|r| r.path.clone()).collect();
                    }
                }
                if ui.button("everything shown").clicked() {
                    self.manage.sel = shown.iter().filter(|r| !recording_now.contains(&r.path)).map(|r| r.path.clone()).collect();
                }
                if ui.button("none").clicked() {
                    self.manage.sel.clear();
                }
            });
            // what is shown
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new("Show").strong());
                let mut p = self.manage.period;
                ui.selectable_value(&mut p, Period::All, "all");
                ui.selectable_value(&mut p, Period::Last7, "last 7 days");
                ui.selectable_value(&mut p, Period::Last30, "last 30 days");
                ui.selectable_value(&mut p, Period::Older, format!("older than {} days", self.manage.older_days));
                self.manage.period = p;
                ui.separator();
                for (b, _) in &bands {
                    let on = !self.manage.hidden_bands.contains(b);
                    if ui.add(egui::Button::selectable(on, b)).on_hover_text("show or hide this band's recordings").clicked() {
                        if on {
                            self.manage.hidden_bands.insert(b.clone());
                        } else {
                            self.manage.hidden_bands.remove(b);
                        }
                    }
                }
            });
            ui.separator();
            // by day, newest first: a tick for the whole day, its files when expanded
            let mut days: Vec<(crate::library::Day, Vec<&crate::library::Rec>)> = Vec::new();
            for r in &shown {
                let d = day_of(r);
                match days.iter_mut().find(|x| x.0 == d) {
                    Some(x) => x.1.push(r),
                    None => days.push((d, vec![r])),
                }
            }
            egui::ScrollArea::vertical().max_height((ctx.content_rect().height() * 0.5).max(220.0)).show(ui, |ui| {
                if days.is_empty() {
                    ui.label(RichText::new("No recordings here.").weak());
                }
                for (d, rs) in &days {
                    let selectable: Vec<&PathBuf> = rs.iter().filter(|r| !recording_now.contains(&r.path)).map(|r| &r.path).collect();
                    let nsel = selectable.iter().filter(|p| self.manage.sel.contains(**p)).count();
                    let bytes: u64 = rs.iter().map(|r| r.bytes).sum();
                    ui.horizontal(|ui| {
                        let mut all = nsel > 0 && nsel == selectable.len();
                        let cb = egui::Checkbox::without_text(&mut all).indeterminate(nsel > 0 && nsel < selectable.len());
                        if ui.add_enabled(!selectable.is_empty(), cb).on_hover_text("the whole day").changed() {
                            for p in &selectable {
                                if all {
                                    self.manage.sel.insert((*p).clone());
                                } else {
                                    self.manage.sel.remove(*p);
                                }
                            }
                        }
                        let open = self.manage.expanded.contains(d);
                        let arrow = if open { "⏷" } else { "⏵" };
                        let t = format!("{arrow} {:04}-{:02}-{:02}   {} recording{} · {}{}", d.0, d.1, d.2, rs.len(), if rs.len() == 1 { "" } else { "s" }, fmt_bytes(bytes), if nsel > 0 { format!(" · {nsel} selected") } else { String::new() });
                        if ui.add(egui::Label::new(RichText::new(t).strong()).sense(Sense::click())).on_hover_text("show / hide its recordings").clicked() {
                            if open {
                                self.manage.expanded.remove(d);
                            } else {
                                self.manage.expanded.insert(*d);
                            }
                        }
                    });
                    if self.manage.expanded.contains(d) {
                        egui::Grid::new(("mg", d.0, d.1, d.2)).striped(true).spacing([12.0, 2.0]).show(ui, |ui| {
                            for r in rs {
                                let busy = recording_now.contains(&r.path);
                                let mut on = self.manage.sel.contains(&r.path);
                                ui.add_space(14.0);
                                if ui.add_enabled(!busy, egui::Checkbox::without_text(&mut on)).changed() {
                                    if on {
                                        self.manage.sel.insert(r.path.clone());
                                    } else {
                                        self.manage.sel.remove(&r.path);
                                    }
                                }
                                ui.label(&r.band);
                                ui.label(format!("{}–{}", timefmt::hms(r.start), timefmt::hms(r.end())));
                                let du = r.dur;
                                ui.label(if du >= 3600.0 { format!("{} h {:02} m", (du / 3600.0) as u64, (du % 3600.0 / 60.0) as u64) } else { format!("{} m {:02} s", (du / 60.0) as u64, (du % 60.0) as u64) });
                                ui.label(fmt_bytes(r.bytes));
                                ui.label(r.path.extension().map(|x| x.to_string_lossy().to_uppercase()).unwrap_or_default());
                                if busy {
                                    ui.colored_label(GREEN, "recording now");
                                } else if playing.as_ref() == Some(&r.path) {
                                    ui.colored_label(AMBER, "playing");
                                } else if r.gaps > 0 {
                                    ui.colored_label(AMBER, "has gaps");
                                } else {
                                    ui.label("");
                                }
                                ui.end_row();
                            }
                        });
                    }
                }
            });
            ui.separator();
            ui.horizontal_wrapped(|ui| {
                let after = disk.map(|(f, _)| f + sel_bytes);
                ui.label(RichText::new(format!(
                    "{} selected · {}{}",
                    sel.len(),
                    fmt_bytes(sel_bytes),
                    after.filter(|_| !sel.is_empty()).map_or(String::new(), |a| format!(" → {} free afterwards", fmt_bytes(a)))
                )).strong());
                if ui.add_enabled(!sel.is_empty(), egui::Button::new("Move to Trash…")).clicked() {
                    self.manage.permanent = false;
                    self.manage.confirm = true;
                }
                if ui.add_enabled(!sel.is_empty(), egui::Button::new("Delete…")).on_hover_text("permanently (asked first)").clicked() {
                    self.manage.permanent = true;
                    self.manage.confirm = true;
                }
                if let Some(d) = self.lib_day {
                    if ui.button("Show folder").on_hover_text("the day open in the browser, in Finder / Explorer / your file manager").clicked() {
                        let dir = self.manage.recs.iter().find(|r| day_of(r) == d).and_then(|r| r.path.parent().map(|p| p.to_path_buf())).unwrap_or_else(|| root.clone());
                        open_url(&dir.display().to_string());
                    }
                }
                if ui.button("Close").clicked() {
                    close = true;
                }
            });
            if let Some((m, ok)) = &self.manage.msg {
                ui.colored_label(if *ok { GREEN } else { RED }, m);
            }
        });
        if start_delete {
            let paths: Vec<PathBuf> = self.manage.recs.iter().filter(|r| self.manage.sel.contains(&r.path) && !recording_now.contains(&r.path)).map(|r| r.path.clone()).collect();
            if playing.as_ref().is_some_and(|p| paths.contains(p)) {
                let _ = self.ptx.send(PlayCmd::Close);
                std::thread::sleep(Duration::from_millis(100)); // (the player lets go of the file)
            }
            let bytes: u64 = self.manage.recs.iter().filter(|r| paths.contains(&r.path)).map(|r| r.bytes).sum();
            let st = Arc::new(Mutex::new((0usize, paths.len(), None)));
            self.manage.job = Some(st.clone());
            self.manage.confirm = false;
            let (permanent, ctx2) = (self.manage.permanent, ctx.clone());
            std::thread::spawn(move || {
                let mut failed: Vec<String> = Vec::new();
                for (k, chunk) in paths.chunks(25).enumerate() {
                    let r = if permanent {
                        chunk.iter().try_for_each(|p| std::fs::remove_file(p).map_err(|e| e.to_string()))
                    } else {
                        trash::delete_all(chunk).map_err(|e| e.to_string())
                    };
                    if let Err(e) = r {
                        failed.push(e);
                    }
                    st.lock().unwrap().0 = ((k + 1) * 25).min(paths.len());
                    ctx2.request_repaint();
                }
                // day folders left empty go too (krec's YYYY/MM/DD under the recordings folder only)
                for p in &paths {
                    let mut d = p.parent().map(|d| d.to_path_buf());
                    for _ in 0..3 {
                        match d {
                            Some(ref dir) if dir.starts_with(&root) && dir != &root && std::fs::remove_dir(dir).is_ok() => d = dir.parent().map(|x| x.to_path_buf()),
                            _ => break,
                        }
                    }
                }
                let n = paths.len();
                let what = if permanent { "deleted" } else { "moved to the Trash" };
                st.lock().unwrap().2 = Some(if failed.is_empty() {
                    (format!("{n} recording{} ({}) {what}", if n == 1 { "" } else { "s" }, fmt_bytes(bytes)), true)
                } else {
                    (format!("some couldn't be {what}: {}", failed.join("; ")), false)
                });
                ctx2.request_repaint();
            });
        }
        if close || (resp.should_close() && !self.manage.confirm && self.manage.job.is_none()) {
            self.manage.open = false;
        } else if resp.should_close() && self.manage.confirm {
            self.manage.confirm = false; // (Escape / a click outside while asking: back to the list)
        }
    }

    /// Play `band` from instant `t` (UTC seconds): the recording covering it, else the band's next one that day.
    fn play_from(&mut self, band: &str, t: f64, playing: Option<PathBuf>) {
        let mut on: Vec<&crate::library::Rec> = self.lib_recs.iter().filter(|r| r.band == band).collect();
        on.sort_by(|a, b| a.start.total_cmp(&b.start));
        let pick = on
            .iter()
            .find(|r| r.start <= t && t < r.end())
            .map(|r| (*r, t - r.start))
            .or_else(|| on.iter().find(|r| r.start > t).map(|r| (*r, 0.0)))
            .map(|(r, off)| (r.clone(), off));
        match pick {
            Some((r, off)) => {
                self.goto_msg = Some(if off == 0.0 && r.start > t + 0.5 {
                    (format!("nothing on {band} at {}: playing from {}", timefmt::hms(t), timefmt::hms(r.start)), false)
                } else {
                    (format!("{band} from {} {}", timefmt::hms(r.start + off), timefmt::zone(t)), true)
                });
                let path = r.path.clone();
                if playing.as_ref() != Some(&path) {
                    let carry = self.vfo; // (mode, passband, AGC, NB / notch / NR, squelch go along; the dial moves)
                    self.open_file(path);
                    if let Some(mut v) = carry {
                        let same_band = self.lib_recs.iter().any(|x| Some(&x.path) == playing.as_ref() && x.band == r.band);
                        if !same_band {
                            v.f_hz = r.center_hz;
                        }
                        let _ = self.ptx.send(PlayCmd::Vfo(v));
                        self.vfo = Some(v);
                    }
                }
                let _ = self.ptx.send(PlayCmd::Seek(off.min((r.dur - 0.5).max(0.0))));
                let _ = self.ptx.send(PlayCmd::Play);
            }
            None => self.goto_msg = Some((format!("nothing on {band} at or after {} that day", timefmt::hms(t)), false)),
        }
    }

    // ---------------------------------------------------------------- Live
    fn send_vfo(&self, g: &GVfo) {
        if g.lv.band != usize::MAX {
            let _ = self.live.tx.send(LiveIn::Vfo(g.lv));
        }
    }
    /// The bands the live thread needs: every band with a VFO, and the one whose waterfall is shown.
    /// Every frame while a session runs, whatever tab is shown: VFOs follow their bands by name, the bands ticked for
    /// FT8 / FT4 / WSPR are decoded, and the live thread gets every band it needs (VFOs, decoding, the band in view).
    /// So VFOs (CW too) and decoding go on from the session's start, the Live tab shown or not.
    fn sync_live(&mut self) {
        let Some(st) = self.rec.as_ref().filter(|r| !r.finished()).map(|r| r.status.lock().unwrap().clone()) else { return };
        // VFOs follow their band by name (a new session may order the bands differently)
        let mut resend = Vec::new();
        for (i, g) in self.vfos.iter_mut().enumerate() {
            let k = st.bands.iter().position(|b| b.name == g.band_name && b.state == BandState::Recording).unwrap_or(usize::MAX);
            if k != g.lv.band {
                g.lv.band = k;
                resend.push(i);
            }
        }
        for i in resend {
            self.send_vfo(&self.vfos[i].clone());
        }
        self.live_dec_idx = (0..st.bands.len())
            .filter(|&k| st.bands[k].state == BandState::Recording && self.s.live_decode.contains(&st.bands[k].name))
            .filter(|&k| !crate::decode::dials_in((st.bands[k].center_hz - 0.4 * st.bands[k].fs, st.bands[k].center_hz + 0.4 * st.bands[k].fs)).is_empty())
            .collect();
        let mask = self.live_dec_idx.iter().filter(|&&k| k < 32).fold(0u32, |m, &k| m | 1 << k);
        if self.live_dec_sent != Some(mask) {
            let _ = self.live.tx.send(LiveIn::Decode(mask));
            self.live_dec_sent = Some(mask);
        }
        self.update_mask();
    }
    fn update_mask(&self) {
        let bands = self.vfos.iter().map(|g| g.lv.band).filter(|&b| b != usize::MAX).chain(self.live_focus).chain(self.live_dec_idx.iter().copied());
        self.live.set_mask(bands);
    }
    fn live_tab(&mut self, ui: &mut egui::Ui) {
        let busy = self.recording();
        let rec_status = self.rec.as_ref().map(|r| r.status.lock().unwrap().clone());
        ui.horizontal_wrapped(|ui| {
            let lim = self.limits();
            let p = plan(&self.s.bands, &lim);
            self.session_buttons(ui, &p, lim);
            ui.separator();
            let label = if self.live_master { "🔊 Live sound on" } else { "🔇 Live sound off" };
            if ui.add(egui::Button::new(RichText::new(label).size(15.0)).selected(self.live_master)).clicked() {
                self.live_master = !self.live_master;
                let _ = self.live.tx.send(LiveIn::Master(self.live_master));
            }
            let d = self.live.dropped.load(std::sync::atomic::Ordering::Relaxed);
            if d > 0 {
                ui.colored_label(AMBER, format!("{d} samples skipped: this PC fell behind"));
            }
        });
        if !busy {
            ui.add_space(8.0);
            ui.label("Nothing is streaming. Start the bands set on the Record tab: those ticked \"on\" stream (listen here), those also ticked \"rec\" are recorded.");
            if let Some(st) = rec_status.as_ref().filter(|s| s.phase == Phase::Failed) {
                ui.colored_label(RED, &st.message);
            }
            if !self.vfos.is_empty() {
                ui.label(RichText::new(format!("{} VFO(s) are kept for when the bands stream again.", self.vfos.len())).weak());
            }
            return;
        }
        let st = rec_status.unwrap();
        // the bands streaming: pick the one to look at
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new("Band").strong());
            // by frequency, low to high (the session's own order is the DDCs')
            let mut order: Vec<usize> = (0..st.bands.len()).collect();
            order.sort_by(|&x, &y| st.bands[x].center_hz.total_cmp(&st.bands[y].center_hz));
            for k in order {
                let b = &st.bands[k];
                let running = b.state == BandState::Recording;
                let rec = self.s.bands.iter().find(|x| x.name == b.name).is_some_and(|x| x.record);
                let nv = self.vfos.iter().filter(|g| g.lv.band == k).count();
                let label = format!("{}{}{}", b.name, if nv > 0 { format!(" ({nv})") } else { String::new() }, if rec { " ●" } else { "" });
                let tip = format!("{}{}", if rec { "streaming and recording" } else { "streaming (not recorded)" }, if nv > 0 { format!(", {nv} VFO(s)") } else { String::new() });
                if ui.add_enabled(running, egui::Button::selectable(self.live_focus == Some(k), label)).on_hover_text(tip).clicked() && self.live_focus != Some(k) {
                    self.live_focus = Some(k);
                    self.live_wf.clear();
                    let _ = self.live.tx.send(LiveIn::Focus(Some(k)));
                    // the band's own VFO is the one tuned now (the first, if it has several)
                    if let Some(g) = self.vfos.iter().find(|g| g.lv.band == k) {
                        self.sel_vfo = Some(g.lv.id);
                    }
                }
            }
        });
        // FT8 / FT4 / WSPR, decoded live on the bands ticked (each on every dial in it)
        let decodable: Vec<usize> = {
            let mut v: Vec<usize> = (0..st.bands.len())
                .filter(|&k| st.bands[k].state == BandState::Recording)
                .filter(|&k| !crate::decode::dials_in((st.bands[k].center_hz - 0.4 * st.bands[k].fs, st.bands[k].center_hz + 0.4 * st.bands[k].fs)).is_empty())
                .collect();
            v.sort_by(|&x, &y| st.bands[x].center_hz.total_cmp(&st.bands[y].center_hz));
            v
        };
        if !decodable.is_empty() {
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new("Decode FT8 · FT4 · WSPR").strong());
                for &k in &decodable {
                    let name = st.bands[k].name.clone();
                    let mut on = self.s.live_decode.contains(&name);
                    if ui.toggle_value(&mut on, &name).on_hover_text("decode this band's FT8, FT4 and WSPR dials as they come").changed() {
                        if on {
                            self.s.live_decode.push(name);
                        } else {
                            self.s.live_decode.retain(|n| *n != name);
                        }
                    }
                }
                ui.separator();
                if ui.small_button("All").clicked() {
                    for &k in &decodable {
                        if !self.s.live_decode.contains(&st.bands[k].name) {
                            self.s.live_decode.push(st.bands[k].name.clone());
                        }
                    }
                }
                if ui.small_button("None").clicked() {
                    self.s.live_decode.clear();
                }
                ui.label(RichText::new("(the decodes show below, for the band you're looking at)").weak().small());
            });
        }
        self.sync_live(); // (the ticks just changed take effect at once)
        if self.live_focus.is_none() {
            if let Some(k) = self.vfos.iter().map(|g| g.lv.band).find(|&b| b != usize::MAX).or_else(|| st.bands.iter().position(|b| b.state == BandState::Recording)) {
                self.live_focus = Some(k);
                let _ = self.live.tx.send(LiveIn::Focus(Some(k)));
            }
        }
        self.update_mask();
        let (bands, rows, meters) = {
            let mut l = self.live_st.lock().unwrap();
            (l.bands.clone(), std::mem::take(&mut l.rows), l.meters.clone())
        };
        for r in rows {
            self.live_wf.push(&r.codes, r.f0, r.f1);
        }
        let Some(fk) = self.live_focus else { return };
        let Some(bl) = bands.get(&fk).cloned() else {
            ui.label(format!("starting {}…", st.bands.get(fk).map_or("", |b| b.name.as_str())));
            ui.ctx().request_repaint_after(Duration::from_millis(100));
            return;
        };
        let span = bl.span();
        ui.label(format!("{} · centre {} · {:.1} kS/s · {}", bl.name, fmt_freq(bl.fc), bl.fs / 1e3, if bl.utc > 0.0 { timefmt::datetime(bl.utc) } else { String::new() }));

        // the waterfall: the selected VFO tunes here; other VFOs on this band are marked
        let sel = self.vfos.iter().position(|g| Some(g.lv.id) == self.sel_vfo);
        let on_band = sel.filter(|&i| self.vfos[i].lv.band == fk);
        let others: Vec<(f64, f64, f64)> = self.vfos.iter().enumerate().filter(|(i, g)| g.lv.band == fk && Some(*i) != on_band).map(|(_, g)| (g.lv.v.f_hz, g.lv.v.lo, g.lv.v.hi)).collect();
        let mut v = on_band.map_or_else(|| VfoSettings::new(f64::NAN, ko_dsp::Mode::Usb), |i| self.vfos[i].lv.v);
        let before = v;
        let fft0 = self.s.fft_size;
        let clicked = tuner(ui, &mut self.live_wf, &mut v, span, (bl.fc - bl.fs / 2.0, bl.fc + bl.fs / 2.0), &others, &mut self.s.fft_size, bl.fs, &mut self.s.spec_frac);
        if self.s.fft_size != fft0 {
            let _ = self.live.tx.send(LiveIn::Fft(self.s.fft_size));
            let _ = self.ptx.send(PlayCmd::Fft(self.s.fft_size));
        }
        if clicked && on_band.is_none() {
            // a click on a band with no VFO selected on it: a new VFO here, set as the selected one was (mode,
            // passband, CW decoding, output); a VFO on another band stays where it is
            let tmpl = sel.map(|i| self.vfos[i].clone());
            self.add_vfo(fk, &bl.name, v.f_hz);
            if let Some(t) = tmpl {
                let n = self.vfos.last_mut().unwrap();
                let f = n.lv.v.f_hz;
                n.lv.v = t.lv.v;
                n.lv.v.f_hz = f;
                (n.lv.cw, n.lv.pan, n.lv.volume) = (t.lv.cw, t.lv.pan, t.lv.volume);
                let g = n.clone();
                self.send_vfo(&g);
            }
        } else if let Some(i) = on_band {
            if v != before {
                self.vfos[i].lv.v = v;
                let g = self.vfos[i].clone();
                self.send_vfo(&g);
            }
        }

        // the VFOs
        ui.horizontal_wrapped(|ui| {
            if ui.button(format!("+ Add a VFO on {}", bl.name)).clicked() {
                let f = sel.map(|i| self.vfos[i].lv.v.f_hz).filter(|f| *f >= span.0 && *f <= span.1).map_or(bl.fc, |f| f + 3000.0);
                self.add_vfo(fk, &bl.name, f.clamp(span.0, span.1));
            }
            ui.label(RichText::new("Click a VFO's row to tune it; click the waterfall to tune this band's VFO there (a band without one gets a new VFO).").weak());
        });
        let mut remove = None;
        let mut changed = Vec::new();
        let top_hz = self.limits().board.max_center_hz(); // (a VFO whose band has gone: anywhere the board tunes)
        egui::ScrollArea::horizontal().id_salt("vfos_scroll").show(ui, |ui| egui::Grid::new("vfos").striped(true).spacing([10.0, 3.0]).show(ui, |ui| {
            for h in ["", "band", "dial", "mode", "output", "volume", "mute", "CW", "signal", ""] {
                ui.label(RichText::new(h).strong());
            }
            ui.end_row();
            for (i, g) in self.vfos.iter_mut().enumerate() {
                let active = g.lv.band != usize::MAX;
                let mut c = false;
                if ui.radio(self.sel_vfo == Some(g.lv.id), "").clicked() {
                    self.sel_vfo = Some(g.lv.id);
                    if active && self.live_focus != Some(g.lv.band) {
                        self.live_focus = Some(g.lv.band);
                        self.live_wf.clear();
                        let _ = self.live.tx.send(LiveIn::Focus(Some(g.lv.band)));
                    }
                }
                ui.label(if active { g.band_name.clone() } else { format!("{} (not streaming)", g.band_name) });
                let bspan = bands.get(&g.lv.band).map_or((0.0, top_hz), |b| b.span());
                let mut khz = g.lv.v.f_hz / 1e3;
                if ui.add(egui::DragValue::new(&mut khz).speed(0.01).max_decimals(3).min_decimals(3).range(bspan.0 / 1e3..=bspan.1 / 1e3).suffix(" kHz")).changed() {
                    g.lv.v.f_hz = khz * 1e3;
                    c = true;
                }
                let mut mode = g.lv.v.mode;
                egui::ComboBox::from_id_salt(("vmode", g.lv.id)).width(90.0).selected_text(mode.label()).show_ui(ui, |ui| {
                    for md in ko_dsp::Mode::ALL {
                        ui.selectable_value(&mut mode, md, md.label());
                    }
                });
                if mode != g.lv.v.mode {
                    g.lv.v.mode = mode;
                    (g.lv.v.lo, g.lv.v.hi) = mode.default_passband();
                    if mode == ko_dsp::Mode::Cw {
                        g.lv.cw = true; // (CW mode: its decoder on; untick to stop it)
                    }
                    c = true;
                }
                let mut pan = g.lv.pan;
                egui::ComboBox::from_id_salt(("vpan", g.lv.id)).width(64.0).selected_text(pan.label()).show_ui(ui, |ui| {
                    for x in Pan::ALL {
                        ui.selectable_value(&mut pan, x, x.label());
                    }
                });
                if pan != g.lv.pan {
                    g.lv.pan = pan;
                    c = true;
                }
                c |= ui.add(egui::Slider::new(&mut g.lv.volume, 0.0..=1.5).show_value(false)).changed();
                c |= ui.checkbox(&mut g.lv.mute, "").changed();
                c |= ui.checkbox(&mut g.lv.cw, "").on_hover_text("decode CW on this VFO (UberSDR's morse decoder: its neural network, any speed); its text shows below").changed();
                // fixed width and padded digits, so the column (and the ✖ after it) stays put as the numbers change
                let txt = match meters.get(&g.lv.id) {
                    Some(m) if active => format!("{:>5.0} dBFS  SNR {:>4.0} dB", m.level_db.clamp(-999.0, 99.0), m.snr_db.clamp(-99.0, 999.0)),
                    _ => format!("{:>5} dBFS  SNR {:>4} dB", "–", "–"),
                };
                // left-aligned in a fixed cell (centred, a shorter text sat elsewhere), the same length whatever the
                // numbers, in monospace: nothing moves as they change
                ui.allocate_ui_with_layout(Vec2::new(200.0, 18.0), egui::Layout::left_to_right(egui::Align::Center), |ui| {
                    ui.set_min_width(200.0);
                    ui.add(egui::Label::new(RichText::new(txt).monospace()).truncate());
                });
                if ui.small_button("✖").on_hover_text("remove this VFO").clicked() {
                    remove = Some(i);
                }
                ui.end_row();
                if c {
                    changed.push(i);
                }
            }
        }));
        for i in changed {
            let g = self.vfos[i].clone();
            self.send_vfo(&g);
        }
        if let Some(i) = remove {
            let g = self.vfos.remove(i);
            let _ = self.live.tx.send(LiveIn::Remove(g.lv.id));
            if self.sel_vfo == Some(g.lv.id) {
                self.sel_vfo = self.vfos.first().map(|g| g.lv.id);
            }
        }
        // the selected VFO's demodulator settings
        if let Some(i) = self.vfos.iter().position(|g| Some(g.lv.id) == self.sel_vfo) {
            ui.separator();
            let g = &mut self.vfos[i];
            // (taken before the controls below change anything, the Decode CW button included: what changed is sent)
            let before = (g.lv.v, g.lv.volume, g.lv.cw, g.lv.nr);
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new(format!("VFO {} · {} · {}", g.lv.id, g.band_name, fmt_freq(g.lv.v.f_hz))).strong());
                ui.toggle_value(&mut g.lv.cw, "Decode CW").on_hover_text("UberSDR's morse decoder on this VFO (its neural network: any speed, a note from 400 to 1200 Hz); on by itself in CW mode");
            });
            let mode0 = g.lv.v.mode;
            let bspan = bands.get(&g.lv.band).map_or((0.0, top_hz), |b| b.span());
            let m = meters.get(&g.lv.id).copied().unwrap_or_default();
            demod_controls(ui, &mut g.lv.v, bspan, &mut g.lv.volume, &m, &mut g.lv.nr);
            if g.lv.v.mode != mode0 && g.lv.v.mode == ko_dsp::Mode::Cw {
                g.lv.cw = true;
            }
            if (g.lv.v, g.lv.volume, g.lv.cw, g.lv.nr) != before {
                let g = g.clone();
                self.send_vfo(&g);
            }
        }
        // the CW decoders' text: a panel per VFO decoding CW on the band in view (the selected VFO's first); VFOs on
        // other bands go on decoding, shown when their band is
        let cw = self.live_st.lock().unwrap().cw.clone();
        let mut ids: Vec<u32> = self.vfos.iter().filter(|g| g.lv.cw && g.lv.band == fk && cw.contains_key(&g.lv.id)).map(|g| g.lv.id).collect();
        ids.sort_by_key(|id| (Some(*id) != self.sel_vfo, *id));
        for id in ids {
            let g = self.vfos.iter().find(|g| g.lv.id == id).unwrap();
            ui.separator();
            ui.label(RichText::new(format!("VFO {} · {} · {}", id, g.band_name, fmt_freq(g.lv.v.f_hz))).small());
            decode_ui::cw_panel(ui, ("live_cw", id), &cw[&id], if Some(id) == self.sel_vfo { 90.0 } else { 44.0 });
        }
        self.live_decodes(ui, fk, &bl.name, span);
        ui.ctx().request_repaint_after(Duration::from_millis(40));
    }
    fn add_vfo(&mut self, band: usize, name: &str, f_hz: f64) {
        self.next_vfo += 1;
        let g = GVfo {
            lv: LiveVfo { id: self.next_vfo, band, v: VfoSettings::new(f_hz, ko_dsp::Mode::Usb), pan: Pan::Both, volume: 0.5, mute: false, cw: false, nr: Default::default() },
            band_name: name.to_string(),
        };
        self.send_vfo(&g);
        self.sel_vfo = Some(g.lv.id);
        self.vfos.push(g);
        self.update_mask();
    }

    /// Start / Stop for the session (the bands ticked "on" stream; those ticked "rec" are also recorded).
    fn session_buttons(&mut self, ui: &mut egui::Ui, p: &ko_plan::Plan, lim: Limits) {
        if self.recording() {
            if ui.add(egui::Button::new(RichText::new("■ Stop").size(18.0)).fill(RED)).clicked() {
                if let Some(r) = &self.rec {
                    r.stop();
                }
            }
            return;
        }
        let rec = p.slices.iter().filter(|s| self.s.bands[s.band].record).count();
        let stream = p.slices.len() - rec;
        let label = match (rec, stream) {
            (0, n) => format!("▶ Start: stream {n} band{} (nothing recorded)", if n == 1 { "" } else { "s" }),
            (r, 0) => format!("● Start: record {r} band{}", if r == 1 { "" } else { "s" }),
            (r, n) => format!("● Start: record {r}, stream {n} more"),
        };
        let ok = p.fits() && !p.slices.is_empty();
        if ui.add_enabled(ok, egui::Button::new(RichText::new(label).size(18.0))).clicked() {
            self.start_recording(lim, None);
        }
    }
    /// Start a session with the Record tab's settings (by hand, or for a schedule with its duration).
    fn start_recording(&mut self, lim: Limits, duration: Option<Duration>) {
        self.live_wf.clear();
        self.live_focus = None;
        self.rec = Some(Recorder::start(RecConfig {
            host: self.s.host.trim().to_string(),
            port: self.s.port,
            dir: PathBuf::from(&self.s.dir),
            bands: self.s.bands.clone(),
            limits: lim,
            split_minutes: self.s.split_minutes,
            keep_standing: self.s.keep_standing,
            duration,
            live: Some(self.live.clone()),
            min_free_gb: self.s.min_free_gb,
            min_free_pct: self.s.min_free_pct,
            format: self.s.format,
        }));
    }
}


impl eframe::App for App {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        egui::Panel::top("tabs").show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.heading("krec");
                ui.separator();
                ui.selectable_value(&mut self.tab, Tab::Record, RichText::new("Record").size(16.0));
                ui.selectable_value(&mut self.tab, Tab::Live, RichText::new("Live").size(16.0));
                ui.selectable_value(&mut self.tab, Tab::Play, RichText::new("Play").size(16.0));
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.label(RichText::new(format!("kiwi-offload · krec {}", env!("CARGO_PKG_VERSION"))).weak());
                    ui.separator();
                    if ui.small_button("⟳").on_hover_text("look for sound cards again").clicked() {
                        self.devices = audio::output_devices();
                    }
                    let cur = self.audio.as_ref().map(|a| a.device.clone()).unwrap_or_else(|| "none".into());
                    let mut pick: Option<String> = None;
                    egui::ComboBox::from_id_salt("device").width(220.0).selected_text(&cur).show_ui(ui, |ui| {
                        if ui.selectable_label(self.s.audio_device.is_empty(), format!("System default ({})", audio::default_device().unwrap_or_default())).clicked() {
                            pick = Some(String::new());
                        }
                        for d in &self.devices {
                            if ui.selectable_label(*d == self.s.audio_device, d).clicked() {
                                pick = Some(d.clone());
                            }
                        }
                    });
                    ui.label("Sound");
                    ui.separator();
                    let mut lt = self.s.local_time;
                    ui.selectable_value(&mut lt, true, "Local");
                    ui.selectable_value(&mut lt, false, "UTC");
                    ui.label("Times");
                    if lt != self.s.local_time {
                        self.s.local_time = lt;
                        timefmt::set_local(lt);
                        self.lib_scanned = None; // (days are counted in the chosen zone)
                        self.lib_day = None;
                        self.tl_view = None;
                    }
                    if let Some(d) = pick {
                        self.audio = None; // (the old stream stops first)
                        match AudioOut::open(&d, self.mixer.clone()) {
                            Ok(a) => {
                                self.audio = Some(a);
                                self.audio_err = None;
                            }
                            Err(e) => self.audio_err = Some(e),
                        }
                        self.s.audio_device = d;
                    }
                });
            });
        });
        egui::CentralPanel::default().show(ui, |ui| match self.tab {
            Tab::Record => self.record_tab(ui),
            Tab::Live => {
                egui::ScrollArea::vertical().id_salt("live_scroll").auto_shrink([false, false]).show(ui, |ui| self.live_tab(ui));
            }
            Tab::Play => {
                let mut sa = egui::ScrollArea::vertical().id_salt("play_scroll").auto_shrink([false, false]);
                if let Some(y) = std::env::var("KREC_SCREENSHOT_SCROLL").ok().and_then(|v| v.parse::<f32>().ok()) {
                    sa = sa.vertical_scroll_offset(y); // (the developer's screenshots: see dev_screenshot)
                }
                sa.show(ui, |ui| self.play_tab(ui));
            }
        });
        if self.manage.open {
            let ctx = ui.ctx().clone();
            self.manage_window(&ctx);
        }
        ko_gui::waterfall::dev_screenshot(ui.ctx(), "KREC_SCREENSHOT");
        self.sync_live();
        self.schedule_tick();
        if self.sched.open {
            let ctx = ui.ctx().clone();
            self.schedule_window(&ctx);
        }
        let repaint = if self.recording() { 250 } else { 500 };
        ui.ctx().request_repaint_after(Duration::from_millis(repaint));
    }
    fn save(&mut self, storage: &mut dyn eframe::Storage) {
        eframe::set_value(storage, eframe::APP_KEY, &self.s);
    }
    /// Save often (eframe's default is 30 s), so a crash or a forced quit keeps nearly everything.
    fn auto_save_interval(&self) -> Duration {
        Duration::from_secs(5)
    }
}
