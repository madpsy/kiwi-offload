//! kdiversity's window: the two receivers and the reference at the top, the diversity controls (what you hear, Null /
//! Peak, gain and phase) in the middle, the waterfall and the receiver below.

use crate::core::{Auto, PilotState, Source, Verdict};
use crate::decode::{self, DMode, Spot};
use crate::dsp::{self, Cmd, Kind, Shared, Spec, Status, View};
use eframe::egui::{self, Color32, RichText, Sense, Stroke, Vec2};
use ko_dsp::{Agc, Mode, Squelch, VfoSettings};
use ko_gui::audio::{self, AudioOut, Mixer};
use ko_gui::waterfall::{demod_controls, tuner, Waterfall};
use rustfft::num_complex::Complex64 as C64;
use serde::{Deserialize, Serialize};
use std::sync::mpsc::Sender;
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

const RED: Color32 = Color32::from_rgb(0xe0, 0x50, 0x40);
const AMBER: Color32 = Color32::from_rgb(0xe0, 0xa0, 0x30);
const GREEN: Color32 = Color32::from_rgb(0x50, 0xb0, 0x60);
/// One point of the charts' history: seconds, the levels of A, B and out (dBFS), their SNRs (dB; NaN if not known).
#[derive(Clone, Copy)]
struct Hist {
    t: f64,
    a: f64,
    b: f64,
    y: f64,
    sa: f64,
    sb: f64,
    sy: f64,
}
/// One point of the weight pad's history: seconds, where Null would put B's weight, the deepest null one weight could
/// give (dB), and the weight in use.
#[derive(Clone, Copy)]
struct PadHist {
    t: f64,
    null: Option<C64>,
    floor: f64,
    w: C64,
}

/// The strip chart's (and the meter line's) colours: A, B, and what you hear.
const COL_A: Color32 = Color32::from_rgb(0x5a, 0xa8, 0xff);
const COL_B: Color32 = Color32::from_rgb(0xff, 0x9a, 0x3c);
const COL_OUT: Color32 = Color32::from_rgb(0xf0, 0xf0, 0xf0);

/// The listening slice's usable widths offered (kbridge picks the rate: the slowest whose flat 80 % holds it).
const WIDTHS: [(f64, &str); 4] = [(48e3, "48 kHz"), (96e3, "96 kHz"), (192e3, "192 kHz"), (384e3, "384 kHz")];
const TRACK: [f64; 5] = [1.0, 2.0, 5.0, 10.0, 20.0];

/// The receiver's settings as saved (ko-dsp's VfoSettings isn't serialisable).
#[derive(Clone, Serialize, Deserialize)]
#[serde(default)]
struct SavedVfo {
    f_hz: f64,
    mode: String,
    lo: f64,
    hi: f64,
    agc: String,
    agc_max_gain_db: f32,
    manual_gain_db: f32,
    nb: bool,
    anf: bool,
    nr: bool,
    cw_pitch: f32,
}
impl Default for SavedVfo {
    fn default() -> Self {
        SavedVfo::of(&VfoSettings::new(7_150_000.0, Mode::Lsb))
    }
}
impl SavedVfo {
    fn of(v: &VfoSettings) -> Self {
        SavedVfo {
            f_hz: v.f_hz,
            mode: v.mode.label().into(),
            lo: v.lo,
            hi: v.hi,
            agc: format!("{:?}", v.agc),
            agc_max_gain_db: v.agc_max_gain_db,
            manual_gain_db: v.manual_gain_db,
            nb: v.nb,
            anf: v.anf,
            nr: v.nr,
            cw_pitch: v.cw_pitch,
        }
    }
    fn get(&self) -> VfoSettings {
        let mode = Mode::ALL.iter().copied().find(|m| m.label() == self.mode).unwrap_or(Mode::Lsb);
        let mut v = VfoSettings::new(self.f_hz, mode);
        if self.hi > self.lo {
            (v.lo, v.hi) = (self.lo, self.hi);
        }
        v.agc = match self.agc.as_str() {
            "Fast" => Agc::Fast,
            "Manual" => Agc::Manual,
            _ => Agc::Slow,
        };
        v.agc_max_gain_db = self.agc_max_gain_db;
        v.manual_gain_db = self.manual_gain_db;
        v.nb = self.nb;
        v.anf = self.anf;
        v.nr = self.nr;
        v.cw_pitch = if self.cw_pitch > 0.0 { self.cw_pitch } else { 600.0 };
        v.squelch = Squelch::Off;
        v
    }
}

#[derive(Clone, Serialize, Deserialize)]
#[serde(default)]
struct Settings {
    host_a: String,
    host_b: String,
    kind_a: Kind,
    kind_b: Kind,
    pass_a: String,
    pass_b: String,
    ref_mhz: f64,
    center_hz: f64,
    width_hz: f64,
    vfo: SavedVfo,
    source: Source,
    gain_db: f64,
    phase_deg: f64,
    auto: Auto,
    avg_s: f64,
    track_hz: f64,
    drift_on: bool,
    keep_aligned: bool,
    view: View,
    fft: usize,
    volume: f32,
    audio_device: String,
    spec_frac: f32,
    connect_at_start: bool,
    /// No reference: both receivers' ADCs GPSDO-locked.
    no_ref: bool,
    /// Decoding what you hear (FT8, FT4, WSPR at the receiver's dial), and the decodes window: open, its search, CQ only.
    decode: Option<DMode>,
    dec_open: bool,
    dec_search: String,
    dec_cq: bool,
    /// Decode A and B alone too, and compare them with what you hear; show only the messages that differ.
    dec_compare: bool,
    dec_diff_only: bool,
    /// A + B decoded as digital diversity (A, B and both combined streams, merged) rather than as you hear it.
    dec_digi: bool,
    /// FT8's neural network level: 1 (default) or 2.
    nn_level: u8,
    /// FT8's and FT4's depth: 1 fast, 2 normal, 3 deep (the default).
    ft_depth: u8,
    /// The noise reduction on what is heard (ko_gui::nr).
    nr_choice: ko_gui::nr::NrChoice,
}
impl Default for Settings {
    fn default() -> Self {
        Settings {
            host_a: String::new(),
            host_b: String::new(),
            kind_a: Kind::Kiwi,
            kind_b: Kind::Kiwi,
            pass_a: String::new(),
            pass_b: String::new(),
            ref_mhz: 25.0,
            center_hz: 7_150_000.0,
            width_hz: 96e3,
            vfo: SavedVfo::default(),
            source: Source::Diversity,
            gain_db: 0.0,
            phase_deg: 0.0,
            auto: Auto::Off,
            avg_s: 0.5,
            track_hz: 5.0,
            drift_on: true,
            keep_aligned: true,
            view: View::Out,
            fft: ko_gui::spectrum::DEFAULT_SIZE,
            volume: 0.6,
            audio_device: String::new(),
            spec_frac: 0.25,
            connect_at_start: false,
            no_ref: false,
            decode: None,
            dec_open: false,
            dec_search: String::new(),
            dec_cq: false,
            dec_compare: false,
            dec_diff_only: false,
            dec_digi: true,
            nn_level: 1,
            ft_depth: 3,
            nr_choice: Default::default(),
        }
    }
}

pub struct App {
    /// The comparison of A, B and what you hear: every period compared since the last reset, and the latest
    /// comparison (made again at most twice a second).
    cmp_hist: crate::compare::History,
    cmp: (Option<Instant>, crate::compare::Comparison),
    s: Settings,
    tx: Sender<Cmd>,
    sh: Arc<Mutex<Shared>>,
    st: Status,
    log: Vec<String>,
    wf: Waterfall,
    v: VfoSettings,
    mixer: Arc<Mixer>,
    audio: Option<AudioOut>,
    audio_err: Option<String>,
    devices: Vec<String>,
    connected: bool,
    /// The user is moving gain / phase: until then the weight shown follows the DSP's (Null, Peak, Auto).
    editing: Option<Instant>,
    /// The listening slice asked for (centre, width): retune only when it changes.
    asked: (f64, f64),
    /// The passband's levels over the last minute, for the strip chart: (seconds since start, A, B, out).
    hist: std::collections::VecDeque<Hist>,
    /// The weight pad's last minute (its trail, and the phase chart under it).
    pad_hist: std::collections::VecDeque<PadHist>,
    t0: Instant,
    /// (seconds, B's missing-sample count) over the last 10 s.
    missing: std::collections::VecDeque<(f64, u64)>,
}

/// The window; `connect`: connect at once, to these receivers if given (A, B).
pub fn run(connect: Option<(Option<String>, Option<String>)>) {
    let viewport = egui::ViewportBuilder::default().with_inner_size([1180.0, 900.0]).with_min_inner_size([720.0, 520.0]).with_title("kdiversity");
    let options = eframe::NativeOptions { viewport, ..Default::default() };
    if let Err(e) = eframe::run_native(
        "kdiversity",
        options,
        Box::new(move |cc| {
            let mut app = App::new(cc);
            if let Some((a, b)) = &connect {
                if let Some(a) = a {
                    let (sa, sb) = (Spec::parse(a), Spec::parse(&b.clone().unwrap_or_default()));
                    (app.s.kind_a, app.s.host_a) = (sa.kind, sa.host);
                    (app.s.kind_b, app.s.host_b) = (if sb.host.is_empty() { sa.kind } else { sb.kind }, sb.host);
                }
            }
            if (connect.is_some() || app.s.connect_at_start) && !app.s.host_a.trim().is_empty() {
                app.connect();
            }
            Ok(Box::new(app))
        }),
    ) {
        eprintln!("kdiversity: {e}");
        std::process::exit(1);
    }
}

fn polar(db: f64, deg: f64) -> C64 {
    C64::from_polar(10f64.powf(db / 20.0), deg.to_radians())
}

impl App {
    fn new(cc: &eframe::CreationContext<'_>) -> App {
        let s: Settings = cc.storage.and_then(|st| eframe::get_value(st, eframe::APP_KEY)).unwrap_or_default();
        let mixer = Mixer::new();
        // (KDIV_NO_AUDIO: no sound card, for the developer's screenshots)
        let (audio, audio_err) = if std::env::var_os("KDIV_NO_AUDIO").is_some() {
            (None, None)
        } else {
            match AudioOut::open(&s.audio_device, mixer.clone()) {
                Ok(a) => (Some(a), None),
                Err(e) => (None, Some(e)),
            }
        };
        let (tx, sh) = dsp::spawn(mixer.clone());
        let v = s.vfo.get();
        let app = App {
            tx,
            sh,
            cmp_hist: Default::default(),
            cmp: (None, Default::default()),
            st: Status::default(),
            log: Vec::new(),
            wf: Waterfall::new(),
            v,
            mixer,
            audio,
            audio_err,
            devices: audio::output_devices(),
            connected: false,
            editing: None,
            asked: (0.0, 0.0),
            hist: Default::default(),
            pad_hist: Default::default(),
            t0: Instant::now(),
            missing: Default::default(),
            s,
        };
        app.send_all();
        app
    }
    /// Everything the DSP thread keeps: sent at start (and it keeps them across connections).
    fn send_all(&self) {
        let s = &self.s;
        let _ = self.tx.send(Cmd::Vfo(self.v));
        let _ = self.tx.send(Cmd::Source(s.source));
        let _ = self.tx.send(Cmd::Weight(polar(s.gain_db, s.phase_deg)));
        let _ = self.tx.send(Cmd::Auto(s.auto));
        let _ = self.tx.send(Cmd::Average(s.avg_s));
        let _ = self.tx.send(Cmd::TrackHz(s.track_hz));
        let _ = self.tx.send(Cmd::Drift(s.drift_on));
        let _ = self.tx.send(Cmd::KeepAligned(s.keep_aligned));
        let _ = self.tx.send(Cmd::View(s.view));
        let _ = self.tx.send(Cmd::Fft(s.fft));
        let _ = self.tx.send(Cmd::Volume(s.volume));
        let _ = self.tx.send(Cmd::Decode(s.decode));
        let _ = self.tx.send(Cmd::DecodeCompare(s.dec_compare));
        let _ = self.tx.send(Cmd::DecodeDigi(s.dec_digi));
        decode::set_nn_level(s.nn_level);
        decode::set_depth(s.ft_depth);
        let _ = self.tx.send(Cmd::Nr(s.nr_choice));
    }
    fn connect(&mut self) {
        // the slice where the receiver is (inside it already: keep the slice)
        let c = self.s.center_hz;
        let half = 0.5 * self.s.width_hz;
        if (self.v.f_hz - c).abs() > half {
            self.s.center_hz = (self.v.f_hz / 1e3).round() * 1e3;
        }
        self.asked = (self.s.center_hz, self.s.width_hz);
        self.wf.clear();
        let _ = self.tx.send(Cmd::Connect {
            a: Spec { kind: self.s.kind_a, host: self.s.host_a.clone(), password: self.s.pass_a.clone() },
            b: Spec { kind: self.s.kind_b, host: self.s.host_b.clone(), password: self.s.pass_b.clone() },
            ref_hz: self.s.ref_mhz * 1e6,
            center_hz: self.s.center_hz,
            width_hz: self.s.width_hz,
            as_two: false,
            no_ref: self.s.no_ref,
        });
        self.log.clear();
        self.connected = true;
    }
    fn disconnect(&mut self) {
        let _ = self.tx.send(Cmd::Disconnect);
        self.connected = false;
    }
    fn retune(&mut self, center: f64) {
        self.s.center_hz = (center / 1e3).round() * 1e3;
        let want = (self.s.center_hz, self.s.width_hz);
        if self.connected && want != self.asked {
            self.asked = want;
            let _ = self.tx.send(Cmd::Listen { center_hz: want.0, width_hz: want.1 });
        }
    }

    /// The receiver set for decoding `m`: USB, the decoder's passband (FT8 / FT4 100 - 3300 Hz, WSPR 1250 - 1750), at
    /// `dial` (or where it is).
    fn digi_tune(&mut self, m: DMode, dial: Option<f64>) {
        let mut v = self.v;
        if let Some(f) = dial {
            v.f_hz = f;
        }
        v.mode = ko_dsp::Mode::Usb;
        (v.lo, v.hi) = if m == DMode::Wspr { (1250.0, 1750.0) } else { (100.0, 3300.0) };
        self.v = v;
        self.s.vfo = SavedVfo::of(&v);
        let _ = self.tx.send(Cmd::Vfo(v));
        let (fs, _) = (self.st.fs, self.st.fc);
        if self.connected && fs > 0.0 && ((v.f_hz - self.st.fc).abs() > 0.4 * fs - 3_500.0) {
            self.retune(v.f_hz);
        }
    }

    /// The decodes window: a window of its own beside the main one (moved, resized and closed as any; the
    /// "Decodes" button opens it again): the decodes a period at a time, newest first; a search; CQ only; the current
    /// period's progress; or the comparison of A, B and what you hear.
    fn decodes_window(&mut self, ctx: &egui::Context) {
        if !self.s.dec_open {
            return;
        }
        let vp = egui::ViewportId::from_hash_of("kdiversity_decodes");
        let builder = egui::ViewportBuilder::default().with_title("kdiversity · Decodes").with_inner_size([660.0, 480.0]).with_min_inner_size([360.0, 200.0]);
        ctx.show_viewport_immediate(vp, builder, |ui, class| {
            if ui.ctx().input(|i| i.viewport().close_requested()) {
                self.s.dec_open = false;
            }
            if class == egui::ViewportClass::EmbeddedWindow {
                self.decodes_body(ui);
            } else {
                egui::CentralPanel::default().show(ui, |ui| self.decodes_body(ui));
            }
        });
    }

    /// The decodes window's content.
    fn decodes_body(&mut self, ui: &mut egui::Ui) {
        let l = self.sh.lock().unwrap().lists();
        let ctx = ui.ctx().clone();
        let two = !self.st.loopback;
        {
            {

                let now = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0.0, |d| d.as_secs_f64());
                ui.horizontal_wrapped(|ui| {
                    match (self.s.decode, l.dial) {
                        (Some(m), Some(f)) if l.on => {
                            ui.label(RichText::new(format!("{} · {:.3} MHz · {} decodes", m.label(), f / 1e6, l.y.len())).weak());
                            if decode::busy(f) {
                                ui.spinner();
                            }
                        }
                        (Some(m), _) => {
                            ui.label(RichText::new(format!("{}: starting (it needs the receivers connected and lined up)", m.label())).weak());
                        }
                        (None, _) => {
                            ui.label(RichText::new("off: choose a mode under Decode, beside the slice").weak());
                        }
                    }
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        if ui.small_button(if self.s.dec_compare { "reset" } else { "clear" }).on_hover_text("forget the decodes (and the comparison's totals): start again from the next period").clicked() {
                            self.reset_decodes();
                        }
                        ui.checkbox(&mut self.s.dec_cq, "CQ only");
                        if self.s.dec_compare {
                            ui.checkbox(&mut self.s.dec_diff_only, "differences only").on_hover_text("only the messages not decoded by all three");
                        }
                        let r = ui
                            .add_enabled(two, egui::Checkbox::new(&mut self.s.dec_compare, "Compare A · B · A+B"))
                            .on_hover_text("Show A's decodes, B's and A + B's side by side: which messages A + B gained, which it lost, how much stronger they are, cycle by cycle and in all. (Diversity decoding decodes A and B anyway; decoding what you hear, A and B are decoded as well for it.)")
                            .on_disabled_hover_text("needs two receivers");
                        if r.changed() {
                            let _ = self.tx.send(Cmd::DecodeCompare(self.s.dec_compare));
                        }
                        let r = ui.add(egui::TextEdit::singleline(&mut self.s.dec_search).desired_width(110.0).hint_text("search"));
                        if r.has_focus() && ui.input(|i| i.key_pressed(egui::Key::Escape)) {
                            self.s.dec_search.clear();
                        }
                        r.on_hover_text("show only decodes whose text contains this (Esc clears)");
                    });
                });
                // how A + B is decoded
                ui.horizontal_wrapped(|ui| {
                    ui.label("A + B decoded as");
                    let mut d = self.s.dec_digi;
                    let r1 = ui.add_enabled(two, egui::RadioButton::new(d, "diversity: A, B and both combined")).on_hover_text(
                        "Four decoders: A, B, A with B added in and B with A added in, each signal by its own weight (up to +3 dB where both receivers have it), their decodes merged. Never fewer than A's and B's together. On 40 m FT8 from two receivers 10 m apart: +13 % on the better receiver, +2 % on A's and B's lists together.",
                    );
                    if r1.clicked() {
                        d = true;
                    }
                    if ui.radio(!d || !two, "what you hear").on_hover_text("What you hear as Null or Peak combine it, one decoder. Null and Peak are made for one signal; in a band of many they can cancel some.").clicked() {
                        d = false;
                    }
                    if d != self.s.dec_digi {
                        self.s.dec_digi = d;
                        self.reset_decodes();
                        let _ = self.tx.send(Cmd::DecodeDigi(d));
                    }
                    // (the FT8 network: krec's decoders use it when ONNX Runtime and the model load)
                    if self.s.decode == Some(DMode::Ft8) {
                        match decode::networks().ft8 {
                            Some(Ok(())) => ui.label(RichText::new("· FT8 neural network on").weak().small()),
                            Some(Err(e)) => ui.colored_label(Color32::from_rgb(0xf0, 0xb3, 0x5e), "· FT8 neural network OFF").on_hover_text(e),
                            None => ui.label(RichText::new("· FT8 neural network: loading").weak().small()),
                        };
                    }
                    if l.digi {
                        if let Some(st) = self.sh.lock().unwrap().digi {
                            ui.label(RichText::new(format!("· added in {:.0} % of the passband (partly {:.0} %), +{:.1} dB where added", st.combined * 100.0, st.blended * 100.0, st.gain_db.max(0.0))).weak().small())
                                .on_hover_text("the combined streams: the share of the passband where the other receiver is added in (fully, partly: as far as its weight can be trusted) and the SNR that adds there, on average");
                        }
                    }
                });
                // the current period: a bar filling to its end, when it's decoded
                if let Some(m) = self.s.decode {
                    let per = m.period();
                    let f = (now.rem_euclid(per) / per) as f32;
                    ui.horizontal(|ui| {
                        let (bar, _) = ui.allocate_exact_size(Vec2::new((ui.available_width() - 150.0).max(60.0), 3.0), Sense::hover());
                        ui.painter().rect_filled(bar, 1.0, ui.visuals().widgets.noninteractive.bg_stroke.color);
                        let mut done = bar;
                        done.set_width(bar.width() * f);
                        ui.painter().rect_filled(done, 1.0, ui.visuals().selection.bg_fill);
                        ui.label(RichText::new(format!("{} · {:.1} s left", m.label(), per * (1.0 - f as f64))).monospace().weak().size(11.0));
                    })
                    .response
                    .on_hover_text("the current UTC period: it is decoded at its end");
                    ctx.request_repaint_after(Duration::from_millis(200));
                }
                if self.s.dec_compare && !self.st.loopback {
                    if self.cmp.0.is_none_or(|t| t.elapsed() >= Duration::from_millis(500)) {
                        let runs = self.sh.lock().unwrap().runs.clone();
                        // (a period counts once every decoder's audio has passed its end)
                        self.cmp = (Some(Instant::now()), crate::compare::compare_with(&l.y, &l.a, &l.b, l.c.as_deref(), &runs, l.done));
                        self.cmp_hist.absorb(&self.cmp.1);
                    }
                    if compare_view(ui, &self.cmp.1, &self.cmp_hist, &self.s.dec_search, self.s.dec_cq, self.s.dec_diff_only) {
                        self.reset_decodes();
                    }
                } else {
                    decodes_table(ui, &l.y, &self.s.dec_search, self.s.dec_cq);
                }
            }
        }
    }

    /// Forgets the decodes and the comparison: it starts again from the next whole period.
    fn reset_decodes(&mut self) {
        let mut sh = self.sh.lock().unwrap();
        for n in [dsp::DECODE_NAME, dsp::DECODE_NAME_A, dsp::DECODE_NAME_B, dsp::DECODE_NAME_AB] {
            if let Some(b) = sh.spots.lock().unwrap().get_mut(n) {
                b.spots.clear();
            }
        }
        let now = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0.0, |d| d.as_secs_f64());
        sh.runs.retain(|r| r.to.is_infinite());
        for r in &mut sh.runs {
            r.from = r.from.max(now);
        }
        drop(sh);
        self.cmp_hist.clear();
        self.cmp = (None, Default::default());
    }

    fn kiwis_panel(&mut self, ui: &mut egui::Ui) {
        let en = !self.connected;
        for k in 0..2 {
            ui.horizontal_wrapped(|ui| {
                let (kind, host, pass) = if k == 0 { (&mut self.s.kind_a, &mut self.s.host_a, &mut self.s.pass_a) } else { (&mut self.s.kind_b, &mut self.s.host_b, &mut self.s.pass_b) };
                ui.label(RichText::new(if k == 0 { "A" } else { "B" }).strong().size(15.0));
                ui.add_enabled_ui(en, |ui| {
                    egui::ComboBox::from_id_salt(("kind", k)).width(90.0).selected_text(kind.label()).show_ui(ui, |ui| {
                        ui.selectable_value(kind, Kind::Kiwi, "KiwiSDR").on_hover_text("A KiwiSDR or FlyDog running kiwi-offload (kbridge, port 9073)");
                        ui.selectable_value(kind, Kind::Uber, "UberSDR").on_hover_text("An UberSDR (its web port, 8080): I/Q over its WebSocket, PCM v4");
                    });
                });
                let hint = match (k, *kind) {
                    (0, _) => "host or host:port",
                    (_, Kind::Kiwi) => "empty: test with A only",
                    (_, Kind::Uber) => "empty: A twice",
                };
                ui.add_enabled(en, egui::TextEdit::singleline(host).desired_width(150.0).hint_text(hint)).on_hover_text(if k == 0 {
                    "The first receiver"
                } else {
                    "The second receiver, at the same place, on the other antenna. Empty (or the same Kiwi as A): a test of the chain with one antenna, where Null should give a deep, steady null."
                });
                if *kind == Kind::Uber {
                    ui.label("password");
                    ui.add_enabled(en, egui::TextEdit::singleline(pass).password(true).desired_width(90.0).hint_text("if needed"))
                        .on_hover_text("The UberSDR's bypass password, if this machine isn't on its bypass list: the wide I/Q modes (48 kHz and up) need one or the other. kdiversity uses two channels per UberSDR (the listening one and a 12 kHz one for the reference).");
                }
                // its state, on the same row
                if !en {
                    ui.separator();
                    if self.st.loopback && k == 1 {
                        ui.label(RichText::new("the same Kiwi as A").weak());
                    } else {
                        receiver_status(ui, &self.st.kiwis[k]);
                    }
                }
            });
        }
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new("Reference").strong());
            let r = ui.add_enabled(!self.connected && !self.s.no_ref, egui::DragValue::new(&mut self.s.ref_mhz).speed(0.001).range(0.01..=62.0).max_decimals(6).suffix(" MHz"));
            r.on_hover_text("A steady carrier both receivers hear: the GPSDO's leak (25 MHz), a local broadcast carrier... It needn't be exact or stable, only the same signal at both. Its phase difference between them is what keeps them in step.");
            ui.add_enabled(!self.connected, egui::Checkbox::new(&mut self.s.no_ref, "none: both GPSDO-locked")).on_hover_text(
                "No reference: for two receivers whose ADCs are both locked to GPS (GPSDO), whose clocks then don't drift apart. The reference isn't asked for, and A + B runs without it: the drift between them is neither measured nor corrected (a GPSDO that lost lock would go unnoticed). Not for a Kiwi on its own crystal: that drifts by about a hertz.",
            );
            if self.connected {
                if ui.button("Disconnect").clicked() {
                    self.disconnect();
                }
            } else {
                let ok = !self.s.host_a.trim().is_empty();
                if ui.add_enabled(ok, egui::Button::new(RichText::new("Connect").strong())).clicked() {
                    self.connect();
                }
            }
            ui.checkbox(&mut self.s.connect_at_start, "at start");
        });
        if !self.connected {
            ui.label(RichText::new("A KiwiSDR needs kiwi-offload's kbridge, and kdiversity becomes its host client (krec or the HPSDR bridge can't use it meanwhile). An UberSDR is a listener like any other, with two channels.").weak());
            return;
        }
        let st = self.st.clone();
        // the two together
        ui.horizontal_wrapped(|ui| {
            if st.loopback {
                ui.label(RichText::new("One Kiwi for both: the same antenna twice. Null should be deep and steady: that checks the chain.").weak());
                return;
            }
            if !st.linked {
                ui.label("Lining A and B up: waiting for both receivers' times…");
                return;
            }
            if st.refined {
                ui.colored_label(GREEN, "● in step");
                ui.label(RichText::new(format!("lined up by correlation ({:+9.3} µs)", st.delay_applied_us)).monospace()).on_hover_text("The listening slices' common signals line up at this shift of B, beyond what the receivers' clocks said. It is kept up to date while 'keep aligned' is on.");
            } else {
                ui.colored_label(AMBER, "● in step by the clocks only");
                ui.label("(finer alignment needs signals both antennas hear across the slice)").on_hover_text("Fine for a null near where it was set; after tuning a long way within the slice, press Null again.");
            }
            if let Some(a) = st.alpha_ppm {
                ui.separator();
                ui.label(RichText::new(format!("clock difference {a:+9.4} ppm")).monospace());
            }
            ui.separator();
            if st.no_ref {
                ui.label("drift: not measured (no reference: clocks taken as GPSDO-locked)");
                return;
            }
            match (st.drift_on, st.drift_hz) {
                (true, Some((r, l))) => {
                    ui.label(RichText::new(format!("drift {:+7.3} Hz at the listening slice ({:+7.3} Hz at the reference): corrected", l, r)).monospace());
                }
                _ => {
                    ui.colored_label(AMBER, "drift: not corrected yet (both receivers need the reference)");
                }
            }
        });
    }

    /// The reference: each Kiwi's carrier (a picture of it, its level and SNR) and the verdict on it.
    fn reference_panel(&mut self, ui: &mut egui::Ui) {
        let st = self.st.clone();
        if st.no_ref {
            ui.label(RichText::new("Reference: none").strong());
            ui.colored_label(AMBER, "Both receivers' clocks are taken as GPSDO-locked: the drift between them is neither measured nor corrected. If a null or peak slowly wanders, one of them may have lost lock: connect with a reference to check.");
            return;
        }
        ui.horizontal(|ui| {
            ui.label(RichText::new(format!("Reference {:.6} MHz", if st.ref_fc > 0.0 { st.ref_fc / 1e6 } else { self.s.ref_mhz })).strong());
            if st.loopback {
                ui.label(RichText::new("(one Kiwi for both: one clock, so the reference isn't needed; shown for checking it)").weak());
            }
        });
        ui.horizontal_wrapped(|ui| {
            for k in 0..2 {
                if st.loopback && k == 1 {
                    break;
                }
                let p = &st.kiwis[k].pilot;
                ui.vertical(|ui| {
                    let name = if st.loopback { "A = B" } else if k == 0 { "A" } else { "B" };
                    let (col, txt) = match p.state {
                        PilotState::Waiting => (ui.visuals().weak_text_color(), "waiting for its slice".to_string()),
                        PilotState::Searching => (ui.visuals().weak_text_color(), "looking for the carrier…".to_string()),
                        PilotState::NotFound(snr) => (RED, format!("✗ not found: best {snr:.0} dB in 1 Hz (30 needed)")),
                        PilotState::Lost => (RED, format!("✗ faded {:.0} dB", p.fade_db)),
                        PilotState::Locked => {
                            let snr = p.snr_now.unwrap_or(p.snr_db);
                            (if snr >= 40.0 { GREEN } else { AMBER }, format!("✓ {:.0} dBFS · SNR {:.0} dB in 1 Hz · {:+.2} Hz", p.level_db, snr, p.offset_hz))
                        }
                    };
                    ui.horizontal(|ui| {
                        ui.label(RichText::new(name).strong());
                        ui.colored_label(col, txt);
                    });
                    carrier_plot(ui, &p.view, p.offset_hz, matches!(p.state, PilotState::Locked));
                });
            }
        });
        let (col, txt) = match &st.verdict {
            Verdict::NotNeeded if st.loopback => (GREEN, "Not needed with one Kiwi: A + B is on.".to_string()),
            Verdict::NotNeeded => (AMBER, "Drift correction is off (Advanced): A + B runs without it, so a null will drift.".to_string()),
            Verdict::Good(deg, lim) => (GREEN, format!("✓ Good: it keeps B in step to {deg:.2}° at the listening frequency, enough for nulls to {lim:.0} dB.")),
            Verdict::Marginal(deg, lim) => (AMBER, format!("⚠ Usable: it keeps B in step to {deg:.1}°, which limits a null to about {lim:.0} dB. A stronger reference (or tracking at 2 Hz, Advanced) does better.")),
            Verdict::Bad(why) => (RED, format!("✗ {why}.")),
        };
        ui.colored_label(col, RichText::new(txt).strong());
    }

    fn diversity_panel(&mut self, ui: &mut egui::Ui) {
        let st = self.st.clone();
        // B's missing samples over the last 10 s (the counter only grows; its history says when)
        let now = self.t0.elapsed().as_secs_f64();
        self.missing.push_back((now, st.b_missing));
        while self.missing.front().is_some_and(|m| now - m.0 > 10.0) {
            self.missing.pop_front();
        }
        let late_ms = match (self.missing.front(), st.fs > 0.0) {
            (Some(&(_, m0)), true) => st.b_missing.saturating_sub(m0) as f64 / st.fs * 1e3,
            _ => 0.0,
        };
        // the weight shown follows the DSP's unless the user is moving it
        if self.editing.is_none_or(|t| t.elapsed() > Duration::from_millis(600)) {
            self.editing = None;
            let w = st.w;
            if w.norm() > 0.0 {
                self.s.gain_db = 20.0 * w.norm().log10();
                self.s.phase_deg = w.arg().to_degrees();
            }
            self.s.auto = st.auto;
        }
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new("Listen to").strong());
            let mut src = self.s.source;
            ui.selectable_value(&mut src, Source::A, "A").on_hover_text("Receiver A only");
            ui.selectable_value(&mut src, Source::B, "B").on_hover_text("Receiver B only (lined up with A)");
            ui.selectable_value(&mut src, Source::Diversity, RichText::new("A + B").strong()).on_hover_text("The combination: A + B × (gain, phase). Null and Peak set the gain and phase.");
            ui.selectable_value(&mut src, Source::Stereo, "A left · B right").on_hover_text("Each Kiwi in one ear: your brain does the diversity");
            if src != self.s.source {
                self.s.source = src;
                let _ = self.tx.send(Cmd::Source(src));
            }
        });
        let ok = st.verdict.ok() || !self.connected;
        if self.connected && !st.verdict.ok() {
            let why = match &st.verdict {
                Verdict::Bad(w) => w.clone(),
                _ => String::new(),
            };
            ui.colored_label(RED, RichText::new(format!("A + B is paused: you hear A alone. {why}. It starts by itself once the reference is good on both.")).strong());
        }
        let div = self.s.source == Source::Diversity && ok;
        ui.add_enabled_ui(div, |ui| {
            ui.horizontal(|ui| {
                // the pad: B's weight as a point (distance out = gain, angle = phase); drag it
                let changed_pad = ui
                    .vertical(|ui| {
                        ui.set_width(PAD_SIZE);
                        let moved = weight_pad(ui, &mut self.s.gain_db, &mut self.s.phase_deg, st.pad.as_ref(), &self.pad_hist);
                        pad_readout(ui, st.pad.as_ref(), self.s.gain_db, self.s.phase_deg);
                        phase_chart(ui, &self.pad_hist);
                        moved
                    })
                    .inner;
                ui.vertical(|ui| {
                    ui.horizontal_wrapped(|ui| {
                        if ui.add(egui::Button::new(RichText::new("Null").strong().size(16.0)).min_size(Vec2::new(80.0, 28.0))).on_hover_text("Cancel what both antennas hear in the passband (a local noise, an interfering station): the gain and phase that leave the least there.").clicked() {
                            let _ = self.tx.send(Cmd::Null);
                            self.editing = None;
                        }
                        if ui.add(egui::Button::new(RichText::new("Peak").strong().size(16.0)).min_size(Vec2::new(80.0, 28.0))).on_hover_text("Add B in phase with A at A's level: the signal in the passband adds up, unrelated noise less (up to 3 dB better; more against fading).").clicked() {
                            let _ = self.tx.send(Cmd::Peak);
                            self.editing = None;
                        }
                        if ui.button("Reset").on_hover_text("B at A's level in the passband (as measured: two kinds of receiver can differ by tens of dB in scale), phase 0°").clicked() {
                            let _ = self.tx.send(Cmd::Reset);
                            self.editing = None;
                        }
                        ui.separator();
                        ui.label("Keep adjusting");
                        let mut a = self.s.auto;
                        ui.selectable_value(&mut a, Auto::Off, "off");
                        ui.selectable_value(&mut a, Auto::Null, "null").on_hover_text("Re-null continuously: follows a noise that changes, and the slice's retunes");
                        ui.selectable_value(&mut a, Auto::Peak, "peak").on_hover_text("Re-peak continuously: follows fading on the wanted signal");
                        if a != self.s.auto {
                            self.s.auto = a;
                            self.editing = Some(Instant::now());
                            let _ = self.tx.send(Cmd::Auto(a));
                        }
                    });
                    let mut changed = changed_pad;
                    ui.horizontal_wrapped(|ui| {
                        ui.label("B gain");
                        // (clamping only what is typed: egui's default clamps the value shown on every frame and calls
                        // that a change, which would turn 'keep adjusting' off whenever it chose a gain off the scale)
                        // (each slider's number in a box of its own fixed width, always one decimal: the row no
                        // longer shifts as the values change)
                        changed |= ui
                            .add(egui::Slider::new(&mut self.s.gain_db, -60.0..=40.0).show_value(false).clamping(egui::SliderClamping::Edits))
                            .changed();
                        changed |= ui
                            .add_sized([78.0, 20.0], egui::DragValue::new(&mut self.s.gain_db).speed(0.1).fixed_decimals(1).suffix(" dB"))
                            .changed();
                        ui.add_space(8.0);
                        ui.label("phase");
                        changed |= ui
                            .add(egui::Slider::new(&mut self.s.phase_deg, -180.0..=180.0).show_value(false).clamping(egui::SliderClamping::Edits))
                            .changed();
                        changed |= ui
                            .add_sized([78.0, 20.0], egui::DragValue::new(&mut self.s.phase_deg).speed(0.5).fixed_decimals(1).suffix("°"))
                            .changed();
                        // (the phase typed or dragged past ±180°: back into range)
                        if self.s.phase_deg > 180.0 || self.s.phase_deg < -180.0 {
                            self.s.phase_deg = (self.s.phase_deg + 180.0).rem_euclid(360.0) - 180.0;
                        }
                    });
                    ui.label(RichText::new("Fine: drag the numbers; or drag the point in the circle (out = more of B, round = phase).").weak().size(11.0));
                    if changed {
                        self.editing = Some(Instant::now());
                        self.s.auto = Auto::Off;
                        let _ = self.tx.send(Cmd::Weight(polar(self.s.gain_db, self.s.phase_deg)));
                    }
                    // the passband's meters: bars, the two figures that say whether it works, and the charts
                    match st.meters {
                        Some(m) => meter_panel(ui, m, st.snr, self.s.source, self.s.auto),
                        None => {
                            ui.label(RichText::new("In the passband: waiting for both receivers").weak());
                        }
                    }
                    level_chart(ui, &self.hist);
                    gain_chart(ui, &self.hist, self.s.source);
                    if st.stale && self.s.auto == Auto::Off {
                        ui.colored_label(AMBER, "The phase setting no longer applies (the listening slice moved, or the reference was gone a while): press Null or Peak again, or set 'keep adjusting'.");
                    }
                });
            });
        });
        egui::CollapsingHeader::new("Advanced").id_salt("adv").show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                if ui.checkbox(&mut self.s.drift_on, "correct the drift from the reference").on_hover_text("Off: B's phase wanders by the two receivers' clock difference (try it: the null drifts away)").changed() {
                    let _ = self.tx.send(Cmd::Drift(self.s.drift_on));
                }
                ui.label("tracking");
                egui::ComboBox::from_id_salt("track").selected_text(format!("{} Hz", self.s.track_hz)).show_ui(ui, |ui| {
                    for h in TRACK {
                        if ui.selectable_value(&mut self.s.track_hz, h, format!("{h} Hz")).clicked() {
                            let _ = self.tx.send(Cmd::TrackHz(h));
                        }
                    }
                })
                .response
                .on_hover_text("How fast the drift correction follows the reference: faster follows the oscillators' wander, slower averages out a weak reference's noise. 5 Hz suits a strong reference.");
                ui.label("averaging");
                if ui.add(egui::Slider::new(&mut self.s.avg_s, 0.1..=5.0).logarithmic(true).suffix(" s")).on_hover_text("What Null, Peak and the meters average over").changed() {
                    let _ = self.tx.send(Cmd::Average(self.s.avg_s));
                }
            });
            ui.horizontal_wrapped(|ui| {
                if ui.checkbox(&mut self.s.keep_aligned, "keep the receivers lined up").on_hover_text("Follow slow drift between the two receivers' clocks: the delay between the listening slices is measured every 2 s, and B is moved only for a steady shift (the median of several). The first line-up after connecting happens by itself either way.").changed() {
                    let _ = self.tx.send(Cmd::KeepAligned(self.s.keep_aligned));
                }
                // the alignment, plainly
                if st.loopback {
                    ui.label("alignment: one Kiwi for both (exact)");
                } else if st.refined {
                    match st.delay_scatter {
                        Some((sc, n)) => {
                            let us = sc * 1e6;
                            let txt = format!("alignment: lined up; the last {n} measurements scatter by ±{us:.2} µs");
                            ui.label(txt).on_hover_text(
                                "kdiversity measures the delay between A and B every 2 s and corrects only a steady shift (the median of several), never one reading. A scatter of a microsecond or two is normal when the two antennas or front ends differ: within a passband the per-bin weights take it up.",
                            );
                        }
                        None => {
                            ui.label("alignment: lined up");
                        }
                    }
                } else {
                    ui.colored_label(AMBER, "alignment: by the clocks only so far").on_hover_text("It lines up by itself as soon as both receivers hear a wide signal alike: tune to a strong station both antennas hear (a local medium-wave station, say), wait for 'in step' to turn green, then tune where you like.");
                }
                // B arriving late: only when it's happening (the first second after connecting always has some)
                if late_ms > 0.5 {
                    ui.colored_label(AMBER, format!("· B late: {late_ms:.0} ms played as A alone in the last 10 s")).on_hover_text("A's samples that had no B to go with them: B's data came too late (over half a second) or was lost. Now and then is harmless; all the time means the network to B is struggling.");
                }
            });
        });
    }

    fn listen_panel(&mut self, ui: &mut egui::Ui) {
        let st = self.st.clone();
        let (fs, fc) = (st.fs, st.fc);
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new("Slice").strong());
            if fs > 0.0 {
                ui.label(format!("{:.1} kHz ± {:.0} kHz", fc / 1e3, 0.4 * fs / 1e3));
            } else {
                ui.label(format!("{:.1} kHz", self.s.center_hz / 1e3));
            }
            let mut w = self.s.width_hz;
            egui::ComboBox::from_id_salt("width").selected_text(WIDTHS.iter().find(|x| x.0 == w).map_or("?", |x| x.1)).show_ui(ui, |ui| {
                for (hz, l) in WIDTHS {
                    ui.selectable_value(&mut w, hz, l);
                }
            })
            .response
            .on_hover_text("The listening slice's usable width, on each Kiwi. Tuning outside it moves the slice (and the phase setting has to be found again).");
            if w != self.s.width_hz {
                self.s.width_hz = w;
                let c = self.s.center_hz;
                self.asked = (0.0, 0.0);
                self.retune(c);
            }
            if ui.button("Centre on the receiver").clicked() {
                let f = self.v.f_hz;
                self.retune(f);
            }
            ui.separator();
            // decoding what you hear, as kweb's digital modes: the receiver goes to USB with the decoder's passband
            ui.label("Decode");
            let mut d = self.s.decode;
            egui::ComboBox::from_id_salt("decode").width(70.0).selected_text(d.map_or("off", |m| m.label())).show_ui(ui, |ui| {
                ui.selectable_value(&mut d, None, "off");
                for m in [DMode::Ft8, DMode::Ft4, DMode::Wspr] {
                    ui.selectable_value(&mut d, Some(m), m.label());
                }
            })
            .response
            .on_hover_text("Decode what you hear (A + B as combined now) at the receiver's dial: FT8, FT4 or WSPR, with krec's decoders (FT8 with its neural network). The decodes come in the Decodes window.");
            if d != self.s.decode {
                self.s.decode = d;
                if let Some(m) = d {
                    self.digi_tune(m, None);
                    self.s.dec_open = true;
                }
                let _ = self.tx.send(Cmd::Decode(d));
            }
            // FT8's and FT4's depth
            if matches!(self.s.decode, Some(DMode::Ft8 | DMode::Ft4)) {
                let mut dp = self.s.ft_depth.clamp(1, 3);
                let name = |d: u8| ["fast", "normal", "deep"][(d - 1) as usize];
                egui::ComboBox::from_id_salt("ft_depth")
                    .width(70.0)
                    .selected_text(name(dp))
                    .show_ui(ui, |ui| {
                        for d in 1..=3u8 {
                            ui.selectable_value(&mut dp, d, name(d));
                        }
                    })
                    .response
                    .on_hover_text("The decoder's depth, as WSJT-X's and ubersdr-skimmer's --ft8-depth: deep searches harder (OSD; decodes built from earlier cycles' calls) for more decodes and more CPU. From the next cycle.");
                if dp != self.s.ft_depth {
                    self.s.ft_depth = dp;
                    decode::set_depth(dp);
                }
            }
            // FT8's neural network: level 1, or 2
            if self.s.decode == Some(DMode::Ft8) {
                let mut lv = self.s.nn_level.clamp(1, 2);
                egui::ComboBox::from_id_salt("nn_level")
                    .width(60.0)
                    .selected_text(format!("NN {lv}"))
                    .show_ui(ui, |ui| {
                        ui.selectable_value(&mut lv, 1, "NN 1").on_hover_text("the default: about 9 % more decodes than none, for 1.7x the CPU");
                        ui.selectable_value(&mut lv, 2, "NN 2").on_hover_text("about 1 % more again, for 2.4x the CPU");
                    })
                    .response
                    .on_hover_text("FT8's neural network level (as ubersdr-skimmer's --ft8-nn-level): from the next cycle");
                if lv != self.s.nn_level {
                    self.s.nn_level = lv;
                    decode::set_nn_level(lv);
                }
            }
            // the mode's usual dials inside the slice: a click tunes there
            if let Some(m) = self.s.decode {
                let span = if self.st.fs > 0.0 { (self.st.fc - 0.4 * self.st.fs, self.st.fc + 0.4 * self.st.fs) } else { (0.0, 0.0) };
                for (dm, f) in decode::dials_in(span).into_iter().filter(|x| x.0 == m) {
                    let on = (self.v.f_hz - f).abs() < 1.0;
                    if ui.selectable_label(on, format!("{:.3}", f / 1e6)).on_hover_text(format!("tune to the {} dial, {:.1} kHz", dm.label(), f / 1e3)).clicked() {
                        self.digi_tune(m, Some(f));
                    }
                }
            }
            if ui.selectable_label(self.s.dec_open, "Decodes").on_hover_text("the decodes window").clicked() {
                self.s.dec_open = !self.s.dec_open;
            }
            ui.separator();
            ui.label("Waterfall of");
            let mut vw = self.s.view;
            ui.selectable_value(&mut vw, View::Out, "what you hear");
            ui.selectable_value(&mut vw, View::A, "A");
            ui.selectable_value(&mut vw, View::B, "B");
            if vw != self.s.view {
                self.s.view = vw;
                self.wf.clear();
                let _ = self.tx.send(Cmd::View(vw));
            }
        });
        let span = if fs > 0.0 { (fc - 0.4 * fs, fc + 0.4 * fs) } else { (self.s.center_hz - 0.4 * self.s.width_hz, self.s.center_hz + 0.4 * self.s.width_hz) };
        let fallback = if fs > 0.0 { (fc - fs / 2.0, fc + fs / 2.0) } else { (self.s.center_hz - self.s.width_hz / 1.6, self.s.center_hz + self.s.width_hz / 1.6) };
        let mut v = self.v;
        let mut fft = self.s.fft;
        let fs_shown = if fs > 0.0 { fs } else { self.s.width_hz / 0.8 };
        tuner(ui, &mut self.wf, &mut v, span, fallback, &[], &mut fft, fs_shown, &mut self.s.spec_frac);
        if fft != self.s.fft {
            self.s.fft = fft;
            let _ = self.tx.send(Cmd::Fft(fft));
        }
        let mut vol = self.s.volume;
        let mut nr = self.s.nr_choice;
        if demod_controls(ui, &mut v, (10e3, 62e6), &mut vol, &st.meter, &mut nr) {
            self.s.volume = vol;
            let _ = self.tx.send(Cmd::Volume(vol));
        }
        if nr != self.s.nr_choice {
            self.s.nr_choice = nr;
            let _ = self.tx.send(Cmd::Nr(nr));
        }
        if v != self.v {
            self.v = v;
            self.s.vfo = SavedVfo::of(&v);
            let _ = self.tx.send(Cmd::Vfo(v));
            // outside the slice's usable span: move the slice there
            let (lo, hi) = (v.f_hz + v.lo.min(v.hi), v.f_hz + v.lo.max(v.hi));
            if self.connected && fs > 0.0 && (lo < span.0 || hi > span.1) {
                self.retune(v.f_hz);
            }
        }
    }
}

/// The passband now, two columns: on the left A, B and what you hear as bars on one dB scale; on the right how the
/// output compares (with A, and with the better of A and B) and how alike A and B are.
fn meter_panel(ui: &mut egui::Ui, (a, b, y, coh): (f64, f64, f64, f64), snr: Option<(f64, f64, f64)>, source: Source, auto: Auto) {
    // (nulling: what you hear well below A)
    let nulling = y - a < -10.0;
    let lo = (((a.min(b).min(y)) - 10.0) / 10.0).floor() * 10.0;
    let hi = (((a.max(b).max(y)) + 3.0) / 10.0).ceil() * 10.0;
    ui.horizontal_top(|ui| {
        // left: the bars
        ui.vertical(|ui| {
            ui.label(RichText::new("In the passband").strong());
            for (name, v, col) in [("A", a, COL_A), ("B", b, COL_B), ("out", y, COL_OUT)] {
                ui.horizontal(|ui| {
                    ui.add_sized([28.0, 16.0], egui::Label::new(RichText::new(name).monospace().color(col)));
                    let (r, _) = ui.allocate_exact_size(Vec2::new(240.0, 14.0), Sense::hover());
                    let p = ui.painter_at(r);
                    p.rect_filled(r, 2.0, Color32::from_rgb(20, 22, 30));
                    let f = (((v - lo) / (hi - lo)) as f32).clamp(0.0, 1.0);
                    p.rect_filled(egui::Rect::from_min_size(r.min, Vec2::new(r.width() * f, r.height())), 2.0, col.gamma_multiply(0.85));
                    ui.label(RichText::new(format!("{v:6.1} dBFS")).monospace());
                });
            }
            ui.label(RichText::new(format!("bars: {lo:.0} to {hi:.0} dBFS")).weak().size(10.0));
        });
        ui.add_space(24.0);
        // right: the figures that say whether it's doing its job
        ui.vertical(|ui| {
            let vs_a = y - a;
            let big = |t: String, c: Color32| RichText::new(t).size(20.0).strong().color(c);
            if source == Source::Diversity {
                // the SNR gain: what Peak is for (the level isn't: adding a scaled copy is louder whether or not it's
                // cleaner, and the AGC takes loudness away anyway)
                match snr {
                    Some((sa, sb, sy)) => {
                        let g = sy - sa.max(sb);
                        // (while nulling, a big drop here is the point: no warning colour)
                        let cg = if auto == Auto::Null || nulling {
                            ui.visuals().weak_text_color()
                        } else if g >= 1.0 {
                            GREEN
                        } else if g >= -1.0 {
                            ui.visuals().strong_text_color()
                        } else {
                            AMBER
                        };
                        ui.horizontal(|ui| {
                            ui.label(big(format!("{g:+.1} dB"), cg));
                            ui.label("SNR: out vs the better of A and B").on_hover_text("Peak's job: what you hear cleaner than either receiver alone. Up to +3 dB when the two hear the same signal with different noise; more while one of them fades; about 0 when they hear the same noise too (one antenna, or a noise both share). (The passband's power against the slice's noise floor, each measured the same way.)");
                        });
                        ui.label(RichText::new(format!("SNR  A {sa:.1} · B {sb:.1} · out {sy:.1} dB")).monospace().size(11.0));
                    }
                    None => {
                        ui.label(RichText::new("SNR: measuring…").weak());
                    }
                }
                let ca = if vs_a < -20.0 { GREEN } else if vs_a < -6.0 { AMBER } else { ui.visuals().strong_text_color() };
                ui.horizontal(|ui| {
                    ui.label(big(format!("{vs_a:+.1} dB"), ca));
                    ui.label("level: out vs A").on_hover_text("Null's job: what you hear far below A (-20 dB is a strong null). With Peak the level goes up (up to +6 dB), which says only that A and B added in phase: the SNR line above says whether it's cleaner.");
                });
            } else {
                ui.label(RichText::new("(listening to one receiver: A + B to combine)").weak());
            }
            ui.horizontal(|ui| {
                ui.label("alike");
                let (r, _) = ui.allocate_exact_size(Vec2::new(140.0, 12.0), Sense::hover());
                let p = ui.painter_at(r);
                p.rect_filled(r, 2.0, Color32::from_rgb(20, 22, 30));
                let col = if coh >= 0.99 { GREEN } else if coh >= 0.9 { AMBER } else { Color32::from_rgb(150, 150, 160) };
                p.rect_filled(egui::Rect::from_min_size(r.min, Vec2::new(r.width() * coh.clamp(0.0, 1.0) as f32, r.height())), 2.0, col);
                ui.label(RichText::new(format!("{:.1} %", coh * 100.0)).monospace());
            })
            .response
            .on_hover_text("How much of the passband is the same signal at both receivers (coherence). A null can only remove what is alike: 90 % allows about 10 dB, 99 % 20 dB, 99.9 % 30 dB.");
        });
    });
}

/// Peak at work: what you hear against the better single receiver, in SNR, over the last minute (dB). Above the zero
/// line (green), A + B is cleaner than either alone; below (amber), worse.
fn gain_chart(ui: &mut egui::Ui, hist: &std::collections::VecDeque<Hist>, source: Source) {
    if source != Source::Diversity {
        return;
    }
    let w = ui.available_width().clamp(200.0, 900.0);
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(w, 70.0), Sense::hover());
    let p = ui.painter_at(rect);
    p.rect_filled(rect, 3.0, Color32::from_rgb(8, 10, 18));
    let Some(last) = hist.back() else { return };
    let t_end = last.t;
    let g: Vec<(f64, f64)> = hist.iter().filter(|h| h.sy.is_finite() && h.sa.is_finite() && h.sb.is_finite()).map(|h| (h.t, h.sy - h.sa.max(h.sb))).collect();
    let small = egui::FontId::proportional(9.5);
    if g.len() < 2 {
        p.text(rect.center(), egui::Align2::CENTER_CENTER, "SNR gain: measuring…", egui::FontId::proportional(11.0), Color32::GRAY);
        return;
    }
    // zero always in the middle; each half scaled on its own, to its furthest point (at least 3 dB), rounded up to
    // 3 dB steps: a deep dip doesn't squash the gains above the line, nor the other way round
    let up = g.iter().map(|&(_, v)| v).fold(3.0f64, f64::max);
    let down = g.iter().map(|&(_, v)| -v).fold(3.0f64, f64::max);
    let (hi, lo) = ((up / 3.0).ceil() * 3.0, -(down / 3.0).ceil() * 3.0);
    let x_of = |t: f64| rect.right() - ((t_end - t) / 60.0) as f32 * rect.width();
    let mid = rect.center().y;
    let half = rect.height() / 2.0;
    let y_of = |v: f64| if v >= 0.0 { mid - ((v / hi) as f32).min(1.0) * half } else { mid + ((v / lo) as f32).min(1.0) * half };
    let y0 = y_of(0.0);
    for w2 in g.windows(2) {
        let (t1, v1) = w2[0];
        let (t2, v2) = w2[1];
        let col = if (v1 + v2) / 2.0 >= 0.0 { Color32::from_rgba_unmultiplied(80, 200, 110, 70) } else { Color32::from_rgba_unmultiplied(230, 160, 50, 70) };
        let quad = vec![egui::pos2(x_of(t1), y0), egui::pos2(x_of(t1), y_of(v1)), egui::pos2(x_of(t2), y_of(v2)), egui::pos2(x_of(t2), y0)];
        p.add(egui::Shape::convex_polygon(quad, col, Stroke::NONE));
    }
    p.line_segment([egui::pos2(rect.left(), y0), egui::pos2(rect.right(), y0)], Stroke::new(1.0, Color32::from_white_alpha(80)));
    let pts: Vec<egui::Pos2> = g.iter().map(|&(t, v)| egui::pos2(x_of(t), y_of(v))).collect();
    p.add(egui::Shape::line(pts, Stroke::new(1.6, COL_OUT)));
    p.text(egui::pos2(rect.left() + 3.0, y0 - 1.0), egui::Align2::LEFT_BOTTOM, "0 = the better of A, B", small.clone(), Color32::GRAY);
    p.text(rect.right_top() + Vec2::new(-4.0, 2.0), egui::Align2::RIGHT_TOP, format!("{hi:+.0} dB"), small.clone(), Color32::GRAY);
    p.text(rect.right_bottom() + Vec2::new(-4.0, -2.0), egui::Align2::RIGHT_BOTTOM, format!("{lo:+.0} dB"), small.clone(), Color32::GRAY);
    p.text(rect.left_top() + Vec2::new(3.0, 2.0), egui::Align2::LEFT_TOP, "SNR: out vs the better of A and B", small, Color32::GRAY);
    resp.on_hover_text("Above the line (green): what you hear is cleaner than either receiver alone; Peak should keep it there, most of all while one of them fades. Below (amber): worse than the better one alone. The halves have scales of their own (the figures at the right).");
}

/// The passband's levels over the last minute: A, B and what you hear, each a line (dBFS, the scale fitted to them).
/// Fading shows as A and B moving apart; with Peak, the output riding above both.
fn level_chart(ui: &mut egui::Ui, hist: &std::collections::VecDeque<Hist>) {
    let w = ui.available_width().clamp(200.0, 900.0);
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(w, 96.0), Sense::hover());
    let p = ui.painter_at(rect);
    p.rect_filled(rect, 3.0, Color32::from_rgb(8, 10, 18));
    let Some(last) = hist.back() else {
        p.text(rect.center(), egui::Align2::CENTER_CENTER, "levels over the last minute: waiting for both receivers", egui::FontId::proportional(11.0), Color32::GRAY);
        return;
    };
    let t_end = last.t;
    let (mut lo, mut hi) = (f64::MAX, f64::MIN);
    for h in hist {
        for v in [h.a, h.b, h.y] {
            if v.is_finite() && v > -250.0 {
                lo = lo.min(v);
                hi = hi.max(v);
            }
        }
    }
    if lo > hi {
        return;
    }
    // 10 dB steps, at least 30 dB shown
    let mid = (lo + hi) / 2.0;
    let span = (hi - lo + 6.0).max(30.0);
    let (lo, hi) = (((mid - span / 2.0) / 10.0).floor() * 10.0, ((mid + span / 2.0) / 10.0).ceil() * 10.0);
    let x_of = |t: f64| rect.right() - ((t_end - t) / 60.0) as f32 * rect.width();
    let y_of = |v: f64| rect.bottom() - (((v - lo) / (hi - lo)) as f32).clamp(0.0, 1.0) * rect.height();
    let small = egui::FontId::proportional(9.5);
    let mut db = hi - 10.0;
    while db > lo {
        let y = y_of(db);
        p.line_segment([egui::pos2(rect.left(), y), egui::pos2(rect.right(), y)], Stroke::new(1.0, Color32::from_white_alpha(18)));
        p.text(egui::pos2(rect.left() + 3.0, y - 1.0), egui::Align2::LEFT_BOTTOM, format!("{db:.0}"), small.clone(), Color32::GRAY);
        db -= 10.0;
    }
    for (k, col, width) in [(1usize, COL_A, 1.2f32), (2, COL_B, 1.2), (3, COL_OUT, 1.8)] {
        let pts: Vec<egui::Pos2> = hist
            .iter()
            .map(|h| {
                let v = [h.a, h.b, h.y][k - 1];
                egui::pos2(x_of(h.t), y_of(v))
            })
            .collect();
        p.add(egui::Shape::line(pts, Stroke::new(width, col)));
    }
    p.text(rect.right_top() + Vec2::new(-4.0, 2.0), egui::Align2::RIGHT_TOP, "A", small.clone(), COL_A);
    p.text(rect.right_top() + Vec2::new(-16.0, 2.0), egui::Align2::RIGHT_TOP, "B", small.clone(), COL_B);
    p.text(rect.right_top() + Vec2::new(-28.0, 2.0), egui::Align2::RIGHT_TOP, "out", small.clone(), COL_OUT);
    p.text(rect.left_bottom() + Vec2::new(3.0, -2.0), egui::Align2::LEFT_BOTTOM, "−60 s", small.clone(), Color32::GRAY);
    p.text(rect.right_bottom() + Vec2::new(-3.0, -2.0), egui::Align2::RIGHT_BOTTOM, "now", small, Color32::GRAY);
    resp.on_hover_text("The passband's levels over the last minute (dBFS): A (blue), B (orange) and what you hear (white). With Peak on a fading station, the white line should ride above the other two, without their dips.");
}

/// The comparison of A, B and what you hear: the totals (decodes each, what combining gained and lost, the SNR it
/// adds), then a period at a time, a row a message with its dB in each (a dot: not decoded there), coloured by who
/// decoded it.
fn compare_view(ui: &mut egui::Ui, c: &crate::compare::Comparison, hist: &crate::compare::History, search: &str, cq_only: bool, diff_only: bool) -> bool {
    use crate::compare::Class;
    let green = Color32::from_rgb(0x7e, 0xe7, 0x87);
    let teal = Color32::from_rgb(0x5e, 0xc4, 0xff);
    let red = Color32::from_rgb(0xff, 0x7b, 0x72);
    let dim = ui.visuals().weak_text_color();
    let fg = ui.visuals().text_color();
    let mono = egui::FontId::monospace(12.0);
    let (t, med) = hist.total();
    if t.periods == 0 {
        ui.label(RichText::new("comparing: the first comes at the end of the first whole period all three decoders heard (FT8 15 s, FT4 7.5 s, WSPR 2 min)").weak());
        return false;
    }
    let net_col = |n: i64| if n > 0 { green } else if n < 0 { red } else { fg };
    let mut reset = false;
    egui::Frame::group(ui.style()).show(ui, |ui| {
        // the latest cycle, as it comes
        if let Some((t0, md, l)) = hist.last() {
            let s = t0.rem_euclid(86_400.0) as u64;
            let net = l.y as i64 - l.a.max(l.b) as i64;
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new(format!("Last cycle {:02}:{:02}:{:02} {}", s / 3600, s / 60 % 60, s % 60, md.label())).strong());
                ui.label(RichText::new(format!("A {:>3} · B {:>3} · A+B {:>3} · A or B {:>3}", l.a, l.b, l.y, l.either)).font(mono.clone()));
                ui.label(RichText::new(format!("{net:+} vs the better")).font(mono.clone()).color(net_col(net)));
                ui.label(RichText::new(format!("· {} gained", l.gained)).font(mono.clone()).color(if l.gained > 0 { green } else { dim }));
                ui.label(RichText::new(format!("· {} lost", l.lost)).font(mono.clone()).color(if l.lost > 0 { red } else { dim }));
            });
        }
        // the running totals since the reset: a bar each, to one scale
        let best = t.a.max(t.b);
        let mins = hist.periods.values().next().map_or(0.0, |f| (hist.last().map_or(f.0, |l| l.0 + l.1.period()) - f.0) / 60.0);
        ui.horizontal(|ui| {
            ui.label(RichText::new(format!("Since reset: {} cycles, {:.0} min", t.periods, mins)).strong());
            if ui.small_button("reset").on_hover_text("start the totals and the chart again from the next cycle").clicked() {
                reset = true;
            }
        });
        let max = t.a.max(t.b).max(t.y).max(t.either).max(t.c).max(1) as f32;
        let mut bars = vec![("A", t.a, CMP_A), ("B", t.b, CMP_B), ("A or B", t.either, CMP_EITHER)];
        if hist.has_c {
            bars.push(("combined", t.c, teal));
            bars.push(("all four", t.y, green));
        } else {
            bars.push(("A+B", t.y, green));
        }
        egui::Grid::new("cmp_totals").num_columns(3).spacing([8.0, 2.0]).show(ui, |ui| {
            for (name, n, col) in bars {
                ui.label(RichText::new(name).font(mono.clone()).strong().color(col));
                let (r, _) = ui.allocate_exact_size(Vec2::new(220.0, 10.0), Sense::hover());
                ui.painter().rect_filled(r, 2.0, ui.visuals().extreme_bg_color);
                let mut f = r;
                f.set_width(r.width() * n as f32 / max);
                ui.painter().rect_filled(f, 2.0, col.gamma_multiply(0.8));
                let r = ui.label(RichText::new(format!("{n:>6} decodes")).font(mono.clone()));
                match name {
                    "A or B" => {
                        r.on_hover_text("A and B decoded each on its own, their lists put together: diversity by decoding each receiver, not by combining the signals");
                    }
                    "combined" => {
                        r.on_hover_text("the combined streams alone (A with B added in, B with A added in), their lists put together: diversity by combining the signals");
                    }
                    "all four" => {
                        r.on_hover_text("A, B and both combined streams, their lists put together: what diversity decoding shows");
                    }
                    _ => {}
                }
                ui.end_row();
            }
        });
        let net = t.y as i64 - best as i64;
        let pct = if best > 0 { 100.0 * net as f64 / best as f64 } else { 0.0 };
        let txt = if net > 0 {
            format!("combining helps: {net:+} decodes ({pct:+.1} %) over the better receiver alone")
        } else if net < 0 {
            format!("combining loses: {net:+} decodes ({pct:+.1} %) against the better receiver alone")
        } else {
            "combining: as many decodes as the better receiver alone".to_string()
        };
        ui.label(RichText::new(txt).color(net_col(net)).strong());
        let ne = t.either as i64 - best as i64;
        ui.label(RichText::new(format!("decoding both and putting the lists together (A or B): {ne:+} decodes ({:+.1} %) over the better receiver; A+B against that: {:+}", if best > 0 { 100.0 * ne as f64 / best as f64 } else { 0.0 }, t.y as i64 - t.either as i64)).color(dim));
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new(format!("{} gained", t.gained)).color(green)).on_hover_text("decoded in what you hear and by neither receiver alone");
            ui.label(RichText::new("·").color(dim));
            ui.label(RichText::new(format!("{} lost", t.lost)).color(if t.lost > 0 { red } else { dim })).on_hover_text("decoded by A or B alone, not in what you hear");
            ui.label(RichText::new("·").color(dim));
            ui.label(format!("vs A +{} / -{}", t.y_not_a, t.a_not_y)).on_hover_text("what you hear decoded and A didn't / A decoded and what you hear didn't");
            ui.label(RichText::new("·").color(dim));
            ui.label(format!("vs B +{} / -{}", t.y_not_b, t.b_not_y)).on_hover_text("what you hear decoded and B didn't / B decoded and what you hear didn't");
            ui.label(RichText::new("·").color(dim));
            match med {
                Some((g, n)) => ui.label(RichText::new(format!("SNR {g:+.1} dB (median of {n})")).color(if g > 0.0 { green } else if g < 0.0 { red } else { fg })),
                None => ui.label(RichText::new("SNR: -").color(dim)),
            }
            .on_hover_text("what you hear's SNR less the better receiver's, over the messages both decoded");
        });
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new(format!("only A {} · only B {} decodes", t.only_a, t.only_b)).color(dim))
                .on_hover_text("messages one receiver decoded and the other didn't (each decoded on its own)");
        });
        // the callsigns heard (each decode's sender, as ubersdr-skimmer takes it)
        let c = &hist.calls;
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new("Callsigns heard").strong());
            let comb = if hist.has_c { format!(" · combined {}", c.c.len()) } else { String::new() };
            ui.label(RichText::new(format!("A {} · B {} · A or B {}{comb} · {} {}", c.a.len(), c.b.len(), c.either(), if hist.has_c { "all four" } else { "A+B" }, c.y.len())).font(mono.clone()))
                .on_hover_text("different callsigns heard since the reset: each decode's sender (FT8 / FT4: the calling station; WSPR: its call), exactly as ubersdr-skimmer takes them. A or B: A and B decoded each on its own, their calls together.");
            let net = c.y.len() as i64 - c.either() as i64;
            ui.label(RichText::new(format!("A+B on A or B {net:+}")).font(mono.clone()).color(net_col(net)))
                .on_hover_text("callsigns A + B heard beyond those A's and B's own decodes heard together");
            ui.label(RichText::new(format!("· only A {} · only B {} · only A+B {}", c.only_a(), c.only_b(), c.gained())).color(dim))
                .on_hover_text("callsigns only one receiver's own decodes heard; callsigns only the combined streams heard");
        });
        // the question: decoding A and B each on its own, or combining them?
        if hist.has_c {
            let (sep_m, com_m, sep_c, com_c) = (t.either as i64, t.c as i64, c.either() as i64, c.c.len() as i64);
            let better = |d: i64| if d > 0 { "combining" } else if d < 0 { "decoding each" } else { "neither" };
            ui.label(
                RichText::new(format!(
                    "Decoding each on its own: {sep_m} decodes, {sep_c} callsigns · combining: {com_m} decodes ({:+}), {com_c} callsigns ({:+}) → more from {}",
                    com_m - sep_m,
                    com_c - sep_c,
                    better(com_c - sep_c)
                ))
                .strong(),
            )
            .on_hover_text(format!(
                "A or B: A and B decoded each on its own, lists together. Combining: the two combined streams alone. Combining heard {} callsigns A's and B's own decodes didn't, and missed {} they heard; {} decodes and {} missed.",
                c.c_only(),
                c.either_not_c(),
                t.c_only,
                t.either_not_c
            ));
        }
        compare_chart(ui, hist);
    });
    if reset {
        return true;
    }
    let q = search.trim().to_uppercase();
    let cell = |v: Option<i32>, col: Color32| match v {
        Some(d) => RichText::new(format!("{d:>4}")).font(egui::FontId::monospace(12.0)).color(col),
        None => RichText::new("   ·").font(egui::FontId::monospace(12.0)).color(dim),
    };
    egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
        egui::Grid::new("cmp_grid").num_columns(7).spacing([10.0, 1.0]).show(ui, |ui| {
            for h in ["   A", "   B", " A+B", "  ±", "Freq", "Message", ""] {
                ui.label(RichText::new(h).font(mono.clone()).color(dim).strong());
            }
            ui.end_row();
            let mut rows = 0;
            for p in &c.periods {
                let shown: Vec<&crate::compare::Row> = p
                    .rows
                    .iter()
                    .filter(|r| !diff_only || r.class() != Class::All)
                    .filter(|r| !cq_only || r.msg.starts_with("CQ "))
                    .filter(|r| q.is_empty() || r.msg.to_uppercase().contains(&q))
                    .collect();
                if (diff_only || cq_only || !q.is_empty()) && shown.is_empty() {
                    continue;
                }
                let secs = p.t0.rem_euclid(86_400.0);
                let (h, m, sec) = ((secs / 3600.0) as u32, ((secs % 3600.0) / 60.0) as u32, secs % 60.0);
                let time = if p.mode == DMode::Ft4 { format!("{h:02}:{m:02}:{sec:04.1}") } else { format!("{h:02}:{m:02}:{:02}", sec as u32) };
                let pt = &p.tally;
                let mut job = egui::text::LayoutJob::default();
                let fmt = |c: Color32| egui::TextFormat { font_id: egui::FontId::monospace(12.0), color: c, ..Default::default() };
                job.append(&format!("── {time} · {} · {:.0} kHz · A {} · B {} · A+B {}", p.mode.label(), p.dial / 1e3, pt.a, pt.b, pt.y), 0.0, fmt(dim));
                if pt.gained > 0 {
                    job.append(&format!(" · {} gained", pt.gained), 0.0, fmt(green));
                }
                if pt.lost > 0 {
                    job.append(&format!(" · {} lost", pt.lost), 0.0, fmt(red));
                }
                job.append(" ──", 0.0, fmt(dim));
                ui.label(job);
                ui.end_row();
                for r in shown {
                    let (col, note) = match r.class() {
                        Class::All => (fg, ""),
                        Class::Gained => (green, "gained"),
                        Class::KeptA => (teal, "B missed"),
                        Class::KeptB => (teal, "A missed"),
                        Class::Lost => (red, "lost"),
                    };
                    ui.label(cell(r.a, fg));
                    ui.label(cell(r.b, fg));
                    ui.label(cell(r.y, col));
                    match r.gain_db() {
                        Some(g) => ui.label(RichText::new(format!("{g:>+3}")).font(mono.clone()).color(if g > 0 { green } else if g < 0 { red } else { dim })),
                        None => ui.label(RichText::new("  ").font(mono.clone())),
                    };
                    let fq = if p.mode == DMode::Wspr { format!("{:.6}", r.freq_hz / 1e6) } else { format!("{:>4.0}", r.freq_hz - r.dial_hz) };
                    ui.label(RichText::new(fq).font(mono.clone()).color(fg));
                    ui.label(RichText::new(if r.low { format!("{} ?", r.msg) } else { r.msg.clone() }).font(mono.clone()).color(col));
                    ui.label(RichText::new(note).font(mono.clone()).color(col).small());
                    ui.end_row();
                    rows += 1;
                    if rows > 800 {
                        return;
                    }
                }
            }
        });
    });
    false
}

/// The comparison's colours for A and B (what you hear: green).
const CMP_A: Color32 = Color32::from_rgb(0xe0, 0xa0, 0x30);
const CMP_B: Color32 = Color32::from_rgb(0x9a, 0x8c, 0xff);
const CMP_EITHER: Color32 = Color32::from_rgb(0x8b, 0x96, 0xa3);

/// The comparison over time: decodes a cycle for A, B and what you hear (top), and what combining made of it against
/// the better receiver, a bar a cycle with the running total as a line (below, zero in the middle). Many cycles are
/// summed a few to a point; hovering shows a point's figures.
fn compare_chart(ui: &mut egui::Ui, hist: &crate::compare::History) {
    let green = Color32::from_rgb(0x7e, 0xe7, 0x87);
    let red = Color32::from_rgb(0xff, 0x7b, 0x72);
    let dim = ui.visuals().weak_text_color();
    let ps: Vec<&(f64, DMode, crate::compare::Tally, Vec<i32>)> = hist.periods.values().collect();
    if ps.len() < 2 {
        ui.label(RichText::new("the chart starts after the second cycle").weak().small());
        return;
    }
    // up to 240 points: k cycles summed to each
    let k = ps.len().div_ceil(240);
    struct Pt {
        t0: f64,
        t1: f64,
        a: usize,
        b: usize,
        y: usize,
        e: usize,
        net: i64,
        run: i64,
    }
    let mut pts: Vec<Pt> = Vec::new();
    let mut run = 0i64;
    for ch in ps.chunks(k) {
        let (a, b, y, e) = ch.iter().fold((0, 0, 0, 0), |s, p| (s.0 + p.2.a, s.1 + p.2.b, s.2 + p.2.y, s.3 + p.2.either));
        let net: i64 = ch.iter().map(|p| p.2.y as i64 - p.2.a.max(p.2.b) as i64).sum();
        run += net;
        pts.push(Pt { t0: ch[0].0, t1: ch[ch.len() - 1].0 + ch[ch.len() - 1].1.period(), a, b, y, e, net, run });
    }
    let w = ui.available_width().max(200.0);
    let (r, resp) = ui.allocate_exact_size(Vec2::new(w, 150.0), Sense::hover());
    let p = ui.painter_at(r);
    let top = egui::Rect::from_min_size(r.min, Vec2::new(w, 78.0));
    let bot = egui::Rect::from_min_max(egui::pos2(r.left(), top.bottom() + 8.0), egui::pos2(r.right(), r.bottom() - 12.0));
    let bg = ui.visuals().extreme_bg_color;
    p.rect_filled(top, 2.0, bg);
    p.rect_filled(bot, 2.0, bg);
    let n = pts.len();
    let x = |i: usize| top.left() + (i as f32 + 0.5) / n as f32 * w;
    // top: decodes a point, to one scale
    let ymax = pts.iter().map(|q| q.a.max(q.b).max(q.y).max(q.e)).max().unwrap_or(1).max(1) as f32;
    for (col, f) in [(CMP_EITHER, 3usize), (CMP_A, 0), (CMP_B, 1), (green, 2)] {
        let line: Vec<egui::Pos2> = pts
            .iter()
            .enumerate()
            .map(|(i, q)| {
                let v = [q.a, q.b, q.y, q.e][f] as f32;
                egui::pos2(x(i), top.bottom() - 2.0 - v / ymax * (top.height() - 14.0))
            })
            .collect();
        p.add(egui::Shape::line(line, egui::Stroke::new(if f == 2 { 1.8 } else { 1.2 }, col)));
    }
    let small = egui::FontId::proportional(10.0);
    p.text(top.left_top() + Vec2::new(4.0, 1.0), egui::Align2::LEFT_TOP, format!("decodes / {} ({:.0} max)", if k == 1 { "cycle".to_string() } else { format!("{k} cycles") }, ymax), small.clone(), dim);
    p.text(top.right_top() + Vec2::new(-4.0, 1.0), egui::Align2::RIGHT_TOP, "A", small.clone(), CMP_A);
    p.text(top.right_top() + Vec2::new(-16.0, 1.0), egui::Align2::RIGHT_TOP, "B", small.clone(), CMP_B);
    p.text(top.right_top() + Vec2::new(-28.0, 1.0), egui::Align2::RIGHT_TOP, "A+B", small.clone(), green);
    p.text(top.right_top() + Vec2::new(-56.0, 1.0), egui::Align2::RIGHT_TOP, "A or B", small.clone(), CMP_EITHER);
    // below: the net a point (bars, their own scale) and the running net (line, its own), zero in the middle
    let mid = bot.center().y;
    let half = bot.height() / 2.0 - 2.0;
    p.hline(bot.x_range(), mid, egui::Stroke::new(1.0, dim.gamma_multiply(0.6)));
    let bmax = pts.iter().map(|q| q.net.abs()).max().unwrap_or(1).max(1) as f32;
    let bw = (w / n as f32 * 0.7).max(1.0);
    for (i, q) in pts.iter().enumerate() {
        if q.net == 0 {
            continue;
        }
        let hgt = q.net.abs() as f32 / bmax * half;
        let (y0, y1) = if q.net > 0 { (mid - hgt, mid) } else { (mid, mid + hgt) };
        p.rect_filled(egui::Rect::from_x_y_ranges(x(i) - bw / 2.0..=x(i) + bw / 2.0, y0..=y1), 0.0, (if q.net > 0 { green } else { red }).gamma_multiply(0.45));
    }
    let rmax = pts.iter().map(|q| q.run.abs()).max().unwrap_or(1).max(1) as f32;
    let line: Vec<egui::Pos2> = pts.iter().enumerate().map(|(i, q)| egui::pos2(x(i), mid - q.run as f32 / rmax * half)).collect();
    let last = pts[n - 1].run;
    p.add(egui::Shape::line(line, egui::Stroke::new(1.8, if last > 0 { green } else if last < 0 { red } else { ui.visuals().text_color() })));
    p.text(bot.left_top() + Vec2::new(4.0, 1.0), egui::Align2::LEFT_TOP, format!("A+B vs the better: bars a point (±{bmax:.0}), line the running total (±{rmax:.0}, now {last:+})"), small.clone(), dim);
    // the time
    let span_min = (pts[n - 1].t1 - pts[0].t0) / 60.0;
    p.text(egui::pos2(r.left() + 2.0, r.bottom()), egui::Align2::LEFT_BOTTOM, format!("-{span_min:.0} min"), small.clone(), dim);
    p.text(egui::pos2(r.right() - 2.0, r.bottom()), egui::Align2::RIGHT_BOTTOM, "now", small.clone(), dim);
    // hover: the point's figures
    if let Some(h) = resp.hover_pos() {
        let i = (((h.x - r.left()) / w * n as f32).floor() as usize).min(n - 1);
        let q = &pts[i];
        p.vline(x(i), r.y_range(), egui::Stroke::new(1.0, dim.gamma_multiply(0.5)));
        let s = q.t0.rem_euclid(86_400.0) as u64;
        resp.on_hover_text(format!("{:02}:{:02}:{:02}{}\nA {} · B {} · A+B {} · A or B {}\nvs the better: {:+} · running {:+}", s / 3600, s / 60 % 60, s % 60, if k > 1 { format!(" (+{} cycles)", k - 1) } else { String::new() }, q.a, q.b, q.y, q.e, q.net, q.run));
    }
}

/// The decodes as kweb lists them: a period at a time, newest first, each under a line with its time, mode, dial and
/// count; dB, DT, frequency (audio Hz for FT8 / FT4, MHz for WSPR) and the message; a CQ in green with its caller in
/// bold; the search's matches marked.
fn decodes_table(ui: &mut egui::Ui, spots: &[Spot], search: &str, cq_only: bool) {
    let q = search.trim().to_uppercase();
    let is_cq = |m: &str| m.starts_with("CQ ");
    // periods (UTC start, mode), newest first
    let mut periods: Vec<(f64, DMode)> = Vec::new();
    for s in spots {
        if !periods.iter().any(|p| (p.0 - s.utc).abs() < 0.01 && p.1 == s.mode) {
            periods.push((s.utc, s.mode));
        }
    }
    periods.sort_by(|a, b| b.0.total_cmp(&a.0));
    let mono = egui::FontId::monospace(12.0);
    let dim = ui.visuals().weak_text_color();
    let fg = ui.visuals().text_color();
    let green = Color32::from_rgb(0x7e, 0xe7, 0x87);
    let mark_bg = Color32::from_rgba_unmultiplied(0x5e, 0xc4, 0xff, 0x40);
    egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
        egui::Grid::new("decodes_grid").num_columns(4).spacing([10.0, 1.0]).show(ui, |ui| {
            for h in ["dB", "DT", "Freq", "Message"] {
                ui.label(RichText::new(h).font(mono.clone()).color(dim).strong());
            }
            ui.end_row();
            let mut rows = 0;
            for &(t0, md) in &periods {
                let mut ds: Vec<&Spot> = spots.iter().filter(|s| s.mode == md && (s.utc - t0).abs() < 0.01).collect();
                let total = ds.len();
                ds.retain(|s| (!cq_only || is_cq(&s.msg)) && (q.is_empty() || s.msg.to_uppercase().contains(&q)));
                if (cq_only || !q.is_empty()) && ds.is_empty() {
                    continue;
                }
                ds.sort_by(|a, b| b.snr.cmp(&a.snr));
                let secs = t0.rem_euclid(86_400.0);
                let (h, m, sec) = ((secs / 3600.0) as u32, ((secs % 3600.0) / 60.0) as u32, secs % 60.0);
                let time = if md == DMode::Ft4 { format!("{h:02}:{m:02}:{sec:04.1}") } else { format!("{h:02}:{m:02}:{:02}", sec as u32) };
                let dial = ds.first().map_or(0.0, |s| s.dial_hz);
                let khz = if md == DMode::Wspr { format!("{:.1}", dial / 1e3) } else { format!("{:.0}", dial / 1e3) };
                ui.label(RichText::new(format!("── {time} · {} · {khz} kHz · {total} decode{} ──", md.label(), if total == 1 { "" } else { "s" })).font(mono.clone()).color(dim));
                ui.end_row();
                for s in ds {
                    let fq = if md == DMode::Wspr { format!("{:.6}", s.freq_hz / 1e6) } else { format!("{:.0}", s.freq_hz - s.dial_hz) };
                    ui.label(RichText::new(format!("{:>4}", s.snr)).font(mono.clone()).color(fg));
                    ui.label(RichText::new(format!("{:>5.1}", s.dt)).font(mono.clone()).color(fg));
                    ui.label(RichText::new(format!("{fq:>9}")).font(mono.clone()).color(fg));
                    // the message: a CQ green with its caller bold, the search's matches marked
                    let base = if is_cq(&s.msg) { green } else { fg };
                    let caller = if is_cq(&s.msg) {
                        let w: Vec<&str> = s.msg.split_whitespace().collect();
                        let i = if w.len() > 2 && (["DX", "POTA", "TEST"].contains(&w[1]) || (w[1].len() == 2 && w[1].chars().all(|c| c.is_ascii_alphabetic()))) { 2 } else { 1 };
                        w.get(i).copied()
                    } else {
                        None
                    };
                    let mut job = egui::text::LayoutJob::default();
                    let upper = s.msg.to_uppercase();
                    let mut i = 0;
                    for (k, word) in s.msg.split_inclusive(' ').enumerate() {
                        let bold = caller.is_some_and(|c| word.trim() == c) && k > 0;
                        let font = if bold { egui::FontId::new(12.0, egui::FontFamily::Monospace) } else { mono.clone() };
                        // split this word at the search's matches
                        let mut j = 0;
                        while j < word.len() {
                            let rest_up = &upper[i + j..i + word.len()];
                            let (pre, hit) = match (!q.is_empty()).then(|| rest_up.find(&q)).flatten() {
                                Some(p) if p + q.len() <= word.len() - j => (p, q.len()),
                                _ => (word.len() - j, 0),
                            };
                            if pre > 0 {
                                job.append(&word[j..j + pre], 0.0, egui::TextFormat { font_id: font.clone(), color: if bold { base.gamma_multiply(1.15) } else { base }, ..Default::default() });
                            }
                            if hit > 0 {
                                job.append(&word[j + pre..j + pre + hit], 0.0, egui::TextFormat { font_id: font.clone(), color: base, background: mark_bg, ..Default::default() });
                            }
                            j += pre + hit;
                        }
                        i += word.len();
                    }
                    let r = ui.label(job);
                    if caller.is_some() {
                        r.on_hover_text("calling CQ");
                    }
                    ui.end_row();
                    rows += 1;
                    if rows > 600 {
                        return;
                    }
                }
            }
            if periods.is_empty() {
                ui.label(RichText::new("no decodes yet: the first come at the end of the first whole period (FT8 15 s, FT4 7.5 s, WSPR 2 min)").weak());
                ui.end_row();
            }
        });
    });
}

/// A carrier's picture: its spectrum within 250 Hz (dBFS), the carrier marked, the floor and the scale.
fn carrier_plot(ui: &mut egui::Ui, view: &[(f64, f32)], f0: f64, locked: bool) {
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(300.0, 80.0), Sense::hover());
    let p = ui.painter_at(rect);
    p.rect_filled(rect, 3.0, Color32::from_rgb(8, 10, 18));
    if view.len() < 3 {
        p.text(rect.center(), egui::Align2::CENTER_CENTER, "no picture yet", egui::FontId::proportional(11.0), Color32::GRAY);
        return;
    }
    let mut sorted: Vec<f32> = view.iter().map(|v| v.1).collect();
    sorted.sort_by(f32::total_cmp);
    let floor = sorted[sorted.len() / 2];
    let peak = sorted[sorted.len() - 1];
    let (lo, hi) = (floor - 10.0, (peak + 5.0).max(floor + 40.0));
    let (fa, fb) = (view[0].0, view[view.len() - 1].0);
    let x_of = |f: f64| rect.left() + ((f - fa) / (fb - fa).max(1e-9)) as f32 * rect.width();
    let y_of = |d: f32| rect.bottom() - ((d - lo) / (hi - lo)).clamp(0.0, 1.0) * rect.height();
    let pts: Vec<egui::Pos2> = view.iter().map(|&(f, d)| egui::pos2(x_of(f), y_of(d))).collect();
    p.add(egui::Shape::line(pts, Stroke::new(1.2, if locked { Color32::from_rgb(120, 220, 140) } else { Color32::from_rgb(220, 160, 80) })));
    p.line_segment([egui::pos2(rect.left(), y_of(floor)), egui::pos2(rect.right(), y_of(floor))], Stroke::new(1.0, Color32::from_white_alpha(30)));
    let xc = x_of(f0);
    p.line_segment([egui::pos2(xc, rect.top()), egui::pos2(xc, rect.bottom())], Stroke::new(1.0, Color32::from_rgba_unmultiplied(255, 200, 60, 90)));
    let small = egui::FontId::proportional(9.5);
    p.text(rect.left_top() + Vec2::new(4.0, 2.0), egui::Align2::LEFT_TOP, format!("{peak:.0} dBFS"), small.clone(), Color32::GRAY);
    p.text(rect.right_top() + Vec2::new(-4.0, 2.0), egui::Align2::RIGHT_TOP, format!("floor {floor:.0} dBFS"), small.clone(), Color32::GRAY);
    p.text(rect.left_bottom() + Vec2::new(4.0, -2.0), egui::Align2::LEFT_BOTTOM, "−250 Hz", small.clone(), Color32::GRAY);
    p.text(rect.right_bottom() + Vec2::new(-4.0, -2.0), egui::Align2::RIGHT_BOTTOM, "+250 Hz", small, Color32::GRAY);
    resp.on_hover_text("This Kiwi's reference slice around the carrier, renewed every second. A clean single peak well above the floor is what's wanted; the floor here is 2 Hz bins.");
}

/// A receiver's state, after its host on its row: connected or not, what it is, its time and tuning (a Kiwi), losses
/// and refusals.
fn receiver_status(ui: &mut egui::Ui, kv: &dsp::KiwiView) {
    let (col, txt) = if !kv.ok {
        (RED, if kv.text.is_empty() { "connecting…".to_string() } else { kv.text.clone() })
    } else {
        (GREEN, kv.text.clone())
    };
    ui.colored_label(col, "●");
    ui.label(txt);
    if kv.kind == "UberSDR" {
        ui.separator();
        ui.label("UberSDR").on_hover_text("Two channels on it: the listening one, and a 12 kHz one on the reference. Lossless I/Q (PCM v4), its AGC turned off; timed by its samples, from its capture timestamps.");
    }
    if let Some(i) = &kv.info {
        ui.separator();
        let board = if i.board == "rpi" { "FlyDog" } else { "KiwiSDR" };
        ui.label(board);
        let ts = match kv.time_src {
            Some(ko_proto::TimeSource::Gps) => "GPS time",
            Some(ko_proto::TimeSource::SystemClock) => "NTP time",
            _ => "no time yet",
        };
        ui.label(ts);
        if let Some(g) = &i.gps {
            if g.tuning_clock == "gps" {
                ui.colored_label(AMBER, "tuning: GPS-corrected ⚠").on_hover_text(
                    "This Kiwi retunes every DDC whenever its GPS clock estimate moves (0.02 ppm). Each retune restarts the slices and upsets the phase for a moment. For a null that stays put, set adc_clock_ppm by hand on both Kiwis (kiwi-offload.conf, [kbridge]) to the value GPS measured.",
                );
            } else if !g.tuning_clock.is_empty() {
                ui.label(format!("tuning: {}", g.tuning_clock));
            }
        }
    }
    if kv.lost > 0 {
        ui.separator();
        ui.colored_label(AMBER, format!("{} datagrams lost", kv.lost)).on_hover_text("Lost on the network on the way from this Kiwi. Each loss is a moment of silence from it (played as zeros): a click in A + B, and the null briefly shallower. Many: check the network (Wi-Fi, a busy link).");
    }
    if let Some(m) = kv.ref_refused.as_ref().or(kv.listen_refused.as_ref()) {
        ui.colored_label(RED, format!("kbridge: {m}"));
    }
}

const PAD_SIZE: f32 = 184.0;
const COL_NULL: Color32 = Color32::from_rgb(0x40, 0xe0, 0xb8);
const COL_PEAK: Color32 = Color32::from_rgb(0x8a, 0xb8, 0xff);
const COL_W: Color32 = Color32::from_rgb(255, 200, 60);

/// The pad's colour for a level heard against A (dB): the darker ground at 0 dB, glowing green-blue the deeper the
/// null (full at -30 dB), a dull red where it is louder than A (full at +9 dB).
fn well_colour(db: f64) -> Color32 {
    let base = [9.0f32, 11.0, 19.0];
    let (to, u) = if db < 0.0 { ([40.0, 215.0, 175.0], ((-db / 30.0).clamp(0.0, 1.0) as f32).powf(0.75)) } else { ([150.0, 44.0, 40.0], (db / 9.0).clamp(0.0, 1.0) as f32) };
    let m = |k: usize| (base[k] + (to[k] - base[k]) * u) as u8;
    Color32::from_rgb(m(0), m(1), m(2))
}

/// The weight pad: a circle, B's weight a point in it (the centre: -60 dB; the ring: 0 dB; the edge: +40 dB), its
/// angle the phase. Drag the point. True when moved.
///
/// Behind the point, the passband as it is now: the disc is shaded by what each weight would let through against A
/// (the null is the bright well; red: louder than A), a ring marks where Null would put the point and a cross where
/// Peak would, and the ring's last ten seconds trail behind it (still on a local noise, wandering with a fading
/// signal).
fn weight_pad(ui: &mut egui::Ui, gain_db: &mut f64, phase_deg: &mut f64, pad: Option<&crate::core::Pad>, hist: &std::collections::VecDeque<PadHist>) -> bool {
    let size = PAD_SIZE;
    let (rect, resp) = ui.allocate_exact_size(Vec2::splat(size), Sense::click_and_drag());
    let p = ui.painter_at(rect);
    let c = rect.center();
    let rmax = size / 2.0 - 6.0;
    // radius from gain: -60 dB at the centre .. +40 dB at the edge, linear in dB (a Kiwi and an UberSDR differ by ~20 dB
    // in scale, so B's weight can sit well off 0 dB)
    let r_of = |db: f64| ((db + 60.0) / 100.0).clamp(0.0, 1.0) as f32 * rmax;
    let db_of = |r: f32| (r / rmax).clamp(0.0, 1.0) as f64 * 100.0 - 60.0;
    let pos_of = |w: C64| {
        let (r, a) = (r_of(20.0 * w.norm().max(1e-12).log10()), w.arg() as f32);
        c + Vec2::new(r * a.cos(), -r * a.sin())
    };
    let weak = ui.visuals().weak_text_color();
    match pad {
        Some(pd) => {
            // the well: a polar grid of the level each weight would give
            const NR: usize = 30;
            const NA: usize = 72;
            let mut mesh = egui::Mesh::default();
            for ir in 0..=NR {
                let r = ir as f32 / NR as f32 * rmax;
                let mag = 10f64.powf(db_of(r) / 20.0);
                for ia in 0..NA {
                    let a = ia as f64 / NA as f64 * std::f64::consts::TAU;
                    mesh.colored_vertex(c + Vec2::new(r * a.cos() as f32, -r * a.sin() as f32), well_colour(pd.level_db(C64::from_polar(mag, a))));
                }
            }
            for ir in 0..NR {
                for ia in 0..NA {
                    let v = |r: usize, a: usize| (r * NA + a % NA) as u32;
                    mesh.add_triangle(v(ir, ia), v(ir + 1, ia), v(ir + 1, ia + 1));
                    mesh.add_triangle(v(ir, ia), v(ir + 1, ia + 1), v(ir, ia + 1));
                }
            }
            p.add(egui::Shape::mesh(mesh));
        }
        None => {
            p.circle_filled(c, rmax, ui.visuals().extreme_bg_color);
        }
    }
    p.circle_stroke(c, rmax, Stroke::new(1.0, weak));
    p.circle_stroke(c, r_of(0.0), Stroke::new(1.0, Color32::from_white_alpha(60)));
    p.circle_stroke(c, r_of(-20.0), Stroke::new(1.0, Color32::from_white_alpha(25)));
    p.line_segment([c - Vec2::new(rmax, 0.0), c + Vec2::new(rmax, 0.0)], Stroke::new(1.0, Color32::from_white_alpha(25)));
    p.line_segment([c - Vec2::new(0.0, rmax), c + Vec2::new(0.0, rmax)], Stroke::new(1.0, Color32::from_white_alpha(25)));
    let tiny = egui::FontId::proportional(9.0);
    let label = Color32::from_white_alpha(110);
    p.text(c + Vec2::new(r_of(0.0) * 0.7071 + 2.0, -r_of(0.0) * 0.7071 - 1.0), egui::Align2::LEFT_BOTTOM, "0 dB", tiny.clone(), label);
    p.text(c + Vec2::new(rmax - 3.0, -2.0), egui::Align2::RIGHT_BOTTOM, "0°", tiny.clone(), label);
    p.text(c + Vec2::new(3.0, -rmax + 3.0), egui::Align2::LEFT_TOP, "90°", tiny.clone(), label);
    p.text(c + Vec2::new(-rmax + 3.0, -2.0), egui::Align2::LEFT_BOTTOM, "180°", tiny.clone(), label);
    p.text(c + Vec2::new(3.0, rmax - 3.0), egui::Align2::LEFT_BOTTOM, "-90°", tiny.clone(), label);
    let mut changed = false;
    if resp.dragged() || resp.clicked() {
        if let Some(pos) = resp.interact_pointer_pos() {
            let d = pos - c;
            *gain_db = db_of(d.length());
            *phase_deg = (-d.y as f64).atan2(d.x as f64).to_degrees();
            changed = true;
        }
    }
    // the null's last ten seconds, fading out behind it
    if let Some(t_end) = hist.back().map(|h| h.t) {
        let tail: Vec<(f64, egui::Pos2)> = hist.iter().filter(|h| t_end - h.t <= 10.0).filter_map(|h| h.null.map(|w| (h.t, pos_of(w)))).collect();
        for s in tail.windows(2) {
            let age = ((t_end - s[1].0) / 10.0) as f32;
            p.line_segment([s[0].1, s[1].1], Stroke::new(1.6, COL_NULL.gamma_multiply((1.0 - age).powi(2) * 0.9)));
        }
    }
    if let Some(pd) = pad {
        if let Some(w) = pd.peak {
            let q = pos_of(w);
            let st = Stroke::new(1.6, COL_PEAK);
            p.line_segment([q - Vec2::new(4.5, 0.0), q + Vec2::new(4.5, 0.0)], st);
            p.line_segment([q - Vec2::new(0.0, 4.5), q + Vec2::new(0.0, 4.5)], st);
            p.text(q + Vec2::new(6.0, -5.0), egui::Align2::LEFT_BOTTOM, "peak", tiny.clone(), COL_PEAK);
        }
        if let Some(w) = pd.null {
            let q = pos_of(w);
            p.circle_stroke(q, 6.5, Stroke::new(1.6, COL_NULL));
            p.text(q + Vec2::new(8.0, 6.0), egui::Align2::LEFT_TOP, "null", tiny.clone(), COL_NULL);
        }
    }
    let r = r_of(*gain_db);
    let a = phase_deg.to_radians() as f32;
    let pt = c + Vec2::new(r * a.cos(), -r * a.sin());
    p.line_segment([c, pt], Stroke::new(1.5, COL_W));
    p.circle_filled(pt, 4.5, COL_W);
    p.circle_stroke(pt, 4.5, Stroke::new(1.0, Color32::from_black_alpha(160)));
    resp.on_hover_text(
        "B's gain and phase: drag the point. Centre: -60 dB; the marked ring: 0 dB; the faint one: -20 dB; edge: +40 dB.\n\n\
         The shading is the passband now: what each setting would let through against A. The bright well is the null (the brighter, the deeper); red is louder than A. \
         The ring is where Null would put the point, the cross where Peak would; the ring's trail is its last ten seconds (still on a local noise, wandering with a fading signal).\n\n\
         Null and Peak then shape the weight across the passband, so they reach deeper than any one point here.",
    );
    changed
}

/// Under the pad: how far the point is from the null, and how deep one weight could go.
fn pad_readout(ui: &mut egui::Ui, pad: Option<&crate::core::Pad>, gain_db: f64, phase_deg: f64) {
    let mono = |s: String, c: Color32| RichText::new(s).monospace().size(10.5).color(c);
    let weak = ui.visuals().weak_text_color();
    match pad.and_then(|pd| pd.null.map(|n| (pd, n))) {
        Some((pd, n)) => {
            let dg = 20.0 * n.norm().max(1e-12).log10() - gain_db;
            let dp = (n.arg().to_degrees() - phase_deg + 180.0).rem_euclid(360.0) - 180.0;
            let here = pd.level_db(polar(gain_db, phase_deg));
            ui.label(mono(format!("to the null {dg:+5.1} dB {dp:+5.0}°"), COL_NULL)).on_hover_text("How far B's gain and phase are from where the passband's null is now.");
            ui.label(mono(format!("here {here:+5.1} · well {:+5.1} dB", pd.floor_db()), weak)).on_hover_text("What one weight gives against A in the passband: at the point as set, and at the bottom of the well (as deep as A and B are alike). Null's own per-frequency weights go deeper: see 'level: out vs A'.");
        }
        None => {
            ui.label(mono("to the null     -".into(), weak));
            ui.label(mono("here     - · well     -".into(), weak));
        }
    }
}

/// Under the pad: the phase where the null is (dots, the brighter the deeper it could be) and the phase in use (the
/// line) over the last minute. A local noise holds one phase; a station by skywave wanders, and turns right round in
/// its fades.
fn phase_chart(ui: &mut egui::Ui, hist: &std::collections::VecDeque<PadHist>) {
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(PAD_SIZE, 78.0), Sense::hover());
    let p = ui.painter_at(rect);
    p.rect_filled(rect, 3.0, Color32::from_rgb(8, 10, 18));
    let small = egui::FontId::proportional(9.0);
    let y_of = |deg: f64| rect.center().y - (deg / 180.0) as f32 * (rect.height() / 2.0 - 3.0);
    for (deg, name) in [(90.0, "90°"), (0.0, "0°"), (-90.0, "-90°")] {
        let y = y_of(deg);
        p.line_segment([egui::pos2(rect.left(), y), egui::pos2(rect.right(), y)], Stroke::new(1.0, Color32::from_white_alpha(if deg == 0.0 { 30 } else { 16 })));
        p.text(egui::pos2(rect.left() + 3.0, y - 1.0), egui::Align2::LEFT_BOTTOM, name, small.clone(), Color32::GRAY);
    }
    p.text(egui::pos2(rect.right() - 3.0, rect.top() + 2.0), egui::Align2::RIGHT_TOP, "phase · last minute", small.clone(), Color32::GRAY);
    let Some(t_end) = hist.back().map(|h| h.t) else { return };
    let x_of = |t: f64| rect.right() - ((t_end - t) / 60.0) as f32 * rect.width();
    for h in hist {
        if let Some(n) = h.null {
            p.circle_filled(egui::pos2(x_of(h.t), y_of(n.arg().to_degrees())), 1.3, COL_NULL.gamma_multiply((-h.floor / 20.0).clamp(0.2, 1.0) as f32));
        }
    }
    // the phase in use: a line, broken where it wraps round
    let pts: Vec<(egui::Pos2, f64)> = hist.iter().filter(|h| h.w.norm() > 0.0).map(|h| (egui::pos2(x_of(h.t), y_of(h.w.arg().to_degrees())), h.w.arg().to_degrees())).collect();
    for s in pts.windows(2) {
        if (s[1].1 - s[0].1).abs() < 180.0 {
            p.line_segment([s[0].0, s[1].0], Stroke::new(1.4, COL_W));
        }
    }
    resp.on_hover_text("B's phase over the last minute. Dots: where the passband's null is (the brighter, the deeper it could be). Line: the phase in use.\n\nA local noise holds one phase. A station by skywave wanders, and turns right round as it fades: that is why 'keep adjusting' is needed for it.");
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        // the DSP's news
        {
            let mut g = self.sh.lock().unwrap();
            let rows = std::mem::take(&mut g.rows);
            self.st = g.status.clone();
            drop(g);
            for r in rows {
                self.wf.push(&r.codes, r.f0, r.f1);
            }
        }
        self.log = self.st.log.clone();
        // the strip chart's history: a point per frame (~10 a second), a minute of them
        if let Some((a, b, y, _)) = self.st.meters {
            let t = self.t0.elapsed().as_secs_f64();
            let (sa, sb, sy) = self.st.snr.unwrap_or((f64::NAN, f64::NAN, f64::NAN));
            if self.hist.back().is_none_or(|h| t - h.t >= 0.1) {
                self.hist.push_back(Hist { t, a, b, y, sa, sb, sy });
                if let Some(pd) = self.st.pad {
                    self.pad_hist.push_back(PadHist { t, null: pd.null, floor: pd.floor_db(), w: self.st.w });
                }
            }
            while self.hist.front().is_some_and(|h| t - h.t > 60.0) {
                self.hist.pop_front();
            }
            while self.pad_hist.front().is_some_and(|h| t - h.t > 60.0) {
                self.pad_hist.pop_front();
            }
        } else if !self.connected {
            self.hist.clear();
            self.pad_hist.clear();
        }
        egui::Panel::top("top").show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.heading("kdiversity");
                ui.label(RichText::new("two receivers, two antennas, one ear").weak());
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    ui.label(RichText::new(format!("kiwi-offload · kdiversity {}", env!("CARGO_PKG_VERSION"))).weak());
                    ui.separator();
                    let cur = self.audio.as_ref().map(|a| a.device.clone()).unwrap_or_else(|| "none".into());
                    let mut pick: Option<String> = None;
                    egui::ComboBox::from_id_salt("device").width(200.0).selected_text(&cur).show_ui(ui, |ui| {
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
                    if let Some(d) = pick {
                        self.audio = None;
                        match AudioOut::open(&d, self.mixer.clone()) {
                            Ok(a) => {
                                self.audio = Some(a);
                                self.audio_err = None;
                            }
                            Err(e) => self.audio_err = Some(e),
                        }
                        self.s.audio_device = d;
                    }
                    if let Some(e) = &self.audio_err {
                        ui.colored_label(RED, format!("sound: {e}"));
                    }
                });
            });
        });
        egui::CentralPanel::default().show(ui, |ui| {
            egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
                ui.group(|ui| {
                    ui.set_width(ui.available_width());
                    self.kiwis_panel(ui);
                });
                if self.connected {
                    ui.add_space(4.0);
                    ui.group(|ui| {
                        ui.set_width(ui.available_width());
                        self.reference_panel(ui);
                    });
                }
                ui.add_space(4.0);
                ui.group(|ui| {
                    ui.set_width(ui.available_width());
                    self.diversity_panel(ui);
                });
                ui.add_space(4.0);
                self.listen_panel(ui);
                egui::CollapsingHeader::new(format!("Messages ({})", self.log.len())).id_salt("log").show(ui, |ui| {
                    for l in self.log.iter().rev().take(30) {
                        ui.label(RichText::new(l).monospace().size(11.0));
                    }
                });
            });
        });
        {
            let ctx = ui.ctx().clone();
            self.decodes_window(&ctx);
        }
        ko_gui::waterfall::dev_screenshot(ui.ctx(), "KDIV_SCREENSHOT");
        ui.ctx().request_repaint_after(Duration::from_millis(100));
    }
    fn save(&mut self, storage: &mut dyn eframe::Storage) {
        eframe::set_value(storage, eframe::APP_KEY, &self.s);
    }
    fn auto_save_interval(&self) -> Duration {
        Duration::from_secs(5)
    }
}
