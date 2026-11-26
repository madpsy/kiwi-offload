//! The decoders in the window: the CW decoder's panel (a VFO's, live or playing: UberSDR's morse panel), the Play
//! tab's decodes (FT8, FT4 and WSPR of the recording playing, found in the background and shown as it plays), and the
//! browser's "Decode day" and callsign search over every recording's spots.

use super::{timefmt, App, AMBER, GREEN, RED};
use crate::decode::{self, DMode, Decoded, DecodeJob, Spot};
use eframe::egui::{self, text::LayoutJob, Color32, FontId, RichText, TextFormat, Vec2};
use ko_decode::Confidence;
use ko_dsp::{Mode, VfoSettings};
use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::{Instant, SystemTime};

/// A search hit: the recording, its band, the spot.
#[derive(Clone)]
pub(super) struct Hit {
    path: PathBuf,
    band: String,
    start: f64,
    spot: Spot,
}

#[derive(Default)]
pub(super) struct DecUi {
    /// Decoding the recording playing: its file, the window (UTC; None: the whole recording), the job.
    job: Option<(PathBuf, Option<(f64, f64)>, DecodeJob)>,
    /// Decoding a whole day (the browser's button).
    day_job: Option<DecodeJob>,
    /// The playing recording's spots from its sidecar, and when they were read.
    shown: Option<(PathBuf, Arc<Decoded>)>,
    filter: String,
    /// Every recording's spots (for the timeline's marks and the search): by path, with the sidecar's time.
    cache: HashMap<PathBuf, (SystemTime, Arc<Decoded>)>,
    cache_at: Option<Instant>,
    find: String,
    found: Vec<Hit>,
    find_msg: Option<(String, bool)>,
    /// Modes shown in the list (FT8, FT4, WSPR).
    hide: Vec<DMode>,
}

impl DecUi {
    /// The spots kept beside a recording (cached by the sidecar's time).
    pub(super) fn spots_of(&mut self, rec: &Path) -> Option<Arc<Decoded>> {
        let side = decode::sidecar(rec);
        let mt = std::fs::metadata(&side).and_then(|m| m.modified()).ok()?;
        if let Some((t, d)) = self.cache.get(rec) {
            if *t == mt {
                return Some(d.clone());
            }
        }
        let d = Arc::new(decode::load(rec)?);
        self.cache.insert(rec.to_path_buf(), (mt, d.clone()));
        Some(d)
    }
    /// Another day: its sidecars are read afresh.
    pub(super) fn invalidate(&mut self) {
        self.cache_at = None;
    }
    /// The marks for a recording's bar on the timeline: the times its spots were sent (each period once).
    pub(super) fn marks(&self, rec: &Path) -> Vec<f64> {
        let Some((_, d)) = self.cache.get(rec) else { return Vec::new() };
        let mut v: Vec<f64> = d.spots.iter().map(|s| s.utc).collect();
        v.dedup();
        v
    }
}

fn conf_color(ui: &egui::Ui, c: Confidence) -> (Color32, bool) {
    let v = ui.visuals();
    match c {
        Confidence::High => (v.strong_text_color(), false),
        Confidence::Medium => (v.text_color(), false),
        Confidence::Low => (v.weak_text_color(), false),
        Confidence::Poor => (v.weak_text_color().gamma_multiply(0.7), true),
    }
}

/// UberSDR's morse panel: the settled text (the surer, the brighter), what follows it so far (grey, may change), the
/// note and speed; Copy and Clear.
pub(super) fn cw_panel(ui: &mut egui::Ui, id: impl std::hash::Hash + std::fmt::Debug, st: &Arc<Mutex<decode::CwState>>, height: f32) {
    let s = st.lock().unwrap().clone();
    ui.horizontal(|ui| {
        ui.label(RichText::new("CW").strong());
        if s.pitch_hz > 0.0 || s.wpm > 0.0 {
            ui.label(RichText::new(format!("{:.0} Hz · {:.0} WPM", s.pitch_hz, s.wpm)).monospace());
        } else {
            ui.label(RichText::new("listening: tune CW (or a note between 400 and 1200 Hz)").weak());
        }
        let n = decode::networks();
        if let Some(Ok(false)) = n.cw {
            ui.label(RichText::new("(network without ONNX Runtime: more CPU)").weak().small());
        }
        if ui.small_button("Copy").clicked() {
            let t: String = s.runs.iter().map(|r| r.text.as_str()).collect::<String>() + &s.pending;
            ui.ctx().copy_text(t.trim().to_string());
        }
        if ui.small_button("Clear").clicked() {
            st.lock().unwrap().clear();
        }
    });
    if let Some(e) = &s.error {
        ui.colored_label(RED, e);
        return;
    }
    let mut job = LayoutJob::default();
    let font = FontId::monospace(14.0);
    for r in &s.runs {
        let (color, italics) = conf_color(ui, r.confidence);
        job.append(&r.text, 0.0, TextFormat { font_id: font.clone(), color, italics, ..Default::default() });
    }
    if !s.pending.is_empty() {
        job.append(&s.pending, 0.0, TextFormat { font_id: font.clone(), color: Color32::from_gray(120), italics: true, ..Default::default() });
    }
    if job.text.is_empty() {
        job.append(" ", 0.0, TextFormat { font_id: font, ..Default::default() });
    }
    job.wrap.max_width = ui.available_width() - 12.0;
    egui::Frame::group(ui.style()).show(ui, |ui| {
        egui::ScrollArea::vertical().id_salt(id).min_scrolled_height(height).max_height(height).stick_to_bottom(true).auto_shrink([false, true]).show(ui, |ui| {
            ui.label(job);
        });
    });
}

impl App {
    /// The Play tab's decoders, under the demodulator: the CW panel, then the recording's FT8 / FT4 / WSPR decodes.
    pub(super) fn play_decoders(&mut self, ui: &mut egui::Ui, f: &crate::audio::FileInfo, pos_s: f64) {
        // CW: the player's audio through the CW network
        let cw = self.pst.lock().unwrap().cw.clone();
        if self.s.play_cw != cw.is_some() {
            let _ = self.ptx.send(crate::audio::PlayCmd::Cw(self.s.play_cw));
        }
        ui.horizontal_wrapped(|ui| {
            ui.toggle_value(&mut self.s.play_cw, RichText::new("Decode CW").strong())
                .on_hover_text("UberSDR's morse decoder on this VFO (its neural network: any speed, a note from 400 to 1200 Hz); on by itself in CW mode");
            if !self.s.play_cw {
                ui.label(RichText::new("tune a CW signal (CW mode) and its text shows here").weak());
            }
        });
        if let Some(st) = &cw {
            cw_panel(ui, "play_cw_text", st, 90.0);
        }
        self.decodes_section(ui, f, pos_s);
    }

    fn decodes_section(&mut self, ui: &mut egui::Ui, f: &crate::audio::FileInfo, pos_s: f64) {
        let path = f.path.clone();
        let m = &f.meta;
        let dials = decode::dials_in(f.span);
        let now_utc = m.start_utc + pos_s;
        // a job for another file: stop it (the one playing comes first)
        if self.dec.job.as_ref().is_some_and(|(p, _, _)| *p != path) {
            self.dec.job = None;
        }
        let side = self.dec.spots_of(&path);
        if self.dec.shown.as_ref().is_none_or(|(p, d)| *p != path || side.as_ref().is_some_and(|s| !Arc::ptr_eq(s, d))) {
            self.dec.shown = side.clone().map(|d| (path.clone(), d));
            if self.dec.shown.is_none() {
                self.dec.shown = Some((path.clone(), Arc::new(Decoded::default())));
            }
        }
        let complete = side.as_ref().is_some_and(|d| d.complete);
        let running = self.dec.job.as_ref().is_some_and(|(p, _, j)| *p == path && !j.finished());
        let whole_running = running && self.dec.job.as_ref().is_some_and(|(_, w, _)| w.is_none());
        // decode as it plays: a window from the play position's WSPR period (two minutes) to 5 minutes on, a new one
        // when playback nears its end or leaves it (a jump); never the whole of a long recording unasked
        if self.s.auto_decode && !dials.is_empty() && m.start_utc > 0.0 && !complete && !whole_running {
            let want_from = (now_utc / 120.0).floor() * 120.0;
            let inside = |w: (f64, f64)| now_utc >= w.0 && now_utc + 90.0 <= w.1;
            let need = match &self.dec.job {
                Some((p, Some(w), j)) if *p == path => {
                    if !inside(*w) && !j.finished() && (now_utc < w.0 || now_utc > w.1) {
                        true // (jumped away: that window's decoding no longer matters)
                    } else {
                        j.finished() && !inside(*w)
                    }
                }
                _ => true,
            };
            if need {
                let w = (want_from, want_from + 300.0);
                self.dec.job = None; // (a job still running stops first)
                self.dec.job = Some((path.clone(), Some(w), DecodeJob::start(vec![path.clone()], Some(w), Some(ui.ctx().clone()))));
            }
        }
        let title = if dials.is_empty() { "Decodes".to_string() } else { format!("Decodes · {}", dial_list(&dials)) };
        egui::CollapsingHeader::new(RichText::new(title).strong()).id_salt("play_decodes").default_open(true).show(ui, |ui| {
            if dials.is_empty() {
                ui.label(RichText::new("No FT8, FT4 or WSPR dial in this recording's span.").weak());
                return;
            }
            if m.start_utc <= 0.0 {
                ui.label(RichText::new("This recording has no time: its periods can't be found.").weak());
                return;
            }
            // what there is: the sidecar's spots, and the job's while it runs
            let mut spots: Vec<Spot> = self.dec.shown.as_ref().map(|(_, d)| d.spots.clone()).unwrap_or_default();
            let mut status = String::new();
            let mut whole_frac: Option<f32> = None;
            if let Some((p, w, j)) = &self.dec.job {
                if *p == path {
                    let pr = j.progress.lock().unwrap();
                    if !j.finished() {
                        spots.extend(pr.found.iter().filter(|(fp, _)| *fp == path).map(|(_, s)| s.clone()));
                        match w {
                            Some((a, b)) => status = format!("decoding {}–{}…", timefmt::hm(*a), timefmt::hm(*b)),
                            None => whole_frac = Some(pr.frac),
                        }
                    } else if let Some(Err(e)) = &pr.done {
                        status = format!("decoding failed: {e}");
                    }
                }
            }
            spots.sort_by(|a, b| a.utc.total_cmp(&b.utc).then(a.freq_hz.total_cmp(&b.freq_hz)));
            spots.dedup_by(|a, b| a.utc == b.utc && a.msg == b.msg && a.mode == b.mode);
            ui.horizontal_wrapped(|ui| {
                ui.checkbox(&mut self.s.decodes_as_played, "As it plays").on_hover_text("show each period's decodes once playback has passed it, as a receiver would; off: the whole recording's");
                for md in [DMode::Ft8, DMode::Ft4, DMode::Wspr] {
                    if !dials.iter().any(|d| d.0 == md) {
                        continue;
                    }
                    let mut on = !self.dec.hide.contains(&md);
                    if ui.toggle_value(&mut on, md.label()).on_hover_text("show or hide this mode's area").changed() {
                        if on {
                            self.dec.hide.retain(|x| *x != md);
                        } else {
                            self.dec.hide.push(md);
                        }
                    }
                }
                ui.add(egui::TextEdit::singleline(&mut self.dec.filter).desired_width(140.0).hint_text("filter: call, CQ, grid"));
                if !status.is_empty() {
                    ui.label(RichText::new(&status).weak());
                } else if complete {
                    ui.label(RichText::new(format!("{} decodes in the recording", spots.len())).weak());
                }
                ui.checkbox(&mut self.s.auto_decode, "Decode as it plays")
                    .on_hover_text("decode the few minutes round the play position (a long recording is never decoded whole unless asked)");
                if let Some(frac) = whole_frac {
                    ui.add(egui::ProgressBar::new(frac).desired_width(140.0).text(format!("whole recording {:.0} %", frac * 100.0)));
                    if ui.small_button("Stop").clicked() {
                        self.dec.job = None;
                    }
                } else if !complete
                    && ui
                        .button("Decode whole recording")
                        .on_hover_text(format!("every period of its {} (many times faster than real time); kept beside it", crate::schedule::fmt_len(f.duration_s)))
                        .clicked()
                {
                    self.dec.job = None;
                    self.dec.job = Some((path.clone(), None, DecodeJob::start(vec![path.clone()], None, Some(ui.ctx().clone()))));
                }
                let n = decode::networks();
                match &n.ft8 {
                    Some(Err(e)) => {
                        ui.colored_label(AMBER, "FT8 without its network").on_hover_text(e);
                    }
                    Some(Ok(())) => {
                        ui.label(RichText::new("FT8 network on").weak().small()).on_hover_text(format!(
                            "ONNX Runtime {}",
                            n.library.as_ref().map_or("from the system".into(), |p| p.display().to_string())
                        ));
                    }
                    None => {}
                }
            });
            let as_played = self.s.decodes_as_played;
            let seek = mode_areas(ui, "play", &dials, &spots, now_utc, as_played, &self.dec.filter, &self.dec.hide);
            if let Some(s) = seek {
                self.tune_to_spot(&s, m.start_utc);
            }
        });
    }

    /// The Live tab's decodes for the band in view: its areas a mode as they come, or how to turn them on.
    pub(super) fn live_decodes(&mut self, ui: &mut egui::Ui, band: usize, name: &str, span: (f64, f64)) {
        let dials = decode::dials_in(span);
        if dials.is_empty() {
            return;
        }
        ui.separator();
        if !self.s.live_decode.iter().any(|n| n == name) {
            ui.label(RichText::new(format!("{name} has {}: tick {name} under \"Decode FT8 · FT4 · WSPR\" (above) to decode them here.", dial_list(&dials))).weak());
            return;
        }
        let mut lb = self.live_st.lock().unwrap().decodes.lock().unwrap().get(name).cloned().unwrap_or_default();
        lb.spots.sort_by(|a, b| a.utc.total_cmp(&b.utc).then(a.freq_hz.total_cmp(&b.freq_hz)));
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new(format!("Decodes · {name}")).strong());
            ui.add(egui::TextEdit::singleline(&mut self.dec.filter).desired_width(140.0).hint_text("filter: call, CQ, grid"));
            ui.label(RichText::new(format!("{} decodes", lb.spots.len())).weak());
            if ui.small_button("Clear").clicked() {
                if let Some(b) = self.live_st.lock().unwrap().decodes.lock().unwrap().get_mut(name) {
                    b.spots.clear();
                }
            }
            if lb.spots.is_empty() {
                ui.label(RichText::new("the first come at the end of the first whole period (FT8 15 s, FT4 7.5 s, WSPR 2 min)").weak().small());
            }
        });
        if let Some(s) = mode_areas(ui, "live", &dials, &lb.spots, lb.utc, true, &self.dec.filter, &[]) {
            // tune the selected VFO (or a new one) to the decode's dial, USB, with the decoder's passband
            let sel = self.vfos.iter().position(|g| Some(g.lv.id) == self.sel_vfo && g.lv.band == band);
            let i = match sel {
                Some(i) => i,
                None => {
                    self.add_vfo(band, name, s.dial_hz);
                    self.vfos.len() - 1
                }
            };
            let g = &mut self.vfos[i];
            g.lv.v.f_hz = s.dial_hz;
            g.lv.v.mode = Mode::Usb;
            (g.lv.v.lo, g.lv.v.hi) = if s.mode == DMode::Wspr { (1250.0, 1750.0) } else { (100.0, 3300.0) };
            let g = g.clone();
            self.send_vfo(&g);
        }
    }

    /// Play from a spot's period (a second before it), the VFO on its dial in USB with the decoder's passband.
    fn tune_to_spot(&mut self, s: &Spot, start_utc: f64) {
        let mut v = self.vfo.unwrap_or_else(|| VfoSettings::new(s.dial_hz, Mode::Usb));
        v.f_hz = s.dial_hz;
        v.mode = Mode::Usb;
        (v.lo, v.hi) = if s.mode == DMode::Wspr { (1250.0, 1750.0) } else { (100.0, 3300.0) };
        let _ = self.ptx.send(crate::audio::PlayCmd::Vfo(v));
        self.vfo = Some(v);
        let _ = self.ptx.send(crate::audio::PlayCmd::Seek((s.utc - start_utc - 1.0).max(0.0)));
        let _ = self.ptx.send(crate::audio::PlayCmd::Play);
    }

    /// The browser's decode tools: decode the day shown, and find a callsign in every recording's decodes.
    pub(super) fn browser_decode_row(&mut self, ui: &mut egui::Ui) {
        let root = PathBuf::from(&self.s.dir);
        if self.lib_recs.is_empty() && self.dec.found.is_empty() {
            return;
        }
        // the day's sidecars, for the timeline's marks (read again every 10 s, or as a day's decode goes)
        if self.dec.cache_at.is_none_or(|t| t.elapsed().as_secs() >= 10) || self.dec.day_job.as_ref().is_some_and(|j| !j.finished()) && self.dec.cache_at.is_none_or(|t| t.elapsed().as_secs() >= 2) {
            for r in self.lib_recs.clone() {
                let _ = self.dec.spots_of(&r.path);
            }
            self.dec.cache_at = Some(Instant::now());
        }
        ui.horizontal_wrapped(|ui| {
            let todo: Vec<PathBuf> = self
                .lib_recs
                .iter()
                .filter(|r| !decode::dials_in((r.center_hz - 0.4 * r.fs, r.center_hz + 0.4 * r.fs)).is_empty())
                .filter(|r| !decode::load(&r.path).is_some_and(|d| d.complete))
                .map(|r| r.path.clone())
                .collect();
            match &self.dec.day_job {
                Some(j) if !j.finished() => {
                    let p = j.progress.lock().unwrap().clone();
                    ui.add(egui::ProgressBar::new((p.files_done as f32 + p.frac) / p.files.max(1) as f32).desired_width(180.0).text(format!(
                        "decoding {} of {} · {} spots",
                        (p.files_done + 1).min(p.files),
                        p.files,
                        p.found.len()
                    )));
                    if ui.button("Stop").clicked() {
                        j.stop();
                    }
                }
                _ => {
                    let label = match todo.len() {
                        0 => "Day decoded".to_string(),
                        1 => "Decode day (1 recording)".to_string(),
                        n => format!("Decode day ({n} recordings)"),
                    };
                    if ui
                        .add_enabled(!todo.is_empty(), egui::Button::new(label))
                        .on_hover_text("FT8, FT4 and WSPR in every recording of this day that has their dials (kept beside each: done once)")
                        .clicked()
                    {
                        self.dec.day_job = Some(DecodeJob::start(todo, None, Some(ui.ctx().clone())));
                    }
                }
            }
            ui.separator();
            ui.label("Find");
            let r = ui.add(egui::TextEdit::singleline(&mut self.dec.find).desired_width(120.0).hint_text("callsign"));
            let go = ui.button("Search").on_hover_text("every decoded recording, all days").clicked() || (r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter)));
            if go {
                self.search(&root);
            }
            if !self.dec.found.is_empty() && ui.small_button("✖").on_hover_text("close the results").clicked() {
                self.dec.found.clear();
                self.dec.find_msg = None;
            }
            if let Some((m, ok)) = &self.dec.find_msg {
                ui.colored_label(if *ok { ui.visuals().weak_text_color() } else { AMBER }, m);
            }
        });
        if !self.dec.found.is_empty() {
            let mut play: Option<Hit> = None;
            egui::ScrollArea::vertical().id_salt("find_results").min_scrolled_height(160.0).max_height(160.0).show(ui, |ui| {
                egui::Grid::new("find_grid").striped(true).spacing([12.0, 2.0]).show(ui, |ui| {
                    for h in ["when", "band", "mode", "kHz", "dB", "message"] {
                        ui.label(RichText::new(h).strong().small());
                    }
                    ui.end_row();
                    for h in &self.dec.found {
                        ui.label(RichText::new(timefmt::datetime(h.spot.utc)).monospace());
                        ui.label(&h.band);
                        ui.label(h.spot.mode.label());
                        ui.label(RichText::new(format!("{:.3}", h.spot.freq_hz / 1e3)).monospace());
                        ui.label(RichText::new(format!("{:>3}", h.spot.snr)).monospace());
                        if ui.add(egui::Label::new(RichText::new(&h.spot.msg).monospace()).sense(egui::Sense::click())).on_hover_text("play it").clicked() {
                            play = Some(h.clone());
                        }
                        ui.end_row();
                    }
                });
            });
            if let Some(h) = play {
                let playing = self.pst.lock().unwrap().file.as_ref().map(|f| f.path.clone());
                if playing.as_ref() != Some(&h.path) {
                    self.open_file(h.path.clone());
                }
                self.tune_to_spot(&h.spot, h.start);
            }
        }
    }

    /// Every recording's decodes for a callsign (or any text in a message), newest first.
    fn search(&mut self, root: &Path) {
        let q = self.dec.find.trim().to_uppercase();
        self.dec.found.clear();
        if q.is_empty() {
            self.dec.find_msg = None;
            return;
        }
        let recs = self.lib.all(root);
        let mut decoded = 0;
        for r in &recs {
            let Some(d) = self.dec.spots_of(&r.path) else { continue };
            decoded += 1;
            for s in &d.spots {
                let hit = if decode::call_shaped(&q) { s.calls().iter().any(|c| c.eq_ignore_ascii_case(&q) || c.split('/').any(|p| p.eq_ignore_ascii_case(&q))) } else { s.msg.to_uppercase().contains(&q) };
                if hit {
                    self.dec.found.push(Hit { path: r.path.clone(), band: r.band.clone(), start: r.start, spot: s.clone() });
                }
            }
        }
        self.dec.found.sort_by(|a, b| b.spot.utc.total_cmp(&a.spot.utc));
        let n = self.dec.found.len();
        self.dec.found.truncate(500);
        self.dec.find_msg = Some(if n == 0 {
            (format!("{q}: not in the decodes of {decoded} recording(s){}", if decoded < recs.len() { format!(" ({} not decoded yet)", recs.len() - decoded) } else { String::new() }), false)
        } else {
            (format!("{q}: {n} decode(s){}", if n > 500 { ", the newest 500 shown" } else { "" }), true)
        });
    }
}

/// An area a mode (FT8, FT4, WSPR) for a set of spots, side by side when there is room, else one under another; each
/// its own list (newest at the bottom when `as_played`, the latest period green). Returns the spot clicked.
#[allow(clippy::too_many_arguments)]
pub(super) fn mode_areas(ui: &mut egui::Ui, id: &str, dials: &[(DMode, f64)], spots: &[Spot], now_utc: f64, as_played: bool, filter: &str, hide: &[DMode]) -> Option<Spot> {
        let flt = filter.trim().to_uppercase();
        let mut modes: Vec<DMode> = Vec::new();
        for (md, _) in dials {
            if !modes.contains(md) && !hide.contains(md) {
                modes.push(*md);
            }
        }
        let mut seek: Option<Spot> = None;
        
        let nothing_yet = spots.is_empty();
        // an area a mode (each with its own list, as WSJT-X's band activity a mode): side by side when the window
        // is wide enough for them, else one under another
        let n = modes.len().max(1);
        let side_by_side = ui.available_width() / n as f32 >= 420.0;
        let mut area = |ui: &mut egui::Ui, md: &DMode, h: f32| {
                let mine: Vec<&Spot> = spots
                    .iter()
                    .filter(|s| s.mode == *md)
                    .filter(|s| !as_played || s.utc + s.mode.period() <= now_utc + 0.5)
                    .filter(|s| flt.is_empty() || s.msg.to_uppercase().contains(&flt))
                    .collect();
                let dial_txt = dial_list(&dials.iter().filter(|d| d.0 == *md).copied().collect::<Vec<_>>());
                let periods = mine.iter().map(|s| (s.utc * 10.0) as i64).collect::<std::collections::BTreeSet<_>>().len();
                let w = ui.available_width();
                egui::Frame::group(ui.style()).show(ui, |ui| {
                    ui.set_width(w - 14.0);
                    ui.horizontal(|ui| {
                        ui.label(RichText::new(dial_txt).strong());
                        ui.label(RichText::new(format!("{} decodes · {} periods", mine.len(), periods)).weak().small());
                        // to the right of the title: the cycle (a short bar, full at the period's end, when its decodes
                        // come; periods are whole multiples from the epoch, so in step with UTC), the time to the next,
                        // and a spinner while the decoder is decoding
                        if now_utc > 0.0 {
                            let per = md.period();
                            let frac = (now_utc.rem_euclid(per) / per) as f32;
                            let (bar, _) = ui.allocate_exact_size(Vec2::new(90.0, 4.0), egui::Sense::hover());
                            ui.painter().rect_filled(bar, 2.0, ui.visuals().extreme_bg_color);
                            let mut done = bar;
                            done.set_width(bar.width() * frac);
                            ui.painter().rect_filled(done, 2.0, ui.visuals().selection.bg_fill);
                            ui.label(RichText::new(format!("{:>3.0} s", (per - now_utc.rem_euclid(per)).ceil())).weak().small().monospace());
                        }
                        if dials.iter().any(|d| d.0 == *md && decode::busy(d.1)) {
                            ui.add(egui::Spinner::new().size(11.0)).on_hover_text("decoding");
                        }
                    });
                    // the period playing (as it plays: its decodes the newest), marked green
                    let latest = mine.iter().map(|s| s.utc).fold(f64::MIN, f64::max);
                    egui::ScrollArea::both()
                        .id_salt((id, "decodes_list", md.label()))
                        .min_scrolled_height(h)
                        .max_height(h)
                        // (newest at the top: the list stays there as decodes come)
                        .auto_shrink([false, false])
                        .show(ui, |ui| {
                            egui::Grid::new((id, "decodes_grid", md.label())).striped(true).spacing([10.0, 2.0]).show(ui, |ui| {
                                let heads: &[&str] = if *md == DMode::Wspr { &["UTC", "dB", "DT", "MHz", "message"] } else { &["UTC", "dB", "DT", "Hz", "message"] };
                                for h in heads {
                                    ui.label(RichText::new(*h).strong().small());
                                }
                                ui.end_row();
                                let mut last_period = f64::NAN;
                                // the newest period first, each period's decodes by frequency
                                let mut rows: Vec<&&Spot> = mine.iter().collect();
                                rows.sort_by(|a, b| b.utc.total_cmp(&a.utc).then(a.freq_hz.total_cmp(&b.freq_hz)));
                                for s in rows.into_iter().take(2000) {
                                    let new_period = s.utc != last_period;
                                    last_period = s.utc;
                                    let t = RichText::new(if new_period { timefmt::hms(s.utc) } else { String::new() }).monospace();
                                    ui.label(if as_played && s.utc == latest { t.color(GREEN) } else { t });
                                    ui.label(RichText::new(format!("{:>3}", s.snr)).monospace());
                                    ui.label(RichText::new(format!("{:>4.1}", s.dt)).monospace());
                                    let f = if *md == DMode::Wspr { format!("{:.6}", s.freq_hz / 1e6) } else { format!("{:>4.0}", s.freq_hz - s.dial_hz) };
                                    ui.label(RichText::new(f).monospace());
                                    let msg = RichText::new(&s.msg).monospace();
                                    if ui
                                        .add(egui::Label::new(if s.msg.starts_with("CQ ") { msg.strong() } else { msg }).sense(egui::Sense::click()))
                                        .on_hover_text(format!("{} kHz · click: play from this period, tuned to its dial (USB)", (s.freq_hz / 10.0).round() / 100.0))
                                        .clicked()
                                    {
                                        seek = Some((*s).clone());
                                    }
                                    ui.end_row();
                                }
                            });
                            if mine.is_empty() {
                                ui.label(
                                    RichText::new(if nothing_yet {
                                        "nothing decoded yet"
                                    } else if as_played {
                                        "nothing yet: a period's decodes show once playback has passed it"
                                    } else {
                                        "nothing decoded"
                                    })
                                    .weak(),
                                );
                            }
                        });
                });
        };
        if side_by_side {
            ui.columns(n, |cols| {
                for (ci, md) in modes.iter().enumerate() {
                    area(&mut cols[ci], md, 260.0);
                }
            });
        } else {
            for md in &modes {
                area(ui, md, 180.0);
            }
        }
        seek
}

/// "FT8 14.074 · FT4 14.080 · WSPR 14.0956".
fn dial_list(d: &[(DMode, f64)]) -> String {
    d.iter()
        .map(|(m, f)| {
            // MHz with 3 decimals, more where the dial has them (WSPR 14.0956)
            let mut t = format!("{:.4}", f / 1e6);
            if t.ends_with('0') {
                t.pop();
            }
            format!("{} {t}", m.label())
        })
        .collect::<Vec<_>>()
        .join(" · ")
}
