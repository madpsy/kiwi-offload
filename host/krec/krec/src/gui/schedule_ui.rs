//! The Record tab's scheduled recordings: the window that lists and edits them, the line that says what runs now or
//! next, and running them while the GUI is open (`krec schedule` runs the same file headless).

use super::{App, AMBER, GREEN, RED};
use crate::config::{config_names, find};
use crate::schedule::{self, due, fmt_dt, fmt_len, next_weekend, now, now_and_next, parse_dt, Done, Schedule, When, WEEKDAYS};
use eframe::egui::{self, RichText};
use ko_plan::plan;
use std::time::Duration;

/// A schedule being added or edited (text fields as typed, checked on Save).
pub(super) struct Draft {
    /// The schedule it edits (None: a new one).
    idx: Option<usize>,
    name: String,
    config: String,
    weekly: bool,
    local: bool,
    // once
    from: String,
    to: String,
    // weekly
    days: [bool; 7],
    at: String,
    len_h: u32,
    len_m: u32,
    enabled: bool,
}

#[derive(Default)]
pub(super) struct SchedUi {
    pub open: bool,
    pub list: Vec<Schedule>,
    loaded: bool,
    draft: Option<Draft>,
    confirm_delete: Option<usize>,
    msg: Option<(String, bool)>,
    /// The schedule recording now (its name and window).
    running: Option<(String, (f64, f64))>,
    done: Done,
    /// The last thing the scheduler did, for the Record tab (text, ok).
    note: Option<(String, bool)>,
}

impl Draft {
    fn new(app_local: bool, config: &str, weekly: bool) -> Draft {
        let t = now();
        let start = ((t / 3600.0).ceil() * 3600.0).max(t);
        Draft {
            idx: None,
            name: String::new(),
            config: config.to_string(),
            weekly,
            local: app_local,
            from: fmt_dt(start, app_local),
            to: fmt_dt(start + 3600.0, app_local),
            days: [false, false, false, false, false, true, true],
            at: "00:00".into(),
            len_h: 24,
            len_m: 0,
            enabled: true,
        }
    }
    fn of(i: usize, s: &Schedule) -> Draft {
        let mut d = Draft::new(s.local, &s.config, matches!(s.when, When::Weekly { .. }));
        d.idx = Some(i);
        d.name = s.name.clone();
        d.enabled = s.enabled;
        match &s.when {
            When::Once { start, end } => {
                d.from = fmt_dt(*start, s.local);
                d.to = fmt_dt(*end, s.local);
            }
            When::Weekly { days, start_min, len_min } => {
                d.days = *days;
                d.at = format!("{:02}:{:02}", start_min / 60, start_min % 60);
                d.len_h = len_min / 60;
                d.len_m = len_min % 60;
            }
        }
        d
    }
    /// The schedule it describes, or what is wrong with it.
    fn build(&self, others: &[Schedule]) -> Result<Schedule, String> {
        let name = self.name.trim().to_string();
        if name.is_empty() {
            return Err("give it a name".into());
        }
        if others.iter().enumerate().any(|(i, s)| Some(i) != self.idx && s.name.eq_ignore_ascii_case(&name)) {
            return Err(format!("there is already a schedule called \"{name}\""));
        }
        if self.config.is_empty() {
            return Err("pick the configuration it records with (save one first if there is none)".into());
        }
        let when = if self.weekly {
            let start_min = parse_hm(&self.at).ok_or("the start time is HH:MM, e.g. 06:30")?;
            let len_min = self.len_h * 60 + self.len_m;
            let ticked: Vec<usize> = (0..7).filter(|&i| self.days[i]).collect();
            if ticked.is_empty() {
                return Err("tick at least one day".into());
            }
            if len_min == 0 {
                return Err("set how long it records".into());
            }
            // the shortest gap from one ticked day to the next: a window may not run into the next one
            let gap_days = ticked.iter().map(|&a| (1..=7).find(|k| self.days[(a + k) % 7]).unwrap_or(7)).min().unwrap_or(7);
            if len_min > gap_days as u32 * 1440 {
                return Err(format!(
                    "{} h is longer than the {} h between the days ticked: for a whole weekend, tick only Sat and record 48 h",
                    len_min / 60,
                    gap_days * 24
                ));
            }
            When::Weekly { days: self.days, start_min, len_min }
        } else {
            let a = parse_dt(&self.from, self.local).ok_or("the start is YYYY-MM-DD HH:MM, e.g. 2026-12-05 00:00")?;
            let b = parse_dt(&self.to, self.local).ok_or("the end is YYYY-MM-DD HH:MM, e.g. 2026-12-06 23:59")?;
            if b <= a {
                return Err("the end is before the start".into());
            }
            if b <= now() {
                return Err("that time is already over".into());
            }
            When::Once { start: a, end: b }
        };
        Ok(Schedule { name, enabled: self.enabled, config: self.config.clone(), when, local: self.local })
    }
}

fn parse_hm(s: &str) -> Option<u32> {
    let (h, m) = s.trim().split_once(':')?;
    let (h, m): (u32, u32) = (h.trim().parse().ok()?, m.trim().parse().ok()?);
    (h < 24 && m < 60).then_some(h * 60 + m)
}

/// "UTC" or "local".
fn zone(local: bool) -> &'static str {
    if local {
        "local"
    } else {
        "UTC"
    }
}

impl App {
    fn sched_load(&mut self) {
        if !self.sched.loaded {
            self.sched.list = schedule::load();
            self.sched.loaded = true;
        }
    }
    fn sched_save(&mut self) {
        self.sched.msg = Some(match schedule::save(&self.sched.list) {
            Ok(()) => ("saved".into(), true),
            Err(e) => (format!("couldn't save: {e}"), false),
        });
    }

    /// Run the schedules (every frame): start one whose window opens (with its configuration loaded into the Record
    /// tab, so what is shown is what records), stop it if its schedule is turned off or changed. A recording started
    /// by hand is never interrupted: a schedule due meanwhile starts when it stops, if its window is still open.
    pub(super) fn schedule_tick(&mut self) {
        self.sched_load();
        let t = now();
        if let Some((name, w)) = self.sched.running.clone() {
            if !self.recording() {
                self.sched.running = None;
            } else if !self.sched.list.iter().any(|s| s.name == name && s.active(t) == Some(w)) {
                if let Some(r) = &self.rec {
                    r.stop();
                }
                self.sched.note = Some((format!("\"{name}\" was turned off or changed: stopped"), true));
                self.sched.running = None;
            }
            return;
        }
        if !self.s.run_schedules || self.recording() {
            return;
        }
        let Some((s, w)) = due(&self.sched.list, &self.sched.done, t).map(|(s, w)| (s.clone(), w)) else { return };
        self.sched.done.add(&s.name, w.0);
        match find(&s.config) {
            Ok((n, pr)) => {
                pr.apply(&mut self.s);
                self.s.config = n.clone();
                self.cfg_name = n;
                let lim = self.limits();
                let p = plan(&self.s.bands, &lim);
                if !p.fits() || p.slices.is_empty() {
                    self.sched.note = Some((format!("\"{}\" can't start: configuration \"{}\" doesn't fit the Kiwi", s.name, s.config), false));
                    return;
                }
                self.start_recording(lim, Some(Duration::from_secs_f64((w.1 - t).max(1.0))));
                self.sched.running = Some((s.name.clone(), w));
                self.sched.note = Some((format!("\"{}\" started at {} {}", s.name, fmt_dt(t, s.local), zone(s.local)), true));
            }
            Err(e) => self.sched.note = Some((format!("\"{}\" can't start: {e}", s.name), false)),
        }
    }

    /// The Record tab's line: Schedule…, and what records now or next.
    pub(super) fn schedule_line(&mut self, ui: &mut egui::Ui) {
        self.sched_load();
        let t = now();
        ui.horizontal_wrapped(|ui| {
            let n = self.sched.list.len();
            let label = if n == 0 { "Schedule…".to_string() } else { format!("Schedule… ({n})") };
            if ui.button(label).on_hover_text("Record a saved configuration at set times: once, weekly, or a contest weekend").clicked() {
                self.sched.open = true;
                self.sched.list = schedule::load();
                self.sched.msg = None;
            }
            if let Some((name, w)) = &self.sched.running {
                ui.colored_label(GREEN, format!("● scheduled \"{name}\": until {} ({} left)", fmt_dt(w.1, self.s.local_time), fmt_len(w.1 - t)));
            } else if !self.s.run_schedules && n > 0 {
                ui.label(RichText::new("schedules don't run in this window (see Schedule…)").weak());
            } else if let Some((s, _)) = due(&self.sched.list, &self.sched.done, t) {
                if self.recording() {
                    ui.colored_label(AMBER, format!("\"{}\" is due: it starts when this recording stops", s.name));
                }
            } else if let (_, Some((i, (a, _)))) = now_and_next(&self.sched.list, t) {
                let s = &self.sched.list[i];
                ui.label(format!("next: \"{}\" {} {} (in {})", s.name, fmt_dt(a, s.local), zone(s.local), fmt_len(a - t)));
            }
            if let Some((m, ok)) = &self.sched.note {
                ui.colored_label(if *ok { ui.visuals().weak_text_color() } else { RED }, m);
            }
        });
    }

    /// The Schedule window: the schedules, with what each does next; add, edit, turn off, delete.
    pub(super) fn schedule_window(&mut self, ctx: &egui::Context) {
        let t = now();
        let configs = config_names();
        let mut close = false;
        let mut save = false;
        #[allow(deprecated)]
        let id = egui::Id::new("schedules");
        egui::Modal::new(id).show(ctx, |ui| {
            ui.set_width(760.0f32.min(ctx.content_rect().width() - 60.0));
            ui.heading("Scheduled recordings");
            ui.label(
                "Record a saved configuration (the Kiwi, bands, bit depths, format and folder) at set times. Schedules run while \
                 krec is open, or with no window at all as `krec schedule` (as a service). Use one or the other: the Kiwi \
                 takes one PC program at a time.",
            );
            ui.checkbox(&mut self.s.run_schedules, "Run schedules in this window");
            ui.add_space(4.0);
            ui.label(RichText::new(format!("Kept in {}", schedule::path().display())).weak().small());
            ui.separator();

            if self.sched.list.is_empty() {
                ui.label(RichText::new("No schedules yet.").weak());
            }
            let mut edit: Option<usize> = None;
            egui::ScrollArea::vertical().max_height(220.0).show(ui, |ui| {
                egui::Grid::new("sched_list").num_columns(6).striped(true).spacing([10.0, 6.0]).show(ui, |ui| {
                    for i in 0..self.sched.list.len() {
                        let s = &mut self.sched.list[i];
                        if ui.checkbox(&mut s.enabled, "").on_hover_text("on / off").changed() {
                            save = true;
                        }
                        let s = &self.sched.list[i];
                        ui.label(RichText::new(&s.name).strong());
                        if configs.contains(&s.config) {
                            ui.label(&s.config);
                        } else {
                            ui.colored_label(RED, format!("{} (missing)", s.config));
                        }
                        ui.label(s.describe());
                        let running = self.sched.running.as_ref().is_some_and(|r| r.0 == s.name);
                        if running {
                            ui.colored_label(GREEN, "recording now");
                        } else if !s.enabled {
                            ui.label(RichText::new("off").weak());
                        } else if let Some((a, b)) = s.active(t) {
                            if self.sched.done.has(&s.name, a) {
                                ui.label(RichText::new(format!("done until {}", fmt_dt(b, s.local))).weak());
                            } else {
                                ui.colored_label(AMBER, "due now");
                            }
                        } else if let Some((a, _)) = s.next(t) {
                            ui.label(format!("in {}", fmt_len(a - t)));
                        } else {
                            ui.label(RichText::new("finished").weak());
                        }
                        ui.horizontal(|ui| {
                            if ui.small_button("Edit").clicked() {
                                edit = Some(i);
                            }
                            if self.sched.confirm_delete == Some(i) {
                                if ui.small_button(RichText::new("Delete it").color(RED)).clicked() {
                                    self.sched.list.remove(i);
                                    self.sched.confirm_delete = None;
                                    self.sched.draft = None;
                                    save = true;
                                }
                                if ui.small_button("Keep").clicked() {
                                    self.sched.confirm_delete = None;
                                }
                            } else if ui.small_button("Delete").clicked() {
                                self.sched.confirm_delete = Some(i);
                            }
                        });
                        ui.end_row();
                        if save {
                            break;
                        }
                    }
                });
            });
            if let Some(i) = edit {
                self.sched.draft = Some(Draft::of(i, &self.sched.list[i]));
            }
            ui.add_space(4.0);
            ui.horizontal_wrapped(|ui| {
                let cfg = if configs.contains(&self.s.config) { self.s.config.clone() } else { configs.first().cloned().unwrap_or_default() };
                if ui.button("+ Contest weekend").on_hover_text("This coming Saturday 00:00 to Sunday 23:59 UTC, once").clicked() {
                    let mut d = Draft::new(false, &cfg, false);
                    let (a, b) = next_weekend(t, false);
                    (d.from, d.to) = (fmt_dt(a, false), fmt_dt(b, false));
                    d.name = format!("Weekend {}", fmt_dt(a, false).split(' ').next().unwrap_or(""));
                    self.sched.draft = Some(d);
                }
                if ui.button("+ Once").on_hover_text("From one date and time to another").clicked() {
                    self.sched.draft = Some(Draft::new(self.s.local_time, &cfg, false));
                }
                if ui.button("+ Weekly").on_hover_text("The same time on chosen days, every week").clicked() {
                    self.sched.draft = Some(Draft::new(self.s.local_time, &cfg, true));
                }
                if configs.is_empty() {
                    ui.colored_label(AMBER, "Save a configuration first (Record tab, top): a schedule records with one.");
                }
            });

            if self.sched.draft.is_some() {
                ui.separator();
                if let Some(saved) = self.draft_editor(ui, &configs, t) {
                    match saved.0 {
                        Some(i) => self.sched.list[i] = saved.1,
                        None => self.sched.list.push(saved.1),
                    }
                    self.sched.draft = None;
                    save = true;
                }
            }

            ui.separator();
            ui.horizontal(|ui| {
                if ui.button("Close").clicked() {
                    close = true;
                }
                if let Some((m, ok)) = &self.sched.msg {
                    ui.colored_label(if *ok { GREEN } else { RED }, m);
                }
            });
        });
        if save {
            self.sched_save();
        }
        if close {
            self.sched.open = false;
            self.sched.draft = None;
            self.sched.confirm_delete = None;
        }
    }

    /// The add / edit form. Returns the schedule (and which it replaces) when saved.
    fn draft_editor(&mut self, ui: &mut egui::Ui, configs: &[String], t: f64) -> Option<(Option<usize>, Schedule)> {
        let list = self.sched.list.clone();
        let d = self.sched.draft.as_mut()?;
        let mut out = None;
        let mut cancel = false;
        ui.label(RichText::new(if d.idx.is_some() { "Edit schedule" } else { "New schedule" }).strong());
        egui::Grid::new("sched_edit").num_columns(2).spacing([10.0, 8.0]).show(ui, |ui| {
            ui.label("Name");
            ui.add(egui::TextEdit::singleline(&mut d.name).desired_width(240.0).hint_text("e.g. CQ WW CW"));
            ui.end_row();

            ui.label("Configuration");
            egui::ComboBox::from_id_salt("sched_cfg").width(240.0).selected_text(if d.config.is_empty() { "(pick one)" } else { &d.config }).show_ui(ui, |ui| {
                for c in configs {
                    ui.selectable_value(&mut d.config, c.clone(), c);
                }
            });
            ui.end_row();

            ui.label("Times in");
            ui.horizontal(|ui| {
                let was = d.local;
                ui.selectable_value(&mut d.local, false, "UTC");
                ui.selectable_value(&mut d.local, true, "Local");
                if d.local != was && !d.weekly {
                    // keep the same moments: re-express the times in the new zone
                    if let (Some(a), Some(b)) = (parse_dt(&d.from, was), parse_dt(&d.to, was)) {
                        d.from = fmt_dt(a, d.local);
                        d.to = fmt_dt(b, d.local);
                    }
                }
            });
            ui.end_row();

            ui.label("Repeat");
            ui.horizontal(|ui| {
                ui.selectable_value(&mut d.weekly, false, "Once");
                ui.selectable_value(&mut d.weekly, true, "Weekly");
            });
            ui.end_row();

            if d.weekly {
                ui.label("Days");
                ui.horizontal_wrapped(|ui| {
                    for (i, w) in WEEKDAYS.iter().enumerate() {
                        ui.toggle_value(&mut d.days[i], *w);
                    }
                    ui.separator();
                    if ui.small_button("weekdays").clicked() {
                        d.days = [true, true, true, true, true, false, false];
                    }
                    if ui.small_button("weekend").clicked() {
                        d.days = [false, false, false, false, false, true, true];
                    }
                    if ui.small_button("every day").clicked() {
                        d.days = [true; 7];
                    }
                });
                ui.end_row();
                ui.label("Starts at");
                ui.add(egui::TextEdit::singleline(&mut d.at).desired_width(60.0).hint_text("HH:MM"));
                ui.end_row();
                ui.label("For");
                ui.horizontal(|ui| {
                    ui.add(egui::DragValue::new(&mut d.len_h).range(0..=168).suffix(" h"));
                    ui.add(egui::DragValue::new(&mut d.len_m).range(0..=59).suffix(" min"));
                });
                ui.end_row();
            } else {
                ui.label("From");
                ui.horizontal(|ui| {
                    ui.add(egui::TextEdit::singleline(&mut d.from).desired_width(140.0).hint_text("YYYY-MM-DD HH:MM"));
                    if ui.small_button("now").clicked() {
                        d.from = fmt_dt(t + 60.0, d.local);
                    }
                });
                ui.end_row();
                ui.label("To");
                ui.horizontal(|ui| {
                    ui.add(egui::TextEdit::singleline(&mut d.to).desired_width(140.0).hint_text("YYYY-MM-DD HH:MM"));
                    if let Some(a) = parse_dt(&d.from, d.local) {
                        for (lbl, secs) in [("+1 h", 3600.0), ("+24 h", 86400.0), ("+48 h", 172800.0)] {
                            if ui.small_button(lbl).clicked() {
                                d.to = fmt_dt(a + secs, d.local);
                            }
                        }
                    }
                    if ui.small_button("this weekend").on_hover_text("Saturday 00:00 to Sunday 23:59, in the zone chosen").clicked() {
                        let (a, b) = next_weekend(t, d.local);
                        d.from = fmt_dt(a, d.local);
                        d.to = fmt_dt(b, d.local);
                    }
                });
                ui.end_row();
            }
            ui.label("");
            ui.checkbox(&mut d.enabled, "On");
            ui.end_row();
        });

        // what it means: the next window, its length, and the disk it needs against the free space
        let built = d.build(&list);
        match &built {
            Ok(s) => {
                let w = s.active(t).or_else(|| s.next(t));
                let mut line = match w {
                    Some((a, b)) => format!("records {} → {} {} ({})", fmt_dt(a, s.local), fmt_dt(b, s.local), zone(s.local), fmt_len(b - a)),
                    None => "no time to record".into(),
                };
                let mut warn = None;
                if let (Some((a, b)), Ok((_, pr))) = (w, find(&s.config)) {
                    let p = plan(&pr.bands, &ko_plan::Limits { user_cap_bps: pr.cap_mbps * 1e6, ..Default::default() });
                    let need = p.disk_bytes_per_s(&pr.bands, pr.format == ko_wav::Format::Kiq) * (b - a);
                    line += &format!(" · needs ≈ {} on disk", super::fmt_bytes(need as u64));
                    if let Some((free, total)) = crate::recorder::disk_space(&std::path::PathBuf::from(&pr.dir)) {
                        let keep = crate::recorder::min_free_bytes(total, pr.min_free_gb, pr.min_free_pct);
                        let usable = free.saturating_sub(keep) as f64;
                        line += &format!(", {} free", super::fmt_bytes(usable as u64));
                        if need > usable {
                            warn = Some(format!(
                                "not enough disk: it will stop after about {} (when free space reaches the limit)",
                                fmt_len(usable / (need / (b - a)).max(1.0))
                            ));
                        }
                    }
                    if !p.fits() {
                        warn = Some("this configuration doesn't fit the Kiwi's links: fix it on the Record tab".into());
                    }
                }
                ui.label(line);
                if let Some(w) = warn {
                    ui.colored_label(AMBER, w);
                }
            }
            Err(e) => {
                ui.colored_label(AMBER, e);
            }
        }
        ui.horizontal(|ui| {
            if ui.add_enabled(built.is_ok(), egui::Button::new("Save schedule")).clicked() {
                out = built.ok().map(|s| (d.idx, s));
            }
            if ui.button("Cancel").clicked() {
                cancel = true;
            }
        });
        if cancel {
            self.sched.draft = None;
        }
        out
    }
}
