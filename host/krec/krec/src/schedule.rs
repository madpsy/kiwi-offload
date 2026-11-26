//! Scheduled recordings: a saved configuration (the Kiwi, bands, bit depths, format, folder), recorded at set times:
//! once (from - to) or weekly (weekdays, a start time and a length), in UTC or this computer's local time. The GUI
//! runs them while it is open; `krec schedule` runs them headless (as a service), from the same file.

use chrono::{Datelike, Local, NaiveDate, NaiveDateTime, NaiveTime, TimeZone, Timelike, Utc, Weekday};
use serde::{Deserialize, Serialize};
use std::path::PathBuf;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum When {
    /// From `start` to `end` (UTC seconds).
    Once { start: f64, end: f64 },
    /// On the days ticked (Monday first), from `start_min` minutes past midnight for `len_min` minutes.
    Weekly { days: [bool; 7], start_min: u32, len_min: u32 },
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Schedule {
    pub name: String,
    pub enabled: bool,
    /// The saved configuration it records with.
    pub config: String,
    pub when: When,
    /// Times are in this computer's time zone (else UTC).
    pub local: bool,
}

const DAY: f64 = 86400.0;
pub const WEEKDAYS: [&str; 7] = ["Mon", "Tue", "Wed", "Thu", "Fri", "Sat", "Sun"];

/// Midnight of a calendar day, in UTC or local time, as UTC seconds.
fn midnight(date: NaiveDate, local: bool) -> Option<f64> {
    let naive = date.and_time(NaiveTime::MIN);
    let t = if local {
        Local.from_local_datetime(&naive).earliest()?.timestamp()
    } else {
        Utc.from_utc_datetime(&naive).timestamp()
    };
    Some(t as f64)
}
fn date_of(t: f64, local: bool) -> NaiveDate {
    let secs = t.floor() as i64;
    if local {
        Local.timestamp_opt(secs, 0).single().map_or_else(|| Utc.timestamp_opt(secs, 0).unwrap().date_naive(), |d| d.date_naive())
    } else {
        Utc.timestamp_opt(secs, 0).unwrap().date_naive()
    }
}

impl Schedule {
    /// The window (start, end) running at `now`, if one is.
    pub fn active(&self, now: f64) -> Option<(f64, f64)> {
        if !self.enabled {
            return None;
        }
        self.windows_around(now).into_iter().find(|&(a, b)| a <= now && now < b)
    }
    /// The next window starting after `now` (the one running now is not it).
    pub fn next(&self, now: f64) -> Option<(f64, f64)> {
        if !self.enabled {
            return None;
        }
        self.windows_around(now).into_iter().filter(|&(a, _)| a > now).min_by(|x, y| x.0.total_cmp(&y.0))
    }
    /// Windows from yesterday to a week ahead (weekly), or the one window (once).
    fn windows_around(&self, now: f64) -> Vec<(f64, f64)> {
        match &self.when {
            When::Once { start, end } => {
                if end > start {
                    vec![(*start, *end)]
                } else {
                    vec![]
                }
            }
            When::Weekly { days, start_min, len_min } => {
                let mut v = Vec::new();
                if *len_min == 0 {
                    return v;
                }
                let today = date_of(now, self.local);
                for k in -8i64..=8 {
                    let d = today + chrono::Duration::days(k);
                    if !days[d.weekday().num_days_from_monday() as usize] {
                        continue;
                    }
                    if let Some(m) = midnight(d, self.local) {
                        let a = m + *start_min as f64 * 60.0;
                        v.push((a, a + *len_min as f64 * 60.0));
                    }
                }
                v
            }
        }
    }
    /// "Sat, Sun 00:00 for 48 h (UTC)", "2026-12-05 00:00 → 2026-12-06 23:59 (UTC)".
    pub fn describe(&self) -> String {
        let zone = if self.local { "local" } else { "UTC" };
        match &self.when {
            When::Once { start, end } => format!("{} → {} ({zone})", fmt_dt(*start, self.local), fmt_dt(*end, self.local)),
            When::Weekly { days, start_min, len_min } => {
                let ds: Vec<&str> = (0..7).filter(|&i| days[i]).map(|i| WEEKDAYS[i]).collect();
                let dtext = if ds.len() == 7 { "every day".to_string() } else if ds.is_empty() { "no day".to_string() } else { ds.join(", ") };
                format!("{dtext} {:02}:{:02} for {} ({zone})", start_min / 60, start_min % 60, fmt_len(*len_min as f64 * 60.0))
            }
        }
    }
}

/// "2026-12-05 00:00" in UTC or local time.
pub fn fmt_dt(t: f64, local: bool) -> String {
    let secs = t.floor() as i64;
    let (d, h, m) = if local {
        let x = Local.timestamp_opt(secs, 0).single().unwrap_or_else(|| Local.timestamp_opt(0, 0).unwrap());
        (x.date_naive(), x.hour(), x.minute())
    } else {
        let x = Utc.timestamp_opt(secs, 0).unwrap();
        (x.date_naive(), x.hour(), x.minute())
    };
    format!("{} {h:02}:{m:02}", d.format("%Y-%m-%d"))
}
/// "2026-12-05 00:00" (or "2026-12-05T00:00", or with seconds) in UTC or local time -> UTC seconds.
pub fn parse_dt(s: &str, local: bool) -> Option<f64> {
    let s = s.trim().replace('T', " ");
    let n = NaiveDateTime::parse_from_str(&s, "%Y-%m-%d %H:%M").or_else(|_| NaiveDateTime::parse_from_str(&s, "%Y-%m-%d %H:%M:%S")).ok()?;
    let t = if local { Local.from_local_datetime(&n).earliest()?.timestamp() } else { Utc.from_utc_datetime(&n).timestamp() };
    Some(t as f64)
}
/// "2 d 4 h", "3 h 05 m", "12 m", "45 s".
pub fn fmt_len(s: f64) -> String {
    let s = s.max(0.0);
    if s >= 2.0 * DAY {
        format!("{} d {} h", (s / DAY) as u64, (s % DAY / 3600.0) as u64)
    } else if s >= 3600.0 {
        format!("{} h {:02} m", (s / 3600.0) as u64, (s % 3600.0 / 60.0) as u64)
    } else if s >= 60.0 {
        format!("{} m", (s / 60.0).round() as u64)
    } else {
        format!("{} s", s.round() as u64)
    }
}

/// This coming weekend (Sat 00:00 to Sun 23:59, the zone's): the usual contest weekend.
pub fn next_weekend(now: f64, local: bool) -> (f64, f64) {
    let mut d = date_of(now, local);
    while d.weekday() != Weekday::Sat {
        d += chrono::Duration::days(1);
    }
    let a = midnight(d, local).unwrap_or(now);
    let b = midnight(d + chrono::Duration::days(2), local).unwrap_or(a + 2.0 * DAY) - 60.0;
    if b <= now {
        // (it is Sunday evening already: the next one)
        return next_weekend(now + 2.0 * DAY, local);
    }
    (a, b)
}

/// The schedules file, beside the saved configurations (the GUI writes it, `krec schedule` reads it).
pub fn path() -> PathBuf {
    crate::config::configs_dir().parent().map(|p| p.join("schedules.json")).unwrap_or_else(|| PathBuf::from("schedules.json"))
}
pub fn load() -> Vec<Schedule> {
    std::fs::read_to_string(path()).ok().and_then(|t| serde_json::from_str(&t).ok()).unwrap_or_default()
}
pub fn save(v: &[Schedule]) -> Result<(), String> {
    let p = path();
    if let Some(d) = p.parent() {
        std::fs::create_dir_all(d).map_err(|e| e.to_string())?;
    }
    let t = serde_json::to_string_pretty(v).map_err(|e| e.to_string())?;
    let tmp = p.with_extension("json.tmp");
    std::fs::write(&tmp, t).map_err(|e| e.to_string())?;
    std::fs::rename(&tmp, &p).map_err(|e| e.to_string())
}

/// What runs now (the first enabled schedule with a window open), and what runs next.
pub fn now_and_next(v: &[Schedule], now: f64) -> (Option<(usize, (f64, f64))>, Option<(usize, (f64, f64))>) {
    let act = v.iter().enumerate().find_map(|(i, s)| s.active(now).map(|w| (i, w)));
    let nxt = v.iter().enumerate().filter_map(|(i, s)| s.next(now).map(|w| (i, w))).min_by(|a, b| a.1 .0.total_cmp(&b.1 .0));
    (act, nxt)
}

/// The schedules a window has been started for (by name and window start): one recording per window. A recording
/// that ends early (stopped, the disk full, a plan the Kiwi refuses) is not started again until the next window.
#[derive(Default)]
pub struct Done(Vec<(String, f64)>);
impl Done {
    pub fn has(&self, name: &str, start: f64) -> bool {
        self.0.iter().any(|(n, a)| n == name && *a == start)
    }
    pub fn add(&mut self, name: &str, start: f64) {
        if !self.has(name, start) {
            self.0.push((name.to_string(), start));
        }
        // (old windows are forgotten after a fortnight)
        let now = now();
        self.0.retain(|(_, a)| now - a < 14.0 * DAY);
    }
}
pub fn now() -> f64 {
    std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0.0, |d| d.as_secs_f64())
}

/// The schedule due to start now: enabled, its window open, not started for this window yet.
pub fn due<'a>(v: &'a [Schedule], done: &Done, now: f64) -> Option<(&'a Schedule, (f64, f64))> {
    v.iter().find_map(|s| s.active(now).filter(|w| !done.has(&s.name, w.0)).map(|w| (s, w)))
}

/// `krec schedule`: run the schedules saved in the GUI, headless, until stopped (Ctrl-C, SIGTERM, SIGHUP). The file
/// is read again whenever it changes, so schedules added or changed in the GUI take effect without a restart.
/// `--list` prints them with their next times and exits.
pub fn run_headless(list: bool) -> i32 {
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::Arc;
    use std::time::{Duration, Instant};
    let mut v = load();
    let local_txt = |s: &Schedule| if s.local { "local" } else { "UTC" };
    if list {
        println!("schedules ({}):", path().display());
        if v.is_empty() {
            println!("  none (add them on the GUI's Record tab: Schedule…)");
        }
        let t = now();
        for s in &v {
            let state = if !s.enabled {
                "off".to_string()
            } else if let Some((_, b)) = s.active(t) {
                format!("now, until {} {}", fmt_dt(b, s.local), local_txt(s))
            } else if let Some((a, _)) = s.next(t) {
                format!("next {} {} (in {})", fmt_dt(a, s.local), local_txt(s), fmt_len(a - t))
            } else {
                "finished".to_string()
            };
            println!("  {:<20} \"{}\"  {}  [{state}]", s.name, s.config, s.describe());
        }
        return 0;
    }
    let signalled = Arc::new(AtomicBool::new(false));
    let sg = signalled.clone();
    let _ = ctrlc::set_handler(move || {
        if sg.swap(true, Ordering::SeqCst) {
            eprintln!("krec: quitting now");
            std::process::exit(130);
        }
        eprintln!("krec: stopping (closing the files; again to quit at once)");
    });
    let mtime = || std::fs::metadata(path()).and_then(|m| m.modified()).ok();
    let mut seen = mtime();
    let mut done = Done::default();
    let mut rec: Option<(crate::recorder::Recorder, String, (f64, f64))> = None;
    let mut t_check = Instant::now() - Duration::from_secs(60);
    let mut t_print = Instant::now();
    let mut idle_said = String::new();
    eprintln!("krec: running {} schedule(s) from {}", v.len(), path().display());
    loop {
        std::thread::sleep(Duration::from_millis(200));
        if signalled.load(Ordering::SeqCst) {
            if let Some((r, n, _)) = rec.as_mut() {
                eprintln!("krec: stopping \"{n}\"");
                r.stop();
                r.join();
            }
            return 0;
        }
        if t_check.elapsed() < Duration::from_secs(1) {
            continue;
        }
        t_check = Instant::now();
        let m = mtime();
        if m != seen {
            seen = m;
            v = load();
            eprintln!("krec: schedules changed: {} now", v.len());
        }
        let t = now();
        // a recording running: it ends by itself at its window's end (its duration); stop it early if its schedule
        // was turned off, deleted or moved
        if let Some((r, name, w)) = rec.as_mut() {
            if r.finished() {
                r.join();
                let st = r.status.lock().unwrap();
                eprintln!("krec: \"{name}\" ended: {}", st.message);
                drop(st);
                rec = None;
                idle_said.clear();
            } else {
                let still = v.iter().any(|s| s.name == *name && s.active(t) == Some(*w));
                if !still {
                    eprintln!("krec: \"{name}\" was turned off or changed: stopping");
                    r.stop();
                } else if t_print.elapsed() >= Duration::from_secs(10) {
                    t_print = Instant::now();
                    let st = r.status.lock().unwrap();
                    let line: Vec<String> = st.bands.iter().map(|b| format!("{} {:.2}%", b.name.replace(' ', ""), b.loss_pct)).collect();
                    eprintln!("[{name} {:?}] {:.1} Mbit/s, lost {}, {} left | {}", st.phase, st.mbps, st.lost, fmt_len(w.1 - t), line.join(" "));
                }
                continue;
            }
        }
        if let Some((s, w)) = due(&v, &done, t) {
            done.add(&s.name, w.0);
            match crate::config::find(&s.config) {
                Ok((_, pr)) => {
                    let secs = (w.1 - t).max(1.0);
                    eprintln!(
                        "krec: \"{}\" starts: configuration \"{}\" ({}:{}, {:?} into {}) until {} {} ({})",
                        s.name,
                        s.config,
                        pr.host,
                        pr.port,
                        pr.format,
                        pr.dir,
                        fmt_dt(w.1, s.local),
                        local_txt(s),
                        fmt_len(secs)
                    );
                    let r = crate::recorder::Recorder::start(pr.rec_config(Some(Duration::from_secs_f64(secs))));
                    rec = Some((r, s.name.clone(), w));
                    t_print = Instant::now();
                }
                Err(e) => eprintln!("krec: \"{}\" can't start: {e}", s.name),
            }
        } else {
            let (_, nx) = now_and_next(&v, t);
            let said = match nx {
                Some((i, (a, _))) => format!("next: \"{}\" at {} {}", v[i].name, fmt_dt(a, v[i].local), local_txt(&v[i])),
                None => "nothing scheduled".to_string(),
            };
            if said != idle_said {
                eprintln!("krec: {said}");
                idle_said = said;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn once_and_weekly_windows() {
        let t0 = parse_dt("2026-12-05 00:00", false).unwrap(); // a Saturday
        let s = Schedule { name: "x".into(), enabled: true, config: "c".into(), when: When::Once { start: t0, end: t0 + 3600.0 }, local: false };
        assert_eq!(s.active(t0 + 10.0), Some((t0, t0 + 3600.0)));
        assert_eq!(s.active(t0 + 3600.0), None);
        assert_eq!(s.next(t0 - 5.0), Some((t0, t0 + 3600.0)));
        // weekly: Saturday and Sunday 00:00 for 24 h
        let mut days = [false; 7];
        days[5] = true;
        days[6] = true;
        let w = Schedule { name: "w".into(), enabled: true, config: "c".into(), when: When::Weekly { days, start_min: 0, len_min: 1440 }, local: false };
        assert_eq!(w.active(t0 + 7200.0), Some((t0, t0 + DAY)));
        assert_eq!(w.active(t0 + DAY + 5.0), Some((t0 + DAY, t0 + 2.0 * DAY))); // Sunday
        assert_eq!(w.active(t0 + 2.0 * DAY + 5.0), None); // Monday
        assert_eq!(w.next(t0 + 2.0 * DAY + 5.0).unwrap().0, t0 + 7.0 * DAY); // next Saturday
        let (a, b) = next_weekend(t0 - 3.0 * DAY, false); // Wednesday -> Sat 00:00 .. Sun 23:59
        assert_eq!((a, b), (t0, t0 + 2.0 * DAY - 60.0));
        assert_eq!(fmt_dt(t0, false), "2026-12-05 00:00");
        assert!(w.describe().starts_with("Sat, Sun 00:00 for"));
    }
}
