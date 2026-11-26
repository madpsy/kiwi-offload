//! Times as the user wants them: UTC, or this computer's local time (its time zone, daylight saving included). One
//! switch for the whole app (the top bar); recordings always carry UTC.

use chrono::{Local, Offset, TimeZone};
use std::sync::atomic::{AtomicBool, Ordering};

static LOCAL: AtomicBool = AtomicBool::new(false);

pub fn set_local(on: bool) {
    LOCAL.store(on, Ordering::Relaxed);
}
pub fn local() -> bool {
    LOCAL.load(Ordering::Relaxed)
}

/// Seconds to add to UTC at instant `t` for the chosen zone.
pub fn offset(t: f64) -> i64 {
    if !local() {
        return 0;
    }
    Local.timestamp_opt(t.floor() as i64, 0).single().map_or(0, |d| d.offset().fix().local_minus_utc() as i64)
}
/// "UTC", or "UTC+1", "UTC-5", "UTC+5:30".
pub fn zone(t: f64) -> String {
    if !local() {
        return "UTC".into();
    }
    let o = offset(t);
    let (h, m) = (o.abs() / 3600, o.abs() % 3600 / 60);
    let sign = if o < 0 { '-' } else { '+' };
    if m == 0 {
        format!("UTC{sign}{h}")
    } else {
        format!("UTC{sign}{h}:{m:02}")
    }
}
/// (year, month, day, hour, minute, second, ms) in the chosen zone.
pub fn civil(t: f64) -> (i64, u32, u32, u32, u32, u32, u32) {
    ko_wav::civil(t + offset(t) as f64)
}
pub fn hms(t: f64) -> String {
    let (_, _, _, h, m, s, _) = civil(t);
    format!("{h:02}:{m:02}:{s:02}")
}
pub fn hm(t: f64) -> String {
    let (_, _, _, h, m, _, _) = civil(t);
    format!("{h:02}:{m:02}")
}
/// "2026-11-29 08:15:30.250 UTC" (or the local time and its offset).
pub fn datetime(t: f64) -> String {
    let (y, mo, d, h, mi, s, ms) = civil(t);
    format!("{y:04}-{mo:02}-{d:02} {h:02}:{mi:02}:{s:02}.{ms:03} {}", zone(t))
}
/// The chosen zone's date of instant `t`.
pub fn date(t: f64) -> (i64, u32, u32) {
    let (y, m, d, ..) = civil(t);
    (y, m, d)
}
/// The instant (UTC seconds) a day of the chosen zone starts.
pub fn day_start(day: (i64, u32, u32)) -> f64 {
    let midnight_utc = crate::library::day_start(day);
    if !local() {
        return midnight_utc;
    }
    // local midnight = UTC midnight less the offset in force then (checked twice across a change)
    let t = midnight_utc - offset(midnight_utc) as f64;
    midnight_utc - offset(t) as f64
}
/// "14:05", "14:05:30", "1405", "140530" -> seconds into the day.
pub fn parse_time(s: &str) -> Option<f64> {
    let digits: String = s.trim().chars().filter(|c| c.is_ascii_digit()).collect();
    let parts: Vec<u32> = if s.contains(':') {
        s.trim().split(':').map(|p| p.trim().parse().ok()).collect::<Option<Vec<u32>>>()?
    } else if digits.len() == 4 || digits.len() == 6 {
        digits.as_bytes().chunks(2).map(|c| std::str::from_utf8(c).ok()?.parse().ok()).collect::<Option<Vec<u32>>>()?
    } else {
        return None;
    };
    let (h, m, sec) = match parts.as_slice() {
        [h, m] => (*h, *m, 0),
        [h, m, s] => (*h, *m, *s),
        _ => return None,
    };
    (h < 24 && m < 60 && sec < 60).then(|| (h * 3600 + m * 60 + sec) as f64)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn utc_and_parsing() {
        set_local(false);
        assert_eq!(datetime(1_795_940_130.25), "2026-11-29 08:15:30.250 UTC");
        assert_eq!(day_start((2026, 11, 29)), 1_795_910_400.0);
        assert_eq!(parse_time("14:05"), Some(50700.0));
        assert_eq!(parse_time("140530"), Some(50730.0));
        assert_eq!(parse_time("25:00"), None);
    }
}
