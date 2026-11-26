//! The recordings, by day (the Play tab's browser): krec records into `<root>/YYYY/MM/DD/`, one file per band and
//! segment (a new one at UTC midnight and at every split), named `KO_YYYYMMDD_HHMMSSZ_<Hz>Hz_<band>_<bits>b_IQ.wav`.
//! Older recordings directly in `<root>` are placed on their days by their start time. Each file's header is read
//! once and cached by its size, so a recording in progress shows its growing length.

use ko_wav::IqFile;
use std::collections::HashMap;
use std::path::{Path, PathBuf};

#[derive(Clone, Debug)]
pub struct Rec {
    pub path: PathBuf,
    pub band: String,
    pub center_hz: f64,
    /// Its sample rate (S/s).
    pub fs: f64,
    /// UTC of the first sample.
    pub start: f64,
    pub dur: f64,
    pub bits: u8,
    pub gaps: u64,
    /// The file's size (bytes).
    pub bytes: u64,
}
impl Rec {
    pub fn end(&self) -> f64 {
        self.start + self.dur
    }
}

pub type Day = (i64, u32, u32);

#[derive(Default)]
pub struct Library {
    root: PathBuf,
    cache: HashMap<PathBuf, (u64, Option<Rec>)>,
}

fn num_dirs(p: &Path, digits: usize) -> Vec<(u32, PathBuf)> {
    let mut v: Vec<(u32, PathBuf)> = std::fs::read_dir(p)
        .map(|d| {
            d.flatten()
                .filter(|e| e.path().is_dir())
                .filter_map(|e| {
                    let n = e.file_name().to_string_lossy().to_string();
                    (n.len() == digits).then(|| n.parse::<u32>().ok().map(|x| (x, e.path()))).flatten()
                })
                .collect()
        })
        .unwrap_or_default();
    v.sort();
    v
}
fn wavs(p: &Path) -> Vec<PathBuf> {
    std::fs::read_dir(p)
        .map(|d| {
            d.flatten()
                .map(|e| e.path())
                .filter(|p| p.is_file() && ko_wav::is_recording(p))
                .collect()
        })
        .unwrap_or_default()
}
/// `KO_YYYYMMDD_...` -> the (UTC) day in the name.
fn day_in_name(p: &Path) -> Option<Day> {
    let n = p.file_name()?.to_str()?;
    let d = n.split('_').find(|s| s.len() == 8 && s.chars().all(|c| c.is_ascii_digit()))?;
    Some((d[0..4].parse().ok()?, d[4..6].parse().ok()?, d[6..8].parse().ok()?))
}
/// `KO_YYYYMMDD_HHMMSSZ_...` -> the start (UTC seconds) in the name.
fn start_in_name(p: &Path) -> Option<f64> {
    let day = day_in_name(p)?;
    let n = p.file_name()?.to_str()?;
    let t = n.split('_').find(|s| s.len() == 7 && s.ends_with('Z') && s[..6].chars().all(|c| c.is_ascii_digit()))?;
    let (h, m, s): (u32, u32, u32) = (t[0..2].parse().ok()?, t[2..4].parse().ok()?, t[4..6].parse().ok()?);
    Some(day_start(day) + (h * 3600 + m * 60 + s) as f64)
}

impl Library {
    pub fn new() -> Library {
        Library::default()
    }
    /// Drop the cache (files were deleted).
    pub fn forget(&mut self) {
        self.cache.clear();
    }
    fn set_root(&mut self, root: &Path) {
        if self.root != root {
            self.root = root.to_path_buf();
            self.cache.clear();
        }
    }
    fn all_files(&self, root: &Path) -> Vec<PathBuf> {
        let mut v = Vec::new();
        for (_, yp) in num_dirs(root, 4) {
            for (_, mp) in num_dirs(&yp, 2) {
                for (_, dp) in num_dirs(&mp, 2) {
                    v.extend(wavs(&dp));
                }
            }
        }
        v.extend(wavs(root));
        v
    }
    /// Every recording, newest first (headers are cached, so this is quick after the first time).
    pub fn all(&mut self, root: &Path) -> Vec<Rec> {
        self.set_root(root);
        let files = self.all_files(root);
        let mut v: Vec<Rec> = files.iter().filter_map(|f| self.rec(f)).filter(|r| r.start > 0.0).collect();
        v.sort_by(|a, b| b.start.total_cmp(&a.start).then(a.center_hz.total_cmp(&b.center_hz)));
        v
    }
    /// The days (in the chosen zone: UTC or local) that recordings start on, oldest first.
    pub fn days(&mut self, root: &Path) -> Vec<Day> {
        self.set_root(root);
        let mut v: Vec<Day> = Vec::new();
        for f in self.all_files(root) {
            let start = start_in_name(&f).or_else(|| self.rec(&f).map(|r| r.start)).filter(|t| *t > 0.0);
            if let Some(t) = start {
                v.push(crate::timefmt::date(t));
            }
        }
        v.sort();
        v.dedup();
        v
    }
    fn rec(&mut self, p: &Path) -> Option<Rec> {
        let size = std::fs::metadata(p).ok()?.len();
        if let Some((s, r)) = self.cache.get(p) {
            if *s == size {
                return r.clone();
            }
        }
        let r = IqFile::open(p).ok().map(|w| {
            let m = w.meta();
            Rec {
                path: p.to_path_buf(),
                band: if m.band.is_empty() { "I/Q".into() } else { m.band.clone() },
                center_hz: m.center_hz,
                fs: m.sample_rate,
                start: m.start_utc,
                dur: w.duration_s(),
                bits: m.bits_received,
                gaps: m.gap_samples,
                bytes: size,
            }
        });
        self.cache.insert(p.to_path_buf(), (size, r.clone()));
        r
    }
    /// A day's recordings (a day of the chosen zone: from the UTC day folders it overlaps, and older recordings
    /// directly in the root), by band frequency then time.
    pub fn day(&mut self, root: &Path, day: Day) -> Vec<Rec> {
        self.set_root(root);
        let (t0, t1) = day_span(day);
        let mut files = Vec::new();
        let mut t = t0 - 86400.0;
        while t < t1 + 86400.0 {
            let (y, m, d, ..) = ko_wav::civil(t);
            files.extend(wavs(&root.join(format!("{y:04}")).join(format!("{m:02}")).join(format!("{d:02}"))));
            t += 86400.0;
        }
        files.extend(wavs(root));
        files.sort();
        files.dedup();
        let mut v: Vec<Rec> = files.iter().filter_map(|f| self.rec(f)).filter(|r| r.start > 0.0 && r.end() > t0 && r.start < t1).collect();
        v.sort_by(|a, b| a.center_hz.total_cmp(&b.center_hz).then(a.start.total_cmp(&b.start)));
        v
    }
}

/// A day of the chosen zone as UTC seconds [start, end): 23 or 25 hours across a daylight-saving change.
pub fn day_span(day: Day) -> (f64, f64) {
    let t0 = crate::timefmt::day_start(day);
    let next = crate::timefmt::date(t0 + 30.0 * 3600.0);
    (t0, crate::timefmt::day_start(next))
}

/// Midnight UTC (Unix seconds) of a day.
pub fn day_start(day: Day) -> f64 {
    let (y, m, d) = day;
    let y2 = if m <= 2 { y - 1 } else { y };
    let era = y2.div_euclid(400);
    let yoe = y2 - era * 400;
    let mp = if m > 2 { m - 3 } else { m + 9 } as i64;
    let doy = (153 * mp + 2) / 5 + d as i64 - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    ((era * 146_097 + doe - 719_468) * 86400) as f64
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn days_and_names() {
        assert_eq!(day_in_name(Path::new("KO_20261129_081530Z_14175000Hz_20m_12b_IQ.wav")), Some((2026, 11, 29)));
        assert_eq!(start_in_name(Path::new("KO_20261129_081530Z_14175000Hz_20m_12b_IQ.wav")), Some(1_795_940_130.0));
        assert_eq!(day_start((2026, 11, 29)), 1_795_910_400.0);
        assert_eq!(ko_wav::civil(day_start((2026, 11, 29))), (2026, 11, 29, 0, 0, 0, 0));
    }
}
