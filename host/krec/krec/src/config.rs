//! Saved recording configurations (the Record tab's "Configuration"), shared by the GUI and `krec record --config`:
//! JSON files in the per-user application data folder of each OS.

use ko_plan::{Band, Region, SixMetres, TenMetres};
use serde::{Deserialize, Serialize};
use std::path::PathBuf;

/// A saved recording configuration: everything the Record tab sets (not the volume or the last file played).
#[derive(Serialize, Deserialize, Clone)]
pub struct Profile {
    pub krec_config: u32,
    pub host: String,
    pub port: u16,
    pub dir: String,
    pub region: Region,
    pub ten: TenMetres,
    #[serde(default)]
    pub six: SixMetres,
    pub bands: Vec<Band>,
    pub cap_mbps: f64,
    pub split_minutes: u32,
    pub keep_standing: bool,
    #[serde(default)]
    pub min_free_gb: f64,
    #[serde(default)]
    pub min_free_pct: f64,
    #[serde(default)]
    pub format: ko_wav::Format,
}
/// Where saved configurations live: the per-user application data folder of each OS.
pub fn configs_dir() -> PathBuf {
    let env = |k: &str| std::env::var_os(k).map(PathBuf::from);
    let base = if cfg!(target_os = "windows") {
        env("APPDATA").unwrap_or_else(|| PathBuf::from("."))
    } else if cfg!(target_os = "macos") {
        env("HOME").map(|h| h.join("Library/Application Support")).unwrap_or_else(|| PathBuf::from("."))
    } else {
        env("XDG_CONFIG_HOME").or_else(|| env("HOME").map(|h| h.join(".config"))).unwrap_or_else(|| PathBuf::from("."))
    };
    base.join("krec").join("configs")
}
pub fn config_names() -> Vec<String> {
    let mut v: Vec<String> = std::fs::read_dir(configs_dir())
        .map(|d| {
            d.flatten()
                .filter_map(|e| {
                    let p = e.path();
                    (p.extension().is_some_and(|x| x == "json")).then(|| p.file_stem()?.to_str().map(String::from)).flatten()
                })
                .collect()
        })
        .unwrap_or_default();
    v.sort_by_key(|n| n.to_lowercase());
    v
}
/// A name safe as a file name on every OS.
pub fn config_file_name(name: &str) -> Option<String> {
    let n: String = name.trim().chars().filter(|c| c.is_alphanumeric() || " -_.()".contains(*c)).collect();
    let n = n.trim().trim_matches('.').to_string();
    (!n.is_empty()).then_some(n)
}
pub fn read_profile(p: &std::path::Path) -> Result<Profile, String> {
    let t = std::fs::read_to_string(p).map_err(|e| format!("{}: {e}", p.display()))?;
    let pr: Profile = serde_json::from_str(&t).map_err(|e| format!("{}: not a krec configuration ({e})", p.display()))?;
    if pr.bands.is_empty() {
        return Err(format!("{}: no bands in it", p.display()));
    }
    Ok(pr)
}
pub fn write_profile(p: &std::path::Path, pr: &Profile) -> Result<(), String> {
    if let Some(d) = p.parent() {
        std::fs::create_dir_all(d).map_err(|e| format!("{}: {e}", d.display()))?;
    }
    let t = serde_json::to_string_pretty(pr).map_err(|e| e.to_string())?;
    std::fs::write(p, t).map_err(|e| format!("{}: {e}", p.display()))
}


/// A configuration by name (one saved in the GUI) or by path (a `.json` file).
pub fn find(name_or_path: &str) -> Result<(String, Profile), String> {
    let p = PathBuf::from(name_or_path);
    if p.extension().is_some_and(|x| x == "json") || p.exists() {
        let name = p.file_stem().and_then(|s| s.to_str()).unwrap_or(name_or_path).to_string();
        return read_profile(&p).map(|pr| (name, pr));
    }
    let f = configs_dir().join(format!("{name_or_path}.json"));
    if f.exists() {
        return read_profile(&f).map(|pr| (name_or_path.to_string(), pr));
    }
    let names = config_names();
    Err(format!(
        "no configuration \"{name_or_path}\" in {} (saved: {})",
        configs_dir().display(),
        if names.is_empty() { "none".to_string() } else { names.join(", ") }
    ))
}

impl Profile {
    /// What a recording with this configuration needs (the headless commands: a KiwiSDR's limits with this
    /// configuration's ceiling; the recorder asks the kbridge for its board's before it plans, and kbridge checks).
    pub fn rec_config(&self, duration: Option<std::time::Duration>) -> crate::recorder::RecConfig {
        crate::recorder::RecConfig {
            host: self.host.trim().to_string(),
            port: self.port,
            dir: PathBuf::from(&self.dir),
            bands: self.bands.clone(),
            limits: ko_plan::Limits { user_cap_bps: self.cap_mbps * 1e6, ..ko_plan::Limits::default() },
            split_minutes: self.split_minutes,
            keep_standing: self.keep_standing,
            duration,
            live: None,
            min_free_gb: self.min_free_gb,
            min_free_pct: self.min_free_pct,
            format: self.format,
        }
    }
}
