//! The recording engine (one thread for the network, one for the disk), shared by the GUI and `krec record`.
//!
//! On start: connect, drop kbridge's standing host slices (as the HPSDR bridge does; optional), ask for time frames,
//! then ask for every band in the planner's order (DDCs 0-3 first, then ascending R) on its planned link and bit depth.
//! Each band's samples go to its own WAV file from its DDC's marker on (the first 64 samples, filter start-up, are
//! left out). A sample index that jumps (FPGA drops, lost datagrams) is zero-filled so time stays exact. A marker
//! (the slice retuned, resized or moved) starts a new file; so does the optional split every N minutes.

use ko_plan::{plan, Band, Limits};
use ko_proto::{sample_rate, Client, Event, Marker, Request, Route, SliceStatus, TimeMap, TimeSource, TIME_SLICE};
use ko_wav::{Meta, WavWriter};
use std::collections::HashMap;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{mpsc, Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

const SKIP: u64 = 64; // filter start-up after a DDC's release
const BATCH: usize = 16384; // samples per disk write

#[derive(Clone, Debug)]
pub struct RecConfig {
    pub host: String,
    pub port: u16,
    pub dir: PathBuf,
    pub bands: Vec<Band>,
    pub limits: Limits,
    /// Start a new file every N minutes (0: one file per band).
    pub split_minutes: u32,
    /// Leave kbridge's standing `[host] slices` alone (they then take DDCs and link budget).
    pub keep_standing: bool,
    /// Stop by itself after this long (the CLI's --secs).
    pub duration: Option<Duration>,
    /// The Live tab's tap: the selected band's samples go there.
    pub live: Option<crate::live::LiveTap>,
    /// Stop recording when the disk's free space falls below this many GB (0: no limit) ...
    pub min_free_gb: f64,
    /// ... or below this percentage of the disk (0: no limit).
    pub min_free_pct: f64,
    /// How recordings are stored.
    pub format: ko_wav::Format,
}

/// Free space (available to this user) and the size of the disk holding `dir` (its nearest existing folder).
pub fn disk_space(dir: &std::path::Path) -> Option<(u64, u64)> {
    let mut p = dir.to_path_buf();
    while !p.exists() {
        if !p.pop() {
            return None;
        }
    }
    Some((fs4::available_space(&p).ok()?, fs4::total_space(&p).ok()?))
}
/// The free-space limit in bytes for a disk of `total` bytes (the stricter of the two; 0: none).
pub fn min_free_bytes(total: u64, min_gb: f64, min_pct: f64) -> u64 {
    let a = if min_gb > 0.0 { (min_gb * 1e9) as u64 } else { 0 };
    let b = if min_pct > 0.0 { (total as f64 * min_pct / 100.0) as u64 } else { 0 };
    a.max(b)
}
/// Why recording must stop (or not start) for disk space, if it must.
pub fn disk_low(cfg: &RecConfig) -> Option<String> {
    let (free, total) = disk_space(&cfg.dir)?;
    let limit = min_free_bytes(total, cfg.min_free_gb, cfg.min_free_pct);
    (limit > 0 && free < limit).then(|| {
        format!("only {:.2} GB free on the recording disk, the limit is {:.2} GB", free as f64 / 1e9, limit as f64 / 1e9)
    })
}

#[derive(Clone, Debug, Default, PartialEq)]
pub enum BandState {
    #[default]
    Waiting,
    Requested,
    Recording,
    Refused(String),
    Stopped(String),
}

#[derive(Clone, Debug, Default)]
pub struct BandStatus {
    pub name: String,
    pub state: BandState,
    pub ddc: Option<u8>,
    pub r: u32,
    pub fs: f64,
    pub lanes: bool,
    pub bits: u8,
    pub center_hz: f64,
    /// Signal level (RMS dBFS) and peak over the last half second.
    pub level_db: f32,
    pub peak_db: f32,
    pub seconds: f64,
    pub bytes: u64,
    pub gap_samples: u64,
    /// Samples missing in the last half second (FPGA drops or lost datagrams), as a percentage.
    pub loss_pct: f32,
    /// Samples missing / expected since the band started.
    pub lost_samples: u64,
    pub expected_samples: u64,
    pub file: Option<PathBuf>,
    pub files: u32,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Phase {
    #[default]
    Idle,
    Connecting,
    /// Lost the Kiwi: waiting to try again (the files so far are closed).
    Reconnecting,
    Recording,
    Stopping,
    Done,
    Failed,
}

#[derive(Clone, Debug, Default)]
pub struct RecStatus {
    pub phase: Phase,
    pub message: String,
    pub time_source: String,
    pub adc_hz: f64,
    pub bands: Vec<BandStatus>,
    /// Measured stream from the Kiwi.
    pub mbps: f64,
    pub lost: u64,
    /// Datagram losses per second over the last half second.
    pub lost_per_s: f64,
    pub datagrams: u64,
    pub resyncs: u64,
    pub started: Option<f64>,
    pub log: Vec<String>,
    /// What the kbridge last said about itself (refreshed every 5 s while recording).
    pub info: Option<ko_proto::KiwiInfo>,
    /// The PC's clock minus the Kiwi's at the last info (s; the network's delay included).
    pub pc_clock_offset: Option<f64>,
    /// When the Kiwi was lost, and when it came back (None: not yet), UTC.
    pub outages: Vec<(f64, Option<f64>)>,
}
impl RecStatus {
    fn log(&mut self, s: impl Into<String>) {
        let s = s.into();
        eprintln!("krec: {s}");
        self.log.push(s);
        if self.log.len() > 200 {
            self.log.remove(0);
        }
    }
}

pub struct Recorder {
    stop: Arc<AtomicBool>,
    pub status: Arc<Mutex<RecStatus>>,
    handle: Option<JoinHandle<()>>,
}

impl Recorder {
    pub fn start(cfg: RecConfig) -> Recorder {
        let stop = Arc::new(AtomicBool::new(false));
        let status = Arc::new(Mutex::new(RecStatus { phase: Phase::Connecting, ..Default::default() }));
        let (s2, st2) = (stop.clone(), status.clone());
        let handle = std::thread::Builder::new()
            .name("krec net".into())
            .spawn(move || {
                if let Err(e) = run(&cfg, &s2, &st2) {
                    let mut st = st2.lock().unwrap();
                    st.phase = Phase::Failed;
                    st.message = e.clone();
                    st.log(format!("failed: {e}"));
                }
            })
            .expect("spawn");
        Recorder { stop, status, handle: Some(handle) }
    }
    pub fn stop(&self) {
        self.stop.store(true, Ordering::Relaxed);
    }
    pub fn finished(&self) -> bool {
        self.handle.as_ref().is_none_or(|h| h.is_finished())
    }
    pub fn join(&mut self) {
        if let Some(h) = self.handle.take() {
            let _ = h.join();
        }
    }
}
impl Drop for Recorder {
    fn drop(&mut self) {
        self.stop();
        self.join();
    }
}

fn now_utc() -> f64 {
    SystemTime::now().duration_since(UNIX_EPOCH).map_or(0.0, |d| d.as_secs_f64())
}

enum WMsg {
    Open(usize, Meta),
    /// Samples (WAV).
    Data(usize, Vec<[i16; 2]>),
    /// Groups as received (KIQ).
    Groups(usize, Vec<[u32; 16]>),
    Gap(usize, u64),
    Close(usize, f64),
}

/// An open recording, either format.
enum Out {
    Wav(WavWriter),
    Kiq(ko_wav::KiqWriter),
}
impl Out {
    fn path(&self) -> &std::path::Path {
        match self {
            Out::Wav(w) => w.path(),
            Out::Kiq(w) => w.path(),
        }
    }
    fn bytes(&self) -> u64 {
        match self {
            Out::Wav(w) => w.bytes(),
            Out::Kiq(w) => w.bytes(),
        }
    }
    fn frames(&self) -> u64 {
        match self {
            Out::Wav(w) => w.frames(),
            Out::Kiq(w) => w.frames(),
        }
    }
    fn meta(&self) -> &Meta {
        match self {
            Out::Wav(w) => &w.meta,
            Out::Kiq(w) => &w.meta,
        }
    }
    fn gap(&mut self, n: u64) -> std::io::Result<()> {
        match self {
            Out::Wav(w) => w.gap(n),
            Out::Kiq(w) => w.gap(n),
        }
    }
    fn finish(self, stop: f64) -> std::io::Result<PathBuf> {
        match self {
            Out::Wav(w) => w.finish(stop),
            Out::Kiq(w) => w.finish(stop),
        }
    }
}

/// The disk thread: owns the open files, reports sizes and paths into the status.
fn writer_thread(dir: PathBuf, format: ko_wav::Format, rx: mpsc::Receiver<WMsg>, status: Arc<Mutex<RecStatus>>) {
    let mut files: HashMap<usize, Out> = HashMap::new();
    let report = |status: &Arc<Mutex<RecStatus>>, k: usize, w: &Out| {
        let mut st = status.lock().unwrap();
        if let Some(b) = st.bands.get_mut(k) {
            b.bytes = w.bytes();
            b.seconds = w.frames() as f64 / w.meta().sample_rate.max(1.0);
            b.gap_samples = w.meta().gap_samples;
        }
    };
    let fail = |status: &Arc<Mutex<RecStatus>>, k: usize, e: std::io::Error| {
        let mut st = status.lock().unwrap();
        let name = st.bands.get(k).map(|b| b.name.clone()).unwrap_or_default();
        st.log(format!("{name}: disk error: {e}"));
        if let Some(b) = st.bands.get_mut(k) {
            b.state = BandState::Stopped(format!("disk error: {e}"));
        }
    };
    let mut t_report = Instant::now();
    for m in rx {
        match m {
            WMsg::Open(k, meta) => {
                let d = ko_wav::dated_dir(&dir, meta.start_utc);
                let r = std::fs::create_dir_all(&d).and_then(|_| match format {
                    ko_wav::Format::Wav => WavWriter::create(&d, meta).map(Out::Wav),
                    ko_wav::Format::Kiq => ko_wav::KiqWriter::create(&d, meta).map(Out::Kiq),
                });
                match r {
                    Ok(w) => {
                        let mut st = status.lock().unwrap();
                        let p = w.path().to_path_buf();
                        if let Some(b) = st.bands.get_mut(k) {
                            b.file = Some(p.clone());
                            b.files += 1;
                        }
                        st.log(format!("recording {}", p.display()));
                        drop(st);
                        files.insert(k, w);
                    }
                    Err(e) => fail(&status, k, e),
                }
            }
            WMsg::Data(k, d) => {
                if let Some(Out::Wav(w)) = files.get_mut(&k) {
                    if let Err(e) = w.write(&d) {
                        files.remove(&k);
                        fail(&status, k, e);
                    }
                }
            }
            WMsg::Groups(k, g) => {
                if let Some(Out::Kiq(w)) = files.get_mut(&k) {
                    if let Err(e) = w.write_groups(&g) {
                        files.remove(&k);
                        fail(&status, k, e);
                    }
                }
            }
            WMsg::Gap(k, n) => {
                if let Some(w) = files.get_mut(&k) {
                    if let Err(e) = w.gap(n) {
                        files.remove(&k);
                        fail(&status, k, e);
                    }
                }
            }
            WMsg::Close(k, stop_utc) => {
                if let Some(w) = files.remove(&k) {
                    report(&status, k, &w);
                    match w.finish(stop_utc) {
                        Ok(p) => status.lock().unwrap().log(format!("closed {}", p.display())),
                        Err(e) => fail(&status, k, e),
                    }
                }
            }
        }
        if t_report.elapsed() >= Duration::from_millis(500) {
            t_report = Instant::now();
            for (&k, w) in &files {
                report(&status, k, w);
            }
        }
    }
    for (_, w) in files {
        let _ = w.finish(now_utc());
    }
}

/// A band's open segment (file).
struct Seg {
    next: u64,
    buf: Vec<[i16; 2]>,
    /// Groups waiting to be written (KIQ).
    gbuf: Vec<[u32; 16]>,
    t_open: Instant,
    /// The UTC day it started on (a new file starts at midnight, so each day's folder holds that day).
    day: i64,
}
fn utc_day(t: f64) -> i64 {
    (t / 86400.0).floor() as i64
}

struct Level {
    sum: f64,
    n: u64,
    peak: i32,
    /// Samples missing (index jumps) in this interval.
    gaps: u64,
}

fn run(cfg: &RecConfig, stop: &AtomicBool, status: &Arc<Mutex<RecStatus>>) -> Result<(), String> {
    // the board's own figures (its ADC clock and R limits set each band's R and the width asked for; its links what
    // fits), asked of its kbridge now: the GUI's last probe may be stale, the headless commands start from a
    // KiwiSDR's. Unreachable: those, and the sessions below keep trying
    let probed;
    let cfg = match ko_proto::probe(&cfg.host, cfg.port, Duration::from_secs(3)) {
        Ok(i) => {
            let lim = Limits::from_info(&i, cfg.limits.user_cap_bps);
            let b = lim.board;
            status.lock().unwrap().log(format!(
                "{}:{} is a {}: ADC {:.4} MHz, R up to {} on DDCs 0–{} and {} on the rest, {} DDCs, {:.0} Mbit/s in all",
                cfg.host,
                cfg.port,
                b.name(),
                b.adc_hz / 1e6,
                b.narrow_max_r,
                lim.narrow_ddcs.saturating_sub(1),
                b.max_r,
                lim.ddcs,
                lim.total_bps / 1e6
            ));
            probed = RecConfig { limits: lim, ..cfg.clone() };
            &probed
        }
        Err(_) => cfg,
    };
    let p = plan(&cfg.bands, &cfg.limits);
    if !p.fits() {
        return Err(p
            .problems
            .iter()
            .filter_map(|x| if let ko_plan::Problem::Refused(s) = x { Some(s.clone()) } else { None })
            .collect::<Vec<_>>()
            .join("; "));
    }
    let records = p.slices.iter().any(|s| cfg.bands[s.band].record);
    if records {
        std::fs::create_dir_all(&cfg.dir).map_err(|e| format!("{}: {e}", cfg.dir.display()))?;
        if let Some(why) = disk_low(cfg) {
            return Err(format!("not started: {why}"));
        }
    }
    {
        let mut st = status.lock().unwrap();
        st.bands = p
            .slices
            .iter()
            .map(|s| {
                let b = &cfg.bands[s.band];
                BandStatus { name: b.name.clone(), r: s.r, fs: s.fs, lanes: s.lanes, bits: b.bits, center_hz: s.center_hz, ..Default::default() }
            })
            .collect();
        st.message = format!("connecting to {}:{}", cfg.host, cfg.port);
    }
    let (tx, rx) = mpsc::sync_channel::<WMsg>(4096);
    let dir = cfg.dir.clone();
    let st_w = status.clone();
    let format = cfg.format;
    let kiq = format == ko_wav::Format::Kiq;
    let writer = std::thread::Builder::new().name("krec disk".into()).spawn(move || writer_thread(dir, format, rx, st_w)).unwrap();

    // sessions, until stopped: a lost one is retried (5, 10, 20, then every 30 s) and recording resumes in new files
    let started = Instant::now();
    let mut carry = Carry::default();
    let mut attempt = 0u32;
    let mut stop_reason: Option<String> = None;
    let mut result: Result<(), String> = Ok(());
    loop {
        if stop.load(Ordering::Relaxed) || cfg.duration.is_some_and(|d| started.elapsed() >= d) {
            break;
        }
        status.lock().unwrap().phase = if attempt == 0 { Phase::Connecting } else { Phase::Reconnecting };
        let mut got_data = false;
        let r = session(cfg, &p, stop, status, &tx, kiq, started, &mut carry, &mut got_data);
        let now = now_utc();
        match r {
            Ok(End::Done) => break,
            Ok(End::Disk(why)) => {
                stop_reason = Some(why);
                break;
            }
            Err(e) => {
                if stop.load(Ordering::Relaxed) {
                    break;
                }
                if got_data {
                    attempt = 0; // (it was working: start the back-off again)
                }
                attempt += 1;
                let wait = [5u64, 10, 20, 30][(attempt as usize - 1).min(3)];
                {
                    let mut st = status.lock().unwrap();
                    if got_data || st.outages.last().is_none_or(|o| o.1.is_some()) {
                        st.outages.push((now, None));
                    }
                    for b in st.bands.iter_mut() {
                        if b.state == BandState::Recording || b.state == BandState::Requested {
                            b.state = BandState::Requested;
                        }
                    }
                    st.phase = Phase::Reconnecting;
                    st.message = format!("{e}: trying again in {wait} s (attempt {attempt})");
                    // (lost: it was recording; else it was never reached this time)
                    let what = if got_data { "lost the Kiwi" } else { "can't reach the Kiwi" };
                    st.log(format!("{what} at {} UTC: {e}; trying again in {wait} s", crate::timefmt::hms(now)));
                }
                let t = Instant::now();
                while t.elapsed() < Duration::from_secs(wait) && !stop.load(Ordering::Relaxed) {
                    std::thread::sleep(Duration::from_millis(100));
                }
                if stop.load(Ordering::Relaxed) {
                    result = Err(e);
                    break;
                }
            }
        }
    }
    {
        // an outage still open when stopped: it ends now
        let mut st = status.lock().unwrap();
        if let Some(o) = st.outages.last_mut().filter(|o| o.1.is_none()) {
            o.1 = Some(now_utc());
        }
    }
    status.lock().unwrap().phase = Phase::Stopping;
    drop(tx);
    let _ = writer.join();
    let mut st = status.lock().unwrap();
    for b in st.bands.iter_mut() {
        if b.state == BandState::Recording {
            b.state = BandState::Stopped("done".into());
        }
    }
    let outages = st.outages.len();
    let msg = format!(
        "stopped: {} datagram losses, {} resyncs, {:.0} MB written{}",
        carry.lost,
        carry.resyncs,
        st.bands.iter().map(|b| b.bytes).sum::<u64>() as f64 / 1e6,
        if outages > 0 { format!(", {outages} outage(s)") } else { String::new() }
    );
    let msg = match &stop_reason {
        Some(why) => format!("stopped for disk space ({why}): {msg}"),
        None => msg,
    };
    st.log(msg.clone());
    match result {
        Ok(()) => {
            st.phase = Phase::Done;
            st.message = msg;
            Ok(())
        }
        Err(e) => {
            st.phase = Phase::Done;
            st.message = format!("stopped while reconnecting ({e})");
            Ok(())
        }
    }
}

/// How a session (one connection) ended, when it was not lost.
enum End {
    /// Stop pressed, or the duration is up.
    Done,
    /// The disk fell below the free-space limit.
    Disk(String),
}

/// Counters carried from one session to the next (each connection's decoder starts at zero).
#[derive(Default)]
struct Carry {
    lost: u64,
    resyncs: u64,
    datagrams: u64,
    bytes: u64,
}

/// One connection to the Kiwi: ask for the bands, record until stopped (Ok) or until the connection is lost (Err,
/// with why). Its files are closed either way; the next session starts new ones at the Kiwi's first samples after.
#[allow(clippy::too_many_arguments)]
fn session(
    cfg: &RecConfig,
    p: &ko_plan::Plan,
    stop: &AtomicBool,
    status: &Arc<Mutex<RecStatus>>,
    tx: &mpsc::SyncSender<WMsg>,
    kiq: bool,
    started: Instant,
    carry: &mut Carry,
    got_data: &mut bool,
) -> Result<End, String> {
    let records = p.slices.iter().any(|s| cfg.bands[s.band].record);
    let mut c = Client::connect(&cfg.host, cfg.port, Duration::from_secs(5)).map_err(|e| format!("can't connect to {}:{}: {e}", cfg.host, cfg.port))?;
    let n = p.slices.len();
    status.lock().unwrap().log(format!(
        "connected to {} ({} DDCs); UDP buffer {} kB",
        cfg.host,
        c.config.nch,
        c.recv_buffer() / 1024
    ));
    let _ = c.label(None, &format!("krec {}, {n} bands", env!("CARGO_PKG_VERSION")));

    // kbridge's standing slices arrive as "current" once data flows
    let mut standing: Vec<u32> = Vec::new();
    let t0 = Instant::now();
    while t0.elapsed() < Duration::from_millis(1500) {
        c.poll(Duration::from_millis(100), &mut |e| {
            if let Event::Slice(m) = e {
                if std::env::var_os("KREC_DEBUG").is_some() {
                    eprintln!("krec: KOS1 slice {} ddc {:?} {:?} R {}: {}", m.slice, m.ddc, m.status, m.r, m.msg);
                }
                if m.msg == "current" && m.slice < TIME_SLICE && !standing.contains(&m.slice) {
                    standing.push(m.slice);
                }
            }
        })
        .map_err(|e| e.to_string())?;
    }
    let base = if cfg.keep_standing { standing.iter().max().map_or(0, |m| m + 1) } else { 0 };
    if !cfg.keep_standing {
        for &s in &standing {
            status.lock().unwrap().log(format!("deleting kbridge's standing host slice {s}"));
            c.send(&Request::delete(s)).map_err(|e| e.to_string())?;
        }
    }
    c.send(&Request::time(true)).map_err(|e| e.to_string())?;
    let _ = c.send(&Request::info());
    let mut t_info = Instant::now();
    for (k, s) in p.slices.iter().enumerate() {
        let b = &cfg.bands[s.band];
        let route = if s.lanes { Route::Lanes } else { Route::Spi };
        c.send(&Request::set(base + k as u32, s.center_hz, s.request_width_hz, route, b.bits)).map_err(|e| e.to_string())?;
        let _ = c.label(Some(base + k as u32), &format!("krec {}", b.name));
        status.lock().unwrap().bands[k].state = BandState::Requested;
    }


    let debug = std::env::var_os("KREC_DEBUG").is_some();
    let mut tmap: Option<TimeMap> = None;
    let mut ddc_band: [Option<usize>; 16] = [None; 16];
    let mut markers: [Option<Marker>; 16] = [None; 16];
    // the epoch of each DDC's current configuration (KOS1 rel, 8 bits like the marker's): a band's file starts only at
    // its own marker, never at the one of whatever used the DDC before (its samples may still be in flight)
    let mut want_epoch: [Option<u8>; 16] = [None; 16];
    // kbridge has confirmed our slice for band k: until then a "deleted" with its id is about the standing slice we
    // deleted first (it had the same id), not about ours
    let mut acked = vec![false; n];
    let mut seg: Vec<Option<Seg>> = (0..n).map(|_| None).collect();
    let mut level: Vec<Level> = (0..n).map(|_| Level { sum: 0.0, n: 0, peak: 0, gaps: 0 }).collect();
    let mut lost0 = c.decoder.stats.lost;
    let (mut t_stat, mut bytes0) = (Instant::now(), c.decoder.stats.bytes);
    {
        let mut st = status.lock().unwrap();
        st.phase = Phase::Recording;
        if st.started.is_none() {
            st.started = Some(now_utc());
        }
        st.message = "recording".into();
    }
    let split = Duration::from_secs(cfg.split_minutes as u64 * 60);
    let mut t_disk = Instant::now();
    // bands streamed only (not recorded) keep their segment bookkeeping (sample counts, loss) but write nothing
    let rec_k: Vec<bool> = p.slices.iter().map(|s| cfg.bands[s.band].record).collect();
    let live = cfg.live.clone();
    // the live tap: which bands it wants (a mask the GUI sets), whether each has had its Input yet, and a batch each
    let mut live_mask = 0u32;
    let mut live_open = vec![false; n];
    let mut live_buf: Vec<Vec<[i16; 2]>> = vec![Vec::new(); n];
    let mut result: Result<End, String> = Ok(End::Done);
    let (mut t_seen, mut seen) = (Instant::now(), c.decoder.stats.datagrams);

    while !stop.load(Ordering::Relaxed) && cfg.duration.is_none_or(|d| started.elapsed() < d) {
        let mut closes: Vec<usize> = Vec::new();
        let mask = live.as_ref().map_or(0, |l| l.mask.load(Ordering::Relaxed));
        if mask != live_mask {
            for k in 0..n.min(32) {
                if (mask ^ live_mask) >> k & 1 == 1 {
                    live_open[k] = false; // (added: send its Input first; dropped: forget it)
                    live_buf[k].clear();
                }
            }
            live_mask = mask;
        }
        let r = c.poll(Duration::from_millis(100), &mut |e| match e {
            Event::Time(t) => {
                if tmap.is_none_or(|o| o.seq != t.seq || o.src != t.src) {
                    let mut st = status.lock().unwrap();
                    st.time_source = time_label(t.src).into();
                    st.adc_hz = t.adc_hz;
                }
                tmap = Some(t);
            }
            Event::Slice(m) => {
                let mut st = status.lock().unwrap();
                if debug {
                    st.log(format!("KOS1 slice {} ddc {:?} {:?} R {} {:.3} kHz: {}", m.slice, m.ddc, m.status, m.r, m.freq_hz / 1e3, m.msg));
                }
                if m.slice == TIME_SLICE {
                    if m.status == SliceStatus::Rejected {
                        st.log(format!("this kbridge has no time frames ({}): start times from the PC's clock", m.msg));
                        st.time_source = "PC clock".into();
                    }
                    return;
                }
                let Some(k) = m.slice.checked_sub(base).map(|k| k as usize).filter(|&k| k < n) else { return };
                match m.status {
                    SliceStatus::Active => {
                        acked[k] = true;
                        if let Some(d) = m.ddc {
                            for x in ddc_band.iter_mut().filter(|x| **x == Some(k)) {
                                *x = None;
                            }
                            ddc_band[d as usize] = Some(k);
                            want_epoch[d as usize] = Some((m.rel & 0xff) as u8);
                            let b = &mut st.bands[k];
                            b.ddc = Some(d);
                            b.r = m.r;
                            if m.fs > 0.0 {
                                b.fs = m.fs; // (kbridge's nominal rate: its clock / 2R)
                            }
                            b.lanes = m.lanes;
                            b.center_hz = m.freq_hz;
                            if b.state == BandState::Requested {
                                b.state = BandState::Recording;
                            }
                        }
                    }
                    SliceStatus::Rejected => {
                        let name = st.bands[k].name.clone();
                        st.log(format!("{name}: kbridge refused it: {}", m.msg));
                        st.bands[k].state = BandState::Refused(m.msg.clone());
                    }
                    SliceStatus::Deleted if !acked[k] => {} // (the standing slice that had this id)
                    SliceStatus::Deleted => {
                        if let Some(d) = m.ddc {
                            if ddc_band[d as usize] == Some(k) {
                                ddc_band[d as usize] = None;
                            }
                        }
                        if m.msg != "moved away" {
                            closes.push(k);
                            st.bands[k].state = BandState::Stopped(m.msg.clone());
                        }
                    }
                    _ => {}
                }
            }
            Event::Marker(m) => {
                if debug {
                    eprintln!("krec: marker ddc {} epoch {} cfg {:#x} R {} bits {} lanes {} en {} rtick {}", m.ddc, m.epoch, m.cfg, m.r, m.bits, m.lanes, m.enabled, m.rtick);
                }
                markers[m.ddc as usize] = Some(m);
                if let Some(k) = ddc_band[m.ddc as usize] {
                    // a new configuration: its file ends here, at once (not after this batch: the new configuration's
                    // samples may follow in it, and they start a new file of their own)
                    if let Some(mut s) = seg[k].take() {
                        if !s.buf.is_empty() {
                            let _ = tx.send(WMsg::Data(k, std::mem::take(&mut s.buf)));
                        }
                        if !s.gbuf.is_empty() {
                            let _ = tx.send(WMsg::Groups(k, std::mem::take(&mut s.gbuf)));
                        }
                        let _ = tx.send(WMsg::Close(k, now_utc()));
                    }
                    live_open[k] = false; // (the live demodulators restart with it)
                }
            }
            Event::Samples { ddc, index, iq, group, .. } => {
                let Some(k) = ddc_band[ddc as usize] else { return };
                let lv = &mut level[k];
                for s in iq {
                    let (i, q) = (s[0] as i32, s[1] as i32);
                    lv.sum += (i * i + q * q) as f64;
                    lv.peak = lv.peak.max(i.abs()).max(q.abs());
                }
                lv.n += iq.len() as u64;
                let end = index + iq.len() as u64;
                if seg[k].is_none() {
                    let Some(m) = markers[ddc as usize] else { return };
                    if want_epoch[ddc as usize].is_some_and(|e| e != m.epoch) {
                        return; // samples of the DDC's previous configuration
                    }
                    if end <= SKIP || (kiq && rec_k[k] && index < SKIP) {
                        return; // (KIQ files start at a whole group past the filters' start-up)
                    }
                    let first = index.max(SKIP);
                    if rec_k[k] {
                        let meta = segment_meta(cfg, &p, k, &m, first, tmap.as_ref(), &status.lock().unwrap().bands[k]);
                        if tx.send(WMsg::Open(k, meta)).is_err() {
                            return;
                        }
                    }
                    seg[k] = Some(Seg { next: first, buf: Vec::with_capacity(BATCH), gbuf: Vec::new(), t_open: Instant::now(), day: utc_day(now_utc()) });
                }
                let rec = rec_k[k];
                let s = seg[k].as_mut().unwrap();
                // the Live tab's band: (re)start its demodulator at this band's rate, centre and time, then feed it
                let to_live = k < 32 && live_mask >> k & 1 == 1 && live.is_some();
                if to_live && !live_open[k] {
                    if let Some(m) = markers[ddc as usize] {
                        let tm = tmap.filter(|t| t.valid());
                        let adc = tm.map_or_else(|| nominal_adc(&status.lock().unwrap().bands[k], cfg), |t| t.adc_hz);
                        let at = index.max(s.next);
                        let utc0 = match tm {
                            Some(t) if m.rtick != 0 => t.utc_of_tick(t.sample_tick(m.rtick, m.r, at)).unwrap_or_else(now_utc),
                            _ => now_utc(),
                        };
                        let st = status.lock().unwrap();
                        let fc = st.bands[k].center_hz;
                        let name = st.bands[k].name.clone();
                        drop(st);
                        live.as_ref().unwrap().feed(crate::live::LiveIn::Input { band: k, name, fs: sample_rate(adc, m.r), fc, utc0 });
                        live_open[k] = true;
                    }
                }
                if index > s.next {
                    let gap = index - s.next;
                    level[k].gaps += gap;
                    if rec {
                        if !s.buf.is_empty() {
                            let _ = tx.send(WMsg::Data(k, std::mem::replace(&mut s.buf, Vec::with_capacity(BATCH))));
                        }
                        if !s.gbuf.is_empty() {
                            let _ = tx.send(WMsg::Groups(k, std::mem::take(&mut s.gbuf)));
                        }
                        let _ = tx.send(WMsg::Gap(k, gap));
                    }
                    if to_live && live_open[k] {
                        let b = &mut live_buf[k];
                        b.resize(b.len() + gap.min(1 << 20) as usize, [0, 0]); // (time stays right)
                    }
                    s.next = index;
                }
                if end > s.next {
                    let from = (s.next - index) as usize;
                    if rec && kiq {
                        if from == 0 {
                            s.gbuf.push(*group); // (a group partly seen already: a recount; KIQ keeps whole groups)
                        }
                    } else if rec {
                        s.buf.extend_from_slice(&iq[from..]);
                    }
                    if to_live && live_open[k] {
                        live_buf[k].extend_from_slice(&iq[from..]);
                    }
                    s.next = end;
                }
                if to_live && live_buf[k].len() >= 2048 {
                    live.as_ref().unwrap().feed(crate::live::LiveIn::Samples { band: k, iq: std::mem::take(&mut live_buf[k]) });
                }
                if rec && s.buf.len() >= BATCH {
                    let _ = tx.send(WMsg::Data(k, std::mem::replace(&mut s.buf, Vec::with_capacity(BATCH))));
                }
                if rec && s.gbuf.len() >= 512 {
                    let _ = tx.send(WMsg::Groups(k, std::mem::take(&mut s.gbuf)));
                }
                if !split.is_zero() && s.t_open.elapsed() >= split {
                    closes.push(k); // the next samples open the following file (the same marker: continuous)
                }
            }
            Event::Gap { .. } => {} // (the next samples' index says where they go)
            Event::Info(i) => {
                let mut st = status.lock().unwrap();
                st.pc_clock_offset = (i.utc > 0.0).then(|| now_utc() - i.utc);
                st.info = Some(*i);
            }
        });
        if t_info.elapsed() >= Duration::from_secs(5) {
            t_info = Instant::now();
            let _ = c.send(&Request::info());
        }
        let now = now_utc();
        for (k, s) in seg.iter().enumerate() {
            if s.as_ref().is_some_and(|s| s.day != utc_day(now)) && rec_k[k] {
                closes.push(k); // UTC midnight: the next samples open a file in the new day's folder
            }
        }
        for k in closes {
            if let Some(mut s) = seg[k].take() {
                if !s.buf.is_empty() {
                    let _ = tx.send(WMsg::Data(k, std::mem::take(&mut s.buf)));
                }
                if !s.gbuf.is_empty() {
                    let _ = tx.send(WMsg::Groups(k, std::mem::take(&mut s.gbuf)));
                }
                let _ = tx.send(WMsg::Close(k, now)); // (a split: the next samples reopen at their own index)
            }
        }
        if let Err(e) = r {
            result = Err(format!("the connection closed ({e})"));
            break;
        }
        // no data for 10 s: the network may have gone while TCP still looks open
        if c.decoder.stats.datagrams != seen {
            (seen, t_seen) = (c.decoder.stats.datagrams, Instant::now());
            if !*got_data {
                *got_data = true;
                let mut st = status.lock().unwrap();
                if let Some(o) = st.outages.last_mut().filter(|o| o.1.is_none()) {
                    let now = now_utc();
                    o.1 = Some(now);
                    let gone = now - o.0;
                    st.log(format!("the Kiwi is back after {gone:.0} s: recording again (new files from here)"));
                }
            }
        } else if t_seen.elapsed() >= Duration::from_secs(10) {
            result = Err("no data from the Kiwi for 10 s".into());
            break;
        }
        if records && t_disk.elapsed() >= Duration::from_secs(5) {
            t_disk = Instant::now();
            if let Some(why) = disk_low(cfg) {
                status.lock().unwrap().log(format!("stopping: {why}"));
                result = Ok(End::Disk(why));
                break;
            }
        }
        if t_stat.elapsed() >= Duration::from_millis(500) {
            let dt = t_stat.elapsed().as_secs_f64();
            t_stat = Instant::now();
            let mut st = status.lock().unwrap();
            st.mbps = (c.decoder.stats.bytes - bytes0) as f64 * 8.0 / dt / 1e6;
            bytes0 = c.decoder.stats.bytes;
            st.lost = carry.lost + c.decoder.stats.lost;
            st.lost_per_s = (c.decoder.stats.lost - lost0) as f64 / dt;
            lost0 = c.decoder.stats.lost;
            st.datagrams = carry.datagrams + c.decoder.stats.datagrams;
            st.resyncs = carry.resyncs + c.decoder.stats.resyncs;
            for (k, lv) in level.iter_mut().enumerate() {
                let b = &mut st.bands[k];
                if lv.n > 0 {
                    b.level_db = (10.0 * (lv.sum / (2.0 * lv.n as f64) / (32768.0f64 * 32768.0)).log10()) as f32;
                    b.peak_db = (20.0 * (lv.peak.max(1) as f64 / 32768.0).log10()) as f32;
                }
                let expected = lv.n + lv.gaps;
                b.loss_pct = if expected > 0 { (lv.gaps as f64 / expected as f64 * 100.0) as f32 } else { 0.0 };
                b.lost_samples += lv.gaps;
                b.expected_samples += expected;
                *lv = Level { sum: 0.0, n: 0, peak: 0, gaps: 0 };
            }
        }
    }

    if let Some(l) = &live {
        l.feed(crate::live::LiveIn::Reset);
    }
    for k in 0..n {
        let _ = c.send(&Request::delete(base + k as u32));
    }
    let _ = c.send(&Request::time(false));
    let now = now_utc();
    for (k, s) in seg.iter_mut().enumerate() {
        if let Some(mut s) = s.take() {
            if !s.buf.is_empty() {
                let _ = tx.send(WMsg::Data(k, std::mem::take(&mut s.buf)));
            }
            if !s.gbuf.is_empty() {
                let _ = tx.send(WMsg::Groups(k, std::mem::take(&mut s.gbuf)));
            }
            let _ = tx.send(WMsg::Close(k, now));
        }
    }
    carry.lost += c.decoder.stats.lost;
    carry.resyncs += c.decoder.stats.resyncs;
    carry.datagrams += c.decoder.stats.datagrams;
    carry.bytes += c.decoder.stats.bytes;
    result
}

/// The ADC clock before a time frame gives the measured one: kbridge's nominal clock, from the band's slice message
/// (its rate and R), else the board's.
fn nominal_adc(bs: &BandStatus, cfg: &RecConfig) -> f64 {
    if bs.fs > 0.0 && bs.r > 0 {
        bs.fs * 2.0 * bs.r as f64
    } else {
        cfg.limits.board.adc_hz
    }
}

fn time_label(s: TimeSource) -> &'static str {
    match s {
        TimeSource::Gps => "gps",
        TimeSource::SystemClock => "system clock",
        _ => "none",
    }
}

fn segment_meta(
    cfg: &RecConfig,
    p: &ko_plan::Plan,
    k: usize,
    m: &Marker,
    first: u64,
    tmap: Option<&TimeMap>,
    bs: &BandStatus,
) -> Meta {
    let band = &cfg.bands[p.slices[k].band];
    let tm = tmap.filter(|t| t.valid());
    let adc = tm.map_or_else(|| nominal_adc(bs, cfg), |t| t.adc_hz);
    let (start_tick, start_utc, src) = match tm {
        Some(t) if m.rtick != 0 => {
            let tick = t.sample_tick(m.rtick, m.r, first);
            (Some(tick), t.utc_of_tick(tick).unwrap_or_else(now_utc), time_label(t.src))
        }
        _ => (None, now_utc(), "none"),
    };
    Meta {
        band: band.name.clone(),
        center_hz: if bs.center_hz > 0.0 { bs.center_hz } else { p.slices[k].center_hz },
        band_lo_hz: band.lo_hz,
        band_hi_hz: band.hi_hz,
        sample_rate: sample_rate(adc, m.r),
        decimation: m.r,
        bits_received: m.bits,
        gain_step: m.gain,
        adc_hz: adc,
        time_source: src.into(),
        start_utc,
        start_tick,
        kiwi: cfg.host.clone(),
        ddc: m.ddc,
        lanes: m.lanes,
        ..Default::default()
    }
}
