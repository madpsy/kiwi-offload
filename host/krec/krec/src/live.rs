//! Live listening: any number of VFOs on any of the bands streaming, each through kweb's Engine (one Engine per band
//! with a VFO on it, each VFO one of its channels), each routed left / right / both at its own volume into the mixer.
//! The recorder's network thread copies only the bands that have a VFO (or whose waterfall is shown) here, never
//! blocking: if this thread falls behind, samples are dropped and counted. Gaps arrive as zeros so timing stays right;
//! each voice queues at most ~0.4 s, so the sound stays close to real time.

use crate::audio::{Mixer, Pan, Resampler};
use ko_dsp::{Engine, Meter, Row, VfoSettings};
use std::collections::HashMap;
use std::sync::atomic::{AtomicU32, AtomicU64, Ordering};
use std::sync::mpsc::{self, Receiver, SyncSender};
use std::sync::{Arc, Mutex};

/// One live VFO (the GUI owns the list and sends every change).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LiveVfo {
    /// 1 and up (it is also the VFO's voice in the mixer).
    pub id: u32,
    /// Index into the session's bands (the recorder's status order).
    pub band: usize,
    pub v: VfoSettings,
    pub pan: Pan,
    pub volume: f32,
    pub mute: bool,
    /// UberSDR's morse panel's CW decoder on its audio (heard or not).
    pub cw: bool,
    /// The noise reduction on what is heard of it.
    pub nr: ko_gui::nr::NrChoice,
}

pub enum LiveIn {
    /// A band's stream starts (or restarts: a retune): its rate, centre and the UTC of its next sample.
    Input { band: usize, name: String, fs: f64, fc: f64, utc0: f64 },
    Samples { band: usize, iq: Vec<[i16; 2]> },
    Vfo(LiveVfo),
    Remove(u32),
    /// The band whose waterfall the GUI shows.
    Focus(Option<usize>),
    /// All live sound on or off.
    Master(bool),
    /// The waterfall's FFT size.
    Fft(usize),
    /// The session ended: forget the bands.
    Reset,
    /// Decode FT8 / FT4 / WSPR on these bands (bit k: band k), on every dial in each.
    Decode(u32),
}

/// The decoders' VFOs on a band: ids from here up (never a listening VFO's: those count from 1).
const DEC_BASE: i32 = 0x4000_0000;

#[derive(Clone, Default)]
pub struct BandLive {
    pub name: String,
    pub fs: f64,
    pub fc: f64,
    /// UTC of its latest sample demodulated.
    pub utc: f64,
}
impl BandLive {
    pub fn span(&self) -> (f64, f64) {
        (self.fc - 0.4 * self.fs, self.fc + 0.4 * self.fs)
    }
}

#[derive(Default)]
pub struct LiveState {
    pub bands: HashMap<usize, BandLive>,
    pub focus: Option<usize>,
    /// New waterfall rows of the focused band since the GUI last took them.
    pub rows: Vec<Row>,
    pub meters: HashMap<u32, Meter>,
    /// The CW decoders' text, per VFO with one on.
    pub cw: HashMap<u32, Arc<Mutex<crate::decode::CwState>>>,
    /// FT8 / FT4 / WSPR decodes of the bands decoded, by band name.
    pub decodes: crate::decode::LiveSpots,
}

/// What the recorder needs to feed the Live tab: which bands to copy (bit k: band k) and where to send them.
#[derive(Clone)]
pub struct LiveTap {
    pub mask: Arc<AtomicU32>,
    pub tx: SyncSender<LiveIn>,
    /// Samples dropped because the live thread fell behind.
    pub dropped: Arc<AtomicU64>,
}
impl std::fmt::Debug for LiveTap {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "LiveTap(mask {:#x})", self.mask.load(Ordering::Relaxed))
    }
}
impl LiveTap {
    pub fn set_mask(&self, bands: impl IntoIterator<Item = usize>) {
        self.mask.store(bands.into_iter().filter(|&b| b < 32).fold(0, |m, b| m | 1 << b), Ordering::Relaxed);
    }
    /// From the network thread: never blocks (a full queue drops the block and counts it).
    pub fn feed(&self, m: LiveIn) {
        let n = if let LiveIn::Samples { iq, .. } = &m { iq.len() as u64 } else { 0 };
        if self.tx.try_send(m).is_err() {
            self.dropped.fetch_add(n, Ordering::Relaxed);
        }
    }
}

pub fn spawn_live(mixer: Arc<Mixer>) -> (LiveTap, Arc<Mutex<LiveState>>) {
    let (tx, rx) = mpsc::sync_channel::<LiveIn>(1024);
    let st = Arc::new(Mutex::new(LiveState::default()));
    let (ld, decodes) = crate::decode::spawn_live_decoder();
    st.lock().unwrap().decodes = decodes;
    let st2 = st.clone();
    std::thread::Builder::new().name("krec live".into()).spawn(move || live_thread(rx, st2, mixer, ld)).unwrap();
    (LiveTap { mask: Arc::new(AtomicU32::new(0)), tx, dropped: Arc::new(AtomicU64::new(0)) }, st)
}

struct BandEngine {
    engine: Engine,
    fs: f64,
    fc: f64,
    name: String,
    /// UTC of the first sample since its input (re)started.
    utc0: f64,
    /// Decoding its dials (their VFOs are on).
    decoding: bool,
}

/// Start or stop a band's decoding: its dials' VFOs (from DEC_BASE) and the decoder's state.
fn set_decoding(be: &mut BandEngine, band: usize, on: bool, ld: &std::sync::mpsc::SyncSender<crate::decode::LdIn>) {
    let dials = crate::decode::dials_in((be.fc - 0.4 * be.fs, be.fc + 0.4 * be.fs));
    if on {
        for (i, &(md, d)) in dials.iter().enumerate() {
            be.engine.set_vfo(DEC_BASE + i as i32, &crate::decode::dial_vfo(md, d));
        }
        let _ = ld.send(crate::decode::LdIn::Start { band, name: be.name.clone(), fs: be.fs, utc0: be.utc0, dials });
    } else if be.decoding {
        for i in 0..dials.len() {
            be.engine.remove_vfo(DEC_BASE + i as i32);
        }
        let _ = ld.send(crate::decode::LdIn::Stop { band });
    }
    be.decoding = on;
}

fn clamp_into(v: &VfoSettings, fs: f64, fc: f64) -> VfoSettings {
    let mut v = *v;
    v.f_hz = v.f_hz.clamp(fc - 0.4 * fs, fc + 0.4 * fs);
    v
}

fn live_thread(rx: Receiver<LiveIn>, st: Arc<Mutex<LiveState>>, mixer: Arc<Mixer>, ld: std::sync::mpsc::SyncSender<crate::decode::LdIn>) {
    let mut decode_mask = 0u32;
    let mut engines: HashMap<usize, BandEngine> = HashMap::new();
    let mut vfos: HashMap<u32, LiveVfo> = HashMap::new();
    let mut rs: HashMap<u32, Resampler> = HashMap::new();
    let mut nrs: HashMap<u32, ko_gui::nr::NrAudio> = HashMap::new();
    let mut frames: Vec<[f32; 2]> = Vec::new();
    let mut master = true;
    let mut focus: Option<usize> = None;
    let mut out = Vec::new();
    let mut fft = crate::spectrum::DEFAULT_SIZE;
    // the waterfall's FFT: only for the band in view (its samples are copied here anyway while it is in view)
    let mut spec: Option<(usize, crate::spectrum::Spectrum)> = None;
    let mut rows: Vec<Row> = Vec::new();
    let mut cwt: HashMap<u32, crate::decode::CwTap> = HashMap::new();
    for m in rx {
        match m {
            LiveIn::Input { band, name, fs, fc, utc0 } => {
                let be = engines.entry(band).or_insert_with(|| BandEngine { engine: Engine::new(), fs, fc, name: name.clone(), utc0, decoding: false });
                (be.fs, be.fc, be.name, be.utc0) = (fs, fc, name.clone(), utc0);
                be.engine.set_input(fs, fc);
                for lv in vfos.values().filter(|lv| lv.band == band) {
                    be.engine.set_vfo(lv.id as i32, &clamp_into(&lv.v, fs, fc));
                }
                // (a new input: its decoding starts afresh, its time counted from this sample)
                let on = band < 32 && decode_mask >> band & 1 == 1;
                set_decoding(be, band, on, &ld);
                if focus == Some(band) {
                    spec = Some((band, crate::spectrum::Spectrum::new(fft, fs, fc)));
                }
                let mut s = st.lock().unwrap();
                s.bands.insert(band, BandLive { name, fs, fc, utc: utc0 });
                if focus == Some(band) {
                    s.rows.clear();
                }
            }
            LiveIn::Samples { band, iq } => {
                let Some(be) = engines.get_mut(&band) else { continue };
                be.engine.push(&iq);
                let rate = mixer.rate();
                for blk in be.engine.take_audio() {
                    if blk.vfo >= DEC_BASE {
                        // a decoder's dial: to the live decoder (dropped if it is behind, as the sound's are)
                        let _ = ld.try_send(crate::decode::LdIn::Audio { band, k: (blk.vfo - DEC_BASE) as usize, t_in: blk.t_in, pcm: blk.pcm, ch: blk.channels });
                        continue;
                    }
                    let id = blk.vfo as u32;
                    let Some(lv) = vfos.get(&id) else { continue };
                    if let Some(t) = cwt.get(&id) {
                        t.feed(&blk.pcm, blk.channels); // (decoded whether heard or not)
                    }
                    if !master || lv.mute || rate == 0 {
                        continue;
                    }
                    let r = rs.entry(id).or_insert_with(|| Resampler::new(ko_dsp::out_rate(), rate));
                    if r.to != rate {
                        *r = Resampler::new(ko_dsp::out_rate(), rate);
                    }
                    out.clear();
                    // (the noise reduction on what is heard: after the decoder's tap)
                    let ch = blk.channels.max(1);
                    let left: Vec<f32> = blk.pcm.chunks(ch).map(|f| f[0] as f32 / 32768.0).collect();
                    let right: Option<Vec<f32>> = (ch > 1).then(|| blk.pcm.chunks(ch).map(|f| f[ch - 1] as f32 / 32768.0).collect());
                    let nr = nrs.entry(id).or_insert_with(|| ko_gui::nr::NrAudio::new(ko_dsp::out_rate()));
                    if nr.choice() != lv.nr {
                        nr.set(lv.nr);
                    }
                    frames.clear();
                    nr.process(&left, right.as_deref(), &mut frames);
                    for f in &frames {
                        r.push(lv.pan.route(f[0], f[1], lv.volume), &mut out);
                    }
                    mixer.push(id, &out, (0.4 * rate as f64) as usize);
                }
                let _ = be.engine.take_rows(); // (kweb's own 2048-bin rows: the waterfall uses krec's FFT)
                rows.clear();
                if focus == Some(band) {
                    if spec.as_ref().is_none_or(|(b, _)| *b != band) {
                        spec = Some((band, crate::spectrum::Spectrum::new(fft, be.fs, be.fc)));
                    }
                    spec.as_mut().unwrap().1.push(&iq, &mut rows);
                }
                let mut s = st.lock().unwrap();
                if let Some(b) = s.bands.get_mut(&band) {
                    b.utc += iq.len() as f64 / be.fs.max(1.0);
                }
                if focus == Some(band) {
                    s.rows.append(&mut rows);
                    if s.rows.len() > 600 {
                        let n = s.rows.len() - 600;
                        s.rows.drain(..n);
                    }
                }
                for lv in vfos.values().filter(|lv| lv.band == band) {
                    if let Some(m) = be.engine.meter(lv.id as i32) {
                        s.meters.insert(lv.id, m);
                    }
                }
            }
            LiveIn::Vfo(lv) => {
                // the CW decoder: on or off; another station (a retune or another mode) starts it afresh
                if lv.cw {
                    let old = vfos.get(&lv.id).copied();
                    let t = cwt.entry(lv.id).or_insert_with(|| {
                        let t = crate::decode::CwTap::new(None);
                        st.lock().unwrap().cw.insert(lv.id, t.state.clone());
                        t
                    });
                    if old.is_some_and(|o| o.cw && ((o.v.f_hz - lv.v.f_hz).abs() > 30.0 || o.v.mode != lv.v.mode || o.band != lv.band)) {
                        t.reset();
                    }
                    if old.is_some_and(|o| o.band != lv.band) {
                        t.state.lock().unwrap().clear(); // (moved to another band: the old band's text goes)
                    }
                } else if cwt.remove(&lv.id).is_some() {
                    st.lock().unwrap().cw.remove(&lv.id);
                }
                if let Some(old) = vfos.get(&lv.id) {
                    if old.band != lv.band {
                        if let Some(be) = engines.get_mut(&old.band) {
                            be.engine.remove_vfo(lv.id as i32);
                        }
                        mixer.clear(lv.id);
                    }
                }
                if let Some(be) = engines.get_mut(&lv.band) {
                    be.engine.set_vfo(lv.id as i32, &clamp_into(&lv.v, be.fs, be.fc));
                }
                if lv.mute {
                    mixer.clear(lv.id);
                }
                vfos.insert(lv.id, lv);
            }
            LiveIn::Remove(id) => {
                nrs.remove(&id);
                if let Some(lv) = vfos.remove(&id) {
                    if let Some(be) = engines.get_mut(&lv.band) {
                        be.engine.remove_vfo(id as i32);
                    }
                }
                mixer.clear(id);
                rs.remove(&id);
                cwt.remove(&id);
                let mut s = st.lock().unwrap();
                s.meters.remove(&id);
                s.cw.remove(&id);
            }
            LiveIn::Focus(b) => {
                focus = b;
                spec = None;
                let mut s = st.lock().unwrap();
                s.focus = b;
                s.rows.clear();
            }
            LiveIn::Fft(n) => {
                fft = n;
                if let Some((b, sp)) = spec.as_mut() {
                    if let Some(be) = engines.get(b) {
                        *sp = crate::spectrum::Spectrum::new(n, be.fs, be.fc);
                    }
                }
                st.lock().unwrap().rows.clear();
            }
            LiveIn::Master(on) => {
                master = on;
                if !on {
                    for id in vfos.keys() {
                        mixer.clear(*id);
                    }
                }
            }
            LiveIn::Decode(mask) => {
                decode_mask = mask;
                for (&band, be) in engines.iter_mut() {
                    let on = band < 32 && mask >> band & 1 == 1;
                    if on != be.decoding {
                        set_decoding(be, band, on, &ld);
                    }
                }
            }
            LiveIn::Reset => {
                for (&band, be) in engines.iter_mut() {
                    if be.decoding {
                        set_decoding(be, band, false, &ld);
                    }
                }
                engines.clear();
                for id in vfos.keys() {
                    mixer.clear(*id);
                }
                let mut s = st.lock().unwrap();
                s.bands.clear();
                s.rows.clear();
                s.meters.clear();
            }
        }
    }
}
