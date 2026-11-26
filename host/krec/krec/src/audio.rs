//! The Play tab's thread: it runs a recording through kweb's Engine just fast enough to keep ~0.25 s queued in the
//! mixer (`ko_gui::audio`: the voices of the player and each live VFO, played on the chosen sound card).

use crate::player::Playback;
pub use ko_gui::audio::{default_device, output_devices, AudioOut, Mixer, Pan, Resampler};
use ko_dsp::{Meter, Row, VfoSettings};
use std::path::PathBuf;
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::{Arc, Mutex};
use std::time::Duration;

/// The player's voice in the mixer (live VFOs use their ids, 1 and up).
pub const PLAY_VOICE: u32 = 0;

pub enum PlayCmd {
    Open(PathBuf),
    Play,
    Pause,
    /// Seconds from the start.
    Seek(f64),
    Vfo(VfoSettings),
    Volume(f32),
    Pan(Pan),
    /// The waterfall's FFT size.
    Fft(usize),
    /// Close the file (it is about to be deleted).
    Close,
    /// The CW decoder on the player's audio, on or off.
    Cw(bool),
    /// The noise reduction on what is heard.
    Nr(ko_gui::nr::NrChoice),
}

#[derive(Clone, Default)]
pub struct FileInfo {
    pub path: PathBuf,
    pub meta: ko_wav::Meta,
    pub duration_s: f64,
    pub span: (f64, f64),
}

#[derive(Default)]
pub struct PlayState {
    pub file: Option<FileInfo>,
    pub playing: bool,
    pub pos_s: f64,
    /// New waterfall rows since the GUI last took them.
    pub rows: Vec<Row>,
    pub meter: Meter,
    pub vfo: Option<VfoSettings>,
    pub error: Option<String>,
    /// The CW decoder's text, while it is on.
    pub cw: Option<Arc<Mutex<crate::decode::CwState>>>,
}

pub fn spawn_player(mixer: Arc<Mixer>) -> (Sender<PlayCmd>, Arc<Mutex<PlayState>>) {
    let (tx, rx) = mpsc::channel();
    let st = Arc::new(Mutex::new(PlayState::default()));
    let st2 = st.clone();
    std::thread::Builder::new().name("krec play".into()).spawn(move || player_thread(rx, st2, mixer)).unwrap();
    (tx, st)
}

fn player_thread(rx: Receiver<PlayCmd>, st: Arc<Mutex<PlayState>>, mixer: Arc<Mixer>) {
    let mut pb: Option<Playback> = None;
    let (mut playing, mut volume, mut pan) = (false, 0.5f32, Pan::Both);
    let mut fft = crate::spectrum::DEFAULT_SIZE;
    let mut rs = Resampler::new(ko_dsp::out_rate(), mixer.rate().max(48000));
    let mut out = Vec::new();
    let mut nr = ko_gui::nr::NrAudio::new(ko_dsp::out_rate());
    let mut frames: Vec<[f32; 2]> = Vec::new();
    let mut cw: Option<crate::decode::CwTap> = None;
    loop {
        loop {
            let cmd = if playing { rx.try_recv().ok() } else { rx.recv_timeout(Duration::from_millis(50)).ok() };
            let Some(cmd) = cmd else {
                if !playing && matches!(rx.try_recv(), Err(mpsc::TryRecvError::Disconnected)) {
                    return;
                }
                break;
            };
            match cmd {
                PlayCmd::Open(p) => {
                    playing = false;
                    mixer.clear(PLAY_VOICE);
                    if let Some(c) = &cw {
                        c.reset();
                        c.state.lock().unwrap().clear();
                    }
                    match Playback::open(&p) {
                        Ok(mut x) => {
                            x.set_fft(fft);
                            let mut s = st.lock().unwrap();
                            s.file = Some(FileInfo { path: p, meta: x.file.meta().clone(), duration_s: x.file.duration_s(), span: x.span() });
                            s.vfo = Some(x.vfo);
                            s.pos_s = 0.0;
                            s.rows.clear();
                            s.error = None;
                            pb = Some(x);
                        }
                        Err(e) => st.lock().unwrap().error = Some(format!("{}: {e}", p.display())),
                    }
                }
                PlayCmd::Play => playing = pb.is_some(),
                PlayCmd::Pause => {
                    playing = false;
                    mixer.clear(PLAY_VOICE);
                }
                PlayCmd::Seek(s) => {
                    if let Some(c) = &cw {
                        c.reset(); // (another moment: the network starts afresh; the text so far stays)
                    }
                    if let Some(p) = pb.as_mut() {
                        p.seek((s.max(0.0) * p.fs()) as u64);
                        mixer.clear(PLAY_VOICE);
                        if let Ok((_, rows)) = p.step((0.3 * p.fs()) as usize) {
                            st.lock().unwrap().rows.extend(rows); // (the waterfall at the new place at once)
                        }
                    }
                }
                PlayCmd::Vfo(v) => {
                    if let (Some(c), Some(p)) = (&cw, pb.as_ref()) {
                        if (p.vfo.f_hz - v.f_hz).abs() > 30.0 || p.vfo.mode != v.mode {
                            c.reset();
                        }
                    }
                    if let Some(p) = pb.as_mut() {
                        p.set_vfo(v);
                        st.lock().unwrap().vfo = Some(v);
                    }
                }
                PlayCmd::Volume(v) => volume = v,
                PlayCmd::Pan(p) => pan = p,
                PlayCmd::Close => {
                    playing = false;
                    pb = None;
                    mixer.clear(PLAY_VOICE);
                    let mut s = st.lock().unwrap();
                    s.file = None;
                    s.playing = false;
                    s.rows.clear();
                }
                PlayCmd::Nr(c) => nr.set(c),
                PlayCmd::Cw(on) => {
                    if on && cw.is_none() {
                        let t = crate::decode::CwTap::new(None);
                        st.lock().unwrap().cw = Some(t.state.clone());
                        cw = Some(t);
                    } else if !on {
                        cw = None;
                        st.lock().unwrap().cw = None;
                    }
                }
                PlayCmd::Fft(n) => {
                    fft = n;
                    if let Some(p) = pb.as_mut() {
                        p.set_fft(n);
                    }
                }
            }
        }
        let Some(p) = pb.as_mut() else { continue };
        if playing {
            let rate = mixer.rate();
            if rate != 0 && rate != rs.to {
                rs = Resampler::new(ko_dsp::out_rate(), rate);
            }
            let target = (0.25 * rate as f64) as usize;
            if rate == 0 || mixer.queued(PLAY_VOICE) < target {
                match p.step((0.02 * p.fs()) as usize) {
                    Ok((audio, rows)) => {
                        out.clear();
                        for blk in audio {
                            if let Some(c) = &cw {
                                c.feed(&blk.pcm, blk.channels);
                            }
                            // (the noise reduction on what is heard: after the decoder's tap)
                            let ch = blk.channels.max(1);
                            let l: Vec<f32> = blk.pcm.chunks(ch).map(|f| f[0] as f32 / 32768.0).collect();
                            let r: Option<Vec<f32>> = (ch > 1).then(|| blk.pcm.chunks(ch).map(|f| f[ch - 1] as f32 / 32768.0).collect());
                            frames.clear();
                            nr.process(&l, r.as_deref(), &mut frames);
                            for f in &frames {
                                rs.push(pan.route(f[0], f[1], volume), &mut out);
                            }
                        }
                        if rate != 0 {
                            mixer.push(PLAY_VOICE, &out, rate as usize);
                        }
                        let mut s = st.lock().unwrap();
                        s.rows.extend(rows);
                        if s.rows.len() > 600 {
                            let n = s.rows.len() - 600;
                            s.rows.drain(..n);
                        }
                        s.pos_s = p.pos as f64 / p.fs();
                        s.meter = p.engine.meter(crate::player::VFO).unwrap_or_default();
                        if p.at_end() {
                            playing = false;
                        }
                        s.playing = playing;
                    }
                    Err(e) => {
                        playing = false;
                        st.lock().unwrap().error = Some(e.to_string());
                    }
                }
                if rate == 0 {
                    std::thread::sleep(Duration::from_millis(20)); // (no sound card: about real time)
                }
                continue;
            }
            std::thread::sleep(Duration::from_millis(5));
        }
        let mut s = st.lock().unwrap();
        s.playing = playing;
        s.pos_s = p.pos as f64 / p.fs();
    }
}
