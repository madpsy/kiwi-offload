//! Audio out: a mixer of voices (each with its own queue, already routed to left / right / both), played on the chosen
//! sound card through cpal (CoreAudio on macOS, WASAPI on Windows, ALSA / PulseAudio / PipeWire on Linux). The card
//! can be changed while running; the voices carry on. Shared by krec and kdiversity.

use cpal::traits::{DeviceTrait, HostTrait, StreamTrait};
use cpal::{FromSample, SizedSample};
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, VecDeque};
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Arc, Mutex};

/// Where a voice goes: both ears, or one.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum Pan {
    #[default]
    Both,
    Left,
    Right,
}
impl Pan {
    pub const ALL: [Pan; 3] = [Pan::Both, Pan::Left, Pan::Right];
    pub fn label(self) -> &'static str {
        match self {
            Pan::Both => "L + R",
            Pan::Left => "Left",
            Pan::Right => "Right",
        }
    }
    /// One frame of a voice (mono, or stereo for SAM stereo / IQ) -> the output's left and right.
    pub fn route(self, l: f32, r: f32, gain: f32) -> [f32; 2] {
        let m = 0.5 * (l + r);
        match self {
            Pan::Both => [l * gain, r * gain],
            Pan::Left => [m * gain, 0.0],
            Pan::Right => [0.0, m * gain],
        }
    }
}

#[derive(Default)]
pub struct Mixer {
    voices: Mutex<HashMap<u32, VecDeque<[f32; 2]>>>,
    /// The sound card's rate (0: no card: nothing plays, producers pace themselves).
    rate: AtomicU32,
}
impl Mixer {
    pub fn new() -> Arc<Mixer> {
        Arc::new(Mixer::default())
    }
    pub fn rate(&self) -> u32 {
        self.rate.load(Ordering::Relaxed)
    }
    pub fn queued(&self, voice: u32) -> usize {
        self.voices.lock().unwrap().get(&voice).map_or(0, |q| q.len())
    }
    /// Queue a voice's frames; past `max` queued the oldest go (it fell behind, or the clocks drifted).
    pub fn push(&self, voice: u32, frames: &[[f32; 2]], max: usize) {
        let mut v = self.voices.lock().unwrap();
        let q = v.entry(voice).or_default();
        q.extend(frames.iter().copied());
        if q.len() > max {
            let n = q.len() - max / 2;
            q.drain(..n);
        }
    }
    pub fn clear(&self, voice: u32) {
        self.voices.lock().unwrap().remove(&voice);
    }
    fn mix_into<T: SizedSample + FromSample<f32>>(&self, out: &mut [T], ch: usize) {
        let mut v = self.voices.lock().unwrap();
        for frame in out.chunks_mut(ch) {
            let (mut l, mut r) = (0.0f32, 0.0f32);
            for q in v.values_mut() {
                if let Some(s) = q.pop_front() {
                    l += s[0];
                    r += s[1];
                }
            }
            let (l, r) = (l.clamp(-1.0, 1.0), r.clamp(-1.0, 1.0));
            for (c, o) in frame.iter_mut().enumerate() {
                *o = T::from_sample(if ch == 1 { 0.5 * (l + r) } else if c % 2 == 0 { l } else { r });
            }
        }
    }
}

/// The output devices' names (the system default first is not guaranteed: see [`default_device`]).
pub fn output_devices() -> Vec<String> {
    cpal::default_host()
        .output_devices()
        .map(|it| it.filter_map(|d| d.description().ok().map(|x| x.name().to_string())).collect())
        .unwrap_or_default()
}
pub fn default_device() -> Option<String> {
    cpal::default_host().default_output_device().and_then(|d| d.description().ok()).map(|x| x.name().to_string())
}

pub struct AudioOut {
    _stream: cpal::Stream,
    pub device: String,
}

impl AudioOut {
    /// Play the mixer on a device by name ("" or unknown: the system default).
    pub fn open(name: &str, mixer: Arc<Mixer>) -> Result<AudioOut, String> {
        let host = cpal::default_host();
        let dev = (!name.is_empty())
            .then(|| host.output_devices().ok()?.find(|d| d.description().is_ok_and(|x| x.name() == name)))
            .flatten()
            .or_else(|| host.default_output_device())
            .ok_or("no audio output device")?;
        let device = dev.description().map(|x| x.name().to_string()).unwrap_or_default();
        let sc = dev.default_output_config().map_err(|e| e.to_string())?;
        let rate = sc.sample_rate();
        let cfg = sc.config();
        let stream = match sc.sample_format() {
            cpal::SampleFormat::F32 => build::<f32>(&dev, cfg, mixer.clone()),
            cpal::SampleFormat::I16 => build::<i16>(&dev, cfg, mixer.clone()),
            cpal::SampleFormat::U16 => build::<u16>(&dev, cfg, mixer.clone()),
            cpal::SampleFormat::I32 => build::<i32>(&dev, cfg, mixer.clone()),
            f => return Err(format!("unsupported audio sample format {f:?}")),
        }?;
        stream.play().map_err(|e| e.to_string())?;
        mixer.rate.store(rate, Ordering::Relaxed);
        Ok(AudioOut { _stream: stream, device })
    }
}

fn build<T: SizedSample + FromSample<f32>>(dev: &cpal::Device, cfg: cpal::StreamConfig, mixer: Arc<Mixer>) -> Result<cpal::Stream, String> {
    let ch = cfg.channels as usize;
    dev.build_output_stream::<T, _, _>(cfg, move |out: &mut [T], _| mixer.mix_into(out, ch), |e| eprintln!("audio: {e}"), None)
        .map_err(|e| e.to_string())
}

/// Linear-interpolating resampler, 24 kS/s stereo -> the device's rate (the audio is band-limited well below either).
pub struct Resampler {
    step: f64,
    pos: f64,
    prev: [f32; 2],
    pub to: u32,
}
impl Resampler {
    pub fn new(from: f64, to: u32) -> Self {
        Resampler { step: from / to.max(1) as f64, pos: 0.0, prev: [0.0; 2], to }
    }
    pub fn push(&mut self, cur: [f32; 2], out: &mut Vec<[f32; 2]>) {
        while self.pos < 1.0 {
            let t = self.pos as f32;
            out.push([self.prev[0] + (cur[0] - self.prev[0]) * t, self.prev[1] + (cur[1] - self.prev[1]) * t]);
            self.pos += self.step;
        }
        self.pos -= 1.0;
        self.prev = cur;
    }
}
