//! What krec and kdiversity share on screen and in the speakers: the waterfall with its spectrum and tuner, the
//! demodulator controls, the waterfall's own FFT, and the audio mixer.

pub mod audio;
pub mod nr;
pub mod spectrum;
pub mod waterfall;

/// A frequency for the dial and tooltips: kHz with three decimals.
pub fn fmt_freq(hz: f64) -> String {
    let khz = hz / 1e3;
    format!("{khz:.3} kHz")
}
