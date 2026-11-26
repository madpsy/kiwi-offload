//! The noise reduction on a program's audio: ko-nr's neural networks (HamNoise's, for CW and for voice), the choice
//! of one as the window keeps it, and the left and right streams kept in step.

pub use ko_nr::Model;
use eframe::egui;
use ko_nr::Nr;
use std::collections::VecDeque;

/// Which noise reduction, if any, and how much of it (0-100 %: the cleaned audio's share of what is heard).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct NrChoice {
    pub model: Option<Model>,
    pub strength: f32,
}
impl Default for NrChoice {
    fn default() -> Self {
        NrChoice { model: None, strength: 100.0 }
    }
}

/// One voice's noise reduction: mono audio through one stream, stereo through two, coming out as frames.
pub struct NrAudio {
    rate: u32,
    choice: NrChoice,
    nr: [Option<Nr>; 2],
    q: [VecDeque<f32>; 2],
}
impl NrAudio {
    /// For audio at `rate` (ko_dsp::out_rate()).
    pub fn new(rate: f64) -> NrAudio {
        NrAudio { rate: rate.round() as u32, choice: NrChoice::default(), nr: [None, None], q: [VecDeque::new(), VecDeque::new()] }
    }
    pub fn set(&mut self, c: NrChoice) {
        if c.model != self.choice.model {
            self.nr = [None, None];
            self.q.iter_mut().for_each(VecDeque::clear);
        }
        self.choice = c;
        for n in self.nr.iter().flatten() {
            n.set_strength(c.strength / 100.0);
        }
    }
    pub fn choice(&self) -> NrChoice {
        self.choice
    }
    /// The stream for a side, made when first wanted. Only two of the larger models run at once (in all the program):
    /// a third gets the same kind's small one.
    fn stream(&mut self, side: usize) -> Option<&mut Nr> {
        let m = self.choice.model?;
        if self.nr[side].is_none() {
            let light = match m {
                Model::Voice | Model::VoiceLight => Model::VoiceLight,
                Model::Cw | Model::CwLight => Model::CwLight,
            };
            let n = Nr::new(m, self.rate).or_else(|| Nr::new(light, self.rate))?;
            n.set_strength(self.choice.strength / 100.0);
            self.nr[side] = Some(n);
        }
        self.nr[side].as_mut()
    }
    /// Audio in (`right` None: mono), frames out: as many over time as went in, a little later while it is on, and
    /// just as they came while it is off.
    pub fn process(&mut self, left: &[f32], right: Option<&[f32]>, out: &mut Vec<[f32; 2]>) {
        if self.choice.model.is_none() {
            match right {
                Some(r) => out.extend(left.iter().zip(r).map(|(a, b)| [*a, *b])),
                None => out.extend(left.iter().map(|a| [*a, *a])),
            }
            return;
        }
        let mut buf = Vec::with_capacity(left.len() + 64);
        match self.stream(0) {
            Some(n) => n.process(left, &mut buf),
            None => buf.extend_from_slice(left),
        }
        let Some(r) = right else {
            // (mono: the second stream, if a stereo mode left one, goes)
            self.nr[1] = None;
            self.q[1].clear();
            out.extend(self.q[0].drain(..).chain(buf).map(|a| [a, a]));
            return;
        };
        self.q[0].extend(buf.drain(..));
        match self.stream(1) {
            Some(n) => n.process(r, &mut buf),
            None => buf.extend_from_slice(r),
        }
        self.q[1].extend(buf);
        let n = self.q[0].len().min(self.q[1].len());
        let (a, b) = self.q.split_at_mut(1);
        out.extend(a[0].drain(..n).zip(b[0].drain(..n)).map(|(l, r)| [l, r]));
    }
}

/// The control: off, or one of the models, and how much of it. Returns true when it changed.
pub fn nr_control(ui: &mut egui::Ui, c: &mut NrChoice) -> bool {
    let before = *c;
    egui::ComboBox::from_id_salt("nr_kind")
        .width(110.0)
        .selected_text(c.model.map_or("NR off".to_string(), |m| format!("NR: {}", m.label())))
        .show_ui(ui, |ui| {
            ui.selectable_value(&mut c.model, None, "NR off");
            for m in Model::ALL {
                ui.selectable_value(&mut c.model, Some(m), format!("NR: {}", m.label())).on_hover_text(m.about());
            }
        })
        .response
        .on_hover_text("noise reduction: neural networks trained on radio audio (HamNoise), one kind for Morse and one for voice. They take out what isn't that: use neither for music or data");
    if c.model.is_some() {
        ui.add(egui::Slider::new(&mut c.strength, 0.0..=100.0).step_by(5.0).suffix(" %").show_value(true))
            .on_hover_text("how much of the cleaned audio is heard: the rest is the audio as it came");
    }
    *c != before
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tone(n: usize, f: f32, amp: f32) -> Vec<f32> {
        (0..n).map(|i| amp * (std::f32::consts::TAU * f * i as f32 / 24000.0).sin()).collect()
    }
    /// Blocks of 20 ms through `a` as a sound thread sends them, then time for the last to come back.
    fn feed(a: &mut NrAudio, l: &[f32], r: Option<&[f32]>) -> Vec<[f32; 2]> {
        let mut out = Vec::new();
        for i in (0..l.len()).step_by(480) {
            let j = (i + 480).min(l.len());
            a.process(&l[i..j], r.map(|r| &r[i..j]), &mut out);
            std::thread::sleep(std::time::Duration::from_millis(2));
        }
        for _ in 0..200 {
            if out.len() + 800 >= l.len() {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(10));
            a.process(&[], r.map(|_| &[][..]), &mut out);
        }
        out
    }

    /// Off: the audio just as it came. On, mono: both sides the same, as many frames as went in (but for the last
    /// few milliseconds, still inside). Stereo: each side its own audio, the two in step.
    #[test]
    fn frames_in_frames_out() {
        let n = 24000 * 3;
        let (l, r) = (tone(n, 700.0, 0.3), tone(n, 1500.0, 0.3));
        let mut a = NrAudio::new(24000.0);
        let off = feed(&mut a, &l, Some(&r));
        assert!(off.len() == n && off[1234] == [l[1234], r[1234]]);
        a.set(NrChoice { model: Some(Model::CwLight), strength: 0.0 });
        let mono = feed(&mut a, &l, None);
        assert!(mono.len() + 800 >= n && mono.len() <= n && mono.iter().all(|f| f[0] == f[1]), "{} of {n}", mono.len());
        a.set(NrChoice { model: Some(Model::VoiceLight), strength: 0.0 });
        let st = feed(&mut a, &l, Some(&r));
        assert!(st.len() + 800 >= n && st.len() <= n, "{} of {n}", st.len());
        // (strength 0: each side is its own tone, delayed; the same delay on both)
        let power = |x: &[f32], f: f32| -> f64 {
            let (mut c, mut s) = (0.0f64, 0.0f64);
            for (i, v) in x.iter().enumerate() {
                let w = std::f64::consts::TAU * f as f64 * i as f64 / 24000.0;
                c += *v as f64 * w.cos();
                s += *v as f64 * w.sin();
            }
            (c * c + s * s) / (x.len() as f64).powi(2)
        };
        let (sl, sr): (Vec<f32>, Vec<f32>) = st[24000..].iter().map(|f| (f[0], f[1])).unzip();
        assert!(power(&sl, 700.0) > 100.0 * power(&sl, 1500.0) && power(&sr, 1500.0) > 100.0 * power(&sr, 700.0), "the sides are mixed up");
    }
}
