//! The waterfall and its spectrum, the tuner (click / drag to tune, zoom, pan) and the demodulator controls: shared by
//! krec's Live and Play tabs and kdiversity.

use crate::fmt_freq;
use eframe::egui::{self, Align2, Color32, FontId, RichText, Sense, Stroke, TextureHandle, TextureOptions, Vec2};
use ko_dsp::{Agc, Mode, Squelch, VfoSettings};
use std::time::{Duration, Instant};

pub const AMBER: Color32 = Color32::from_rgb(0xe0, 0xa0, 0x30);

/// What a left-button drag on the waterfall does (decided where it starts).
#[derive(Clone, Copy, PartialEq)]
pub enum Drag {
    /// It started on the VFO (its line or passband): move it.
    Vfo,
    /// It started elsewhere while zoomed in: pan the view.
    Pan,
    /// It started on the passband's low or high edge: resize the passband.
    Lo,
    Hi,
}

/// A waterfall (Live and Play): kweb's narrow-waterfall rows (0.5 dB codes, 2048 bins across the band), newest at the
/// top. The rows are kept at full resolution and drawn for the span in view, so zooming in stays sharp: each column
/// shows the strongest bin under it, or the nearest bin when zoomed past one bin per column.
pub struct Waterfall {
    pub w: usize,
    pub h: usize,
    pub rows: std::collections::VecDeque<(Vec<u8>, f32)>, // (codes, the row's noise floor)
    pub rgba: Vec<u8>,
    pub tex: Option<TextureHandle>,
    /// The band's full span (Hz), from the rows.
    pub f0: f64,
    pub f1: f64,
    /// The span in view (Hz); None: all of it.
    pub view: Option<(f64, f64)>,
    pub dirty: bool,
    /// What the current left-button drag does: true moves the VFO (it started on it), false pans the view.
    pub drag_vfo: Option<Drag>,
    /// The spectrum: each bin's level (dBFS), smoothed over the rows (an exponential average, as UberSDR's).
    pub trace: Vec<f32>,
    /// Its dB window, eased towards the signal (auto range), and the window drawn (at least a minimum span).
    pub auto_lo: f32,
    pub auto_hi: f32,
    pub shown_db: Option<(f32, f32)>,
}
impl Waterfall {
    pub fn new() -> Self {
        let (w, h) = (1024, 320);
        Waterfall {
            w,
            h,
            rows: Default::default(),
            rgba: vec![0; w * h * 4],
            tex: None,
            f0: 0.0,
            f1: 1.0,
            view: None,
            dirty: true,
            drag_vfo: None,
            trace: Vec::new(),
            auto_lo: -120.0,
            auto_hi: -60.0,
            shown_db: None,
        }
    }
    pub fn clear(&mut self) {
        self.rows.clear();
        self.trace.clear();
        self.shown_db = None;
        self.rgba.iter_mut().for_each(|x| *x = 0);
        self.view = None;
        self.dirty = true;
    }
    /// The span drawn (Hz).
    pub fn shown(&self) -> (f64, f64) {
        self.view.unwrap_or((self.f0, self.f1))
    }
    pub fn zoom(&self) -> f64 {
        (self.f1 - self.f0) / (self.shown().1 - self.shown().0).max(1.0)
    }
    /// Show [a, b] (clamped inside the band, at most 256x in), and redraw every row for it.
    pub fn set_view(&mut self, a: f64, b: f64) {
        let full = self.f1 - self.f0;
        if full <= 0.0 {
            return;
        }
        let w = (b - a).clamp(full / 256.0, full);
        let c = ((a + b) / 2.0).clamp(self.f0 + w / 2.0, self.f1 - w / 2.0);
        self.view = if w >= full * 0.999 { None } else { Some((c - w / 2.0, c + w / 2.0)) };
        self.redraw();
    }
    pub fn draw_row(&self, codes: &[u8], floor: f32, out: &mut [u8]) {
        let n = codes.len().max(1) as f64;
        let (a, b) = self.shown();
        let (f0, df) = (self.f0, (self.f1 - self.f0).max(1.0));
        for x in 0..self.w {
            let fa = a + (b - a) * x as f64 / self.w as f64;
            let fb = a + (b - a) * (x + 1) as f64 / self.w as f64;
            let ka = (((fa - f0) / df * n).floor().max(0.0) as usize).min(codes.len() - 1);
            let kb = (((fb - f0) / df * n).ceil() as usize).clamp(ka + 1, codes.len());
            let c = codes[ka..kb].iter().copied().max().unwrap_or(0);
            let t = ((c as f32 - floor + 6.0) / 90.0).clamp(0.0, 1.0); // 45 dB above the floor
            let [r, g, bl] = palette(t);
            out[x * 4..x * 4 + 4].copy_from_slice(&[r, g, bl, 255]);
        }
    }
    pub fn redraw(&mut self) {
        let row = self.w * 4;
        let mut rgba = std::mem::take(&mut self.rgba);
        rgba.iter_mut().for_each(|x| *x = 0);
        for (y, (codes, floor)) in self.rows.iter().enumerate().take(self.h) {
            self.draw_row(codes, *floor, &mut rgba[y * row..(y + 1) * row]);
        }
        self.rgba = rgba;
        self.dirty = true;
    }
    pub fn push(&mut self, codes: &[u8], f0: f64, f1: f64) {
        if codes.is_empty() {
            return;
        }
        if (f0 - self.f0).abs() > 1.0 || (f1 - self.f1).abs() > 1.0 {
            self.f0 = f0;
            self.f1 = f1;
            self.rows.clear();
            self.view = None;
            self.rgba.iter_mut().for_each(|x| *x = 0);
        }
        if self.rows.front().is_some_and(|r| r.0.len() != codes.len()) {
            self.rows.clear(); // (another FFT size: its rows can't share the picture)
            self.rgba.iter_mut().for_each(|x| *x = 0);
        }
        let mut sorted = codes.to_vec();
        let k = sorted.len() / 5;
        let floor = *sorted.select_nth_unstable(k).1 as f32;
        // the spectrum: the row in dBFS, averaged with the ones before (half each, as UberSDR's default smoothing)
        if self.trace.len() != codes.len() {
            self.trace = codes.iter().map(|&c| c as f32 / 2.0 - 140.0).collect();
        } else {
            for (t, &c) in self.trace.iter_mut().zip(codes) {
                *t = 0.5 * *t + 0.5 * (c as f32 / 2.0 - 140.0);
            }
        }
        self.rows.push_front((codes.to_vec(), floor));
        self.rows.truncate(self.h);
        let row = self.w * 4;
        self.rgba.copy_within(0..row * (self.h - 1), row);
        let mut top = vec![0u8; row];
        self.draw_row(codes, floor, &mut top);
        self.rgba[..row].copy_from_slice(&top);
        self.dirty = true;
    }
    pub fn texture(&mut self, ctx: &egui::Context) -> &TextureHandle {
        let img = || egui::ColorImage::from_rgba_unmultiplied([self.w, self.h], &self.rgba);
        if self.tex.is_none() {
            self.tex = Some(ctx.load_texture("waterfall", img(), TextureOptions::LINEAR));
            self.dirty = false;
        } else if self.dirty {
            let i = img();
            self.tex.as_mut().unwrap().set(i, TextureOptions::LINEAR);
            self.dirty = false;
        }
        self.tex.as_ref().unwrap()
    }
}
pub fn palette(t: f32) -> [u8; 3] {
    // black -> blue -> cyan -> yellow -> red -> white
    let stops: [(f32, [f32; 3]); 6] = [
        (0.0, [0.0, 0.0, 0.0]),
        (0.2, [0.05, 0.05, 0.45]),
        (0.45, [0.0, 0.6, 0.8]),
        (0.65, [0.95, 0.9, 0.1]),
        (0.85, [0.95, 0.2, 0.05]),
        (1.0, [1.0, 1.0, 1.0]),
    ];
    for w in stops.windows(2) {
        let ((a, ca), (b, cb)) = (w[0], w[1]);
        if t <= b {
            let u = (t - a) / (b - a);
            return [0, 1, 2].map(|i| ((ca[i] + (cb[i] - ca[i]) * u) * 255.0) as u8);
        }
    }
    [255, 255, 255]
}

/// The spectrum (UberSDR v2's way): the trace of the band's smoothed levels, columns the strongest bin under them,
/// over an opaque fill coloured by level with the waterfall's palette (hot at the top, cold at the bottom), the line
/// itself from the palette's brighter part; the dB window ranged to the signal (a low percentile for the floor, the
/// peak for the ceiling, eased 8 % a frame, at least 50 dB shown, moved only by more than 3 dB); the dB scale inside
/// at the left.
pub fn draw_spectrum(ui: &egui::Ui, wf: &mut Waterfall, r: egui::Rect, (a, b): (f64, f64), have: bool) {
    let p = ui.painter_at(r);
    p.rect_filled(r, 0.0, Color32::from_rgb(8, 10, 18));
    if !have || wf.trace.is_empty() || r.height() < 8.0 {
        return;
    }
    let n = wf.trace.len();
    let (f0, df) = (wf.f0, (wf.f1 - wf.f0).max(1.0));
    let cols = r.width().max(1.0) as usize;
    let mut lv = vec![-200.0f32; cols];
    for (x, l) in lv.iter_mut().enumerate() {
        let fa = a + (b - a) * x as f64 / cols as f64;
        let fb = a + (b - a) * (x + 1) as f64 / cols as f64;
        let ka = (((fa - f0) / df * n as f64).floor().max(0.0) as usize).min(n - 1);
        let kb = (((fb - f0) / df * n as f64).ceil() as usize).clamp(ka + 1, n);
        *l = wf.trace[ka..kb].iter().copied().fold(-200.0, f32::max);
    }
    // auto range: the floor a low percentile (strong carriers don't drag it), the ceiling the peak, both eased
    let mut sorted = lv.clone();
    sorted.sort_by(f32::total_cmp);
    let floor = sorted[sorted.len() / 10] - 3.0;
    let ceil = sorted[sorted.len() - 1] + 5.0;
    wf.auto_lo += 0.08 * (floor - wf.auto_lo);
    wf.auto_hi += 0.08 * (ceil - wf.auto_hi);
    if wf.shown_db.is_none() {
        (wf.auto_lo, wf.auto_hi) = (floor, ceil);
    }
    const MIN_SPAN: f32 = 50.0;
    let (mut lo, mut hi) = (wf.auto_lo, wf.auto_hi);
    if hi - lo < MIN_SPAN {
        let d = MIN_SPAN - (hi - lo);
        (lo, hi) = ((lo - d * 0.25).round(), (hi + d * 0.75).round());
    }
    let (lo, hi) = match wf.shown_db {
        Some((l, h)) if (l - lo).abs() <= 3.0 && (h - hi).abs() <= 3.0 => (l, h),
        _ => (lo, hi),
    };
    wf.shown_db = Some((lo, hi));
    let t_of = |db: f32| ((db - lo) / (hi - lo)).clamp(0.0, 1.0);
    let y_of = |t: f32| r.bottom() - t * r.height();
    let col = |t: f32| {
        let [cr, cg, cb] = palette(t);
        Color32::from_rgb(cr, cg, cb)
    };
    // the fill: each column from the bottom to its level, in the palette's colours by height (split at its stops)
    let stops = [0.0f32, 0.2, 0.45, 0.65, 0.85, 1.0];
    let mut mesh = egui::Mesh::default();
    let dx = r.width() / cols as f32;
    for (x, &l) in lv.iter().enumerate() {
        let t = t_of(l);
        let (xa, xb) = (r.left() + x as f32 * dx, r.left() + (x + 1) as f32 * dx);
        let mut prev = 0.0f32;
        for &s in stops.iter().skip(1).chain(std::iter::once(&t)) {
            let top = s.min(t);
            if top <= prev {
                continue;
            }
            let i = mesh.vertices.len() as u32;
            let (cb, ct) = (col(prev), col(top));
            mesh.colored_vertex(egui::pos2(xa, y_of(prev)), cb);
            mesh.colored_vertex(egui::pos2(xb, y_of(prev)), cb);
            mesh.colored_vertex(egui::pos2(xb, y_of(top)), ct);
            mesh.colored_vertex(egui::pos2(xa, y_of(top)), ct);
            mesh.add_triangle(i, i + 1, i + 2);
            mesh.add_triangle(i, i + 2, i + 3);
            prev = top;
            if top >= t {
                break;
            }
        }
    }
    p.add(egui::Shape::mesh(mesh));
    // the trace: from the palette's brighter part (so a weak signal still shows against the dark)
    for x in 1..cols {
        let (ta, tb) = (t_of(lv[x - 1]), t_of(lv[x]));
        let c = col(0.35 + 0.65 * ta.max(tb));
        p.line_segment([egui::pos2(r.left() + (x as f32 - 0.5) * dx, y_of(ta)), egui::pos2(r.left() + (x as f32 + 0.5) * dx, y_of(tb))], Stroke::new(1.25, c));
    }
    // the dB scale, inside at the left: 10, 20, 50 or 100 dB steps, the first that leaves the labels 18 px apart
    // (7 at most); a notch and the number, no unit
    let span = hi - lo;
    for step in [10.0f32, 20.0, 50.0, 100.0] {
        let k = (span / step) as usize;
        if k <= 7 && r.height() / (span / step) >= 18.0 || step == 100.0 {
            let mut db = (hi / step).floor() * step;
            while db > lo {
                let y = y_of(t_of(db));
                if y > r.top() + 6.0 && y < r.bottom() - 6.0 {
                    p.line_segment([egui::pos2(r.left(), y), egui::pos2(r.right(), y)], Stroke::new(1.0, Color32::from_white_alpha(14)));
                    p.line_segment([egui::pos2(r.left(), y), egui::pos2(r.left() + 5.0, y)], Stroke::new(1.0, Color32::from_white_alpha(160)));
                    let txt = format!("{db:.0}");
                    p.text(egui::pos2(r.left() + 9.0, y + 1.0), Align2::LEFT_CENTER, &txt, FontId::monospace(9.5), Color32::from_black_alpha(220));
                    p.text(egui::pos2(r.left() + 8.0, y), Align2::LEFT_CENTER, &txt, FontId::monospace(9.5), Color32::from_white_alpha(210));
                }
                db -= step;
            }
            break;
        }
    }
}

/// A developer's aid: with the variable `var` (krec: KREC_SCREENSHOT) set to PREFIX the window photographs itself every 4 s (PREFIX-N.ppm), for
/// checking the layout without a screen recorder's permission (KREC_SCREENSHOT_SCROLL=Y: the Play tab scrolled to Y).
/// Off unless set.
pub fn dev_screenshot(ctx: &egui::Context, var: &str) {
    use std::sync::atomic::{AtomicU32, Ordering};
    static N: AtomicU32 = AtomicU32::new(0);
    static LAST: std::sync::Mutex<Option<Instant>> = std::sync::Mutex::new(None);
    let Some(prefix) = std::env::var_os(var) else { return };
    let mut last = LAST.lock().unwrap();
    if last.is_none_or(|t| t.elapsed() >= Duration::from_secs(4)) {
        *last = Some(Instant::now());
        let prefix = prefix.to_string_lossy().into_owned();
        ctx.request_screenshot(move |image| {
            let n = N.fetch_add(1, Ordering::Relaxed);
            let mut out = format!("P6\n{} {}\n255\n", image.size[0], image.size[1]).into_bytes();
            for p in &image.pixels {
                out.extend_from_slice(&[p.r(), p.g(), p.b()]);
            }
            let _ = std::fs::write(format!("{prefix}-{n}.ppm"), out);
        });
    }
    ctx.request_repaint_after(Duration::from_millis(500));
}

/// The least half width of a symmetric mode's passband (Hz).
const SYM_MIN: f64 = 25.0;

/// A waterfall with its frequency scale, the span outside the usable 80 % shaded, the passband and the dial; click or
/// drag to tune. Shared by Live and Play.
#[allow(clippy::too_many_arguments)]
pub fn tuner(ui: &mut egui::Ui, wf: &mut Waterfall, v: &mut VfoSettings, span: (f64, f64), fallback: (f64, f64), others: &[(f64, f64, f64)], fft: &mut usize, fs: f64, spec_frac: &mut f32) -> bool {
    let ctx = ui.ctx().clone();
    let have = wf.f1 > wf.f0 + 1.0 && !wf.rows.is_empty();
    ui.horizontal_wrapped(|ui| {
        ui.label("Detail");
        egui::ComboBox::from_id_salt("fft").width(150.0).selected_text(format!("FFT {} · {:.1} Hz", *fft, crate::spectrum::bin_hz(*fft, fs))).show_ui(ui, |ui| {
            for n in crate::spectrum::SIZES {
                ui.selectable_value(fft, n, format!("FFT {n} · {:.1} Hz per bin", crate::spectrum::bin_hz(n, fs)));
            }
        })
        .response
        .on_hover_text("The waterfall's FFT, computed on this PC from the I/Q: bigger = finer detail (each row then takes longer)");
    });
    // zoom: the buttons, the wheel or a pinch (around the pointer); pan: a sideways swipe or a right-button drag
    ui.horizontal_wrapped(|ui| {
        let (a, b) = wf.shown();
        if ui.add_enabled(have, egui::Button::new("−").small()).on_hover_text("zoom out (or the mouse wheel)").clicked() {
            let c = (a + b) / 2.0;
            wf.set_view(c - (b - a), c + (b - a));
        }
        if ui.add_enabled(have, egui::Button::new("+").small()).on_hover_text("zoom in (or the mouse wheel / pinch)").clicked() {
            let c = if v.f_hz.is_finite() && v.f_hz > a && v.f_hz < b { v.f_hz } else { (a + b) / 2.0 };
            wf.set_view(c - (b - a) / 4.0, c + (b - a) / 4.0);
        }
        if ui.add_enabled(have && wf.view.is_some(), egui::Button::new("Fit").small()).on_hover_text("the whole band").clicked() {
            wf.view = None;
            wf.redraw();
        }
        if ui.add_enabled(have && v.f_hz.is_finite(), egui::Button::new("Centre on VFO").small()).clicked() {
            let h = (b - a) / 2.0;
            wf.set_view(v.f_hz - h, v.f_hz + h);
        }
        ui.label(RichText::new(format!("×{:.0} · {:.1} kHz across · click to tune, drag the VFO to move it or its edges to resize, drag elsewhere to pan, wheel or pinch to zoom", wf.zoom(), (b - a) / 1e3)).weak().size(11.0));
    });
    let (f0, f1) = if have { wf.shown() } else { fallback };
    let width = ui.available_width();
    let tex = wf.texture(&ctx).id();
    let (scale_rect, _) = ui.allocate_exact_size(Vec2::new(width, 18.0), Sense::hover());
    // spectrum above, waterfall below, a bar between them to drag (the split is the user's: 20 % at first)
    const TOTAL: f32 = 380.0;
    const BAR: f32 = 6.0;
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(width, TOTAL), Sense::click_and_drag());
    let spec_h = (*spec_frac * TOTAL).clamp(24.0, TOTAL - 60.0).round();
    let spec_rect = egui::Rect::from_min_size(rect.min, Vec2::new(width, spec_h));
    let bar_rect = egui::Rect::from_min_size(egui::pos2(rect.left(), rect.top() + spec_h), Vec2::new(width, BAR));
    let wf_rect = egui::Rect::from_min_max(egui::pos2(rect.left(), bar_rect.bottom()), rect.max);
    ui.painter().image(tex, wf_rect, egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0)), Color32::WHITE);
    draw_spectrum(ui, wf, spec_rect, if have { wf.shown() } else { fallback }, have);
    // the bar: on top of the rest (added after), so a drag there moves the split, not the VFO
    let bar = ui.interact(bar_rect.expand2(Vec2::new(0.0, 2.0)), ui.id().with("spectrum_split"), Sense::drag());
    let bar_col = if bar.hovered() || bar.dragged() { ui.visuals().widgets.hovered.bg_fill } else { ui.visuals().widgets.noninteractive.bg_fill };
    ui.painter().rect_filled(bar_rect, 0.0, bar_col);
    ui.painter().line_segment(
        [egui::pos2(bar_rect.center().x - 14.0, bar_rect.center().y), egui::pos2(bar_rect.center().x + 14.0, bar_rect.center().y)],
        Stroke::new(2.0, ui.visuals().weak_text_color()),
    );
    if bar.hovered() || bar.dragged() {
        ui.ctx().set_cursor_icon(egui::CursorIcon::ResizeVertical);
    }
    if bar.dragged() {
        if let Some(p) = bar.interact_pointer_pos() {
            *spec_frac = ((p.y - rect.top() - BAR / 2.0) / TOTAL).clamp(0.06, 0.84);
        }
    }
    let bar = bar.on_hover_text("drag: more spectrum or more waterfall");
    let _ = bar;
    if have && resp.hovered() {
        let (scroll, pinch, ptr) = ui.input(|i| (i.smooth_scroll_delta, i.zoom_delta(), i.pointer.hover_pos()));
        let at = ptr.map_or((f0 + f1) / 2.0, |p| f0 + ((p.x - rect.left()) / rect.width()) as f64 * (f1 - f0));
        let mut k = 1.0f64 / pinch as f64; // (pinch > 1: in)
        if scroll.y.abs() > scroll.x.abs() {
            k *= (-scroll.y as f64 * 0.003).exp();
        }
        if (k - 1.0).abs() > 1e-4 {
            wf.set_view(at - (at - f0) * k, at + (f1 - at) * k);
        } else if scroll.x.abs() > 0.5 {
            let d = -scroll.x as f64 / rect.width() as f64 * (f1 - f0);
            wf.set_view(f0 + d, f1 + d);
        }
        // the wheel was the waterfall's: the page around it (a scroll area) must not scroll too
        ui.input_mut(|i| i.smooth_scroll_delta = Vec2::ZERO);
    }
    if have && resp.dragged_by(egui::PointerButton::Secondary) {
        let d = -resp.drag_delta().x as f64 / rect.width() as f64 * (f1 - f0);
        wf.set_view(f0 + d, f1 + d);
    }
    let (f0, f1) = if have { wf.shown() } else { fallback };
    let x_of = |hz: f64| rect.left() + ((hz - f0) / (f1 - f0)) as f32 * rect.width();
    let hz_of = |x: f32| f0 + ((x - rect.left()) / rect.width()) as f64 * (f1 - f0);
    let painter = ui.painter_at(scale_rect.union(rect));
    let span_khz = (f1 - f0) / 1e3;
    let step = [0.1, 0.2, 0.5, 1.0, 2.0, 5.0, 10.0, 20.0, 25.0, 50.0, 100.0, 200.0].into_iter().find(|s| span_khz / s <= 12.0).unwrap_or(500.0) * 1e3;
    let dec = if step < 1e3 { 1 } else { 0 };
    let mut t = (f0 / step).ceil() * step;
    while t <= f1 {
        let x = x_of(t);
        painter.line_segment([egui::pos2(x, scale_rect.bottom() - 5.0), egui::pos2(x, scale_rect.bottom())], Stroke::new(1.0, Color32::GRAY));
        painter.text(egui::pos2(x, scale_rect.top()), Align2::CENTER_TOP, format!("{:.*}", dec, t / 1e3), FontId::monospace(11.0), Color32::GRAY);
        t += step;
    }
    let dim = Color32::from_black_alpha(110);
    let clampx = |x: f32| x.clamp(rect.left(), rect.right());
    painter.rect_filled(egui::Rect::from_min_max(rect.min, egui::pos2(clampx(x_of(span.0)), rect.bottom())), 0.0, dim);
    painter.rect_filled(egui::Rect::from_min_max(egui::pos2(clampx(x_of(span.1)), rect.top()), rect.max), 0.0, dim);
    for &(f, lo, hi) in others {
        let (a, b) = (x_of(f + lo), x_of(f + hi));
        painter.rect_filled(egui::Rect::from_min_max(egui::pos2(a.min(b), rect.top()), egui::pos2(a.max(b).max(a.min(b) + 2.0), rect.bottom())), 0.0, Color32::from_rgba_unmultiplied(255, 220, 80, 30));
        painter.line_segment([egui::pos2(x_of(f), rect.top()), egui::pos2(x_of(f), rect.bottom())], Stroke::new(1.0, Color32::from_rgb(255, 200, 60)));
    }
    let shown = v.f_hz.is_finite();
    let (pl, ph) = (x_of(v.f_hz + v.lo), x_of(v.f_hz + v.hi));
    if shown {
    painter.rect_filled(
        egui::Rect::from_min_max(egui::pos2(pl.min(ph), rect.top()), egui::pos2(pl.max(ph).max(pl.min(ph) + 2.0), rect.bottom())),
        0.0,
        Color32::from_rgba_unmultiplied(255, 255, 255, 40),
    );
    painter.line_segment([egui::pos2(x_of(v.f_hz), rect.top()), egui::pos2(x_of(v.f_hz), rect.bottom())], Stroke::new(1.5, Color32::from_rgb(255, 80, 80)));
    }
    // a click tunes; a left drag that starts on the VFO (its line or passband) moves it, elsewhere it pans the view
    // (when zoomed: with nothing to pan, a drag tunes)
    let mut clicked = false;
    let snap = if v.mode == Mode::Cw || wf.zoom() >= 8.0 { 10.0 } else { 100.0 };
    // the passband's edges: within a few pixels of one, a drag resizes it (the cursor says so)
    let (xlo, xhi) = (x_of(v.f_hz + v.lo), x_of(v.f_hz + v.hi));
    let edge_at = |x: f32| -> Option<Drag> {
        let w = (xhi - xlo).abs();
        if !shown || w < 3.0 {
            return None; // (too narrow on screen to tell one edge from the other: zoom in)
        }
        // a zone round each edge: 6 px, less on a narrow passband (a third of it), so its middle still moves it
        let zone = (w / 3.0).clamp(2.0, 6.0);
        let (dl, dh) = ((x - xlo).abs(), (x - xhi).abs());
        if dl <= zone && dl <= dh {
            Some(Drag::Lo)
        } else if dh <= zone {
            Some(Drag::Hi)
        } else {
            None
        }
    };
    if let Some(h) = resp.hover_pos() {
        if wf.drag_vfo.is_none() && edge_at(h.x).is_some() {
            ui.ctx().set_cursor_icon(egui::CursorIcon::ResizeHorizontal);
        }
    }
    if matches!(wf.drag_vfo, Some(Drag::Lo | Drag::Hi)) {
        ui.ctx().set_cursor_icon(egui::CursorIcon::ResizeHorizontal);
    }
    if resp.drag_started_by(egui::PointerButton::Primary) {
        let p = ui.input(|i| i.pointer.press_origin()).or_else(|| resp.interact_pointer_pos());
        let on_vfo = shown
            && p.is_some_and(|p| {
                let (l, r) = (pl.min(ph).min(x_of(v.f_hz)) - 6.0, pl.max(ph).max(x_of(v.f_hz)) + 6.0);
                p.x >= l && p.x <= r
            });
        wf.drag_vfo = Some(match p.and_then(|p| edge_at(p.x)) {
            Some(e) => e,
            None if on_vfo || wf.view.is_none() => Drag::Vfo,
            None => Drag::Pan,
        });
    }
    if resp.dragged_by(egui::PointerButton::Primary) {
        match wf.drag_vfo {
            Some(Drag::Pan) if have => {
                let d = -resp.drag_delta().x as f64 / rect.width() as f64 * (f1 - f0);
                wf.set_view(f0 + d, f1 + d);
            }
            Some(e @ (Drag::Lo | Drag::Hi)) => {
                if let Some(pos) = resp.interact_pointer_pos() {
                    let off = ((hz_of(pos.x) - v.f_hz) / 10.0).round() * 10.0; // (relative to the dial, 10 Hz steps)
                    if v.mode.symmetric() {
                        // (either edge sets the half width: the other mirrors it)
                        let half = (if e == Drag::Lo { -off } else { off }).clamp(SYM_MIN, 12000.0);
                        (v.lo, v.hi) = (-half, half);
                    } else if e == Drag::Lo {
                        v.lo = off.clamp(-12000.0, v.hi - 50.0);
                    } else {
                        v.hi = off.clamp(v.lo + 50.0, 12000.0);
                    }
                    clicked = true;
                }
            }
            _ => {
                if let Some(pos) = resp.interact_pointer_pos() {
                    v.f_hz = (hz_of(pos.x) / snap).round() * snap;
                    clicked = true;
                }
            }
        }
    }
    if resp.drag_stopped() {
        wf.drag_vfo = None;
    }
    if resp.clicked() {
        if let Some(pos) = resp.interact_pointer_pos() {
            if edge_at(pos.x).is_none() {
                // (a click on a passband edge is the start of resizing it, not a retune)
                v.f_hz = (hz_of(pos.x) / snap).round() * snap;
                clicked = true;
            }
        }
    }
    // when zoomed: a bar showing where the view is in the band; drag it (or click) to move along
    if have && wf.view.is_some() {
        let (bar, br) = ui.allocate_exact_size(Vec2::new(width, 10.0), Sense::click_and_drag());
        let p = ui.painter_at(bar);
        p.rect_filled(bar, 3.0, ui.visuals().extreme_bg_color);
        let full = wf.f1 - wf.f0;
        let (a, b) = wf.shown();
        let xa = bar.left() + ((a - wf.f0) / full) as f32 * bar.width();
        let xb = bar.left() + ((b - wf.f0) / full) as f32 * bar.width();
        p.rect_filled(egui::Rect::from_min_max(egui::pos2(xa, bar.top()), egui::pos2(xb.max(xa + 6.0), bar.bottom())), 3.0, ui.visuals().widgets.active.bg_fill);
        if v.f_hz.is_finite() {
            let xv = bar.left() + ((v.f_hz - wf.f0) / full) as f32 * bar.width();
            p.line_segment([egui::pos2(xv, bar.top()), egui::pos2(xv, bar.bottom())], Stroke::new(1.5, Color32::from_rgb(255, 80, 80)));
        }
        if br.dragged() || br.clicked() {
            if let Some(pos) = br.interact_pointer_pos() {
                let c = wf.f0 + ((pos.x - bar.left()) / bar.width()) as f64 * full;
                let h = (b - a) / 2.0;
                wf.set_view(c - h, c + h);
            }
        }
        br.on_hover_text("where the view is in the band: drag to move along");
    }
    if let Some(h) = resp.hover_pos() {
        resp.clone().on_hover_text_at_pointer(fmt_freq(hz_of(h.x)));
    }
    clicked
}

/// The dial, mode, passband, AGC, NB / notch / NR, squelch, volume and meter (shared by Live and Play). Returns true
/// when the volume changed.
///
/// `nr`: the noise reduction the program runs on what is heard (nr.rs), chosen here.
pub fn demod_controls(ui: &mut egui::Ui, v: &mut VfoSettings, span: (f64, f64), volume: &mut f32, meter: &ko_dsp::Meter, nr: &mut crate::nr::NrChoice) -> bool {
    ui.horizontal_wrapped(|ui| {
        // the dial: typed into, taken on Enter or Go (not as each digit goes in: "7" on the way to "7074" would tune to
        // 7 kHz); while not being edited it shows where the receiver is
        ui.label("Dial");
        // (what's typed is kept until Enter or Go takes it, Esc drops it, or the receiver is tuned some other way: the
        // waterfall, a dial button. Not dropped on losing focus: pressing Go takes the focus a frame before its click.)
        let id = ui.make_persistent_id("dial_text");
        let shown = format!("{:.3}", v.f_hz / 1e3);
        let (mut text, was_hz) = ui.data_mut(|d| d.get_temp::<(String, f64)>(id)).unwrap_or_else(|| (shown.clone(), v.f_hz));
        if was_hz != v.f_hz {
            text = shown.clone();
        }
        let r = ui.add(egui::TextEdit::singleline(&mut text).desired_width(90.0).hint_text("kHz"));
        let enter = r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
        if r.has_focus() && ui.input(|i| i.key_pressed(egui::Key::Escape)) || r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Escape)) {
            text = shown.clone();
        }
        ui.label("kHz");
        let go = ui.button("Go").on_hover_text("tune to the frequency typed (or press Enter)").clicked();
        if enter || go {
            if let Some(hz) = parse_dial(&text) {
                v.f_hz = hz.clamp(span.0, span.1);
            }
            text = format!("{:.3}", v.f_hz / 1e3);
        }
        ui.data_mut(|d| d.insert_temp(id, (text, v.f_hz)));
        ui.separator();
        let mut mode = v.mode;
        egui::ComboBox::from_id_salt("mode").selected_text(mode.label()).show_ui(ui, |ui| {
            for md in Mode::ALL {
                ui.selectable_value(&mut mode, md, md.label());
            }
        });
        if mode != v.mode {
            v.mode = mode;
            (v.lo, v.hi) = mode.default_passband();
        }
        ui.label("passband");
        if v.mode.symmetric() {
            // (a mode that lies evenly about the dial: one edge changed, the other follows; a passband that came in
            // lopsided, from settings kept before this, is evened out at its width)
            if v.lo != -v.hi {
                let half = ((v.hi - v.lo).abs() / 2.0).clamp(SYM_MIN, 12000.0);
                (v.lo, v.hi) = (-half, half);
            }
            let tip = "This mode's signal lies evenly about the dial, so the two edges move together.";
            if ui.add(egui::DragValue::new(&mut v.lo).speed(10.0).range(-12000.0..=-SYM_MIN).suffix(" Hz")).on_hover_text(tip).changed() {
                v.hi = -v.lo;
            }
            if ui.add(egui::DragValue::new(&mut v.hi).speed(10.0).range(SYM_MIN..=12000.0).suffix(" Hz")).on_hover_text(tip).changed() {
                v.lo = -v.hi;
            }
        } else {
            ui.add(egui::DragValue::new(&mut v.lo).speed(10.0).range(-12000.0..=12000.0).suffix(" Hz"));
            ui.add(egui::DragValue::new(&mut v.hi).speed(10.0).range(-12000.0..=12000.0).suffix(" Hz"));
        }
        if v.mode == Mode::Cw {
            ui.label("pitch");
            ui.add(egui::DragValue::new(&mut v.cw_pitch).speed(10.0).range(200.0..=1500.0).suffix(" Hz"));
        }
    });
    ui.horizontal_wrapped(|ui| {
        ui.label("AGC");
        egui::ComboBox::from_id_salt("agc").selected_text(format!("{:?}", v.agc)).show_ui(ui, |ui| {
            ui.selectable_value(&mut v.agc, Agc::Slow, "Slow");
            ui.selectable_value(&mut v.agc, Agc::Fast, "Fast");
            ui.selectable_value(&mut v.agc, Agc::Manual, "Manual");
        });
        if v.agc == Agc::Manual {
            ui.add(egui::Slider::new(&mut v.manual_gain_db, 0.0..=100.0).text("gain dB"));
        } else {
            ui.add(egui::Slider::new(&mut v.agc_max_gain_db, 20.0..=100.0).text("max gain dB"));
        }
        ui.checkbox(&mut v.nb, "NB");
        ui.checkbox(&mut v.anf, "notch");
        // (kweb's own NR, an LMS line enhancer, is not offered: the networks do far more)
        v.nr = false;
        crate::nr::nr_control(ui, nr);
        if v.mode == Mode::Nfm {
            ui.checkbox(&mut v.deemph, "de-emphasis");
        }
        ui.separator();
        ui.label("squelch");
        egui::ComboBox::from_id_salt("sq").selected_text(format!("{:?}", v.squelch)).show_ui(ui, |ui| {
            for (s, l) in [(Squelch::Off, "Off"), (Squelch::Level, "Level"), (Squelch::Noise, "Noise"), (Squelch::Snr, "SNR")] {
                ui.selectable_value(&mut v.squelch, s, l);
            }
        });
        if v.squelch != Squelch::Off {
            ui.add(egui::DragValue::new(&mut v.sq_thr).speed(0.5));
        }
    });
    ui.horizontal_wrapped(|ui| {
        ui.label("Volume");
        let changed = ui.add(egui::Slider::new(volume, 0.0..=1.5).show_value(false)).changed();
        ui.separator();
        let lvl = ((meter.level_db + 130.0) / 100.0).clamp(0.0, 1.0);
        // (monospace, the numbers padded: the text keeps its place in the bar as they change)
        ui.add(egui::ProgressBar::new(lvl).desired_width(260.0).text(
            RichText::new(format!("signal {:>6.1} dBFS  SNR {:>5.1} dB", meter.level_db.clamp(-999.9, 99.9), meter.snr_db.clamp(-99.9, 999.9))).monospace(),
        ));
        if !meter.in_window && meter.channels > 0 {
            ui.colored_label(AMBER, "outside the usable span: muted");
        }
        changed
    })
    .inner
}

/// A typed dial frequency in Hz: kHz by default ("7074", "7074.5"), or with a unit ("7.074 MHz", "7074 kHz",
/// "7074000 Hz"); spaces and commas as digit groups ignored. None if it isn't a number.
pub fn parse_dial(s: &str) -> Option<f64> {
    let t: String = s.trim().chars().filter(|c| !c.is_whitespace() && *c != ',').collect::<String>().to_ascii_lowercase();
    let (num, mult) = if let Some(n) = t.strip_suffix("mhz") {
        (n, 1e6)
    } else if let Some(n) = t.strip_suffix("khz") {
        (n, 1e3)
    } else if let Some(n) = t.strip_suffix("hz") {
        (n, 1.0)
    } else if let Some(n) = t.strip_suffix('m') {
        (n, 1e6)
    } else if let Some(n) = t.strip_suffix('k') {
        (n, 1e3)
    } else {
        (t.as_str(), 1e3)
    };
    let v: f64 = num.parse().ok()?;
    (v.is_finite() && v > 0.0).then_some(v * mult)
}

#[cfg(test)]
mod dial_tests {
    use super::parse_dial;
    #[test]
    fn dial_forms() {
        assert_eq!(parse_dial("7074"), Some(7_074_000.0));
        assert_eq!(parse_dial(" 7074.5 "), Some(7_074_500.0));
        assert_eq!(parse_dial("7.074 MHz"), Some(7_074_000.0));
        assert_eq!(parse_dial("7074 kHz"), Some(7_074_000.0));
        assert_eq!(parse_dial("7,074,000 Hz"), Some(7_074_000.0));
        assert_eq!(parse_dial("14.074m"), Some(14_074_000.0));
        assert_eq!(parse_dial("abc"), None);
        assert_eq!(parse_dial(""), None);
    }
}
