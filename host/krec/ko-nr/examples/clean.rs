//! A file through the noise reduction, to judge it: `clean MODEL IN OUT [STRENGTH]`, raw 32-bit float mono at
//! 24 kS/s in and out; MODEL one of voice, voice-light, cw, cw-light; STRENGTH 0 to 1 (default 1).
use ko_nr::{Model, Nr};

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let model = match a.get(1).map(String::as_str) {
        Some("voice") => Model::Voice,
        Some("voice-light") => Model::VoiceLight,
        Some("cw") => Model::Cw,
        Some("cw-light") => Model::CwLight,
        _ => {
            eprintln!("usage: clean voice|voice-light|cw|cw-light IN OUT [STRENGTH]   (raw f32 mono, 24 kS/s)");
            std::process::exit(2);
        }
    };
    let raw = std::fs::read(&a[2]).expect("the input file");
    let x: Vec<f32> = raw.chunks_exact(4).map(|b| f32::from_le_bytes(b.try_into().unwrap())).collect();
    let mut nr = Nr::new(model, 24000).expect("the model");
    nr.set_strength(a.get(4).and_then(|s| s.parse().ok()).unwrap_or(1.0));
    let t0 = std::time::Instant::now();
    let mut y = Vec::with_capacity(x.len());
    nr.process_all(&x, &mut y);
    let secs = x.len() as f64 / 24000.0;
    eprintln!("{}: {secs:.1} s of audio in {:.2} s ({:.1} % of one core)", model.label(), t0.elapsed().as_secs_f64(), 100.0 * t0.elapsed().as_secs_f64() / secs);
    std::fs::write(&a[3], y.iter().flat_map(|v| v.to_le_bytes()).collect::<Vec<u8>>()).expect("the output file");
}
