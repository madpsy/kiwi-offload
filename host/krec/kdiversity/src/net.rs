//! The Kiwis: one kbridge connection per Kiwi (one for both when A and B are the same Kiwi: the loopback test), each
//! carrying two slices: the reference (narrow, centred on the leaked reference carrier) and the listening slice. The
//! events go to the DSP thread as [`NetMsg`]s, the samples batched per stream.

use ko_proto::{Client, Event, KiwiInfo, Request, Route, SliceStatus, TimeMap, DEFAULT_PORT, TIME_SLICE};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Receiver, Sender, TryRecvError};
use std::sync::Arc;
use std::time::{Duration, Instant};

/// The four streams: Kiwi A's reference and listening slices, then Kiwi B's. A stream's number is also its slice id.
pub const REF_A: usize = 0;
pub const LISTEN_A: usize = 1;
pub const REF_B: usize = 2;
pub const LISTEN_B: usize = 3;
pub fn kiwi_of(stream: usize) -> usize {
    stream / 2
}
pub fn is_ref(stream: usize) -> bool {
    stream % 2 == 0
}

/// The reference slice's requested width: the narrowest kbridge gives (its largest R).
pub const REF_WIDTH_HZ: f64 = 2000.0;
/// Mantissa bits: the most dynamic range (a null is only as deep as the quieter of the two inputs allows).
const BITS: u8 = 16;

pub enum NetMsg {
    /// Kiwi `kiwi`'s connection: `ok` false while down (the text says why).
    Link { kiwi: usize, ok: bool, text: String },
    Info { kiwi: usize, info: Box<KiwiInfo> },
    Time { kiwi: usize, map: TimeMap },
    /// Datagrams lost on the way from the Kiwi so far.
    Lost { kiwi: usize, lost: u64 },
    /// Something for the window's messages.
    Note { kiwi: usize, text: String },
    /// The stream now runs at this rate (nominal), centre, and spacing of its samples in the source's ticks (a Kiwi:
    /// 2R ADC ticks; UberSDR: 1e9 / rate ns), R a Kiwi's decimation (its filters' delay; 0 for others); its samples
    /// start at its next [`NetMsg::Segment`].
    Slice { stream: usize, fs_nom: f64, fc: f64, r: u32, tps: f64 },
    /// What the source's ticks are: their width in bits (a Kiwi's ADC tick count: 48; UberSDR's nanoseconds: 64).
    Clock { kiwi: usize, tick_bits: u32, kind: &'static str },
    Refused { stream: usize, msg: String },
    /// A new configuration of the stream's DDC has started: sample 0 of it left the ADC at `rtick` (plus the filters'
    /// delay, from the time map).
    Segment { stream: usize, rtick: u64, r: u32 },
    /// Samples `index ..` of the stream's current segment.
    Samples { stream: usize, index: u64, iq: Vec<[i16; 2]> },
}

#[derive(Clone, Debug)]
pub enum NetCmd {
    /// The listening slices' centre and usable width.
    Listen { center_hz: f64, width_hz: f64 },
}

/// "host" or "host:port".
pub fn split_host(s: &str) -> (String, u16) {
    let s = s.trim();
    match s.rsplit_once(':') {
        Some((h, p)) if !h.is_empty() && p.parse::<u16>().is_ok() => (h.to_string(), p.parse().unwrap()),
        _ => (s.to_string(), DEFAULT_PORT),
    }
}

pub struct Link {
    pub stop: Arc<AtomicBool>,
    pub cmd: Sender<NetCmd>,
}

/// Run one Kiwi's connection (reconnecting until `stop`): `kiwis` are the Kiwi numbers it serves (`[0]`, `[1]`, or
/// `[0, 1]` for the loopback test, where one Kiwi stands in for both).
pub fn spawn(host: String, kiwis: Vec<usize>, listen: (f64, f64), ref_hz: Option<f64>, out: Sender<NetMsg>) -> Link {
    let stop = Arc::new(AtomicBool::new(false));
    let (tx, rx) = std::sync::mpsc::channel();
    let st = stop.clone();
    std::thread::Builder::new()
        .name(format!("kdiversity net {host}"))
        .spawn(move || {
            let mut listen = listen;
            while !st.load(Ordering::Relaxed) {
                let r = session(&host, &kiwis, &mut listen, ref_hz, &out, &rx, &st);
                for &k in &kiwis {
                    let _ = out.send(NetMsg::Link { kiwi: k, ok: false, text: r.clone().err().unwrap_or_else(|| "disconnected".into()) });
                }
                if st.load(Ordering::Relaxed) {
                    break;
                }
                // (commands sent while down: the last of each kind wins)
                let t = Instant::now();
                while t.elapsed() < Duration::from_secs(3) && !st.load(Ordering::Relaxed) {
                    std::thread::sleep(Duration::from_millis(100));
                }
                while let Ok(c) = rx.try_recv() {
                    match c {
                        NetCmd::Listen { center_hz, width_hz } => listen = (center_hz, width_hz),
                    }
                }
            }
        })
        .unwrap();
    Link { stop, cmd: tx }
}

/// Batches of samples per stream (one message per group would be ~10 000 a second).
struct Batch {
    index: u64,
    iq: Vec<[i16; 2]>,
}
const BATCH: usize = 2048;

fn session(host: &str, kiwis: &[usize], listen: &mut (f64, f64), ref_hz: Option<f64>, out: &Sender<NetMsg>, rx: &Receiver<NetCmd>, stop: &AtomicBool) -> Result<(), String> {
    let (h, port) = split_host(host);
    let mut c = Client::connect(&h, port, Duration::from_secs(5)).map_err(|e| format!("can't connect to {h}:{port}: {e}"))?;
    let label = if kiwis.len() == 2 { "kdiversity (A and B)".to_string() } else { format!("kdiversity {}", if kiwis[0] == 0 { "A" } else { "B" }) };
    let _ = c.label(None, &label);
    for &k in kiwis {
        let _ = out.send(NetMsg::Clock { kiwi: k, tick_bits: 48, kind: "KiwiSDR" });
        let _ = out.send(NetMsg::Link { kiwi: k, ok: true, text: format!("connected to {h}:{port}") });
    }
    // kbridge's standing slices arrive as "current" once data flows: they go (their DDCs and bandwidth are ours now)
    let mut standing: Vec<u32> = Vec::new();
    let t0 = Instant::now();
    while t0.elapsed() < Duration::from_millis(1500) {
        c.poll(Duration::from_millis(100), &mut |e| {
            if let Event::Slice(m) = e {
                if m.msg == "current" && m.slice < TIME_SLICE && !standing.contains(&m.slice) {
                    standing.push(m.slice);
                }
            }
        })
        .map_err(|e| e.to_string())?;
    }
    for &s in &standing {
        c.send(&Request::delete(s)).map_err(|e| e.to_string())?;
    }
    c.send(&Request::time(true)).map_err(|e| e.to_string())?;
    let _ = c.send(&Request::info());
    // (no reference slices when the receivers' clocks are taken as locked)
    let streams: Vec<usize> = kiwis.iter().flat_map(|&k| [2 * k, 2 * k + 1]).filter(|&s| !is_ref(s) || ref_hz.is_some()).collect();
    let set = |c: &mut Client, s: usize, listen: (f64, f64), ref_hz: Option<f64>| -> Result<(), String> {
        let (f, w) = if is_ref(s) { (ref_hz.unwrap_or(0.0), REF_WIDTH_HZ) } else { listen };
        c.send(&Request::set(s as u32, f, w, Route::Auto, BITS)).map_err(|e| e.to_string())?;
        let _ = c.label(Some(s as u32), &format!("kdiversity {} {}", if kiwi_of(s) == 0 { "A" } else { "B" }, if is_ref(s) { "reference" } else { "listen" }));
        Ok(())
    };
    for &s in &streams {
        set(&mut c, s, *listen, ref_hz)?;
    }

    // per DDC: which stream it carries and the epoch of that configuration (KOS1 rel, 8 bits as the marker's)
    let mut ddc_stream: [Option<usize>; 16] = [None; 16];
    let mut want_epoch: [Option<u8>; 16] = [None; 16];
    let mut seg_open: [bool; 16] = [false; 16];
    let mut acked = [false; 4];
    let mut batch: Vec<Option<Batch>> = (0..4).map(|_| None).collect();
    let mut t_info = Instant::now();
    let mut lost_sent = 0u64;
    let flush = |b: &mut Option<Batch>, s: usize| {
        if let Some(b) = b.take() {
            if !b.iq.is_empty() {
                let _ = out.send(NetMsg::Samples { stream: s, index: b.index, iq: b.iq });
            }
        }
    };
    while !stop.load(Ordering::Relaxed) {
        loop {
            match rx.try_recv() {
                Ok(NetCmd::Listen { center_hz, width_hz }) => {
                    *listen = (center_hz, width_hz);
                    for &s in streams.iter().filter(|&&s| !is_ref(s)) {
                        set(&mut c, s, *listen, ref_hz)?;
                    }
                }
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => return Ok(()),
            }
        }
        if t_info.elapsed() >= Duration::from_secs(5) {
            let _ = c.send(&Request::info());
            t_info = Instant::now();
        }
        c.poll(Duration::from_millis(50), &mut |e| match e {
            Event::Info(i) => {
                for &k in kiwis {
                    let _ = out.send(NetMsg::Info { kiwi: k, info: i.clone() });
                }
            }
            Event::Time(t) => {
                for &k in kiwis {
                    let _ = out.send(NetMsg::Time { kiwi: k, map: t });
                }
            }
            Event::Slice(m) => {
                if m.slice == TIME_SLICE {
                    if m.status == SliceStatus::Rejected {
                        for &k in kiwis {
                            let _ = out.send(NetMsg::Link { kiwi: k, ok: false, text: format!("this kbridge has no time frames ({}): it is too old for kdiversity", m.msg) });
                        }
                    }
                    return;
                }
                let s = m.slice as usize;
                if !streams.contains(&s) {
                    return;
                }
                match m.status {
                    SliceStatus::Active => {
                        acked[s] = true;
                        if let Some(d) = m.ddc {
                            for x in ddc_stream.iter_mut().filter(|x| **x == Some(s)) {
                                *x = None;
                            }
                            ddc_stream[d as usize] = Some(s);
                            want_epoch[d as usize] = Some((m.rel & 0xff) as u8);
                            seg_open[d as usize] = false;
                            flush(&mut batch[s], s);
                            let _ = out.send(NetMsg::Slice { stream: s, fs_nom: m.fs, fc: m.freq_hz, r: m.r, tps: 2.0 * m.r as f64 });
                        }
                    }
                    SliceStatus::Rejected => {
                        let _ = out.send(NetMsg::Refused { stream: s, msg: m.msg.clone() });
                    }
                    SliceStatus::Deleted | SliceStatus::Preempted if acked[s] && m.msg != "moved away" => {
                        if let Some(d) = m.ddc {
                            if ddc_stream[d as usize] == Some(s) {
                                ddc_stream[d as usize] = None;
                            }
                        }
                        let _ = out.send(NetMsg::Refused { stream: s, msg: format!("kbridge stopped it: {}", m.msg) });
                    }
                    _ => {}
                }
            }
            Event::Marker(m) => {
                let d = m.ddc as usize;
                let Some(s) = ddc_stream[d] else { return };
                if want_epoch[d].is_some_and(|e| e != m.epoch) {
                    return; // (the DDC's previous configuration)
                }
                flush(&mut batch[s], s);
                seg_open[d] = true;
                let _ = out.send(NetMsg::Segment { stream: s, rtick: m.rtick, r: m.r });
            }
            Event::Samples { ddc, index, iq, .. } => {
                let d = ddc as usize;
                let Some(s) = ddc_stream[d] else { return };
                if !seg_open[d] {
                    return;
                }
                let b = &mut batch[s];
                if b.as_ref().is_some_and(|b| b.index + b.iq.len() as u64 != index) {
                    flush(b, s);
                }
                let b = b.get_or_insert_with(|| Batch { index, iq: Vec::with_capacity(BATCH + 64) });
                b.iq.extend_from_slice(iq);
                if b.iq.len() >= BATCH {
                    flush(&mut batch[s], s);
                }
            }
            Event::Gap { .. } => {} // (the next samples' index says where they go)
        })
        .map_err(|e| e.to_string())?;
        for &s in &streams {
            flush(&mut batch[s], s);
        }
        let lost = c.decoder.stats.lost;
        if lost != lost_sent {
            lost_sent = lost;
            for &k in kiwis {
                let _ = out.send(NetMsg::Lost { kiwi: k, lost });
            }
        }
    }
    for &s in &streams {
        let _ = c.send(&Request::delete(s as u32));
    }
    let _ = c.send(&Request::time(false));
    let _ = c.poll(Duration::from_millis(200), &mut |_| {});
    Ok(())
}
