//! UberSDR as a source: its WebSocket I/Q (PCM v4, `pcm4`), as its own clients speak it (ka9q_ubersdr:
//! handleConnectionCheck, HandleWebSocket; clients/iq-recorder, soapy_driver, ubersdr-audio).
//!
//! - `POST /connection` `{"user_session_id": <v4 UUID>, "password": ...}` with a User-Agent (the server keeps it
//!   against the UUID, and /ws refuses a UUID without one). The answer: `allowed` (or `reason`), `bypassed`,
//!   `allowed_iq_modes` (the wide modes this client may use: iq48, iq96, iq192, iq384; plain `iq`, 12 kHz, is never
//!   listed and always allowed), `vfos` (sockets per UUID: vfo=0 the primary, 1.. secondaries, which may use plain `iq`
//!   only), `max_session_time`.
//! - `GET /ws?frequency=&mode=&user_session_id=&format=pcm-zstd&version=4[&password=][&vfo=]`: binary frames are PCM4
//!   packets (decoded in order, every one), text frames JSON (`status`, `error`, `pong`, `agc_updated`...). A refusal
//!   after the upgrade is a text `{"type":"error"}` and the socket closes.
//! - On the socket: `{"type":"set_agc","agcEnable":false}` (radiod's I/Q presets have AGC on: each channel's gain would
//!   wander on its own; off, it stays where it was), `{"type":"tune","frequency":N}` (the channel keeps its phase
//!   running), `{"type":"ping"}` every 20 s (I/Q sessions have no idle timeout; this is for the network).
//!
//! Timing: each packet's timestamp is the capture time (ns, the host's GPS-disciplined clock) of its first sample,
//! from radiod's RTP sample count; no sequence numbers. A packet the server dropped shows as a timestamp further on
//! than the samples so far account for.

use crate::pcm4::{Header, StreamDecoder};
use std::io::{Read, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::time::{Duration, Instant};
use tungstenite::{client::IntoClientRequest, stream::MaybeTlsStream, Message, WebSocket};

pub const USER_AGENT: &str = concat!("kdiversity/", env!("CARGO_PKG_VERSION"));
pub const DEFAULT_PORT: u16 = 8080;

/// The I/Q modes and their rates (plain `iq` always allowed; the wide ones as /connection says).
pub const MODES: [(&str, u32); 5] = [("iq", 12_000), ("iq48", 48_000), ("iq96", 96_000), ("iq192", 192_000), ("iq384", 384_000)];

/// A random version-4 UUID, lower case (the server's pattern: version 1-5, RFC variant).
pub fn uuid4() -> String {
    use std::collections::hash_map::RandomState;
    use std::hash::{BuildHasher, Hasher};
    let mut b = [0u8; 16];
    for (i, c) in b.chunks_mut(8).enumerate() {
        let mut h = RandomState::new().build_hasher();
        h.write_u128(std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).unwrap_or_default().as_nanos());
        h.write_usize(i);
        c.copy_from_slice(&h.finish().to_le_bytes());
    }
    b[6] = (b[6] & 0x0f) | 0x40;
    b[8] = (b[8] & 0x3f) | 0x80;
    let x: String = b.iter().map(|v| format!("{v:02x}")).collect();
    format!("{}-{}-{}-{}-{}", &x[0..8], &x[8..12], &x[12..16], &x[16..20], &x[20..32])
}

#[derive(Debug, Clone, Default, serde::Deserialize)]
#[serde(default)]
pub struct Admission {
    pub allowed: bool,
    pub reason: Option<String>,
    pub bypassed: bool,
    pub allowed_iq_modes: Option<Vec<String>>,
    pub vfos: Option<u32>,
    pub max_session_time: i64,
    pub client_ip: String,
}
impl Admission {
    /// Whether this client may open `mode` (plain `iq`: always).
    pub fn may(&self, mode: &str) -> bool {
        mode == "iq" || self.allowed_iq_modes.as_ref().is_some_and(|m| m.iter().any(|x| x == mode))
    }
}

/// "host", "host:port" (default 8080).
pub fn split_host(s: &str) -> (String, u16) {
    let s = s.trim();
    match s.rsplit_once(':') {
        Some((h, p)) if !h.is_empty() && p.parse::<u16>().is_ok() => (h.to_string(), p.parse().unwrap()),
        _ => (s.to_string(), DEFAULT_PORT),
    }
}

fn urlenc(s: &str) -> String {
    s.bytes()
        .map(|b| match b {
            b'A'..=b'Z' | b'a'..=b'z' | b'0'..=b'9' | b'-' | b'_' | b'.' | b'~' => (b as char).to_string(),
            _ => format!("%{b:02X}"),
        })
        .collect()
}

/// `POST /connection` (plain HTTP/1.1: the body is a few dozen bytes).
pub fn admit(host: &str, port: u16, uuid: &str, password: &str) -> Result<Admission, String> {
    let mut body = serde_json::json!({ "user_session_id": uuid });
    if !password.is_empty() {
        body["password"] = serde_json::Value::String(password.to_string());
    }
    let body = body.to_string();
    let addr = (host, port).to_socket_addrs().map_err(|e| format!("{host}: {e}"))?.next().ok_or(format!("{host}: no address"))?;
    let mut s = TcpStream::connect_timeout(&addr, Duration::from_secs(5)).map_err(|e| format!("can't connect to {host}:{port}: {e}"))?;
    s.set_read_timeout(Some(Duration::from_secs(10))).ok();
    let req = format!(
        "POST /connection HTTP/1.1\r\nHost: {host}:{port}\r\nUser-Agent: {USER_AGENT}\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
        body.len()
    );
    s.write_all(req.as_bytes()).map_err(|e| e.to_string())?;
    let mut resp = Vec::new();
    s.read_to_end(&mut resp).map_err(|e| format!("{host}: /connection: {e}"))?;
    let text = String::from_utf8_lossy(&resp);
    let (head, rest) = text.split_once("\r\n\r\n").ok_or("/connection: no HTTP body")?;
    // (chunked or not: the JSON object is what's between the first { and the last })
    let json = match (rest.find('{'), rest.rfind('}')) {
        (Some(a), Some(b)) if b > a => &rest[a..=b],
        _ => return Err(format!("/connection: {}", head.lines().next().unwrap_or(""))),
    };
    let a: Admission = serde_json::from_str(json).map_err(|e| format!("/connection: {e}"))?;
    if !a.allowed {
        return Err(format!("refused: {}", a.reason.clone().unwrap_or_default()));
    }
    Ok(a)
}

/// What a socket delivers.
pub enum Item {
    /// A packet: its header and samples (interleaved I/Q, as int16).
    Packet(Header, Vec<i16>),
    /// A JSON text message (`status`, `pong`, `agc_updated`...).
    Text(serde_json::Value),
}

/// One I/Q channel: a socket and its decoder.
pub struct Channel {
    ws: WebSocket<MaybeTlsStream<TcpStream>>,
    dec: StreamDecoder,
    t_ping: Instant,
    pub mode: String,
}

impl Channel {
    /// Open channel `vfo` (0: the primary) of session `uuid` in `mode` at `freq` Hz, AGC off.
    pub fn open(host: &str, port: u16, uuid: &str, password: &str, mode: &str, freq: u64, vfo: u32) -> Result<Channel, String> {
        let mut url = format!("ws://{host}:{port}/ws?frequency={freq}&mode={mode}&user_session_id={uuid}&format=pcm-zstd&version=4");
        if !password.is_empty() {
            url += &format!("&password={}", urlenc(password));
        }
        if vfo > 0 {
            url += &format!("&vfo={vfo}");
        }
        let mut req = url.into_client_request().map_err(|e| e.to_string())?;
        req.headers_mut().insert("User-Agent", USER_AGENT.parse().unwrap());
        let addr = (host, port).to_socket_addrs().map_err(|e| e.to_string())?.next().ok_or("no address")?;
        let tcp = TcpStream::connect_timeout(&addr, Duration::from_secs(5)).map_err(|e| format!("can't connect to {host}:{port}: {e}"))?;
        tcp.set_nodelay(true).ok();
        let (mut ws, _) = tungstenite::client::client(req, MaybeTlsStream::Plain(tcp)).map_err(|e| format!("/ws: {e}"))?;
        if let MaybeTlsStream::Plain(t) = ws.get_mut() {
            t.set_read_timeout(Some(Duration::from_millis(100))).ok();
        }
        // (AGC stays on, as the preset has it, until the gain has settled: see Level)
        Ok(Channel { ws, dec: StreamDecoder::new(), t_ping: Instant::now(), mode: mode.to_string() })
    }
    pub fn send(&mut self, v: serde_json::Value) -> Result<(), String> {
        self.ws.send(Message::Text(v.to_string().into())).map_err(|e| e.to_string())
    }
    /// AGC on or off: off, radiod keeps the gain it had.
    pub fn agc(&mut self, on: bool) -> Result<(), String> {
        self.send(serde_json::json!({ "type": "set_agc", "agcEnable": on }))
    }
    /// Retune (the channel carries on: same rate, its phase continuous).
    pub fn tune(&mut self, freq: u64) -> Result<(), String> {
        self.send(serde_json::json!({ "type": "tune", "frequency": freq }))
    }
    /// The next item, or None if nothing came within the socket's 100 ms. Pings every 20 s.
    pub fn next(&mut self) -> Result<Option<Item>, String> {
        if self.t_ping.elapsed() >= Duration::from_secs(20) {
            self.t_ping = Instant::now();
            self.send(serde_json::json!({ "type": "ping" }))?;
        }
        match self.ws.read() {
            Ok(Message::Binary(b)) => {
                let (h, s) = self.dec.decode(&b).map_err(|e| format!("I/Q stream: {e}"))?;
                Ok(Some(Item::Packet(h, s)))
            }
            Ok(Message::Text(t)) => {
                let v: serde_json::Value = serde_json::from_str(&t).unwrap_or(serde_json::Value::Null);
                if v["type"] == "error" {
                    return Err(format!("UberSDR: {}", v["error"].as_str().unwrap_or("error")));
                }
                Ok(Some(Item::Text(v)))
            }
            Ok(Message::Close(f)) => Err(format!("UberSDR closed the socket{}", f.map(|f| format!(": {}", f.reason)).unwrap_or_default())),
            Ok(_) => Ok(None),
            Err(tungstenite::Error::Io(e)) if matches!(e.kind(), std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut) => Ok(None),
            Err(e) => Err(e.to_string()),
        }
    }
    pub fn set_timeout(&mut self, d: Duration) {
        if let MaybeTlsStream::Plain(t) = self.ws.get_mut() {
            t.set_read_timeout(Some(d)).ok();
        }
    }
    pub fn close(mut self) {
        let _ = self.ws.close(None);
        let _ = self.ws.flush();
    }
}

/// Sample positions from timestamps: counts samples, and places a packet whose timestamp says samples are missing
/// (the server dropped packets for a slow client) after a gap of that many. A timestamp within 3 samples of where the
/// count says is taken as the count (radiod's capture-time anchor is re-estimated now and then, moving timestamps by
/// about a sample); one that goes backwards, or the first, starts a new count.
///
/// The arithmetic is against an integer anchor (the first timestamp and its index): nanoseconds since 1970 are ~1.8e18,
/// where an f64 resolves only 256 ns, so a running f64 expectation would drift a little every packet.
#[derive(Default)]
pub struct Placer {
    next: u64,
    anchor: Option<(u64, u64)>, // (timestamp ns, index)
    rate: f64,
    /// Packets placed after a gap, and the samples missing in all.
    pub gaps: u64,
    pub missing: u64,
    pub reanchors: u64,
    /// The previous packet's size (frames).
    last_frames: u64,
}
impl Placer {
    /// The index of this packet's first frame (I/Q pair), and whether a new count starts here. A packet without a
    /// timestamp (0) is taken to follow on.
    pub fn place(&mut self, ts_ns: u64, frames: u64, rate: f64) -> (u64, bool) {
        let mut fresh = false;
        match self.anchor {
            Some(_) if rate == self.rate && ts_ns == 0 => {}
            Some((t0, i0)) if rate == self.rate => {
                // samples the timestamp is ahead of the count
                let dt = ts_ns.wrapping_sub(t0) as i64 as f64; // (small: since the anchor)
                let off = dt * rate / 1e9 - (self.next - i0) as f64;
                // a dropped packet takes a whole packet's samples (120 or 360 at a time): a jump of less than half a
                // packet is radiod re-estimating its capture time while the samples run on unbroken. That keeps the
                // count (inserting silence would shift this receiver's timeline: 3 samples is 16 µs at 192 kHz), and
                // moves the anchor to the new timestamps.
                let half = (self.last_frames as f64 / 2.0).max(32.0);
                if off >= half && off < rate * 10.0 {
                    let n = off.round() as u64;
                    self.next += n;
                    self.gaps += 1;
                    self.missing += n;
                } else if off <= -half || off >= rate * 10.0 {
                    fresh = true;
                } else if off.abs() > 0.5 {
                    self.reanchors += 1;
                    self.anchor = Some((ts_ns, self.next));
                }
            }
            _ => fresh = ts_ns != 0 || self.anchor.is_none(),
        }
        if fresh {
            self.next = 0;
            self.rate = rate;
            self.anchor = (ts_ns != 0).then_some((ts_ns, 0));
        }
        let at = self.next;
        self.next += frames;
        self.last_frames = frames;
        (at, fresh)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn uuid_matches_the_servers_pattern() {
        let u = uuid4();
        assert_eq!(u.len(), 36);
        let b: Vec<&str> = u.split('-').collect();
        assert_eq!(b.iter().map(|x| x.len()).collect::<Vec<_>>(), [8, 4, 4, 4, 12]);
        assert!(b[2].starts_with('4') && "89ab".contains(&b[3][..1]));
        assert!(u.chars().all(|c| c == '-' || c.is_ascii_hexdigit() && !c.is_ascii_uppercase()));
    }
    #[test]
    fn placer_counts_and_finds_gaps() {
        let mut p = Placer::default();
        let rate = 12_000.0;
        let dt = |n: u64| (n as f64 * 1e9 / rate) as u64;
        let t0 = 1_800_000_000_000_000_000u64;
        assert_eq!(p.place(t0, 240, rate), (0, true));
        assert_eq!(p.place(t0 + dt(240), 240, rate), (240, false));
        // a re-anchor: a sample's worth late, still contiguous
        assert_eq!(p.place(t0 + dt(480) + dt(1), 240, rate), (480, false));
        // a dropped packet: 240 samples missing (after the re-anchor, counted from its new timestamps)
        assert_eq!(p.place(t0 + dt(960) + dt(1), 240, rate), (960, false));
        assert_eq!((p.gaps, p.missing), (1, 240));
        // backwards: a new count
        assert_eq!(p.place(t0, 240, rate), (0, true));
        // an hour of 96 kS/s packets (timestamps rounded to the ns, as sent): no gaps, no re-anchors
        let mut p = Placer::default();
        let rate = 96_000.0;
        let mut k = 0u64;
        for i in 0..1_000_000u64 {
            let n = if i % 4 == 3 { 120 } else { 360 };
            let ts = t0 + (k as f64 * 1e9 / rate).round() as u64;
            assert_eq!(p.place(ts, n, rate).0, k);
            k += n;
        }
        assert_eq!((p.gaps, p.reanchors), (0, 0));
    }

    /// radiod re-estimating its capture time moves the timestamps by a few samples (here 3.4, then -2.6) while the
    /// samples run on: no silence goes in (it would shift the receiver's timeline), and later packets follow the new
    /// timestamps. A dropped packet still leaves its gap.
    #[test]
    fn placer_takes_a_reanchor_for_what_it_is() {
        let rate = 192_000.0;
        let t0 = 1_800_000_000_000_000_000u64;
        let at = |k: u64, shift: f64| t0 + ((k as f64 + shift) * 1e9 / rate).round() as u64;
        let mut p = Placer::default();
        let mut k = 0u64;
        for i in 0..400u64 {
            let shift = if i < 100 { 0.0 } else if i < 200 { 3.4 } else { 0.8 };
            if i == 300 {
                k += 360; // (a dropped packet)
            }
            let (got, fresh) = p.place(at(k, shift), 360, rate);
            assert_eq!(got, k, "packet {i}");
            assert!(!fresh || i == 0);
            k += 360;
        }
        assert_eq!((p.gaps, p.missing, p.reanchors), (1, 360, 2));
    }
}

// ---- the source: an UberSDR as receiver A or B

use crate::net::{Link, NetCmd, NetMsg};
use ko_proto::{TimeMap, TimeSource};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Receiver, Sender, TryRecvError};
use std::sync::Arc;

/// The I/Q mode for a usable width: the narrowest whose rate covers it (iq48 for up to 48 kHz ... iq384).
pub fn mode_for(width_hz: f64) -> (&'static str, u32) {
    MODES[1..].iter().copied().find(|&(_, r)| r as f64 >= width_hz * 0.999).unwrap_or(MODES[4])
}

/// Run receiver `kiwi` (0: A, 1: B) from an UberSDR: its listening channel (VFO 0, `iqNN` at the centre) and its
/// reference channel (VFO 1, plain `iq` at the reference), reconnecting until stopped.
/// `ref_hz` None: no reference channel (both receivers' clocks GPSDO-locked: the drift between them isn't measured).
pub fn spawn(host: String, password: String, kiwi: usize, listen: (f64, f64), ref_hz: Option<f64>, out: Sender<NetMsg>) -> Link {
    let stop = Arc::new(AtomicBool::new(false));
    let (tx, rx) = std::sync::mpsc::channel();
    let st = stop.clone();
    std::thread::Builder::new()
        .name(format!("kdiversity ubersdr {host}"))
        .spawn(move || {
            let mut listen = listen;
            let _ = out.send(NetMsg::Clock { kiwi, tick_bits: 64, kind: "UberSDR" });
            while !st.load(Ordering::Relaxed) {
                let r = session(&host, &password, kiwi, &mut listen, ref_hz, &out, &rx, &st);
                let _ = out.send(NetMsg::Link { kiwi, ok: false, text: r.err().unwrap_or_else(|| "disconnected".into()) });
                let t = Instant::now();
                while t.elapsed() < Duration::from_secs(3) && !st.load(Ordering::Relaxed) {
                    std::thread::sleep(Duration::from_millis(100));
                }
                while let Ok(NetCmd::Listen { center_hz, width_hz }) = rx.try_recv() {
                    listen = (center_hz, width_hz);
                }
            }
        })
        .unwrap();
    Link { stop, cmd: tx }
}

/// A channel's gain: radiod's AGC (it brings the strongest signal to its headroom, about -15 dBFS, at once if too
/// strong, up at 20 dB/s if too weak) is left on until the gain has settled, then turned off, so the gain stays put
/// (two receivers' gains wandering on their own would spoil a null). Each packet is watched: clipping, or a level
/// too low for 16-bit samples to keep their detail, levels it again; so does a retune.
struct Level {
    /// AGC on until then (None: frozen).
    until: Option<Instant>,
    /// This second's samples, clipped ones, and power.
    n: u64,
    clipped: u64,
    pow: f64,
    t: Instant,
    /// Seconds in a row too quiet.
    quiet: u32,
}
impl Level {
    fn start(secs: f64) -> Level {
        Level { until: Some(Instant::now() + Duration::from_secs_f64(secs)), n: 0, clipped: 0, pow: 0.0, t: Instant::now(), quiet: 0 }
    }
}

/// One channel's bookkeeping: its stream number, rate, centre, the sample count.
struct Chan {
    level: Level,
    ch: Channel,
    stream: usize,
    fc: f64,
    rate: u32,
    placer: Placer,
    /// A new count must start (a retune): the next packet opens a segment.
    restart: bool,
}

#[allow(clippy::too_many_arguments)]
fn session(host: &str, password: &str, kiwi: usize, listen: &mut (f64, f64), ref_hz: Option<f64>, out: &Sender<NetMsg>, rx: &Receiver<NetCmd>, stop: &AtomicBool) -> Result<(), String> {
    let (h, port) = split_host(host);
    let uuid = uuid4();
    let adm = admit(&h, port, &uuid, password)?;
    let (mode, _) = mode_for(listen.1);
    if !adm.may(mode) {
        return Err(format!("this UberSDR doesn't allow {mode} here (allowed: iq{}): a password?", adm.allowed_iq_modes.clone().unwrap_or_default().iter().map(|m| format!(", {m}")).collect::<String>()));
    }
    if ref_hz.is_some() && adm.vfos.unwrap_or(1) < 2 {
        return Err("this UberSDR allows one channel per listener: kdiversity needs two (listening and reference)".into());
    }
    let open = |mode: &str, f: f64, vfo: u32| -> Result<Channel, String> {
        let mut c = Channel::open(&h, port, &uuid, password, mode, f.round() as u64, vfo)?;
        c.set_timeout(Duration::from_millis(5));
        Ok(c)
    };
    // the primary first (a secondary needs it)
    let mut chans = vec![Chan { level: Level::start(3.5), ch: open(mode, listen.0, 0)?, stream: 2 * kiwi + 1, fc: listen.0.round(), rate: 0, placer: Placer::default(), restart: true }];
    if let Some(r) = ref_hz {
        chans.push(Chan { level: Level::start(3.5), ch: open("iq", r, 1)?, stream: 2 * kiwi, fc: r.round(), rate: 0, placer: Placer::default(), restart: true });
    }
    let _ = out.send(NetMsg::Link { kiwi, ok: true, text: format!("connected to {h}:{port}{}", if adm.bypassed { "" } else { " (not bypassed)" }) });
    let mut time_sent: Option<Instant> = None;
    let mut lost_sent = 0u64;
    while !stop.load(Ordering::Relaxed) {
        match rx.try_recv() {
            Ok(NetCmd::Listen { center_hz, width_hz }) => {
                let (new_mode, _) = mode_for(width_hz);
                *listen = (center_hz, width_hz);
                let c = &mut chans[0];
                if new_mode != c.ch.mode {
                    // a new rate restarts radiod's channel (and its AGC): open it afresh
                    if !adm.may(new_mode) {
                        let _ = out.send(NetMsg::Refused { stream: c.stream, msg: format!("{new_mode} isn't allowed on this UberSDR") });
                    } else {
                        let old = std::mem::replace(&mut c.ch, open(new_mode, center_hz, 0)?);
                        old.close();
                        c.rate = 0;
                        c.level = Level::start(3.5);
                    }
                } else {
                    c.ch.tune(center_hz.round() as u64)?;
                }
                c.fc = center_hz.round();
                c.restart = true;
                c.rate = 0; // (announce the slice again with its new centre)
                // (the gain frozen on the old frequency may not suit this one: level it again)
                c.ch.agc(true)?;
                c.level = Level::start(3.0);
            }
            Err(TryRecvError::Disconnected) => return Ok(()),
            _ => {}
        }
        for c in chans.iter_mut() {
            // the gain: settled? then freeze it; once a second, clipping or too quiet? then level it again
            if c.level.until.is_some_and(|t| Instant::now() >= t) {
                c.ch.agc(false)?;
                c.level.until = None;
                c.level.quiet = 0;
            }
            if c.level.t.elapsed() >= Duration::from_secs(1) {
                let lv = &mut c.level;
                let rms_db = if lv.n > 0 { 10.0 * (lv.pow / lv.n as f64).max(1e-30).log10() } else { 0.0 };
                let clipping = lv.n > 0 && lv.clipped * 10_000 > lv.n; // (more than 0.01 % of samples at full scale)
                lv.quiet = if lv.n > 0 && rms_db < -75.0 { lv.quiet + 1 } else { 0 };
                let which = if c.stream % 2 == 0 { "reference" } else { "listening" };
                if lv.until.is_none() && (clipping || lv.quiet >= 3) {
                    let why = if clipping { format!("{:.2} % of samples clipped", 100.0 * lv.clipped as f64 / lv.n as f64) } else { format!("too quiet ({rms_db:.0} dBFS)") };
                    let _ = out.send(NetMsg::Note { kiwi, text: format!("{which} channel {why}: levelling its gain again") });
                    c.ch.agc(true)?;
                    c.level = Level::start(3.0);
                } else {
                    (lv.n, lv.clipped, lv.pow, lv.t) = (0, 0, 0.0, Instant::now());
                }
            }
            // everything waiting on this socket (5 ms reads), then the other
            for _ in 0..64 {
                let Some(item) = c.ch.next()? else { break };
                let Item::Packet(hd, s) = item else { continue };
                if hd.channels != 2 || s.len() < 2 {
                    continue;
                }
                for v in &s {
                    if *v >= 32767 || *v <= -32767 {
                        c.level.clipped += 1;
                    }
                    let x = *v as f64 / 32768.0;
                    c.level.pow += x * x;
                }
                c.level.n += s.len() as u64;
                if hd.sample_rate != c.rate {
                    c.rate = hd.sample_rate;
                    c.restart = true;
                    let fs = c.rate as f64;
                    let _ = out.send(NetMsg::Slice { stream: c.stream, fs_nom: fs, fc: c.fc, r: 0, tps: 1e9 / fs });
                }
                if hd.timestamp_ns == 0 {
                    continue; // (no capture time yet: at the start, or just after a rate change)
                }
                let frames = (s.len() / 2) as u64;
                if c.restart {
                    c.placer = Placer::default();
                    c.restart = false;
                }
                let (at, fresh) = c.placer.place(hd.timestamp_ns, frames, c.rate as f64);
                if fresh {
                    let _ = out.send(NetMsg::Segment { stream: c.stream, rtick: hd.timestamp_ns, r: 0 });
                }
                if time_sent.is_none_or(|t| t.elapsed() > Duration::from_secs(10)) {
                    // its ticks are its host's nanoseconds (GPS-disciplined): the map is the identity
                    time_sent = Some(Instant::now());
                    let map = TimeMap { src: TimeSource::Gps, map_ticks: hd.timestamp_ns, map_utc: hd.timestamp_ns as f64 * 1e-9, adc_hz: 1e9, age_s: 0.0, t_off_c0: 0.0, t_off_c1: 0.0, seq: 1 };
                    let _ = out.send(NetMsg::Time { kiwi, map });
                }
                let _ = out.send(NetMsg::Samples { stream: c.stream, index: at, iq: s.chunks_exact(2).map(|p| [p[0], p[1]]).collect() });
            }
        }
        let lost: u64 = chans.iter().map(|c| c.placer.gaps).sum();
        if lost != lost_sent {
            lost_sent = lost;
            let _ = out.send(NetMsg::Lost { kiwi, lost });
        }
    }
    for c in chans.into_iter().rev() {
        c.ch.close();
    }
    Ok(())
}
