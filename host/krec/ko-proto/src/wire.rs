//! The bytes on the wire: kbridge's control records (TCP 9073) and the frames inside its UDP stream.
//! Layouts follow `bridge/kbridge.c` (`ko_req_t`, `ko_slice_msg_t`, `ko_time_msg_t`, `ko_label_t`, `ko_wb2_cfg_t`).
//! Everything is little-endian.

use serde::{Deserialize, Serialize};

pub const KOD1: u32 = 0x3144_4F4B; // a UDP datagram
pub const KOC2: u32 = 0x3243_4F4B; // the config preamble (TCP, once)
pub const KOS1: u32 = 0x3153_4F4B; // a slice message
pub const KWF1: u32 = 0x3146_574B; // a full-band waterfall row
pub const KOW2: u32 = 0x3257_4F4B; // SPI words
pub const KOL2: u32 = 0x324C_4F4B; // a PRU lanes record
pub const KOT1: u32 = 0x3154_4F4B; // the tick -> UTC map (only when asked for: op 9)
pub const KOQ1: u32 = 0x3151_4F4B; // a request (host -> kbridge)
pub const KOL1: u32 = 0x314C_4F4B; // a label (host -> kbridge)

pub const HELLO_TCP: &[u8] = b"KIWI-OFFLOAD-WBU\n";
pub const HELLO_UDP: &[u8] = b"KIWI-OFFLOAD-UDP";
pub const DEFAULT_PORT: u16 = 9073;
/// The KiwiSDR's ADC clock as kbridge assumes it (the real one is measured: [`TimeMap::adc_hz`]; a FlyDog's is
/// 125 MHz: [`Board`]).
pub const ADC_NOMINAL_HZ: f64 = 66_666_600.0;
/// The slice id time requests use (a host id: replies to ids 256+ go to kweb, not to the host).
pub const TIME_SLICE: u32 = 255;
/// Host slice ids kbridge accepts for receivers.
pub const MAX_SLICES: u32 = 15;

fn u32_at(b: &[u8], o: usize) -> u32 {
    u32::from_le_bytes(b[o..o + 4].try_into().unwrap())
}
fn u64_at(b: &[u8], o: usize) -> u64 {
    u64::from_le_bytes(b[o..o + 8].try_into().unwrap())
}
fn f64_at(b: &[u8], o: usize) -> f64 {
    f64::from_le_bytes(b[o..o + 8].try_into().unwrap())
}
fn f32_at(b: &[u8], o: usize) -> f32 {
    f32::from_le_bytes(b[o..o + 4].try_into().unwrap())
}
pub(crate) fn le32(b: &[u8], o: usize) -> u32 {
    u32_at(b, o)
}
pub(crate) fn le16(b: &[u8], o: usize) -> u16 {
    u16::from_le_bytes([b[o], b[o + 1]])
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Op {
    Set = 1,
    Delete = 2,
    SnapshotPeriod = 3,
    FullWaterfallRow = 4,
    RawSnapshots = 5,
    Time = 9,
    Info = 10,
}

/// Which link a slice's samples take. `Auto` lets kbridge pick (the emptier one).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum Route {
    #[default]
    Auto = 0,
    Spi = 1,
    Lanes = 2,
}

/// A `KOQ1` request: 40 bytes (six u32, two f64; kbridge's packed `ko_req_t`).
pub const KOQ1_LEN: usize = 40;

#[derive(Clone, Copy, Debug)]
pub struct Request {
    pub slice: u32,
    pub op: Op,
    /// 0..=8, or `None` to keep kbridge's.
    pub gain: Option<u8>,
    pub route: Route,
    /// 8, 10, 12, 14 or 16 mantissa bits, or `None` to keep.
    pub bits: Option<u8>,
    pub center_hz: f64,
    /// The usable width wanted; kbridge picks the decimation R so it lies in the slice's flat 80 %.
    pub width_hz: f64,
}

impl Request {
    pub fn set(slice: u32, center_hz: f64, width_hz: f64, route: Route, bits: u8) -> Self {
        Request { slice, op: Op::Set, gain: None, route, bits: Some(bits), center_hz, width_hz }
    }
    pub fn delete(slice: u32) -> Self {
        Request { slice, op: Op::Delete, gain: None, route: Route::Auto, bits: None, center_hz: 0.0, width_hz: 0.0 }
    }
    /// Time frames on or off. center_hz = -1 makes a kbridge without them refuse it instead of making a slice.
    pub fn time(on: bool) -> Self {
        Request {
            slice: TIME_SLICE,
            op: Op::Time,
            gain: None,
            route: Route::Auto,
            bits: None,
            center_hz: -1.0,
            width_hz: if on { 1.0 } else { 0.0 },
        }
    }
    /// What the kbridge is (op 10): a `KOJ1` record comes back on the control connection ([`crate::KiwiInfo`]).
    pub fn info() -> Self {
        Request { slice: TIME_SLICE, op: Op::Info, gain: None, route: Route::Auto, bits: None, center_hz: -1.0, width_hz: 0.0 }
    }
    pub fn to_bytes(&self) -> [u8; KOQ1_LEN] {
        let mut b = [0u8; KOQ1_LEN];
        b[0..4].copy_from_slice(&KOQ1.to_le_bytes());
        b[4..8].copy_from_slice(&self.slice.to_le_bytes());
        b[8..12].copy_from_slice(&(self.op as u32).to_le_bytes());
        b[12..16].copy_from_slice(&self.gain.map_or(0xff, u32::from).to_le_bytes());
        b[16..20].copy_from_slice(&(self.route as u32).to_le_bytes());
        b[20..24].copy_from_slice(&self.bits.map_or(0, u32::from).to_le_bytes());
        b[24..32].copy_from_slice(&self.center_hz.to_le_bytes());
        b[32..40].copy_from_slice(&self.width_hz.to_le_bytes());
        b
    }
}

/// A `KOL1` label (80 bytes): shown on kweb's admin page, for a host slice or (`None`) the host itself.
pub fn label_bytes(slice: Option<u32>, text: &str) -> [u8; 80] {
    let mut b = [0u8; 80];
    b[0..4].copy_from_slice(&KOL1.to_le_bytes());
    b[4..8].copy_from_slice(&slice.unwrap_or(0xffff_ffff).to_le_bytes());
    let t = text.as_bytes();
    let n = t.len().min(71);
    b[8..8 + n].copy_from_slice(&t[..n]);
    b
}

/// The `KOC2` preamble kbridge sends once per connection (264 bytes).
#[derive(Clone, Debug)]
pub struct KiwiConfig {
    pub nch: u32,
    pub packed: bool,
}
pub const KOC2_LEN: usize = 264;
impl KiwiConfig {
    pub fn parse(b: &[u8]) -> Option<Self> {
        if b.len() < KOC2_LEN || u32_at(b, 0) != KOC2 {
            return None;
        }
        let nch = u32_at(b, 4);
        Some(KiwiConfig { nch: nch & 0xffff, packed: (nch >> 16) & 1 != 0 })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SliceStatus {
    Active,
    Deleted,
    Rejected,
    Preempted,
    Other(u32),
}

/// A `KOS1` slice message (116 bytes): what a DDC now carries, or why a request was refused.
#[derive(Clone, Debug)]
pub struct SliceMsg {
    pub slice: u32,
    pub ddc: Option<u8>,
    pub rel: u32,
    pub status: SliceStatus,
    pub r: u32,
    pub gain: u32,
    pub lanes: bool,
    pub bits: u32,
    pub freq_hz: f64,
    /// Nominal rate (from the nominal ADC clock); the true one is `TimeMap::adc_hz / 2R`.
    pub fs: f64,
    pub msg: String,
}
pub const KOS1_LEN: usize = 116;
impl SliceMsg {
    pub fn parse(b: &[u8]) -> SliceMsg {
        let ddc = u32_at(b, 8);
        let status = match u32_at(b, 16) {
            0 => SliceStatus::Active,
            1 => SliceStatus::Deleted,
            2 => SliceStatus::Rejected,
            3 => SliceStatus::Preempted,
            x => SliceStatus::Other(x),
        };
        let m = &b[52..116];
        let end = m.iter().position(|&c| c == 0).unwrap_or(m.len());
        SliceMsg {
            slice: u32_at(b, 4),
            ddc: if ddc < 16 { Some(ddc as u8) } else { None },
            rel: u32_at(b, 12),
            status,
            r: u32_at(b, 20),
            gain: u32_at(b, 24),
            lanes: u32_at(b, 28) != 0,
            bits: u32_at(b, 32),
            freq_hz: f64_at(b, 36),
            fs: f64_at(b, 44),
            msg: String::from_utf8_lossy(&m[..end]).into_owned(),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TimeSource {
    None,
    SystemClock,
    Gps,
    Other(u32),
}

/// A `KOT1` frame (48 bytes): the ADC tick -> UTC map.
#[derive(Clone, Copy, Debug)]
pub struct TimeMap {
    pub src: TimeSource,
    pub map_ticks: u64,
    /// UTC (Unix seconds) at `map_ticks`.
    pub map_utc: f64,
    /// The ADC clock, measured against GPS (nominal until it is).
    pub adc_hz: f64,
    pub age_s: f32,
    pub t_off_c0: f32,
    pub t_off_c1: f32,
    pub seq: u32,
}
pub const KOT1_LEN: usize = 48;
impl TimeMap {
    pub fn parse(b: &[u8]) -> TimeMap {
        let src = match u32_at(b, 4) {
            0 => TimeSource::None,
            1 => TimeSource::SystemClock,
            2 => TimeSource::Gps,
            x => TimeSource::Other(x),
        };
        TimeMap {
            src,
            map_ticks: u64_at(b, 8),
            map_utc: f64_at(b, 16),
            adc_hz: f64_at(b, 24),
            age_s: f32_at(b, 32),
            t_off_c0: f32_at(b, 36),
            t_off_c1: f32_at(b, 40),
            seq: u32_at(b, 44),
        }
    }
    pub fn valid(&self) -> bool {
        !matches!(self.src, TimeSource::None) && self.adc_hz > 0.0
    }
    /// The ADC tick (fractional) of sample `k` after a DDC's release at `t_release`, decimation `r`: the moment the
    /// ADC saw that sample's signal (the filters' delay taken off).
    pub fn sample_tick(&self, t_release: u64, r: u32, k: u64) -> f64 {
        t_release as f64 + 2.0 * r as f64 * k as f64 + self.t_off_c0 as f64 + self.t_off_c1 as f64 * r as f64
    }
    /// UTC of an ADC tick (as kweb's `sample_utc`: the whole ticks as a signed 48-bit difference, plus the fraction).
    pub fn utc_of_tick(&self, tick: f64) -> Option<f64> {
        if !self.valid() {
            return None;
        }
        let whole = tick.floor();
        let mut d = ((whole as i64 as u64).wrapping_sub(self.map_ticks)) & 0xffff_ffff_ffff;
        if d >= 1 << 47 {
            d = d.wrapping_sub(1 << 48);
        }
        Some(self.map_utc + (d as i64 as f64 + (tick - whole)) / self.adc_hz)
    }
}

/// A slice's sample rate from its decimation.
pub fn sample_rate(adc_hz: f64, r: u32) -> f64 {
    adc_hz / (2.0 * r as f64)
}

/// Which board a kbridge runs on (its info's `board`): a KiwiSDR (BeagleBone), a FlyDog SDR (Raspberry Pi) or a Web-888
/// (Zynq: the slices go straight to its gigabit Ethernet).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum BoardKind {
    #[default]
    KiwiSdr,
    FlyDog,
    Web888,
}

/// What the decimation and the tuning range depend on (kbridge's `struct plat`): the nominal ADC clock kbridge tunes
/// and decimates with, and the largest R on the narrow DDCs (0..narrow_ddcs-1) and on the others. A kbridge's own is
/// [`crate::KiwiInfo::hardware`].
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Board {
    pub kind: BoardKind,
    pub adc_hz: f64,
    pub narrow_max_r: u32,
    pub max_r: u32,
}
impl Default for Board {
    fn default() -> Self {
        Board::KIWISDR
    }
}
impl Board {
    /// 66.6666 MHz, 14-bit; R up to 511 on DDCs 0-3, 256 on the rest; 0-30 MHz (kbridge tunes to 33.3).
    pub const KIWISDR: Board = Board { kind: BoardKind::KiwiSdr, adc_hz: ADC_NOMINAL_HZ, narrow_max_r: 511, max_r: 256 };
    /// 125 MHz, 16-bit; R up to 1023 on DDCs 0-3, 511 on the rest; 0-62.5 MHz.
    pub const FLYDOG: Board = Board { kind: BoardKind::FlyDog, adc_hz: 125e6, narrow_max_r: 1023, max_r: 511 };
    /// 122.88 MHz (its 12-receiver image; 129.6 MHz with the whole-band one: `KiwiInfo::hardware`), 16-bit; R up to
    /// 1023 on DDCs 0-3, 511 on the rest; 0-61.4 MHz.
    pub const WEB888: Board = Board { kind: BoardKind::Web888, adc_hz: 122.88e6, narrow_max_r: 1023, max_r: 511 };

    pub fn of(kind: BoardKind) -> Board {
        match kind {
            BoardKind::KiwiSdr => Board::KIWISDR,
            BoardKind::FlyDog => Board::FLYDOG,
            BoardKind::Web888 => Board::WEB888,
        }
    }
    pub fn name(&self) -> &'static str {
        match self.kind {
            BoardKind::KiwiSdr => "KiwiSDR",
            BoardKind::FlyDog => "FlyDog SDR",
            BoardKind::Web888 => "Web-888",
        }
    }
    /// The nominal rate at decimation `r` (the true one scales with the measured ADC clock).
    pub fn sample_rate(&self, r: u32) -> f64 {
        sample_rate(self.adc_hz, r)
    }
    /// The decimation kbridge picks for a usable width (as `slice_request_one`): the slowest rate whose flat 80 %
    /// holds it, at most `narrow_max_r`; `None` past R 18.
    pub fn r_for_width(&self, width_hz: f64) -> Option<u32> {
        let r = (self.adc_hz / 2.0 / (width_hz / 0.8)).floor();
        if r < 18.0 {
            None
        } else {
            Some(r.min(self.narrow_max_r as f64) as u32)
        }
    }
    /// The usable width that makes kbridge pick exactly decimation `r` (a hair under, so the floor lands on `r`).
    pub fn width_for_r(&self, r: u32) -> f64 {
        0.8 * self.adc_hz / (2.0 * r as f64) * (1.0 - 1e-9)
    }
    /// The widest usable slice (R 18): 1.48 MHz on a KiwiSDR, 2.78 on a FlyDog.
    pub fn max_width_hz(&self) -> f64 {
        0.8 * self.adc_hz / 36.0
    }
    /// The highest centre kbridge takes: Nyquist, in 0.1 MHz (33.3 MHz on a KiwiSDR, 62.5 on a FlyDog).
    pub fn max_center_hz(&self) -> f64 {
        (self.adc_hz / 2.0 / 1e5).floor() * 1e5
    }
    /// The top of what the board's input passes: the KiwiSDR's low-pass filter (~30 MHz), the FlyDog's whole first
    /// Nyquist zone (62.5 MHz: 6 m too).
    pub fn rf_max_hz(&self) -> f64 {
        match self.kind {
            BoardKind::KiwiSdr => 30e6,
            BoardKind::FlyDog | BoardKind::Web888 => self.max_center_hz(),
        }
    }
    /// The full-band waterfall's raw snapshots at kbridge's `snapshots = ms` (`snap_set`): 547 chunks of 16 words
    /// every period, the period in whole 65536-tick units.
    pub fn snapshot_bps(&self, ms: f64) -> f64 {
        let per = (ms * 1e-3 * self.adc_hz / 65536.0 + 0.5).floor();
        8752.0 * 32.0 / (per * 65536.0 / self.adc_hz)
    }
}

/// Mantissa bits -> samples per 16-word group (gateware WB_PACK).
pub fn samples_per_group(bits: u8) -> usize {
    match bits {
        16 => 15,
        14 => 18,
        10 => 25,
        8 => 31,
        _ => 21,
    }
}
/// The cfg word's bits code (cfg[21:19]) -> mantissa bits (as kbridge's `bits_code` / kwf_mode).
pub fn bits_of_code(code: u32) -> u8 {
    match code {
        1 => 10,
        2 => 8,
        3 => 14,
        4 => 16,
        _ => 12,
    }
}
/// Link bits per complex sample at a mantissa width (512 bits per group over its samples).
pub fn bits_per_sample(bits: u8) -> f64 {
    512.0 / samples_per_group(bits) as f64
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn widths_round_trip_to_r() {
        let k = Board::KIWISDR;
        for r in [18u32, 53, 59, 76, 88, 133, 138, 140, 256, 277, 511] {
            assert_eq!(k.r_for_width(k.width_for_r(r)), Some(r), "R {r}");
        }
        assert_eq!(k.r_for_width(2e6), None);
        assert_eq!(k.r_for_width(1000.0), Some(511));
        // the FlyDog: 125 MHz, R up to 1023
        let f = Board::FLYDOG;
        for r in [18u32, 100, 142, 256, 511, 512, 961, 1023] {
            assert_eq!(f.r_for_width(f.width_for_r(r)), Some(r), "R {r}");
        }
        assert_eq!(f.r_for_width(52e3), Some(961));
        assert_eq!(f.r_for_width(1000.0), Some(1023));
        assert_eq!(f.r_for_width(2e6), Some(25)); // (one slice on a KiwiSDR can't: R 13 there)
        assert_eq!(f.r_for_width(3e6), None);
    }
    #[test]
    fn web888_figures() {
        let w = Board::WEB888;
        assert_eq!((w.max_center_hz(), w.rf_max_hz()), (61.4e6, 61.4e6));
        assert!((w.max_width_hz() - 2.7307e6).abs() < 100.0 && (w.sample_rate(18) - 3_413_333.3).abs() < 0.1);
        for r in [18u32, 49, 245, 511, 983] {
            assert_eq!(w.r_for_width(w.width_for_r(r)), Some(r), "R {r}");
        }
    }
    #[test]
    fn board_figures() {
        let (k, f) = (Board::KIWISDR, Board::FLYDOG);
        assert_eq!((k.max_center_hz(), f.max_center_hz()), (33.3e6, 62.5e6));
        assert_eq!((k.rf_max_hz(), f.rf_max_hz()), (30e6, 62.5e6));
        assert!((k.max_width_hz() - 1.4815e6).abs() < 100.0 && (f.max_width_hz() - 2.7778e6).abs() < 100.0);
        assert!((k.sample_rate(511) - 65_231.5).abs() < 0.1 && (f.sample_rate(961) - 65_036.4).abs() < 0.1);
        // kbridge's snapshot rate at 100 ms: 2.80 Mbit/s on both (the period is whole 65536-tick units)
        assert_eq!((k.snapshot_bps(100.0) / 1e3).round(), 2793.0);
        assert_eq!((f.snapshot_bps(100.0) / 1e3).round(), 2797.0); // (the FlyDog's info says 2796752)
    }
    #[test]
    fn request_layout() {
        let b = Request::time(true).to_bytes();
        assert_eq!(b.len(), 40); // kbridge's packed ko_req_t: 6 x u32 + 2 x f64 (a wrong size misaligns every request after it)
        assert_eq!(le32(&b, 0), KOQ1);
        assert_eq!(le32(&b, 4), 255);
        assert_eq!(le32(&b, 8), 9);
        assert_eq!(f64::from_le_bytes(b[24..32].try_into().unwrap()), -1.0);
    }
    #[test]
    fn tick_to_utc_wraps_48_bits() {
        let m = TimeMap {
            src: TimeSource::Gps,
            map_ticks: (1 << 48) - 10,
            map_utc: 1000.0,
            adc_hz: 10.0,
            age_s: 0.0,
            t_off_c0: 0.0,
            t_off_c1: 0.0,
            seq: 1,
        };
        assert!((m.utc_of_tick(10.0).unwrap() - 1002.0).abs() < 1e-9); // 20 ticks later, across the wrap
        assert!((m.utc_of_tick(((1u64 << 48) - 20) as f64).unwrap() - 999.0).abs() < 1e-9);
    }
}
