//! What a kbridge says about itself: the probe (TCP hello "KIWI-OFFLOAD-INF\n" -> one JSON line, then it closes; no
//! side effects, answered while a host is attached too) and the same JSON from op 10 on an attached host's control
//! connection (a `KOJ1` record). Every field is optional here: kbridge only ever adds keys.

use crate::wire::{Board, BoardKind};
use serde::Deserialize;
use std::io::{self, Read, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::time::Duration;

pub const HELLO_INFO: &[u8] = b"KIWI-OFFLOAD-INF\n";
pub const KOJ1: u32 = 0x314A_4F4B;

#[derive(Clone, Debug, Default, Deserialize, PartialEq)]
#[serde(default)]
pub struct Gps {
    pub state: String,
    pub channels: u32,
    pub tracking: u32,
    pub used: u32,
    pub fixes: u32,
    pub last_solution_s: u32,
    pub adc_ppm: f64,
    pub pps: bool,
    pub position_known: bool,
    /// The correction the tuning uses now (ppm) and where it comes from: "gps", "saved" (the last GPS measurement,
    /// after a restart), "manual" (adc_clock_ppm) or "nominal" (none: every frequency off by the oscillator's own
    /// error). Empty from a kbridge older than these.
    pub tuning_ppm: f64,
    pub tuning_clock: String,
}

#[derive(Clone, Debug, Default, Deserialize, PartialEq)]
#[serde(default)]
pub struct Hw {
    pub model: u32,
    pub adc_overload_per_s: f64,
    pub adc_overload_total: u64,
    pub adc_overload_age_s: f64,
    pub attenuator: bool,
    pub attenuator_db: f64,
}

#[derive(Clone, Debug, Default, Deserialize, PartialEq)]
#[serde(default)]
pub struct Drops {
    pub spi: u64,
    pub lanes: u64,
}

#[derive(Clone, Debug, Default, Deserialize, PartialEq)]
#[serde(default)]
pub struct KiwiInfo {
    pub kiwi_offload: u32,
    pub kbridge: String,
    pub fpga: String,
    pub ddcs: u32,
    pub narrow_ddcs: u32,
    pub host_ddcs: u32,
    pub web_ddcs: u32,
    pub spi_max_bps: f64,
    pub lanes_max_bps: f64,
    pub total_max_bps: f64,
    pub snapshot_bps: f64,
    pub snapshot_link: String,
    pub adc_hz: f64,
    pub ext_clock: bool,
    pub time_frames: bool,
    pub time_source: String,
    pub host_attached: bool,
    pub host: String,
    pub host_label: String,
    pub host_ddcs_in_use: u32,
    pub web_ddcs_in_use: u32,
    pub standing_slices: u32,
    pub max_slice: u32,
    pub utc: f64,
    pub time_map_age_s: f64,
    pub gps: Option<Gps>,
    pub hw: Option<Hw>,
    pub fpga_drops: Drops,
    /// "beaglebone" (a KiwiSDR) or "rpi" (a FlyDog SDR); empty from a kbridge older than the FlyDog's (a KiwiSDR).
    pub board: String,
    pub adc_bits: u32,
    pub cores: u32,
    /// The largest R on DDCs 0..narrow_ddcs-1 and on the others (0: a kbridge older than these: the KiwiSDR's).
    pub narrow_max_r: u32,
    pub max_r: u32,
}

impl KiwiInfo {
    pub fn parse(json: &[u8]) -> Option<KiwiInfo> {
        serde_json::from_slice::<KiwiInfo>(json).ok().filter(|i| i.kiwi_offload >= 1)
    }
    /// The board this kbridge runs on: its kind, R limits and nominal ADC clock. `adc_hz` here is the clock GPS
    /// measured, when it has; kbridge picks R and tunes with the nominal one, so a figure within 0.1 % of the board's
    /// nominal clock is taken as that clock, anything further off (`[kbridge] adc_hz`, an external clock) as given.
    pub fn hardware(&self) -> Board {
        let mut b = Board::of(match self.board.as_str() {
            "rpi" => BoardKind::FlyDog,
            "web888" => BoardKind::Web888,
            _ => BoardKind::KiwiSdr,
        });
        if self.narrow_max_r > 0 {
            b.narrow_max_r = self.narrow_max_r;
        }
        if self.max_r > 0 {
            b.max_r = self.max_r.min(b.narrow_max_r);
        }
        if self.adc_hz > 0.0 && (self.adc_hz / b.adc_hz - 1.0).abs() > 1e-3 {
            // (a Web-888's whole-band image runs its ADC at 129.6 MHz)
            let whole_band = b.kind == BoardKind::Web888 && (self.adc_hz / 129.6e6 - 1.0).abs() < 1e-3;
            b.adc_hz = if whole_band { 129.6e6 } else { self.adc_hz };
        }
        b
    }
}

#[derive(Debug)]
pub enum ProbeError {
    /// Nothing at that address / port (or no route): the message says why.
    Unreachable(String),
    /// It answered, but closed without info: a kbridge from before the probe, or not a kbridge.
    NoInfo,
    /// It answered with something that isn't kbridge's info.
    Garbled,
}
impl std::fmt::Display for ProbeError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            ProbeError::Unreachable(e) => write!(f, "can't reach it: {e}"),
            ProbeError::NoInfo => write!(f, "it answered but gave no info (an older kbridge?)"),
            ProbeError::Garbled => write!(f, "it answered with something that isn't a kiwi-offload kbridge"),
        }
    }
}

/// Ask a kbridge what it is, without attaching (nothing on the Kiwi changes).
pub fn probe(host: &str, port: u16, timeout: Duration) -> Result<KiwiInfo, ProbeError> {
    let addr = (host, port)
        .to_socket_addrs()
        .map_err(|e| ProbeError::Unreachable(e.to_string()))?
        .find(|a| a.is_ipv4())
        .ok_or_else(|| ProbeError::Unreachable(format!("no IPv4 address for {host}")))?;
    let mut s = TcpStream::connect_timeout(&addr, timeout).map_err(|e| ProbeError::Unreachable(e.to_string()))?;
    let _ = s.set_read_timeout(Some(timeout));
    let _ = s.set_write_timeout(Some(timeout));
    s.write_all(HELLO_INFO).map_err(|e| ProbeError::Unreachable(e.to_string()))?;
    let mut d = Vec::new();
    let mut b = [0u8; 4096];
    loop {
        match s.read(&mut b) {
            Ok(0) => break,
            Ok(n) => {
                d.extend_from_slice(&b[..n]);
                if d.contains(&b'\n') || d.len() > 65536 {
                    break;
                }
            }
            Err(e) if matches!(e.kind(), io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut) => break,
            Err(_) => break,
        }
    }
    if d.is_empty() {
        return Err(ProbeError::NoInfo);
    }
    let line = d.split(|&c| c == b'\n').next().unwrap_or(&d);
    KiwiInfo::parse(line).ok_or(ProbeError::Garbled)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn parses_and_tolerates_new_keys() {
        let j = br#"{"kiwi_offload":1,"kbridge":"d4393d5","ddcs":13,"host_ddcs":10,"spi_max_bps":40000000,"lanes_max_bps":0,
            "snapshot_link":"spi","gps":{"state":"fix","tracking":4,"pps":true},"hw":{"adc_overload_per_s":12.5},
            "a_key_from_the_future":[1,2,3]}"#;
        let i = KiwiInfo::parse(j).unwrap();
        assert_eq!((i.ddcs, i.host_ddcs, i.lanes_max_bps), (13, 10, 0.0));
        assert_eq!(i.hardware(), Board::KIWISDR); // (no board keys: an older kbridge, a KiwiSDR)
        assert_eq!(i.gps.as_ref().unwrap().tracking, 4);
        assert_eq!(i.hw.unwrap().adc_overload_per_s, 12.5);
        assert!(KiwiInfo::parse(b"{\"something\":1}").is_none());
    }
    #[test]
    fn the_board_from_the_info() {
        // a FlyDog's info (kbridge from v27), GPS measuring its clock 18.8 ppm slow: decimation uses the nominal 125 MHz
        let j = br#"{"kiwi_offload":1,"ddcs":13,"narrow_ddcs":4,"host_ddcs":13,"spi_max_bps":52000000,"lanes_max_bps":0,
            "total_max_bps":52000000,"snapshot_bps":2796752,"snapshot_link":"spi","adc_hz":124997651.0,"board":"rpi",
            "adc_bits":16,"cores":4,"narrow_max_r":1023,"max_r":511}"#;
        let i = KiwiInfo::parse(j).unwrap();
        assert_eq!(i.hardware(), Board::FLYDOG);
        assert_eq!(i.hardware().r_for_width(52e3), Some(961));
        // the KiwiSDR's, measured a little fast; and a FlyDog with the pre-v26 trial image's R limits
        let k = KiwiInfo { board: "beaglebone".into(), adc_hz: 66_667_350.0, narrow_max_r: 511, max_r: 256, ..i.clone() };
        assert_eq!(k.hardware(), Board::KIWISDR);
        let old = KiwiInfo { narrow_max_r: 511, max_r: 256, ..i.clone() };
        assert_eq!((old.hardware().narrow_max_r, old.hardware().max_r, old.hardware().adc_hz), (511, 256, 125e6));
        // an adc_hz override far from the nominal clock is taken as it is
        assert_eq!(KiwiInfo { adc_hz: 100e6, ..i.clone() }.hardware().adc_hz, 100e6);
        // a Web-888's two images, each with its own clock
        let w = |adc_hz| KiwiInfo { board: "web888".into(), adc_hz, ..i.clone() }.hardware().adc_hz;
        assert_eq!((w(129_600_028.3), w(122_880_026.8), w(0.0)), (129.6e6, 122.88e6, 122.88e6));
    }
}
