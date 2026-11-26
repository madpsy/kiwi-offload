//! Which bands to record and what they cost: band plans (IARU Regions 1-3), each band's slice (decimation R, rate,
//! link Mbit/s at its bit depth), and kbridge's admission rules, so a selection is known to fit before connecting.
//! The figures are the board's, from kbridge's info ([`Limits::from_info`]); offline, a KiwiSDR's
//! ([`Limits::for_board`] for a FlyDog's):
//!
//! - the ADC clock and the R limits ([`ko_proto::Board`]): a KiwiSDR decimates by up to 511 on DDCs 0-3 and 256 on the
//!   rest at 66.6666 MHz, a FlyDog by 1023 and 511 at 125 MHz; a slice past the second (narrower than ~104 kHz on a
//!   KiwiSDR, ~98 kHz on a FlyDog) needs one of DDCs 0-3. Centres from 0 to Nyquist (33.3 MHz, 62.5: 6 m on a FlyDog);
//! - the DDCs kbridge reports (`ddcs`: 14 on a KiwiSDR from v27, 13 on a FlyDog or an older image);
//! - the shared FIR must serve every DDC in time (`fir_sched_ok`, a response-time test, ported as is);
//! - the links: on a KiwiSDR SPI 40 Mbit/s, lanes 45, 87 in all; on a FlyDog one SPI link of 52, with the full-band
//!   waterfall's snapshots counted on their link (`bridge/kbridge.c`: `ko_link_max`, `ko_total_max`, `ko_rate`,
//!   `slice_request_one`);
//! - plus the user's own ceiling for the stream to the PC (90 Mbit/s by default).
//!
//! The DDC layout is the order kbridge itself uses for standing slices and that the recorder requests in: the narrow
//! slices first (DDCs 0-3), then the rest in ascending R. The links are split by trying every assignment (at most
//! 2^14) and keeping the one with the most room on its fuller link.

use ko_proto::{bits_per_sample, Board, BoardKind};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum Region {
    #[default]
    R1,
    R2,
    R3,
}
impl Region {
    pub const ALL: [Region; 3] = [Region::R1, Region::R2, Region::R3];
    pub fn label(self) -> &'static str {
        match self {
            Region::R1 => "IARU Region 1",
            Region::R2 => "IARU Region 2",
            Region::R3 => "IARU Region 3",
        }
    }
}

/// How 10 m is covered (the band is 1.7 MHz: wider than one slice, and expensive).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum TenMetres {
    Off,
    /// 28.000-28.200 MHz: CW and digital (one 200 kHz slice).
    #[default]
    CwDigital,
    /// 28.000-28.200 and 28.300-28.800 MHz: plus the busy part of SSB (two slices).
    CwDigitalSsb,
    /// 28.000-28.500 and 28.540-28.860 MHz (two slices, as the shipped configuration).
    Lower860,
}
impl TenMetres {
    pub const ALL: [TenMetres; 4] = [TenMetres::Off, TenMetres::CwDigital, TenMetres::CwDigitalSsb, TenMetres::Lower860];
    pub fn label(self) -> &'static str {
        match self {
            TenMetres::Off => "off",
            TenMetres::CwDigital => "CW + digital (28.0–28.2)",
            TenMetres::CwDigitalSsb => "CW + digital, and SSB 28.3–28.8",
            TenMetres::Lower860 => "28.0–28.5 and 28.54–28.86",
        }
    }
}

/// 6 m, on a board that reaches it (a FlyDog: 0-62.5 MHz; a KiwiSDR's input stops at ~30 MHz).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum SixMetres {
    #[default]
    Off,
    /// 50.000-50.350 MHz: CW, beacons, the SSB calling frequencies, FT8 / FT4 / MSK144 / WSPR (one 350 kHz slice).
    CwDigital,
    /// 50.000-50.500 MHz: plus more of SSB (one 500 kHz slice).
    Lower500,
}
impl SixMetres {
    pub const ALL: [SixMetres; 3] = [SixMetres::Off, SixMetres::CwDigital, SixMetres::Lower500];
    pub fn label(self) -> &'static str {
        match self {
            SixMetres::Off => "off",
            SixMetres::CwDigital => "CW, calling + digital (50.0–50.35)",
            SixMetres::Lower500 => "50.0–50.5",
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize, Default)]
pub enum RoutePref {
    #[default]
    Auto,
    Spi,
    Lanes,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Band {
    /// "20 m", "10 m CW/dig" ...: also used in file names.
    pub name: String,
    pub lo_hz: f64,
    pub hi_hz: f64,
    /// Streamed from the Kiwi (it can be listened to live).
    pub enabled: bool,
    /// Also written to disk while streamed.
    #[serde(default = "yes")]
    pub record: bool,
    /// Mantissa bits on the Kiwi's links: 8, 10, 12, 14 or 16.
    pub bits: u8,
    pub route: RoutePref,
}
fn yes() -> bool {
    true
}
impl Band {
    fn new(name: &str, lo_khz: f64, hi_khz: f64) -> Band {
        Band { name: name.into(), lo_hz: lo_khz * 1e3, hi_hz: hi_khz * 1e3, enabled: true, record: true, bits: 12, route: RoutePref::Auto }
    }
    pub fn center_hz(&self) -> f64 {
        (self.lo_hz + self.hi_hz) / 2.0
    }
    pub fn width_hz(&self) -> f64 {
        (self.hi_hz - self.lo_hz).max(1.0)
    }
    /// A short name for file names: "20m", "10m-CWdig".
    pub fn file_tag(&self) -> String {
        self.name.chars().filter(|c| c.is_ascii_alphanumeric() || *c == '-').collect()
    }
}

pub const BIT_DEPTHS: [u8; 5] = [8, 10, 12, 14, 16];

/// The amateur bands from 2200 m to 10 m for a region (and 6 m if asked for: a FlyDog reaches it), every one enabled
/// at 12 bits.
pub fn band_plan(region: Region, ten: TenMetres, six: SixMetres) -> Vec<Band> {
    let mut v = vec![Band::new("2200 m", 135.7, 137.8), Band::new("630 m", 472.0, 479.0)];
    v.push(match region {
        Region::R1 => Band::new("160 m", 1810.0, 2000.0),
        _ => Band::new("160 m", 1800.0, 2000.0),
    });
    v.push(match region {
        Region::R1 => Band::new("80 m", 3500.0, 3800.0),
        Region::R2 => Band::new("80 m", 3500.0, 4000.0),
        Region::R3 => Band::new("80 m", 3500.0, 3900.0),
    });
    v.push(match region {
        Region::R2 => Band::new("60 m", 5330.5, 5406.4), // (the US channels, which include the WRC-15 band)
        _ => Band::new("60 m", 5351.5, 5366.5),
    });
    v.push(match region {
        Region::R1 => Band::new("40 m", 7000.0, 7200.0),
        _ => Band::new("40 m", 7000.0, 7300.0),
    });
    v.extend([
        Band::new("30 m", 10100.0, 10150.0),
        Band::new("20 m", 14000.0, 14350.0),
        Band::new("17 m", 18068.0, 18168.0),
        Band::new("15 m", 21000.0, 21450.0),
        Band::new("12 m", 24890.0, 24990.0),
    ]);
    match ten {
        TenMetres::Off => {}
        TenMetres::CwDigital => v.push(Band::new("10 m CW-dig", 28000.0, 28200.0)),
        TenMetres::CwDigitalSsb => {
            v.push(Band::new("10 m CW-dig", 28000.0, 28200.0));
            v.push(Band::new("10 m SSB", 28300.0, 28800.0));
        }
        TenMetres::Lower860 => {
            v.push(Band::new("10 m lower", 28000.0, 28500.0));
            v.push(Band::new("10 m upper", 28540.0, 28860.0));
        }
    }
    match six {
        SixMetres::Off => {}
        SixMetres::CwDigital => v.push(Band::new("6 m", 50000.0, 50350.0)),
        SixMetres::Lower500 => v.push(Band::new("6 m", 50000.0, 50500.0)),
    }
    v
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Limits {
    pub spi_bps: f64,
    pub lanes_bps: f64,
    /// kbridge's ceiling for everything together.
    pub total_bps: f64,
    /// The user's ceiling for the stream to the PC.
    pub user_cap_bps: f64,
    /// The full-band waterfall's raw snapshots (2.8 Mbit/s at kbridge's default `snapshots = 100`; 0 when off).
    pub snap_bps: f64,
    pub snap_on_lanes: bool,
    /// `[kbridge] lanes = off`: everything on SPI.
    pub lanes_available: bool,
    pub ddcs: usize,
    /// DDCs 0..n-1 can decimate past 256 (narrower than ~104 kHz).
    pub narrow_ddcs: usize,
    /// How many DDCs this Kiwi lets a PC hold (`[pool] host_ddcs` in its kiwi-offload.conf).
    pub host_ddcs: usize,
    /// The ADC clock, the R limits and the frequency range.
    pub board: Board,
}
impl Limits {
    /// The limits a kbridge reported about itself (its probe), with the user's own ceiling.
    pub fn from_info(i: &ko_proto::KiwiInfo, user_cap_bps: f64) -> Limits {
        let board = i.hardware();
        let d = Limits::for_board(board);
        let ddcs = if i.ddcs > 0 { i.ddcs as usize } else { d.ddcs };
        let spi_bps = if i.spi_max_bps > 0.0 { i.spi_max_bps } else { d.spi_bps };
        let lanes_available = i.lanes_max_bps > 0.0;
        let total_bps = if i.total_max_bps > 0.0 { i.total_max_bps } else { d.total_bps };
        Limits {
            spi_bps,
            lanes_bps: i.lanes_max_bps.max(0.0),
            // without lanes, SPI is all there is (a kbridge before ko_total_max reported 87 Mbit/s on a FlyDog too)
            total_bps: if lanes_available { total_bps } else { total_bps.min(spi_bps) },
            user_cap_bps,
            snap_bps: if i.snapshot_link == "off" { 0.0 } else { i.snapshot_bps.max(0.0) },
            snap_on_lanes: i.snapshot_link == "lanes",
            lanes_available,
            ddcs,
            narrow_ddcs: if i.narrow_ddcs > 0 { i.narrow_ddcs as usize } else { d.narrow_ddcs },
            host_ddcs: if i.host_ddcs > 0 { (i.host_ddcs as usize).min(ddcs) } else { ddcs },
            board,
        }
    }
    /// A board's usual limits, before its kbridge has been asked: a KiwiSDR's (v27: 14 DDCs, SPI 40 Mbit/s, lanes
    /// 45, 87 in all), a FlyDog's (13 DDCs, one SPI link of 52) or a Web-888's (12 DDCs, Ethernet), with the snapshots at kbridge's default
    /// `snapshots = 100` on SPI.
    pub fn for_board(board: Board) -> Limits {
        // (DDCs: kbridge's info says what the board really has)
        let (spi_bps, lanes_bps, total_bps, ddcs) = match board.kind {
            BoardKind::KiwiSdr => (40e6, 45e6, 87e6, 14),
            BoardKind::FlyDog => (52e6, 0.0, 52e6, 13),
            BoardKind::Web888 => (900e6, 0.0, 900e6, 12), // (gigabit Ethernet: no links in between)
        };
        Limits {
            spi_bps,
            lanes_bps,
            total_bps,
            user_cap_bps: 90e6,
            snap_bps: board.snapshot_bps(100.0),
            snap_on_lanes: false,
            lanes_available: lanes_bps > 0.0,
            ddcs,
            narrow_ddcs: 4,
            host_ddcs: ddcs,
            board,
        }
    }
}
impl Default for Limits {
    /// A KiwiSDR's.
    fn default() -> Self {
        Limits::for_board(Board::KIWISDR)
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Planned {
    /// Index into the bands given to [`plan`].
    pub band: usize,
    pub ddc: usize,
    pub r: u32,
    /// Nominal sample rate (the true one scales with the measured ADC clock).
    pub fs: f64,
    /// What it costs on its link.
    pub bps: f64,
    pub lanes: bool,
    pub center_hz: f64,
    /// The usable width to ask kbridge for (gives exactly `r`).
    pub request_width_hz: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub enum Problem {
    /// kbridge would refuse it (or the user's ceiling is passed).
    Refused(String),
    Warning(String),
}

#[derive(Clone, Debug, Default)]
pub struct Plan {
    pub slices: Vec<Planned>,
    pub spi_bps: f64,
    pub lanes_bps: f64,
    pub total_bps: f64,
    pub fir_ok: bool,
    pub problems: Vec<Problem>,
}
impl Plan {
    pub fn fits(&self) -> bool {
        !self.problems.iter().any(|p| matches!(p, Problem::Refused(_)))
    }
    /// Bytes per second written to disk for the bands that are recorded: 16-bit WAV is 4 bytes per sample whatever
    /// the bit depth; KIQ stores the link's packed groups, so it costs what the band costs on the link.
    pub fn disk_bytes_per_s(&self, bands: &[Band], kiq: bool) -> f64 {
        self.slices
            .iter()
            .filter(|s| bands[s.band].record)
            .map(|s| if kiq { s.bps / 8.0 } else { s.fs * 4.0 })
            .sum()
    }
}

const FIR_SVC: i64 = 10;
/// kbridge's `fir_sched_ok`: can the shared FIR serve DDC d (priority by index: lower first) before its next output
/// (2R clocks later), for every d? `rs[d] = 0` for an idle DDC.
pub fn fir_sched_ok(rs: &[u32]) -> bool {
    for d in 0..rs.len() {
        if rs[d] == 0 {
            continue;
        }
        let dd = 2 * rs[d] as i64;
        let (mut w, mut prev) = (2 * FIR_SVC, -1i64);
        while w != prev && w <= dd {
            prev = w;
            w = 2 * FIR_SVC;
            for (j, &rj) in rs.iter().enumerate() {
                if rj == 0 {
                    continue;
                }
                let rj = rj as i64;
                if j < d {
                    w += ((prev + 2 * rj - 1) / (2 * rj)) * FIR_SVC;
                }
                w += (prev + rj - 1) / rj;
            }
        }
        if w > dd {
            return false;
        }
    }
    true
}

/// The Web-888 has a filter bank per four or five DDCs, and kbridge puts a new slice on the least busy one: a slice takes
/// 5 / R of a bank, which kbridge fills to 93 % (its `fir_sched_ok`).
pub fn banks_ok(rs: &[u32], ddcs: usize) -> bool {
    let mut load = vec![0.0f64; if ddcs >= 12 { 3 } else { 2 }];
    let mut v: Vec<u32> = rs.iter().copied().filter(|&r| r > 0).collect();
    v.sort_unstable();
    for r in v {
        let b = load.iter_mut().min_by(|a, b| a.total_cmp(b)).unwrap();
        *b += 5.0 / r as f64;
    }
    load.iter().all(|&u| u <= 0.93)
}

/// What the enabled bands cost and whether kbridge would take them.
pub fn plan(bands: &[Band], lim: &Limits) -> Plan {
    let mut p = Plan { fir_ok: true, ..Default::default() };
    let bd = &lim.board;
    let mut items: Vec<(usize, u32)> = Vec::new();
    for (i, b) in bands.iter().enumerate().filter(|(_, b)| b.enabled) {
        if !(0.0..=bd.max_center_hz()).contains(&b.center_hz()) || b.hi_hz <= b.lo_hz {
            p.problems.push(Problem::Refused(format!(
                "{}: edges out of range (the {} tunes 0–{:.1} MHz)",
                b.name,
                bd.name(),
                bd.max_center_hz() / 1e6
            )));
            continue;
        }
        if b.hi_hz > bd.rf_max_hz() {
            p.problems.push(Problem::Warning(format!(
                "{}: above the {}'s input filter (~{:.0} MHz): little or nothing there",
                b.name,
                bd.name(),
                bd.rf_max_hz() / 1e6
            )));
        }
        match bd.r_for_width(b.width_hz()) {
            Some(r) => items.push((i, r)),
            None => p.problems.push(Problem::Refused(format!(
                "{}: wider than one slice can be ({:.2} MHz)",
                b.name,
                bd.max_width_hz() / 1e6
            ))),
        }
    }
    // DDC order: narrow ones (R > max_r: 256 on a KiwiSDR, 511 on a FlyDog) on 0..3, then ascending R (fastest
    // first). Only DDCs 0-3 decimate past max_r, so they go to the four narrowest bands; any other band narrower than
    // max_r's (~104 kHz on a KiwiSDR) gets R max_r instead, as the HPSDR bridge does
    let max_r = bd.max_r;
    let (mut narrow, mut wide): (Vec<_>, Vec<_>) = items.into_iter().partition(|&(_, r)| r > max_r);
    narrow.sort_by_key(|&(i, r)| (std::cmp::Reverse(r), i));
    let nn = lim.narrow_ddcs;
    if narrow.len() > nn {
        for &(i, _) in &narrow[nn..] {
            wide.push((i, max_r));
            if bands[i].width_hz() > 0.8 * bd.width_for_r(max_r) {
                continue; // (barely wider than asked: nothing to say)
            }
            p.problems.push(Problem::Warning(format!(
                "{}: recorded {:.0} kHz wide (only {nn} slices can be narrower: DDCs 0–{})",
                bands[i].name,
                bd.width_for_r(max_r) / 1e3,
                nn.saturating_sub(1)
            )));
        }
        narrow.truncate(nn);
    }
    wide.sort_by_key(|&(i, r)| (r, i));
    let order: Vec<(usize, u32)> = narrow.iter().chain(wide.iter()).copied().collect();
    let cap = lim.host_ddcs.min(lim.ddcs);
    if order.len() > cap {
        let over = order.len() - cap;
        p.problems.push(Problem::Refused(if lim.host_ddcs < lim.ddcs {
            format!(
                "{} bands, but this Kiwi lets a PC use {} receivers: turn off {over} band{}, or raise host_ddcs in [pool] of its kiwi-offload.conf (up to {})",
                order.len(),
                lim.host_ddcs,
                if over == 1 { "" } else { "s" },
                lim.ddcs
            )
        } else {
            format!("{} bands, but the Kiwi has {} receivers: turn off {over}", order.len(), lim.ddcs)
        }));
    }
    for (ddc, &(band, r)) in order.iter().enumerate().take(cap) {
        let b = &bands[band];
        let fs = bd.sample_rate(r);
        p.slices.push(Planned {
            band,
            ddc,
            r,
            fs,
            bps: fs * bits_per_sample(b.bits),
            lanes: false,
            center_hz: b.center_hz(),
            request_width_hz: bd.width_for_r(r),
        });
    }
    let rs: Vec<u32> = p.slices.iter().map(|s| s.r).collect();
    p.fir_ok = if bd.kind == BoardKind::Web888 { banks_ok(&rs, lim.ddcs) } else { fir_sched_ok(&rs) };
    if !p.fir_ok {
        p.problems.push(Problem::Refused(
            "the FPGA's shared filter can't serve all of these in time: drop or narrow a slice".into(),
        ));
    }

    // links: try every assignment of the auto slices, keep the feasible one with the most room on its fuller link
    let (snap_spi, snap_lanes) = if lim.snap_on_lanes { (0.0, lim.snap_bps) } else { (lim.snap_bps, 0.0) };
    let auto: Vec<usize> = (0..p.slices.len())
        .filter(|&k| bands[p.slices[k].band].route == RoutePref::Auto && lim.lanes_available)
        .collect();
    let mut best: Option<(f64, u32)> = None;
    for mask in 0u32..(1u32 << auto.len()) {
        let (mut spi, mut lan) = (snap_spi, snap_lanes);
        for (k, s) in p.slices.iter().enumerate() {
            let on_lanes = match bands[s.band].route {
                RoutePref::Lanes => true,
                RoutePref::Spi => false,
                RoutePref::Auto => auto.iter().position(|&a| a == k).is_some_and(|j| mask >> j & 1 == 1),
            };
            if on_lanes {
                lan += s.bps;
            } else {
                spi += s.bps;
            }
        }
        let lanes_max = if lim.lanes_available { lim.lanes_bps } else { 0.0 };
        let over = (spi - lim.spi_bps).max(0.0) + (lan - lanes_max).max(0.0);
        let util = if lanes_max > 0.0 { (spi / lim.spi_bps).max(lan / lanes_max) } else { spi / lim.spi_bps };
        let score = over * 1e3 + util; // feasible first, then the most room
        if best.is_none_or(|(s, _)| score < s) {
            best = Some((score, mask));
        }
    }
    let mask = best.map_or(0, |b| b.1);
    let (mut spi, mut lan) = (snap_spi, snap_lanes);
    for k in 0..p.slices.len() {
        let route = bands[p.slices[k].band].route;
        let on_lanes = lim.lanes_available
            && match route {
                RoutePref::Lanes => true,
                RoutePref::Spi => false,
                RoutePref::Auto => auto.iter().position(|&a| a == k).is_some_and(|j| mask >> j & 1 == 1),
            };
        if route == RoutePref::Lanes && !lim.lanes_available {
            p.problems.push(Problem::Refused(if bd.kind != BoardKind::KiwiSdr {
                format!("{}: a {} has no lanes: route it to SPI", bands[p.slices[k].band].name, if bd.kind == BoardKind::FlyDog { "FlyDog" } else { "Web-888" })
            } else {
                format!("{}: the lanes are off on this Kiwi", bands[p.slices[k].band].name)
            }));
        }
        p.slices[k].lanes = on_lanes;
        if on_lanes {
            lan += p.slices[k].bps;
        } else {
            spi += p.slices[k].bps;
        }
    }
    p.spi_bps = spi;
    p.lanes_bps = lan;
    p.total_bps = spi + lan;
    let mb = |x: f64| x / 1e6;
    if spi > lim.spi_bps {
        p.problems.push(Problem::Refused(format!("SPI over its budget: {:.1} of {:.0} Mbit/s", mb(spi), mb(lim.spi_bps))));
    }
    if lan > lim.lanes_bps {
        p.problems.push(Problem::Refused(format!("lanes over their budget: {:.1} of {:.0} Mbit/s", mb(lan), mb(lim.lanes_bps))));
    }
    if p.total_bps > lim.total_bps {
        p.problems.push(Problem::Refused(format!(
            "{:.1} Mbit/s in all: kbridge takes at most {:.0}",
            mb(p.total_bps),
            mb(lim.total_bps)
        )));
    }
    if p.total_bps > lim.user_cap_bps {
        p.problems.push(Problem::Refused(format!(
            "{:.1} Mbit/s: over your ceiling of {:.0}",
            mb(p.total_bps),
            mb(lim.user_cap_bps)
        )));
    }
    // (the BeagleBone's one core; a FlyDog's Pi has four, and SPI is its limit)
    if p.total_bps > 0.75 * lim.total_bps && p.fits() && bd.kind == BoardKind::KiwiSdr {
        p.problems.push(Problem::Warning(format!(
            "forwarding {:.0} Mbit/s takes about {:.0} % of the Kiwi's CPU: little left for web listeners",
            mb(p.total_bps),
            (mb(p.total_bps) * 0.75).min(70.0)
        )));
    }
    p
}

#[cfg(test)]
mod tests {
    use super::*;

    /// `[host] slices` entries -> bands that make the same slices (a test helper).
    fn from_conf(s: &str) -> Vec<Band> {
        s.split_whitespace()
            .map(|e| {
                let f: Vec<&str> = e.split(':').collect();
                let khz: f64 = f[0].parse().unwrap();
                let r: u32 = f[1].parse().unwrap();
                let w = Board::KIWISDR.width_for_r(r);
                let bits = f.iter().find_map(|x| x.strip_prefix('b')).map_or(12, |b| b.parse().unwrap());
                let route = if f.contains(&"L") { RoutePref::Lanes } else { RoutePref::Spi };
                Band {
                    name: e.into(),
                    lo_hz: khz * 1e3 - w / 2.0,
                    hi_hz: khz * 1e3 + w / 2.0,
                    enabled: true,
                    record: true,
                    bits,
                    route,
                }
            })
            .collect()
    }
    fn mbit(x: f64) -> f64 {
        (x / 1e5).round() / 10.0
    }

    #[test]
    fn shipped_example_every_band() {
        // docs/examples.md 1: SPI 38.4, lanes 41.7, total 80.0, 13 DDCs, FIR on time
        let b = from_conf(
            "136.75:511:4:b10 475.5:511:4:b10 10125:400:4 1905:140:4 3650:87:4 5332:180:4:b10 7100:133:4 \
             18118:256:4 24940:256:4:b10 14175:76:4:L:b10 21225:59:4:L:b10 28250:53:4:L:b10 28700:83:4:L:b10",
        );
        let p = plan(&b, &Limits::default());
        assert_eq!(p.slices.len(), 13);
        assert!(p.fir_ok);
        assert_eq!((mbit(p.spi_bps), mbit(p.lanes_bps), mbit(p.total_bps)), (38.4, 41.7, 80.0));

        assert!(p.fits(), "{:?}", p.problems);
    }

    #[test]
    fn use_case_skim_and_skim13() {
        // docs/use-cases.html: skim (host) SPI 30.5 + snapshots 2.8, lanes 33.9; skim13 SPI 35.2 + 2.8, lanes 44.6
        let skim = from_conf(
            "136.75:511:4:L 475.5:511:4:L 5359:511:4 10125:511:4:L 21225:59:4:L 14175:76:4 \
             3650:88:4 7100:133:4:L 28100:133:4:L 1905:140:4 18118:256:4:L 24940:256:4",
        );
        let p = plan(&skim, &Limits::default());
        assert_eq!((mbit(p.spi_bps - Limits::default().snap_bps), mbit(p.lanes_bps)), (30.5, 33.9));
        let skim13 = from_conf(
            "136.75:511:4:L 475.5:511:4 5359:511:4 10125:511:4 28550:53:4:L 21225:59:4:L \
             14175:76:4:L 3650:88:4 7100:133:4 28100:133:4 1905:140:4 18118:256:4:L 24940:256:4",
        );
        let p = plan(&skim13, &Limits::default());
        assert_eq!((mbit(p.spi_bps), mbit(p.lanes_bps)), (38.0, 44.6));
        assert!(p.fits() && p.fir_ok, "{:?}", p.problems);
        // the same 13 with the links left to the planner still fit
        let auto: Vec<Band> = skim13.into_iter().map(|b| Band { route: RoutePref::Auto, ..b }).collect();
        assert!(plan(&auto, &Limits::default()).fits());
    }

    #[test]
    fn region1_default_plan() {
        let b = band_plan(Region::R1, TenMetres::CwDigital, SixMetres::Off);
        assert_eq!(b.len(), 12);
        let p = plan(&b, &Limits::default());
        assert!(p.fits(), "{:?}", p.problems);
        let rs: Vec<u32> = p.slices.iter().map(|s| s.r).collect();
        assert_eq!(&rs[..4], &[511, 511, 511, 511]); // 2200, 630, 60, 30 m on DDCs 0-3
        // as the use case: the widest band (15 m, 450 kHz) at R 59; 17 m and 12 m (100 kHz: R 266) widened to R 256
        let r_of = |n: &str| p.slices.iter().find(|s| b[s.band].name == n).unwrap().r;
        assert_eq!((r_of("15 m"), r_of("17 m"), r_of("12 m"), r_of("20 m")), (59, 256, 256, 76));
        // 10 m SSB as well: 13 slices, still fits at 12 bits
        let p = plan(&band_plan(Region::R1, TenMetres::CwDigitalSsb, SixMetres::Off), &Limits::default());
        assert_eq!(p.slices.len(), 13);
        assert!(p.fits(), "{:?}", p.problems);
    }

    #[test]
    fn host_pool_from_the_kiwi() {
        let info = ko_proto::KiwiInfo { kiwi_offload: 1, ddcs: 13, host_ddcs: 10, spi_max_bps: 40e6, lanes_max_bps: 45e6, snapshot_bps: 2.79e6, snapshot_link: "spi".into(), ..Default::default() };
        let lim = Limits::from_info(&info, 90e6);
        let p = plan(&band_plan(Region::R1, TenMetres::CwDigital, SixMetres::Off), &lim);
        assert!(!p.fits());
        assert!(matches!(&p.problems[0], Problem::Refused(m) if m.contains("lets a PC use 10 receivers") && m.contains("turn off 2 bands")), "{:?}", p.problems);
        let lanes_off = Limits::from_info(&ko_proto::KiwiInfo { lanes_max_bps: 0.0, ..info }, 90e6);
        assert!(!lanes_off.lanes_available);
    }

    #[test]
    fn ddc_count_from_the_kiwi() {
        // 14 bands: a v27 KiwiSDR (14 DDCs) takes them; a FlyDog or an older image (13) refuses the 14th
        let mut b = band_plan(Region::R1, TenMetres::CwDigitalSsb, SixMetres::Off);
        b.push(Band::new("80 m FT8", 3572.0, 3575.0));
        assert_eq!(b.len(), 14);
        for x in b.iter_mut() {
            x.bits = 10; // (the link budget: 14 bands at 12 bits are over it)
        }
        let info = ko_proto::KiwiInfo { kiwi_offload: 1, ddcs: 14, host_ddcs: 14, spi_max_bps: 40e6, lanes_max_bps: 45e6, snapshot_bps: 2.79e6, snapshot_link: "spi".into(), ..Default::default() };
        let p = plan(&b, &Limits::from_info(&info, 90e6));
        assert!(!p.problems.iter().any(|x| matches!(x, Problem::Refused(_))), "{:?}", p.problems);
        let p = plan(&b, &Limits::from_info(&ko_proto::KiwiInfo { ddcs: 13, host_ddcs: 13, ..info }, 90e6));
        assert!(p.problems.iter().any(|x| matches!(x, Problem::Refused(m) if m.contains("has 13 receivers"))), "{:?}", p.problems);
    }

    /// The FlyDog's info as its kbridge (v27, with ko_total_max) gives it.
    fn flydog_info() -> ko_proto::KiwiInfo {
        ko_proto::KiwiInfo::parse(
            br#"{"kiwi_offload":1,"ddcs":13,"narrow_ddcs":4,"host_ddcs":13,"web_ddcs":13,"spi_max_bps":52000000,
                "lanes_max_bps":0,"total_max_bps":52000000,"snapshot_bps":2796752,"snapshot_link":"spi",
                "adc_hz":124997651.0,"board":"rpi","adc_bits":16,"cores":4,"narrow_max_r":1023,"max_r":511}"#,
        )
        .unwrap()
    }

    #[test]
    fn web888_banks() {
        let lim = Limits { user_cap_bps: 900e6, ..Limits::for_board(Board::WEB888) };
        let band = |i: usize| Band::new("wide", 1000.0 + 3000.0 * i as f64, 3700.0 + 3000.0 * i as f64);
        let nine: Vec<Band> = (0..9).map(band).collect(); // nine of 3.4 MS/s: three to a bank
        let p = plan(&nine, &lim);
        assert!(p.fits() && p.fir_ok && p.slices.iter().all(|s| s.r == 18), "{:?}", p.problems);
        let ten: Vec<Band> = (0..10).map(band).collect();
        assert!(!plan(&ten, &lim).fits());
    }

    #[test]
    fn flydog_from_its_info() {
        let lim = Limits::from_info(&flydog_info(), 90e6);
        assert_eq!(lim.board, Board::FLYDOG);
        assert_eq!((lim.ddcs, lim.spi_bps, lim.total_bps, lim.lanes_available), (13, 52e6, 52e6, false));
        // the same figures offline
        assert_eq!(Limits { snap_bps: 0.0, ..lim }, Limits { snap_bps: 0.0, ..Limits::for_board(Board::FLYDOG) });
        // a kbridge from before ko_total_max said 87 Mbit/s in all: without lanes, SPI's budget is the total
        let old = Limits::from_info(&ko_proto::KiwiInfo { total_max_bps: 87e6, ..flydog_info() }, 90e6);
        assert_eq!(old.total_bps, 52e6);

        // a narrow slice (52 kHz): R 961 at 125 MHz, on DDCs 0-3 (past 511); 6 m within reach
        let mut b = vec![Band::new("FT8 6 m", 50290.0, 50342.0), Band::new("6 m", 50000.0, 50350.0)];
        let p = plan(&b, &lim);
        assert!(p.fits() && p.problems.is_empty(), "{:?}", p.problems);
        let s0 = p.slices.iter().find(|s| s.band == 0).unwrap();
        assert_eq!((s0.r, s0.ddc), (961, 0));
        assert!((s0.fs - 125e6 / 1922.0).abs() < 1e-6);
        assert_eq!(lim.board.r_for_width(s0.request_width_hz), Some(961));
        let s1 = p.slices.iter().find(|s| s.band == 1).unwrap();
        assert_eq!((s1.r, s1.ddc, s1.center_hz), (142, 1, 50_175_000.0));
        assert!(!s1.lanes && !s0.lanes);
        assert!((p.spi_bps - (lim.snap_bps + (s0.fs + s1.fs) * bits_per_sample(12))).abs() < 1.0);
        // the KiwiSDR refuses 6 m (and would not hear it); a FlyDog tunes up to 62.5 MHz, not past it
        let k = plan(&b, &Limits::default());
        assert!(k.problems.iter().any(|x| matches!(x, Problem::Refused(m) if m.starts_with("6 m: edges out of range"))), "{:?}", k.problems);
        b.push(Band::new("too high", 62500.0, 62700.0));
        assert!(!plan(&b, &lim).fits());
        // 100 kHz: R 500, on any DDC (not past 511); and one slice takes up to 2.78 MHz: all of 10 m at R 29 (a
        // KiwiSDR's stops at 1.48)
        let p = plan(&[Band::new("17 m", 18068.0, 18168.0), Band::new("10 m", 28000.0, 29700.0)], &lim);
        assert_eq!(p.slices.iter().map(|s| s.r).collect::<Vec<_>>(), vec![29, 500]);
        assert!(!plan(&[Band::new("10 m", 28000.0, 29700.0)], &Limits::default()).fits());
    }

    #[test]
    fn flydog_budget_and_narrow_ddcs() {
        let lim = Limits::from_info(&flydog_info(), 90e6);
        // Region 1 with 6 m at 12 bits: over SPI's 52 Mbit/s (there are no lanes to spill to)
        let b = band_plan(Region::R1, TenMetres::CwDigital, SixMetres::CwDigital);
        assert_eq!(b.len(), 13);
        assert!(!plan(&b.iter().cloned().map(|x| Band { bits: 8, ..x }).collect::<Vec<_>>(), &lim).fits()); // (8 bits: 53.2)
        let b = band_plan(Region::R1, TenMetres::Off, SixMetres::CwDigital);
        let p = plan(&b, &lim);
        assert!(p.problems.iter().any(|x| matches!(x, Problem::Refused(m) if m.contains("SPI over its budget") && m.contains("of 52 Mbit/s"))), "{:?}", p.problems);
        assert!(p.slices.iter().all(|s| !s.lanes) && p.lanes_bps == 0.0);
        // without 10 m, at 8 bits, it fits: 12 slices, every one on SPI, the total against SPI's budget
        let b8: Vec<Band> = b.iter().cloned().map(|x| Band { bits: 8, ..x }).collect();
        let p = plan(&b8, &lim);
        assert!(p.fits() && p.fir_ok, "{:?}", p.problems);
        assert_eq!(p.slices.len(), 12);
        assert!(p.total_bps <= 52e6 && p.total_bps == p.spi_bps);
        // R per band at 125 MHz: 2200 / 630 / 60 m at the narrow DDCs' 1023, 30 m (50 kHz) at 1000; 17 and 12 m
        // (100 kHz) fit any DDC at 500
        let r_of = |n: &str| p.slices.iter().find(|s| b8[s.band].name == n).unwrap();
        assert_eq!((r_of("2200 m").r, r_of("630 m").r, r_of("60 m").r, r_of("30 m").r), (1023, 1023, 1023, 1000));
        assert!(["2200 m", "630 m", "60 m", "30 m"].iter().all(|n| r_of(n).ddc < 4));
        assert_eq!((r_of("17 m").r, r_of("12 m").r, r_of("20 m").r, r_of("6 m").r), (500, 500, 142, 142));
        // a fifth narrow band: the four narrowest keep DDCs 0-3, 30 m (the widest of them) goes to R 511 (97.8 kHz)
        // on another DDC, with a note
        let mut b5 = b8.clone();
        b5.push(Band::new("80 m FT8", 3572.0, 3575.0));
        let p = plan(&b5, &lim);
        let r_of = |n: &str| p.slices.iter().find(|s| b5[s.band].name == n).unwrap();
        assert_eq!((r_of("80 m FT8").r, r_of("80 m FT8").ddc), (1023, 3));
        assert_eq!((r_of("30 m").r, r_of("30 m").ddc > 3), (511, true));
        assert!(p.problems.iter().any(|x| matches!(x, Problem::Warning(m) if m == "30 m: recorded 98 kHz wide (only 4 slices can be narrower: DDCs 0–3)")), "{:?}", p.problems);
        // a :L slice: refused (no lanes on a FlyDog)
        let p = plan(&[Band { route: RoutePref::Lanes, ..Band::new("20 m", 14000.0, 14350.0) }], &lim);
        assert!(p.problems.iter().any(|x| matches!(x, Problem::Refused(m) if m.contains("a FlyDog has no lanes"))), "{:?}", p.problems);
    }

    #[test]
    fn kiwisdr_offline_defaults_unchanged() {
        let d = Limits::default();
        assert_eq!((d.spi_bps, d.lanes_bps, d.total_bps, d.ddcs, d.host_ddcs, d.lanes_available), (40e6, 45e6, 87e6, 14, 14, true));
        assert_eq!(d.snap_bps, 8752.0 * 32.0 / (102.0 * 65536.0 / 66_666_600.0));
        assert_eq!(d.board, Board::KIWISDR);
        // the KiwiSDR's own info (from today's kbridge) plans exactly as the offline default does
        let i = ko_proto::KiwiInfo::parse(
            br#"{"kiwi_offload":1,"ddcs":14,"narrow_ddcs":4,"host_ddcs":14,"spi_max_bps":40000000,"lanes_max_bps":45000000,
                "total_max_bps":87000000,"snapshot_bps":2793068,"snapshot_link":"spi","adc_hz":66666812.3,"board":"beaglebone",
                "adc_bits":14,"cores":1,"narrow_max_r":511,"max_r":256}"#,
        )
        .unwrap();
        let lim = Limits::from_info(&i, 90e6);
        assert_eq!(lim.board, Board::KIWISDR);
        let b = band_plan(Region::R1, TenMetres::CwDigitalSsb, SixMetres::Off);
        let (p, q) = (plan(&b, &lim), plan(&b, &Limits::default()));
        assert_eq!(p.slices, q.slices);
        assert_eq!((mbit(p.spi_bps), mbit(p.lanes_bps), mbit(p.total_bps)), (mbit(q.spi_bps), mbit(q.lanes_bps), mbit(q.total_bps)));
        // and 6 m is no band for a KiwiSDR: band_plan leaves it out unless asked
        assert!(!b.iter().any(|x| x.name == "6 m"));
    }

    #[test]
    fn refusals() {
        let mut b = band_plan(Region::R2, TenMetres::CwDigitalSsb, SixMetres::Off);
        for x in b.iter_mut() {
            x.bits = 16;
        }
        let p = plan(&b, &Limits::default());
        assert!(!p.fits());
        let mut one = vec![Band::new("wide", 7000.0, 9000.0)];
        assert!(!plan(&one, &Limits::default()).fits());
        one[0].hi_hz = 7_100_000.0;
        assert!(plan(&one, &Limits::default()).fits());
    }
}
