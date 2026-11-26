//! The UDP stream from kbridge -> events: slice messages, time maps, markers, samples (with their exact index since the
//! DDC's release) and gaps. A port of `host/hpsdr/ko_source.c`'s receive path, plus the sample counting of
//! `bridge/kwf.c` (markers start the count, SYNC groups correct it).
//!
//! Datagrams pass a 64-datagram reorder window; a gap that stays is a loss and the stream restarts at the next frame
//! start. After a loss the group count of every DDC is uncertain: its data groups are held until its next SYNC group
//! (one every 128 groups), which gives the number of the next group, so the held groups and the gap before them land
//! at their exact place.
//!
//! Where a link's groups start is found from whole groups (`group_ok`: a header alone often reads right at a wrong
//! phase, and there a sample's top bits as a marker that sets its DDC's configuration at random), at the start and
//! after every break in the index; a locked link is checked group by group and sought again when it is lost.

use crate::wire::*;

/// Gateware group header -> (tag, exponent).
fn hdr(w: u32) -> (u32, u32) {
    let h = w >> 24;
    (h >> 4, h & 15)
}
/// Whether a group is one the gateware's packer makes (`gateware/stream/wb_pack.v`): a DDC's data group (e 0 to
/// 16 - M, so at most 8), its marker (e 15) or SYNC (e 14), whose words 3-15 are zero, or a snapshot chunk (tag 15, type
/// 1 or 2). The header alone does not tell: at a wrong phase a sample's top bits often read as one (a small negative
/// sample's as a marker), and at 14 bits a group's words 1, 5, 8 and 15 begin as headers do in 92-98 % of groups.
fn group_ok(g: &[u32]) -> bool {
    let (tag, e) = hdr(g[0]);
    if tag == 15 {
        return e == 1 || e == 2;
    }
    e <= 8 || (e >= 14 && g[3..16].iter().all(|&x| x == 0))
}

/// A DDC's new configuration, from its marker group.
#[derive(Clone, Copy, Debug)]
pub struct Marker {
    pub ddc: u8,
    pub epoch: u8,
    pub cfg: u32,
    pub r: u32,
    pub gain: u32,
    pub bits: u8,
    pub lanes: bool,
    /// The DDC streams (cfg enable bit); false: it was stopped.
    pub enabled: bool,
    /// The 48-bit ADC tick of the reset release (0 from gateware older than v21: no timing).
    pub rtick: u64,
}

pub enum Event<'a> {
    Slice(SliceMsg),
    Time(TimeMap),
    Marker(Marker),
    /// Samples of `ddc`: `iq[n]` is sample `index + n` after its last marker, as (I, Q) = (re, im). They are one
    /// data group, `group` (16 words as received: what a KIQ recording stores), of `bits`-bit mantissas.
    Samples { ddc: u8, index: u64, iq: &'a [[i16; 2]], group: &'a [u32; 16], bits: u8 },
    /// `samples` samples of `ddc` never arrived before sample `index` (FPGA drops, or datagrams lost).
    Gap { ddc: u8, index: u64, samples: u64 },
    /// What the kbridge is (the answer to [`crate::Request::info`], on the control connection).
    Info(Box<crate::KiwiInfo>),
}

#[derive(Default, Clone, Debug)]
pub struct Stats {
    pub datagrams: u64,
    pub bytes: u64,
    pub lost: u64,
    pub resyncs: u64,
    pub realigns: u64,
    pub bad_frames: u64,
    pub groups: [u64; 16],
    pub gap_samples: [u64; 16],
    pub dropped_held: u64,
    /// Groups that arrived on the other link than their DDC's current configuration (the previous one's, in flight).
    pub wrong_path: u64,
    /// SYNC groups that found a DDC's count ahead (stale groups were counted): corrected backwards, no gap.
    pub recounts: u64,
    /// Groups the gateware never makes (`group_ok`), dropped: a marker header on words that are not a marker, say.
    pub bad_groups: u64,
    /// A link's group phase lost (more than 6 of 32 groups bad) and sought again.
    pub unlocks: u64,
    /// Phase searches where two or more phases looked like groups.
    pub ambiguous: u64,
}

struct Framer {
    w: Vec<u32>,
    next: Option<u32>,
    locked: bool,
    /// The lock's check: groups seen, and bad, of 32.
    checked: u32,
    bad: u32,
    /// The index mod 16 where groups start, from the last clear lock (kept over losses).
    grid: Option<u32>,
}
impl Framer {
    fn new() -> Self {
        Framer { w: Vec::with_capacity(8192), next: None, locked: false, checked: 0, bad: 0, grid: None }
    }
    fn reset(&mut self) {
        self.w.clear();
        self.next = None;
        self.unlock();
    }
    fn unlock(&mut self) {
        self.locked = false;
        self.checked = 0;
        self.bad = 0;
    }
}

#[derive(Clone)]
struct DdcState {
    known: bool,
    /// The current configuration's link (its marker's cfg): its groups come only on that path.
    lanes: bool,
    bits: u8,
    s: usize,
    gcount: u64,
    uncertain: bool,
    held: Vec<[u32; 16]>,
}
impl Default for DdcState {
    fn default() -> Self {
        DdcState { known: false, lanes: false, bits: 12, s: 21, gcount: 0, uncertain: false, held: Vec::new() }
    }
}

const WIN: u32 = 64;
const HELD_MAX: usize = 512;

pub struct Decoder {
    pend: Vec<Option<(u32, u16, Vec<u8>)>>,
    expect: Option<u32>,
    sb: Vec<u8>,
    spi: Framer,
    lanes: Framer,
    lw: Vec<u32>,
    ddc: [DdcState; 16],
    iq: Vec<[i16; 2]>,
    pub stats: Stats,
}

impl Default for Decoder {
    fn default() -> Self {
        Self::new()
    }
}

impl Decoder {
    pub fn new() -> Self {
        Decoder {
            pend: vec![None; WIN as usize],
            expect: None,
            sb: Vec::with_capacity(1 << 16),
            spi: Framer::new(),
            lanes: Framer::new(),
            lw: Vec::new(),
            ddc: Default::default(),
            iq: Vec::with_capacity(32),
            stats: Stats::default(),
        }
    }

    /// One UDP datagram from kbridge.
    pub fn datagram(&mut self, p: &[u8], out: &mut dyn FnMut(Event)) {
        if p.len() < 12 || le32(p, 0) != KOD1 {
            return;
        }
        let seq = le32(p, 4);
        let first = le16(p, 8);
        let len = le16(p, 10) as usize;
        if len + 12 > p.len() {
            return;
        }
        self.stats.datagrams += 1;
        self.stats.bytes += p.len() as u64;
        let pl = &p[12..12 + len];
        let Some(expect) = self.expect else {
            self.apply(seq, first, pl, out);
            return;
        };
        let d = seq.wrapping_sub(expect);
        if d >= 1 << 31 {
            return; // late: already given up on
        }
        if d > 0 {
            if d < WIN {
                self.pend[(seq % WIN) as usize] = Some((seq, first, pl.to_vec()));
            }
            let waiting = self.pend.iter().filter(|x| x.is_some()).count() as u32;
            if d >= WIN || waiting > WIN / 2 {
                self.stats.lost += 1;
                self.pend.iter_mut().for_each(|x| *x = None);
                self.resync();
            }
            return;
        }
        self.apply(seq, first, pl, out);
        while let Some(e) = self.expect {
            let slot = (e % WIN) as usize;
            match self.pend[slot].take() {
                Some((s, f, d)) if s == e => self.apply(s, f, &d, out),
                other => {
                    self.pend[slot] = other;
                    break;
                }
            }
        }
    }

    fn resync(&mut self) {
        self.expect = None;
        self.sb.clear();
        self.spi.reset();
        self.lanes.reset();
        self.stats.resyncs += 1;
        self.all_uncertain();
    }
    fn all_uncertain(&mut self) {
        for d in self.ddc.iter_mut() {
            if d.known {
                d.uncertain = true;
            }
        }
    }

    fn apply(&mut self, seq: u32, first: u16, pl: &[u8], out: &mut dyn FnMut(Event)) {
        if self.expect.is_none() {
            if first == 0xffff || first as usize > pl.len() {
                return;
            }
            self.sb.clear();
            self.sb.extend_from_slice(&pl[first as usize..]);
        } else {
            self.sb.extend_from_slice(pl);
        }
        self.expect = Some(seq.wrapping_add(1));
        self.frames(out);
    }

    fn frames(&mut self, out: &mut dyn FnMut(Event)) {
        let mut o = 0usize;
        let sb = std::mem::take(&mut self.sb);
        while sb.len() - o >= 4 {
            let f = &sb[o..];
            let left = f.len();
            let magic = le32(f, 0);
            let need = match magic {
                KOS1 => KOS1_LEN,
                KOT1 => KOT1_LEN,
                KWF1 => {
                    if left < 28 {
                        break;
                    }
                    28 + le32(f, 24) as usize
                }
                KOL2 => {
                    if left < 28 {
                        break;
                    }
                    28 + 4 * le32(f, 24) as usize
                }
                KOW2 => {
                    if left < 24 {
                        break;
                    }
                    24 + 4 * le32(f, 20) as usize
                }
                _ => {
                    self.stats.bad_frames += 1;
                    self.resync();
                    return;
                }
            };
            if left < need {
                break;
            }
            let f = &f[..need];
            match magic {
                KOS1 => out(Event::Slice(SliceMsg::parse(f))),
                KOT1 => out(Event::Time(TimeMap::parse(f))),
                KOW2 => {
                    let idx = le32(f, 16);
                    let nw = le32(f, 20) as usize;
                    let words: Vec<u32> = (0..nw).map(|i| le32(f, 24 + 4 * i)).collect();
                    self.feed(false, idx, &words, out);
                }
                KOL2 => {
                    let nslots = le16(f, 8) as usize;
                    let avail = le32(f, 12) as usize;
                    let idx = le32(f, 16);
                    let nsamp = le32(f, 20) as usize;
                    let nw = le32(f, 24) as usize;
                    let packed: Vec<u32> = (0..nw).map(|i| le32(f, 28 + 4 * i)).collect();
                    let mut lw = std::mem::take(&mut self.lw);
                    lanes_words(&packed, nslots, nsamp, avail, &mut lw);
                    self.feed(true, idx, &lw, out);
                    self.lw = lw;
                }
                _ => {} // KWF1: the full-band waterfall (not used here)
            }
            o += need;
        }
        self.sb = sb;
        self.sb.drain(..o);
    }

    fn feed(&mut self, lanes: bool, idx: u32, w: &[u32], out: &mut dyn FnMut(Event)) {
        let mut realign = false;
        {
            let fr = if lanes { &mut self.lanes } else { &mut self.spi };
            if fr.next != Some(idx) {
                if fr.next.is_some() {
                    realign = true;
                }
                fr.w.clear();
                fr.unlock();
            }
            fr.next = Some(idx.wrapping_add(w.len() as u32));
            fr.w.extend_from_slice(w);
        }
        if realign {
            self.stats.realigns += 1;
            self.all_uncertain();
        }
        let fr = if lanes { &mut self.lanes } else { &mut self.spi };
        if !fr.locked {
            // Each phase's first 48 whole groups (49 groups of words, for phase 15's): the one where nearly all are
            // groups. Two or more alike (repeating or zero samples look like groups at other phases too): the only
            // one with markers or SYNCs among them (13 zero words never follow a header-like word at a wrong phase),
            // else the one on the grid of the last lock (kbridge's index runs on over what is lost, but need not be a
            // multiple of 16 at a group: a host's starts where kbridge took a snapshot group out), else later groups.
            const NG: usize = 48;
            if fr.w.len() < (NG + 1) * 16 {
                return;
            }
            let idx0 = fr.next.unwrap_or(0).wrapping_sub(fr.w.len() as u32);
            let (mut n_good, mut first, mut on_grid, mut anchored, mut n_anchored) = (0, None, None, None, 0);
            for off in 0..16 {
                let (mut good, mut anchors) = (0, 0);
                for i in 0..NG {
                    let g = &fr.w[off + 16 * i..off + 16 * i + 16];
                    if group_ok(g) {
                        good += 1;
                        let (tag, e) = hdr(g[0]);
                        anchors += (tag < 15 && e >= 14) as usize;
                    }
                }
                if good * 10 < NG * 9 {
                    continue;
                }
                n_good += 1;
                first.get_or_insert(off);
                if Some(idx0.wrapping_add(off as u32) % 16) == fr.grid {
                    on_grid = Some(off);
                }
                if anchors > 0 {
                    anchored = Some(off);
                    n_anchored += 1;
                }
            }
            let mut best = first;
            if n_good > 1 {
                self.stats.ambiguous += 1;
                best = if n_anchored == 1 { anchored } else { on_grid };
            }
            let Some(best) = best else {
                let keep = fr.w.len() - NG * 16;
                fr.w.drain(..keep);
                return;
            };
            fr.grid = Some(idx0.wrapping_add(best as u32) % 16);
            fr.w.drain(..best);
            fr.locked = true;
            fr.checked = 0;
            fr.bad = 0;
        }
        // Locked: every group checked as it comes (a bad one is never applied), the phase sought again when more than
        // 6 of 32 are bad (as kbridge's kwf_lock_check).
        let words = std::mem::take(&mut fr.w);
        let whole = words.len() / 16 * 16;
        let mut i = 0;
        while i < whole {
            let ok = self.group(words[i..i + 16].try_into().unwrap(), lanes, out);
            i += 16;
            let fr = if lanes { &mut self.lanes } else { &mut self.spi };
            fr.bad += !ok as u32;
            fr.checked += 1;
            if fr.checked < 32 {
                continue;
            }
            let lost = fr.bad > 6;
            fr.checked = 0;
            fr.bad = 0;
            if lost {
                fr.unlock();
                self.stats.unlocks += 1;
                self.all_uncertain();
                break;
            }
        }
        let fr = if lanes { &mut self.lanes } else { &mut self.spi };
        fr.w = words;
        fr.w.drain(..i);
    }

    /// One group from a link. False if it is not one the gateware makes (`group_ok`): dropped, and counted against the
    /// link's lock.
    fn group(&mut self, g: &[u32; 16], lanes: bool, out: &mut dyn FnMut(Event)) -> bool {
        if !group_ok(g) {
            self.stats.bad_groups += 1;
            return false;
        }
        let (tag, e) = hdr(g[0]);
        if tag >= 15 {
            return true; // raw ADC / DDC snapshots
        }
        let t = tag as usize;
        if e == 15 {
            let cfg = ((g[0] & 0xffff) << 8) | (g[1] >> 24);
            let m = Marker {
                ddc: tag as u8,
                epoch: ((g[0] >> 16) & 0xff) as u8,
                cfg,
                r: (cfg & 0x1ff) | (((g[1] >> 16) & 1) << 9), // R bit 9: the marker's spare byte (v26)
                gain: (cfg >> 15) & 0xf,
                bits: bits_of_code((cfg >> 19) & 7),
                lanes: cfg & (1 << 23) != 0,
                enabled: cfg & (1 << 22) != 0,
                rtick: (((g[1] & 0xffff) as u64) << 32) | g[2] as u64,
            };
            let d = &mut self.ddc[t];
            self.stats.dropped_held += d.held.len() as u64;
            *d = DdcState {
                known: m.enabled && m.r > 0,
                lanes: m.lanes,
                bits: m.bits,
                s: samples_per_group(m.bits),
                ..Default::default()
            };
            out(Event::Marker(m));
            return true;
        }
        if !self.ddc[t].known {
            return true;
        }
        if self.ddc[t].lanes != lanes {
            // the previous configuration's groups still in flight on its old link (the two links are not in step):
            // counting them would put the new configuration's count ahead
            self.stats.wrong_path += 1;
            return true;
        }
        if e == 14 {
            let want = (g[0] & 0xffff) as i64;
            let d = &mut self.ddc[t];
            // how far the count is behind (positive: groups lost) or ahead (negative: stale groups counted), as a
            // signed 16-bit difference: a small over-count must never read as a 65536-group (2^16) gap
            let mut dx = (want - (d.gcount & 0xffff) as i64) & 0xffff;
            if dx >= 0x8000 {
                dx -= 0x10000;
            }
            let n = d.held.len() as i64;
            let s = d.s as u64;
            let g0 = d.gcount as i64;
            if d.uncertain {
                d.uncertain = false;
                let next = (g0 + dx).max(n); // the number of the group after the held ones
                let first = next - n;
                if first > g0 {
                    let gap = (first - g0) as u64;
                    self.stats.gap_samples[t] += gap * s;
                    out(Event::Gap { ddc: tag as u8, index: g0 as u64 * s, samples: gap * s });
                } else if first < g0 {
                    self.stats.recounts += 1;
                }
                let held = std::mem::take(&mut self.ddc[t].held);
                self.ddc[t].gcount = first as u64;
                for h in &held {
                    self.emit(t, h, e_of(h), out);
                }
                self.ddc[t].gcount = next as u64;
            } else if dx > 0 {
                let x = dx as u64;
                self.stats.gap_samples[t] += x * s;
                out(Event::Gap { ddc: tag as u8, index: d.gcount * s, samples: x * s });
                d.gcount += x;
            } else if dx < 0 {
                d.gcount = (g0 + dx).max(0) as u64; // (the samples already given out at the counts it repeats are kept)
                self.stats.recounts += 1;
            }
            return true;
        }
        if self.ddc[t].uncertain {
            let d = &mut self.ddc[t];
            if d.held.len() >= HELD_MAX {
                d.held.remove(0);
                self.stats.dropped_held += 1;
            }
            d.held.push(*g);
            return true;
        }
        self.emit(t, g, e, out);
        true
    }

    fn emit(&mut self, t: usize, g: &[u32; 16], e: u32, out: &mut dyn FnMut(Event)) {
        let (m, s) = (self.ddc[t].bits as u32, self.ddc[t].s);
        self.iq.clear();
        for k in 0..s {
            let q = field(g, m, 2 * k as u32, e); // field 2k: Q (the gateware's "I")
            let i = field(g, m, 2 * k as u32 + 1, e); // field 2k+1: I
            self.iq.push([i, q]);
        }
        self.stats.groups[t] += 1;
        let index = self.ddc[t].gcount * s as u64;
        self.ddc[t].gcount += 1;
        out(Event::Samples { ddc: t as u8, index, iq: &self.iq, group: g, bits: m as u8 });
    }
}

fn e_of(g: &[u32; 16]) -> u32 {
    hdr(g[0]).1
}

/// A data group's samples ((I, Q) = (re, im), exact at 16 bits) from its 16 words and its mantissa width (as the
/// stream decoder does; for reading KIQ recordings). A group of zeros gives zeros (a KIQ file's gap).
pub fn unpack_group(g: &[u32; 16], bits: u8, out: &mut Vec<[i16; 2]>) {
    let e = e_of(g).min(8);
    let m = bits as u32;
    for k in 0..crate::samples_per_group(bits) {
        let q = field(g, m, 2 * k as u32, e);
        let i = field(g, m, 2 * k as u32 + 1, e);
        out.push([i, q]);
    }
}

/// Field n of a group (M bits each, MSB first after the 8-bit header), sign-extended and scaled by the exponent, at
/// the 16-bit FIR scale: exact in an i16 (as kbridge's kwf_field).
#[inline]
fn field(g: &[u32; 16], m: u32, n: u32, e: u32) -> i16 {
    let b = 8 + n * m;
    let (w, off) = ((b >> 5) as usize, b & 31);
    let f = if off + m <= 32 { g[w] << off } else { (g[w] << off) | (g[w + 1] >> (32 - off)) };
    let x = ((f as i32) >> (32 - m)) * (1 << e);
    x.clamp(-32768, 32767) as i16
}

/// A PRU lanes record -> stream words: 10 three-bit samples per packed word (earliest in the high bits; the last word
/// may be partial), sample bit l = lane l, 32 samples per slot = one word per lane, MSB first.
fn lanes_words(w: &[u32], nslots: usize, nsamp: usize, avail: usize, out: &mut Vec<u32>) {
    out.clear();
    let nw = w.len();
    if nw == 0 {
        return;
    }
    let k_last = nsamp as i64 - 10 * (nw as i64 - 1);
    for sl in 0..nslots {
        let mut l = [0u32; 3];
        for b in 0..32 {
            let s = sl * 32 + b;
            let (wi, pos) = (s / 10, (s % 10) as i64);
            if s >= nsamp || wi >= nw {
                break;
            }
            let v = if wi < nw - 1 {
                (w[wi] >> (3 * (9 - pos))) & 7
            } else {
                (w[wi] >> (3 * (k_last - 1 - pos))) & 7
            };
            for (c, lc) in l.iter_mut().enumerate() {
                *lc |= ((v >> c) & 1) << (31 - b);
            }
        }
        out.extend_from_slice(&l);
    }
    out.truncate((3 * nslots).min(avail));
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Build a 12-bit data group of DDC `tag` with exponent `e` and the given (I, Q) mantissas.
    fn data_group(tag: u32, e: u32, iq: &[(i32, i32)]) -> [u32; 16] {
        let mut bits: Vec<bool> = Vec::new();
        let hdr = (tag << 4) | e;
        for k in (0..8).rev() {
            bits.push((hdr >> k) & 1 != 0);
        }
        for &(i, q) in iq {
            for v in [q, i] {
                for k in (0..12).rev() {
                    bits.push((v >> k) & 1 != 0);
                }
            }
        }
        let mut g = [0u32; 16];
        for (n, b) in bits.iter().enumerate() {
            if *b {
                g[n / 32] |= 1 << (31 - n % 32);
            }
        }
        g
    }
    fn marker(tag: u32, r: u32, rtick: u64) -> [u32; 16] {
        let cfg = r | (1 << 22); // 12-bit (code 0), enabled
        let mut g = [0u32; 16];
        g[0] = (((tag << 4) | 15) << 24) | (7 << 16) | (cfg >> 8);
        g[1] = ((cfg & 0xff) << 24) | ((rtick >> 32) as u32 & 0xffff);
        g[2] = rtick as u32;
        g
    }
    fn sync(tag: u32, next: u32) -> [u32; 16] {
        let mut g = [0u32; 16];
        g[0] = (((tag << 4) | 14) << 24) | (next & 0xffff);
        g
    }

    #[test]
    fn decodes_fields_exactly() {
        let iq: Vec<(i32, i32)> = (0..21).map(|k| (k * 97 - 1000, 2047 - k * 200)).collect();
        let g = data_group(3, 4, &iq);
        let mut d = Decoder::new();
        d.ddc[3] = DdcState { known: true, bits: 12, s: 21, ..Default::default() };
        let mut got = Vec::new();
        d.group(&g, false, &mut |e| {
            if let Event::Samples { iq, .. } = e {
                got.extend_from_slice(iq)
            }
        });
        let want: Vec<[i16; 2]> = iq.iter().map(|&(i, q)| [(i * 16) as i16, (q * 16) as i16]).collect();
        assert_eq!(got, want);
    }

    #[test]
    fn counts_and_fills_gaps_from_sync() {
        let mut d = Decoder::new();
        let mut log: Vec<String> = Vec::new();
        let mut ev = |e: Event| match e {
            Event::Marker(m) => log.push(format!("M{} R{} t{}", m.ddc, m.r, m.rtick)),
            Event::Samples { index, iq, .. } => log.push(format!("S{} n{}", index, iq.len())),
            Event::Gap { index, samples, .. } => log.push(format!("G{} n{}", index, samples)),
            _ => {}
        };
        let dg = data_group(1, 0, &[(1, 1); 21]);
        d.group(&marker(1, 133, 123_456), false, &mut ev);
        d.group(&sync(1, 0), false, &mut ev);
        d.group(&dg, false, &mut ev);
        d.group(&dg, false, &mut ev);
        // two groups dropped in the FPGA: the next SYNC says group 4 comes next
        d.group(&sync(1, 4), false, &mut ev);
        d.group(&dg, false, &mut ev);
        // a stream loss: held until the SYNC, which says the 2 held groups are 9 and 10
        d.all_uncertain();
        d.group(&dg, false, &mut ev);
        d.group(&dg, false, &mut ev);
        d.group(&sync(1, 11), false, &mut ev);
        d.group(&dg, false, &mut ev);
        assert_eq!(
            log,
            vec![
                "M1 R133 t123456", "S0 n21", "S21 n21", "G42 n42", "S84 n21", "G105 n84", "S189 n21", "S210 n21",
                "S231 n21"
            ]
        );
    }

    /// A DDC moved from SPI to the lanes: the old configuration's groups still arriving on SPI are not counted, and a
    /// count found ahead by a SYNC is corrected backwards instead of reading as a 65536-group gap.
    #[test]
    fn stale_groups_on_the_old_link_and_overcounts() {
        let log = std::cell::RefCell::new(Vec::<String>::new());
        let mut ev = |e: Event| match e {
            Event::Samples { index, .. } => log.borrow_mut().push(format!("S{index}")),
            Event::Gap { index, samples, .. } => log.borrow_mut().push(format!("G{index}+{samples}")),
            _ => {}
        };
        let mut d = Decoder::new();
        let dg = data_group(0, 0, &[(1, 1); 21]);
        let mut mk = marker(0, 511, 1000);
        mk[0] |= 1 << 15; // cfg bit 23 (in word 0 as cfg >> 8): the lanes
        d.group(&mk, true, &mut ev);
        d.group(&dg, false, &mut ev); // the old SPI configuration's group: ignored
        d.group(&dg, true, &mut ev); // group 0
        d.group(&sync(0, 1), true, &mut ev); // in step
        d.group(&dg, true, &mut ev); // group 1
        assert_eq!(*log.borrow(), vec!["S0", "S21"]);
        assert_eq!(d.stats.wrong_path, 1);
        // an over-count (2 groups counted that the FPGA never sent): the SYNC says group 0 comes next, not 2
        log.borrow_mut().clear();
        d.group(&sync(0, 0), true, &mut ev);
        d.group(&dg, true, &mut ev);
        assert_eq!(*log.borrow(), vec!["S0"]); // no 65534-group gap
        assert_eq!(d.stats.recounts, 1);
    }

    /// Words as 'KOW2' frames of `per` words, their index from `idx` on.
    fn feed_words(d: &mut Decoder, w: &[u32], per: usize, idx: u32, out: &mut dyn FnMut(Event)) {
        for (k, c) in w.chunks(per).enumerate() {
            d.feed(false, idx.wrapping_add((k * per) as u32), c, out);
        }
    }
    /// A 12-bit data group of DDC 2 whose words begin as headers do at wrong phases, as 14-bit samples' often do: word
    /// 15 as a marker of DDC 0 (sample 19's I is 15: its low byte 0x0f), word 5 as one of DDC 3 (sample 6's Q ends in
    /// 3, its I is -5: 0x3f), the rest varying.
    fn tricky_group(k: i32) -> [u32; 16] {
        let mut iq: Vec<(i32, i32)> =
            (0..21).map(|j| ((k * 37 + j * 101) % 1500 - 700, (k * 53 + j * 71) % 1400 - 650)).collect();
        iq[19].0 = 15;
        iq[6] = (-5, 0x013);
        data_group(2, 0, &iq)
    }
    /// DDC 2's marker and SYNC (if `marked`), then n tricky groups from group `from`, a SYNC every 128.
    fn tricky_words(n: i32, from: i32, marked: bool) -> Vec<u32> {
        let mut gs = Vec::new();
        if marked {
            gs.push(marker(2, 76, 5));
            gs.push(sync(2, from as u32));
        }
        for k in from..from + n {
            gs.push(tricky_group(k));
            if (k + 1) % 128 == 0 {
                gs.push(sync(2, (k + 1) as u32));
            }
        }
        gs.concat()
    }
    #[derive(Default)]
    struct Tally {
        markers: Vec<u8>,
        got: [u64; 16],
    }
    impl Tally {
        fn ev(&mut self, e: Event) {
            match e {
                Event::Marker(m) => self.markers.push(m.ddc),
                Event::Samples { ddc, iq, .. } => self.got[ddc as usize] += iq.len() as u64,
                _ => {}
            }
        }
    }

    /// Entered one word into a group (as after a loss): the phase a word early has a header-like word 15 in every group
    /// (the old framer locked there and took every group for a marker of DDC 0).
    #[test]
    fn entered_mid_group_a_phase_a_word_early_is_not_taken() {
        let mut w = tricky_group(999)[1..].to_vec();
        w.extend(tricky_words(600, 0, true));
        let mut d = Decoder::new();
        let mut t = Tally::default();
        feed_words(&mut d, &w, 333, 1, &mut |e| t.ev(e));
        assert_eq!(t.markers, vec![2]);
        assert_eq!(t.got[2], 600 * 21);
        assert_eq!(t.got[0], 0);
        assert_eq!(d.stats.unlocks, 0);
        assert_eq!(d.stats.bad_groups, 0);
    }

    /// 5 words gone mid-stream with the index running on: the groups now read 5 words late, word 5 of each a header (a
    /// marker of DDC 3). Seen within 32 groups, the phase found again, the rest placed by the next SYNC.
    #[test]
    fn a_locked_links_phase_lost_is_found_again() {
        let mut w = tricky_words(300, 0, true);
        w.drain(16 * 150 + 3..16 * 150 + 8);
        w.extend(tricky_words(900, 300, false));
        let mut d = Decoder::new();
        let mut t = Tally::default();
        feed_words(&mut d, &w, 500, 0, &mut |e| t.ev(e));
        assert_eq!(t.markers, vec![2]); // never DDC 3's or DDC 0's
        assert_eq!(d.stats.unlocks, 1);
        assert!(d.stats.bad_groups > 0);
        assert_eq!(t.got[3], 0);
        assert_eq!(t.got[0], 0);
        assert!(t.got[2] >= (1200 - 200) * 21, "{}", t.got[2]);
        assert!(t.got[2] < 1200 * 21);
    }

    /// A header saying marker or SYNC on words that are not one: dropped, no configuration taken from it.
    #[test]
    fn a_marker_header_on_a_group_not_a_marker_is_no_configuration() {
        let mut d = Decoder::new();
        let log = std::cell::RefCell::new(Vec::<String>::new());
        let mut ev = |e: Event| match e {
            Event::Marker(m) => log.borrow_mut().push(format!("M{} R{}", m.ddc, m.r)),
            Event::Samples { index, .. } => log.borrow_mut().push(format!("S{index}")),
            _ => {}
        };
        let dg = data_group(1, 0, &[(1, 1); 21]);
        assert!(d.group(&marker(1, 133, 1), false, &mut ev));
        assert!(d.group(&sync(1, 0), false, &mut ev));
        assert!(d.group(&dg, false, &mut ev));
        // e 15, saying the lanes and a new epoch, but word 7 not zero
        let mut bad = marker(1, 200, 2);
        bad[0] = (bad[0] | 1 << 15) & !(0xff << 16) | 99 << 16;
        bad[7] = 0x1234_5678;
        assert!(!d.group(&bad, false, &mut ev));
        let mut bad_sync = sync(1, 40);
        bad_sync[9] = 1;
        assert!(!d.group(&bad_sync, false, &mut ev));
        // nor a header the gateware never makes (e 9-13; tag 15 other than chunk types 1 and 2)
        assert!(!d.group(&data_group(1, 11, &[(1, 1); 21]), false, &mut ev));
        assert!(!d.group(&data_group(15, 3, &[(1, 1); 21]), false, &mut ev));
        assert!(d.group(&data_group(15, 2, &[(1, 1); 21]), false, &mut ev));
        assert!(d.group(&dg, false, &mut ev));
        assert_eq!(*log.borrow(), vec!["M1 R133", "S0", "S21"]);
        assert_eq!(d.stats.bad_groups, 4);
        assert_eq!(d.stats.wrong_path, 0);
    }

    /// 'KOD1' datagrams of 'KOW2' frames of `per` groups each, the index from `idx` on.
    fn datagrams(gs: &[[u32; 16]], per: usize, mut idx: u32) -> Vec<Vec<u8>> {
        let mut out = Vec::new();
        for (seq, c) in gs.chunks(per).enumerate() {
            let mut f = Vec::new();
            for v in [KOW2, 0, 0, 0, idx, 16 * c.len() as u32] {
                f.extend_from_slice(&v.to_le_bytes());
            }
            for w in c.iter().flatten() {
                f.extend_from_slice(&w.to_le_bytes());
            }
            idx = idx.wrapping_add(16 * c.len() as u32);
            let mut d = Vec::new();
            d.extend_from_slice(&KOD1.to_le_bytes());
            d.extend_from_slice(&(seq as u32).to_le_bytes());
            d.extend_from_slice(&0u16.to_le_bytes());
            d.extend_from_slice(&(f.len() as u16).to_le_bytes());
            d.extend(f);
            out.push(d);
        }
        out
    }

    /// A datagram lost: given up on, the stream found again, the rest in place. A host's index need not be a multiple
    /// of 16 at a group (it starts where kbridge took a snapshot group out); these groups' samples repeat, so after the
    /// loss other phases look like groups too: the one on the grid the first lock found is taken.
    #[test]
    fn one_datagram_lost_the_stream_found_again() {
        const N: u64 = 2000;
        let mut gs = vec![marker(2, 76, 5), sync(2, 0)];
        for k in 0..N as i32 {
            gs.push(data_group(2, 0, &[(k % 2000, -k % 2000); 21]));
            if (k + 1) % 128 == 0 {
                gs.push(sync(2, (k + 1) as u32));
            }
        }
        for start in [0u32, 5] {
            let dl = datagrams(&gs, 8, start);
            let mut d = Decoder::new();
            let (mut got, mut gaps, mut last_end, mut ordered) = (0u64, 0u64, 0u64, true);
            for (i, p) in dl.iter().enumerate() {
                if i == 20 {
                    continue;
                }
                d.datagram(p, &mut |e| match e {
                    Event::Samples { index, iq, .. } => {
                        ordered &= index >= last_end;
                        last_end = index + iq.len() as u64;
                        got += iq.len() as u64;
                    }
                    Event::Gap { samples, .. } => gaps += samples,
                    _ => {}
                });
            }
            assert_eq!(d.stats.lost, 1, "start {start}");
            assert_eq!(d.stats.resyncs, 1, "start {start}");
            assert!(ordered, "start {start}");
            assert!(got + gaps <= N * 21, "start {start}");
            assert!(got >= N * 21 / 2, "start {start}: {got}");
            assert_eq!(last_end, N * 21, "start {start}"); // the last sample where it belongs
        }
    }

    #[test]
    fn lanes_round_trip() {
        // three words per slot, one per lane: pack them as the PRU does, then unpack
        let words = [0xdead_beefu32, 0x0123_4567, 0x89ab_cdef, 0x5555_aaaa, 0xffff_0000, 0x1234_5678];
        let nslots = 2;
        let nsamp = 64;
        let mut samples = Vec::new();
        for sl in 0..nslots {
            for b in 0..32 {
                let mut v = 0u32;
                for c in 0..3 {
                    v |= ((words[3 * sl + c] >> (31 - b)) & 1) << c;
                }
                samples.push(v);
            }
        }
        let mut packed = Vec::new();
        for ch in samples.chunks(10) {
            let mut w = 0u32;
            for &s in ch {
                w = (w << 3) | s;
            }
            packed.push(w);
        }
        let mut out = Vec::new();
        lanes_words(&packed, nslots, nsamp, 6, &mut out);
        assert_eq!(out, words);
    }
}
