//! Comparing the decodes of A alone, B alone and what you hear (A + B combined): per message, which of the three
//! decoded it and how strongly; per period and in all, what combining gained and lost.
//!
//! Only periods all three decoders ran over the whole of, on the same dial, are compared (the `runs`): a period
//! before comparing began, or across a retune, would count every decode one of them never had the audio for.

use crate::decode::{DMode, Spot};
use std::collections::BTreeMap;

/// A time all three decoders ran together: from `from` (UTC s) to `to` (still running: infinity), on `dial`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Run {
    pub from: f64,
    pub to: f64,
    pub mode: DMode,
    pub dial: f64,
}

/// Who decoded a message.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Class {
    /// All three.
    All,
    /// What you hear only: neither receiver alone decoded it.
    Gained,
    /// What you hear and one receiver: the other missed it, combining kept it.
    KeptA,
    KeptB,
    /// A or B (or both) decoded it, what you hear didn't.
    Lost,
}

/// One message in a period: its SNR (dB) in A, B and what you hear (None: not decoded there).
#[derive(Clone, Debug, PartialEq)]
pub struct Row {
    pub msg: String,
    pub a: Option<i32>,
    pub b: Option<i32>,
    pub y: Option<i32>,
    /// Its SNR in the combined streams alone (A with B added in, B with A: diversity decoding's), if decoded there.
    pub c: Option<i32>,
    /// Audio Hz above the dial (FT8 / FT4) or RF Hz (WSPR), and DT: from whichever decoded it (what you hear first).
    pub freq_hz: f64,
    pub dial_hz: f64,
    pub dt: f32,
    /// Every decoder that had it marked it low-confidence.
    pub low: bool,
}
impl Row {
    pub fn class(&self) -> Class {
        match (self.a.is_some(), self.b.is_some(), self.y.is_some()) {
            (true, true, true) => Class::All,
            (false, false, true) => Class::Gained,
            (true, false, true) => Class::KeptA,
            (false, true, true) => Class::KeptB,
            _ => Class::Lost,
        }
    }
    /// What you hear's SNR less the better receiver's (where it and at least one of them decoded it).
    pub fn gain_db(&self) -> Option<i32> {
        let best = self.a.max(self.b)?;
        Some(self.y? - best)
    }
}

/// Counts over a set of rows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Tally {
    pub a: usize,
    pub b: usize,
    pub y: usize,
    /// Messages any of the three decoded.
    pub any: usize,
    /// Messages A or B decoded (the two decoders' results put together: the other way to use two receivers).
    pub either: usize,
    pub gained: usize,
    pub lost: usize,
    /// The combined streams alone (diversity decoding): their messages; those A's and B's own decodes didn't have;
    /// and those A's or B's had and they didn't.
    pub c: usize,
    pub c_only: usize,
    pub either_not_c: usize,
    /// Messages A decoded and B didn't, and the other way round.
    pub only_a: usize,
    pub only_b: usize,
    /// What you hear has it and A (B) hasn't, and the other way round.
    pub y_not_a: usize,
    pub a_not_y: usize,
    pub y_not_b: usize,
    pub b_not_y: usize,
    pub periods: usize,
}
impl Tally {
    fn add(&mut self, r: &Row) {
        let (a, b, y, c) = (r.a.is_some(), r.b.is_some(), r.y.is_some(), r.c.is_some());
        self.c += c as usize;
        self.c_only += (c && !a && !b) as usize;
        self.either_not_c += (!c && (a || b)) as usize;
        self.a += a as usize;
        self.b += b as usize;
        self.y += y as usize;
        self.any += 1;
        self.either += (a || b) as usize;
        self.only_a += (a && !b) as usize;
        self.only_b += (b && !a) as usize;
        self.gained += (y && !a && !b) as usize;
        self.lost += (!y && (a || b)) as usize;
        self.y_not_a += (y && !a) as usize;
        self.a_not_y += (a && !y) as usize;
        self.y_not_b += (y && !b) as usize;
        self.b_not_y += (b && !y) as usize;
    }
    fn merge(&mut self, o: &Tally) {
        self.a += o.a;
        self.b += o.b;
        self.y += o.y;
        self.any += o.any;
        self.either += o.either;
        self.c += o.c;
        self.c_only += o.c_only;
        self.either_not_c += o.either_not_c;
        self.only_a += o.only_a;
        self.only_b += o.only_b;
        self.gained += o.gained;
        self.lost += o.lost;
        self.y_not_a += o.y_not_a;
        self.a_not_y += o.a_not_y;
        self.y_not_b += o.y_not_b;
        self.b_not_y += o.b_not_y;
        self.periods += o.periods;
    }
}

/// One period compared.
#[derive(Clone, Debug, PartialEq)]
pub struct Period {
    pub t0: f64,
    pub mode: DMode,
    pub dial: f64,
    /// Strongest first.
    pub rows: Vec<Row>,
    pub tally: Tally,
}

/// The comparison: the periods (newest first), the totals, and the SNR gains of the messages decoded by what you
/// hear and at least one receiver (for their median).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Comparison {
    /// Whether the combined streams' own decodes were given (diversity decoding).
    pub has_c: bool,
    pub periods: Vec<Period>,
    pub total: Tally,
    pub gains_db: Vec<i32>,
}
impl Comparison {
    /// The median SNR gain of what you hear over the better receiver (dB), over the messages both have.
    pub fn median_gain_db(&self) -> Option<f64> {
        if self.gains_db.is_empty() {
            return None;
        }
        let mut g = self.gains_db.clone();
        g.sort_unstable();
        let n = g.len();
        Some(if n % 2 == 1 { g[n / 2] as f64 } else { (g[n / 2 - 1] + g[n / 2]) as f64 / 2.0 })
    }
}

/// A message as the three are matched by: without the decoder's low-confidence mark (a "?" after padding) and with
/// hashed calls as `<...>` (one decoder may have heard the call in full before and show it, another not: the same
/// transmission either way).
pub fn match_key(msg: &str) -> String {
    let m = msg.trim_end();
    let m = m.strip_suffix('?').unwrap_or(m).trim_end();
    let mut k = String::with_capacity(m.len());
    let mut inside = false;
    for c in m.chars() {
        match c {
            '<' if !inside => {
                inside = true;
                k.push_str("<...>");
            }
            '>' if inside => inside = false,
            _ if inside => {}
            _ => k.push(c),
        }
    }
    k
}
/// The decoder's low-confidence mark.
fn low(msg: &str) -> bool {
    msg.trim_end().ends_with('?')
}

/// Several decoders' lists as one: a message once a period, its strongest copy (with a hashed call in full if any
/// copy had it; low-confidence only if every copy was).
pub fn merge(lists: &[&[Spot]]) -> Vec<Spot> {
    let mut m: BTreeMap<(i64, u8, String), Spot> = BTreeMap::new();
    for s in lists.iter().flat_map(|l| l.iter()) {
        let k = ((s.utc * 10.0).round() as i64, s.mode as u8, match_key(&s.msg));
        match m.get_mut(&k) {
            None => {
                m.insert(k, s.clone());
            }
            Some(e) => {
                let full = |x: &str| !x.contains("<...>");
                let keep_msg = if full(&e.msg) || !full(&s.msg) { e.msg.clone() } else { s.msg.clone() };
                let sure = !low(&e.msg) || !low(&s.msg);
                if s.snr > e.snr {
                    *e = s.clone();
                }
                e.msg = keep_msg;
                if sure {
                    e.msg = e.msg.trim_end().strip_suffix('?').unwrap_or(&e.msg).trim_end().to_string();
                }
            }
        }
    }
    let mut v: Vec<Spot> = m.into_values().collect();
    v.sort_by(|a, b| a.utc.total_cmp(&b.utc).then(a.freq_hz.total_cmp(&b.freq_hz)));
    v
}

/// Compares the decodes of what you hear (`y`), A and B over the periods inside the runs that all three decoders
/// have finished (each decoder's audio has reached `done_utc`).
pub fn compare(y: &[Spot], a: &[Spot], b: &[Spot], runs: &[Run], done_utc: f64) -> Comparison {
    compare_with(y, a, b, None, runs, done_utc)
}

/// As `compare`, with the combined streams' own decodes too (`c`: diversity decoding's, without A's and B's).
pub fn compare_with(y: &[Spot], a: &[Spot], b: &[Spot], c: Option<&[Spot]>, runs: &[Run], done_utc: f64) -> Comparison {
    // the periods: (t0 in tenths of a second, mode) -> (dial, rows by message)
    type Key = (i64, u8);
    let key = |s: &Spot| -> Key { ((s.utc * 10.0).round() as i64, s.mode as u8) };
    let inside = |s: &Spot| -> bool {
        let per = s.mode.period();
        s.utc + per <= done_utc && runs.iter().any(|r| r.mode == s.mode && (r.dial - s.dial_hz).abs() < 1.0 && s.utc >= r.from - 0.05 && s.utc + per <= r.to + 0.05)
    };
    let mut ps: BTreeMap<Key, (f64, DMode, f64, BTreeMap<String, Row>)> = BTreeMap::new();
    for (which, spots) in [(2usize, y), (0, a), (1, b), (3, c.unwrap_or(&[]))] {
        for s in spots.iter().filter(|s| inside(s)) {
            let e = ps.entry(key(s)).or_insert_with(|| (s.utc, s.mode, s.dial_hz, BTreeMap::new()));
            let shown = s.msg.trim_end().strip_suffix('?').unwrap_or(&s.msg).trim_end().to_string();
            let r = e.3.entry(match_key(&s.msg)).or_insert_with(|| Row { msg: shown.clone(), a: None, b: None, y: None, c: None, freq_hz: s.freq_hz, dial_hz: s.dial_hz, dt: s.dt, low: true });
            // (shown: a hashed call in full if any of them had it; low confidence only if every one that decoded it was)
            if r.msg.contains("<...>") && !shown.contains("<...>") {
                r.msg = shown;
            }
            r.low &= low(&s.msg);
            let slot = match which {
                0 => &mut r.a,
                1 => &mut r.b,
                3 => &mut r.c,
                _ => &mut r.y,
            };
            // (a message twice in one period: its stronger)
            *slot = Some(slot.map_or(s.snr, |v| v.max(s.snr)));
        }
    }
    // every finished period inside a run is compared, even one where nobody decoded anything (it counts)
    for r in runs {
        let per = r.mode.period();
        let mut t = (r.from / per).ceil() * per;
        while t + per <= r.to.min(done_utc) + 0.05 {
            ps.entry(((t * 10.0).round() as i64, r.mode as u8)).or_insert_with(|| (t, r.mode, r.dial, BTreeMap::new()));
            t += per;
        }
    }
    let has_c = c.is_some();
    let mut c = Comparison { has_c, ..Comparison::default() };
    for (_, (t0, mode, dial, rows)) in ps.into_iter().rev() {
        let mut rows: Vec<Row> = rows.into_values().collect();
        rows.sort_by_key(|r| std::cmp::Reverse(r.y.or(r.a.max(r.b)).unwrap_or(i32::MIN)));
        let mut tally = Tally { periods: 1, ..Tally::default() };
        for r in &rows {
            tally.add(r);
            if let Some(g) = r.gain_db() {
                c.gains_db.push(g);
            }
        }
        c.total.merge(&tally);
        c.periods.push(Period { t0, mode, dial, rows, tally });
    }
    c
}

/// Every period compared since the last reset, kept apart from the decodes (the live decoder keeps only its last few
/// thousand: a long comparison would lose its start): a period's tally and SNR gains, as it was when all three had
/// finished it.
#[derive(Clone, Debug, Default)]
pub struct History {
    pub periods: BTreeMap<(i64, u8), (f64, DMode, Tally, Vec<i32>)>,
    /// The callsigns heard (each decode's sender, as ubersdr-skimmer takes it: calls.rs) by A, B and A + B.
    pub calls: Calls,
    /// Whether the combined streams' own decodes were compared too.
    pub has_c: bool,
}

/// Callsigns heard since the reset, by who decoded them.
#[derive(Clone, Debug, Default)]
pub struct Calls {
    pub a: std::collections::BTreeSet<String>,
    pub b: std::collections::BTreeSet<String>,
    pub y: std::collections::BTreeSet<String>,
    /// The combined streams' alone (diversity decoding).
    pub c: std::collections::BTreeSet<String>,
}
impl Calls {
    /// A's and B's together (each decoded on its own).
    pub fn either(&self) -> usize {
        self.a.union(&self.b).count()
    }
    pub fn only_a(&self) -> usize {
        self.a.difference(&self.b).count()
    }
    pub fn only_b(&self) -> usize {
        self.b.difference(&self.a).count()
    }
    /// The combined streams' not heard by A's or B's own decodes, and A's or B's they didn't hear.
    pub fn c_only(&self) -> usize {
        self.c.iter().filter(|x| !self.a.contains(*x) && !self.b.contains(*x)).count()
    }
    pub fn either_not_c(&self) -> usize {
        self.a.union(&self.b).filter(|x| !self.c.contains(*x)).count()
    }
    /// A + B's not heard by A or B alone.
    pub fn gained(&self) -> usize {
        self.y.iter().filter(|c| !self.a.contains(*c) && !self.b.contains(*c)).count()
    }
}
impl History {
    /// Takes in a comparison's new periods. A period is final once compared (every decoder had passed its end), so
    /// one already here is kept as it was: compared again after the live decoder dropped its old decodes it would
    /// read empty.
    pub fn absorb(&mut self, c: &Comparison) {
        for p in &c.periods {
            let k = ((p.t0 * 10.0).round() as i64, p.mode as u8);
            if self.periods.contains_key(&k) {
                continue;
            }
            self.has_c |= c.has_c;
            self.periods.insert(k, (p.t0, p.mode, p.tally, p.rows.iter().filter_map(Row::gain_db).collect()));
            for r in &p.rows {
                if let Some(call) = crate::calls::sender(&r.msg, p.mode) {
                    for (heard, set) in [(r.a.is_some(), &mut self.calls.a), (r.b.is_some(), &mut self.calls.b), (r.y.is_some(), &mut self.calls.y), (r.c.is_some(), &mut self.calls.c)] {
                        if heard {
                            set.insert(call.clone());
                        }
                    }
                }
            }
        }
        // (a day of FT4 at most)
        while self.periods.len() > 12_000 {
            self.periods.pop_first();
        }
    }
    pub fn clear(&mut self) {
        self.periods.clear();
        self.calls = Calls::default();
        self.has_c = false;
    }
    /// The totals, and the median SNR gain (dB) with how many messages it's over.
    pub fn total(&self) -> (Tally, Option<(f64, usize)>) {
        let mut t = Tally::default();
        let mut g: Vec<i32> = Vec::new();
        for (_, _, pt, pg) in self.periods.values() {
            t.merge(pt);
            g.extend_from_slice(pg);
        }
        let c = Comparison { has_c: false, periods: Vec::new(), total: t, gains_db: g };
        (t, c.median_gain_db().map(|m| (m, c.gains_db.len())))
    }
    /// The latest period's (UTC start, mode, tally).
    pub fn last(&self) -> Option<(f64, DMode, Tally)> {
        self.periods.values().next_back().map(|p| (p.0, p.1, p.2))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sp(utc: f64, msg: &str, snr: i32) -> Spot {
        Spot { utc, mode: DMode::Ft8, dial_hz: 7_074_000.0, freq_hz: 7_075_000.0, snr, dt: 0.1, msg: msg.into() }
    }
    const RUN: Run = Run { from: 100.0, to: f64::INFINITY, mode: DMode::Ft8, dial: 7_074_000.0 };

    #[test]
    fn classes_and_tally() {
        let a = [sp(105.0, "CQ AA1A FN42", -10), sp(105.0, "CQ CC3C JO01", -18), sp(105.0, "LOST1 X Y", -20)];
        let b = [sp(105.0, "CQ AA1A FN42", -12), sp(105.0, "CQ DD4D JO02", -19)];
        let y = [sp(105.0, "CQ AA1A FN42", -8), sp(105.0, "CQ CC3C JO01", -15), sp(105.0, "CQ DD4D JO02", -17), sp(105.0, "NEW1 X Y", -21)];
        let c = compare(&y, &a, &b, &[RUN], 200.0);
        // (105 is the only period with decodes; 120..195 are compared too, empty)
        let p = c.periods.iter().find(|p| p.t0 == 105.0).unwrap();
        let cls = |m: &str| p.rows.iter().find(|r| r.msg == m).unwrap().class();
        assert_eq!(cls("CQ AA1A FN42"), Class::All);
        assert_eq!(cls("CQ CC3C JO01"), Class::KeptA);
        assert_eq!(cls("CQ DD4D JO02"), Class::KeptB);
        assert_eq!(cls("NEW1 X Y"), Class::Gained);
        assert_eq!(cls("LOST1 X Y"), Class::Lost);
        let t = p.tally;
        assert_eq!((t.a, t.b, t.y, t.any, t.gained, t.lost), (3, 2, 4, 5, 1, 1));
        // A or B: AA1A, CC3C, LOST1, DD4D
        assert_eq!(t.either, 4);
        assert_eq!((t.y_not_a, t.a_not_y, t.y_not_b, t.b_not_y), (2, 1, 2, 0));
        // gains: AA1A -8 vs -10 (+2), CC3C -15 vs -18 (+3), DD4D -17 vs -19 (+2)
        let mut g = c.gains_db.clone();
        g.sort();
        assert_eq!(g, vec![2, 2, 3]);
        assert_eq!(c.median_gain_db(), Some(2.0));
        // strongest first (by what you hear's SNR, else the better receiver's)
        assert_eq!(p.rows[0].msg, "CQ AA1A FN42");
    }

    #[test]
    fn same_transmission_matched() {
        assert_eq!(match_key("R3KF F4KNJ R+01                     ?"), "R3KF F4KNJ R+01");
        assert_eq!(match_key("<3Z0YOTA> HB9ELE JN47"), "<...> HB9ELE JN47");
        assert_eq!(match_key("<...> HB9ELE JN47"), "<...> HB9ELE JN47");
        let a = [sp(105.0, "R3KF F4KNJ R+01                     ?", -10), sp(105.0, "<3Z0YOTA> HB9ELE JN47", 3)];
        let b = [sp(105.0, "<...> HB9ELE JN47", 6)];
        let y = [sp(105.0, "R3KF F4KNJ R+01", -9), sp(105.0, "<...> HB9ELE JN47", 9)];
        let c = compare(&y, &a, &b, &[RUN], 121.0);
        let p = &c.periods[0];
        assert_eq!(p.rows.len(), 2);
        assert!(p.rows.iter().all(|r| r.class() != Class::Lost && r.class() != Class::Gained));
        let h = p.rows.iter().find(|r| r.msg.contains("HB9ELE")).unwrap();
        assert_eq!(h.msg, "<3Z0YOTA> HB9ELE JN47");
        assert!(!p.rows.iter().find(|r| r.msg.contains("R3KF")).unwrap().low);
    }

    #[test]
    fn merged_once_each_strongest() {
        let a = [sp(105.0, "CQ AA1A FN42", -10), sp(105.0, "<...> HB9ELE JN47", 1)];
        let b = [sp(105.0, "CQ AA1A FN42", -7), sp(105.0, "R3KF F4KNJ R+01   ?", -20)];
        let c = [sp(105.0, "<3Z0YOTA> HB9ELE JN47", -1), sp(120.0, "CQ AA1A FN42", -9)];
        let m = merge(&[&a, &b, &c]);
        assert_eq!(m.len(), 4);
        let aa: Vec<&Spot> = m.iter().filter(|s| s.msg == "CQ AA1A FN42").collect();
        assert_eq!(aa.len(), 2); // (two periods)
        assert_eq!(aa[0].snr, -7);
        let h = m.iter().find(|s| s.msg.contains("HB9ELE")).unwrap();
        assert_eq!((h.msg.as_str(), h.snr), ("<3Z0YOTA> HB9ELE JN47", 1));
        assert!(m.iter().any(|s| s.msg.ends_with('?')));
    }

    #[test]
    fn history_keeps_what_the_decodes_drop() {
        let mut h = History::default();
        let y1 = [sp(105.0, "ONE", -5)];
        let a1 = [sp(105.0, "ONE", -9)];
        h.absorb(&compare(&y1, &a1, &[], &[RUN], 121.0));
        // later the decoder has dropped period 105's spots: it stays as it was in the history
        let y2 = [sp(120.0, "TWO", -3), sp(120.0, "THREE", -4)];
        h.absorb(&compare(&y2, &[], &[], &[RUN], 136.0));
        let (t, g) = h.total();
        assert_eq!((t.periods, t.y, t.a, t.gained), (2, 3, 1, 2));
        assert_eq!(g, Some((4.0, 1)));
        // (period 105 compared again with the decodes gone would read "empty": it isn't taken over what was)
        assert_eq!(h.last().map(|l| (l.0, l.2.y)), Some((120.0, 2)));
        // callsigns: ONE's and TWO's, THREE's senders aren't calls ("ONE" etc. aren't call-shaped): none
        assert!(h.calls.y.is_empty());
        h.clear();
        assert_eq!(h.total().0, Tally::default());
    }

    #[test]
    fn callsigns_by_receiver() {
        let a = [sp(105.0, "CQ AA1A FN42", -10), sp(105.0, "K9XYZ CC3C JO01", -18)];
        let b = [sp(105.0, "CQ AA1A FN42", -12), sp(105.0, "CQ DD4D JO02", -19)];
        let y = [sp(105.0, "CQ AA1A FN42", -8), sp(105.0, "K9XYZ CC3C JO01", -15), sp(105.0, "CQ DD4D JO02", -17), sp(105.0, "CQ EE5E JO03", -21)];
        let mut h = History::default();
        h.absorb(&compare(&y, &a, &b, &[RUN], 121.0));
        let c = &h.calls;
        assert_eq!((c.a.len(), c.b.len(), c.either(), c.y.len()), (2, 2, 3, 4));
        assert_eq!((c.only_a(), c.only_b(), c.gained()), (1, 1, 1));
        let t = h.total().0;
        assert_eq!((t.only_a, t.only_b), (1, 1));
        // the combined streams alone: AA1A and EE5E (they missed CC3C and DD4D, which A and B had)
        let comb = [sp(105.0, "CQ AA1A FN42", -8), sp(105.0, "CQ EE5E JO03", -21)];
        let mut h = History::default();
        h.absorb(&compare_with(&y, &a, &b, Some(&comb), &[RUN], 121.0));
        let c = &h.calls;
        assert!(h.has_c);
        assert_eq!((c.c.len(), c.c_only(), c.either_not_c()), (2, 1, 2));
        let t = h.total().0;
        assert_eq!((t.c, t.c_only, t.either_not_c), (2, 1, 2));
    }

    #[test]
    fn only_whole_periods_inside_a_run() {
        // a period before the run, one cut by the run's end, one not yet finished by every decoder
        let run = Run { from: 100.0, to: 145.0, ..RUN };
        let y = [sp(90.0, "BEFORE", 0), sp(105.0, "IN", 0), sp(135.0, "CUT", 0), sp(150.0, "AFTER", 0)];
        let c = compare(&y, &[], &[], &[run], 1000.0);
        let msgs: Vec<&str> = c.periods.iter().flat_map(|p| p.rows.iter().map(|r| r.msg.as_str())).collect();
        assert_eq!(msgs, vec!["IN"]);
        // periods 105 and 120 (inside 100..145; 135's runs past its end): 2 compared
        assert_eq!(c.total.periods, 2);
        // not finished: the period from 105 needs the audio up to 120
        let c = compare(&y, &[], &[], &[RUN], 119.0);
        assert_eq!(c.total.periods, 0);
        // another dial: not this run's
        let mut o = sp(105.0, "OTHER DIAL", 0);
        o.dial_hz = 14_074_000.0;
        assert!(compare(&[o], &[], &[], &[RUN], 200.0).periods.iter().all(|p| p.rows.is_empty()));
    }
}
