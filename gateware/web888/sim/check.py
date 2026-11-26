#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# check.py <folder laid out by stage.sh>: simulates the whole gateware (tb.v), the cases
# side by side, and compares every sample with its reference. Exit 0: all right.
import sys, os, re, subprocess, random
import numpy as np
D = sys.argv[1]; HERE = os.path.dirname(os.path.abspath(__file__)); KIWI = HERE + '/../../stream'
SRC = [D + '/rtl/' + f for f in sorted(os.listdir(D + '/rtl')) if f.endswith('.v') and f != 'clk_gen.v']
CFG, CMD, STS = 0x40000000, 0x43000000, 0x41000000
NLEN = 361 * 4; LLEN = 256
def shift(R): return int(np.floor(5 * np.log2(R))) - 5
def rx(n, f, R, net=1, m=4, en=1):
    gn = n % 4 if m == 4 else 0
    p = int(f / 122.88e6 * 2**48) & (2**48 - 1); c = R & 511 | shift(R) << 9 | gn << 15 | m << 19 | en << 22 | net << 23 | (R >> 9) << 24
    return ['w %x %x' % (CMD + 0x100 + 8*n, p & 0xffff), 'w %x %x' % (CMD + 0x104 + 8*n, p >> 16), 'w %x %x' % (CMD + 0x80 + 4*n, c)]
def start(ctl, net=NLEN):
    return ['w %x 10000000' % (CFG+4), 'w %x %x' % (CFG+8, net-1), 'w %x 18000000' % (CFG+12), 'w %x %x' % (CFG+16, LLEN-1),
            'w %x %x' % (CFG, ctl), 'd 64', 'w %x 0' % CMD]
rnd = random.Random(5)
def run(name, nddc, nfir, wb, cmds, x, extra=()):
    np.savetxt('%s.x' % name, x.astype(np.int64) & 0xffff, '%04x'); open(name + '.cmd', 'w').write('\n'.join(cmds) + '\n')
    subprocess.run(['iverilog', '-g2012', '-s', 'tb', '-DNDDC=%d' % nddc, '-DNFIR=%d' % nfir, '-DWB=%d' % wb, *extra, '-o', name + '.vvp', '-I' + KIWI, HERE + '/tb.v', KIWI + '/wb_ddc.v', KIWI + '/../rx/iq_mixer.v', KIWI + '/sim/dds_model.v'] + SRC, check=True)
    subprocess.run(['vvp', '-n', name + '.vvp', '+x=%s.x' % name, '+cmds=%s.cmd' % name, '+out=%s.out' % name], check=True, stdout=subprocess.DEVNULL)
    return parse(name + '.out', NLEN if not wb else None)
def parse(fn, nlen):
    o = dict(N=[], L=[], R={}, RS={}, Y=[], RD=[]); na = dict(N=[], L=[])
    for l in open(fn):
        p = l.split()
        if p[0] in ('ND', 'LD'): v = int(p[1], 16); o[p[0][0]] += [v & 0xffffffff, v >> 32]
        elif p[0] in ('NA', 'LA'): na[p[0][0]].append(int(p[1], 16))
        elif p[0] == 'R': o['R'].setdefault(int(p[1]), []).append(p[2])
        elif p[0] == 'RS': o['RS'].setdefault(int(p[1]), []).append(int(p[2])); o['R'][int(p[1])] = []
        elif p[0] == 'Y': o['Y'].append(int(p[1]))
        elif p[0] == 'M': o['Y'].append((int(p[1]), int(p[2])))
        elif p[0] == 'RD': o['RD'].append((int(p[1], 16), int(p[2], 16)))
    for k, base in (('N', 0x10000000), ('L', 0x18000000)):
        n = LLEN if k == 'L' else nlen
        if n: assert na[k] == [base + 128 * (i % n) for i in range(len(na[k]))], 'ring addresses'
    return o
def groups(words, o, lanes, st):
    """16-word groups -> samples per receiver, checked against the reference; st: per receiver state"""
    for i in range(0, len(words) - 15, 16):
        w = words[i:i+16]; tag, e = w[0] >> 28, w[0] >> 24 & 15
        if tag == 15:
            st.setdefault('snap', []).append(w); continue
        if e == 15: st[tag] = [0, []]; assert ((w[1] & 0xffff) << 32 | w[2]) == o['RS'][tag][-1], 'marker tick'; continue
        if e == 14: assert (w[0] & 0xffff) == st[tag][0], 'group number'; continue
        bits = ''.join('%08x' % v for v in w)[2:]; st[tag][1] += [bits[8*k:8*k+8] for k in range(15)]; st[tag][0] += 1; assert e == 0
def datagrams(o, taken=()):
    w = o['N']; n = len(w) // 361; ws = []; miss = []; expect = None; idx = None
    for i in range(n):
        d = w[361*i:361*i+361]; assert d[0] == 0x31444F4B and d[2] == 1432 << 16 and d[3] == 0x32574F4B and d[8] == 352, 'header %d' % i
        if expect is not None: miss += range(expect, d[1])
        expect = d[1] + 1; assert idx is None or d[7] == idx; idx = d[7] + 352; ws += d[9:]
    assert miss == [t for t in taken if t < (expect or 0)], ('numbers', miss, taken)
    return ws, n
def compare(o, st, want):
    t = []
    for r in want:
        g = st[r][1]; ref = o['R'][r]; assert len(g) >= 15 and g == ref[:len(g)], 'receiver %d' % r; assert len(ref) - len(g) < 1100, (r, len(ref), len(g)); t.append(len(g))
    return t
def noise(a=6000):
    g = np.random.default_rng(3); n = np.arange(65536); return np.round(a*np.sin(n*0.7) + a*np.sin(n*2.1) + g.normal(0, a/4, 65536)).astype(int)
def slices(name, nddc, nfir, Rs, clocks, netmask, also=0, take=1):
    c = start(3) + ['w %x %x' % (CMD + 20, also)]
    for i, R in enumerate(Rs): c += rx(i, 1e6 + 4.1e6*i, R, netmask >> i & 1)
    for _ in range(6): c += ['d %x' % rnd.randrange(clocks // 10, clocks // 6), 'w %x %x' % (CMD + 12, take), 'd 4', 'r %x' % (STS + 0x44)]
    c += ['d 1000'] + ['r %x' % (STS + 4*k) for k in range(20)]
    o = run(name, nddc, nfir, 0, c, noise()); sts = {a - STS: v for a, v in o['RD']}; tk = [v for a, v in o['RD'][:6]]
    st = {}; ws, n = datagrams(o, [v + i for v in tk for i in range(take)]); groups(ws, o, 1, st); assert all(netmask >> t & 1 for t in st if t != 'snap'); s2 = {}; groups(o['L'], o, 0, s2)
    cop = {t: s2.pop(t) for t in list(s2) if t != 'snap' and netmask >> t & 1}
    assert set(cop) == {t for t in range(len(Rs)) if (netmask & also) >> t & 1}; compare(o, cop, cop)
    fill = st.pop('snap', []); assert all(w[0] == 0xF1FFFFFF and not any(w[1:]) for w in fill); st.update(s2)
    got = compare(o, st, range(len(Rs))); assert sts[0x14] == 0 and sts[0x20] == 0 and sts[0x40] == 0 and sts[0x48] == 0, sts
    return '%d receivers, %d samples, %d datagrams, %d fill groups, %d numbers taken' % (nddc, sum(got), n, len(fill), len(tk))
def snaps(name):
    c = start(3) + rx(0, 5e6, 40, 1) + rx(1, 9e6, 60, 0) + ['w %x 1' % (CMD + 4), 'd c800']
    o = run(name, 6, 2, 0, c, noise()); st = {}; ws, _ = datagrams(o); groups(ws, o, 1, st); st.pop('snap', 0); groups(o['L'], o, 0, st)
    compare(o, st, [0, 1]); s = [w for w in st['snap'] if w[0] >> 16 & 0xff == 0]; assert [w[0] & 0xffff for w in s[:547]] == list(range(547))
    a = np.array([v for w in s[:546] for v in w[1:]]); v = np.stack([a >> 16, a & 0xffff], 1).ravel(); v = np.where(v > 32767, v - 65536, v)
    x = noise(); p = [k for k in range(65536) if x[k] == v[0] and all(x[(k+j) % 65536] == v[j] for j in range(20))]; assert len(p) == 1
    assert np.array_equal(x[(p[0] + np.arange(len(v))) % 65536], v); return 'raw ADC snapshot exact, %d samples' % len(v)
def coefs():
    k = [int(a + b) for a, b in re.findall(r"\d+: hb_coef = (-?)18'sd(\d+)", open(D + '/hb_coef.vh').read())]; h = np.zeros(303, np.int64)
    h[0::2] = k + k[::-1]; h[151] = 2**17; return h
def wband(name, hi, test, amp):
    x = noise(amp); x = np.clip(x, -32768, 32767); ctl = 1 | 4 | test << 3 | hi << 4
    c = ['w %x %x' % (CFG, ctl & ~1), 'd 400'] + start(ctl, 183 * 16) + ['d %x' % 40000] + ['r %x' % (STS + 4*k) for k in range(20)]
    o = run(name, 5, 2, 1, c, x, ('-DSHOWY',)); w = o['N']; n = len(w) // 366; assert n > 15; out = []; es = set()
    for i in range(n):
        d = w[366*i:366*i+366]; assert d[0] == 0x31444F4B and d[1] == i and d[2] == 1452 << 16 and d[3] == 0x31574C48 and d[8] == 357
        assert d[5] == 816 * i and d[7] == i and d[6] & 0xffff == 0; fl = d[6] >> 24; e = fl >> 2 & 7; es.add(e); assert d[6] >> 16 & 255 == 14
        assert fl & 0xe3 == (test << 7 | hi << 6 | 0x22), hex(fl); b = ''.join('{:032b}'.format(v) for v in d[9:]); s = [int(b[14*k:14*k+14], 2) for k in range(816)]
        out += [((v - 16384) if v > 8191 else v) * 2**e for v in s]
    out = np.array(out)
    if test:
        q = np.arange(len(out)) % 16384; assert np.array_equal(out, np.where(q > 8191, q - 16384, q)); return 'counter exact, %d datagrams' % n
    y = np.array(o['Y'][:len(out)]); e = np.repeat([w[366*i + 6] >> 26 & 7 for i in range(n)], 816)
    assert np.array_equal(np.minimum((y + np.where(e > 0, 1 << np.maximum(e, 1) - 1, 0)) >> e, 8191) << e, out), 'packing'
    h = coefs(); s = np.where(np.arange(131072) % 2, -1, 1) if hi else 1; xx = np.concatenate([x, x])
    best = None
    for ph in (0, 1):
        z = np.clip(np.where(np.arange(131072) % 2 == ph, xx, np.clip(-xx, -32768, 32767)), -32768, 32767) if hi else xx
        f = (np.convolve(z, h) + 32768) >> 16; f = np.clip(f, -131071, 131071)
        for off in (0, 1):
            g = f[off::2]; g1 = g * np.where(np.arange(len(g)) % 2, -1, 1) if hi else g
            for sg in (1, -1):
                for k in np.flatnonzero(sg * g1[:33000] == y[0]):
                    if np.array_equal(sg * g1[k:k+len(y)], y): best = (ph, off, int(k))
    assert best, 'filter'; return '%s half exact, %d datagrams, exponents %s' % ('upper' if hi else 'lower', n, sorted(es))
def osc(name):
    f = 14.2e6; o = run(name, 5, 2, 0, start(3) + rx(0, f, 40) + ['d 10000'], np.full(65536, 32767), ('-DSHOWM',)); m = np.array(o['Y'], float)[8:65544]
    z = (m[:, 0] - 1j * m[:, 1]) / 131071; w = np.blackman(len(z)) ** 3; s = 20 * np.log10(abs(np.fft.fft(z * w)) / w.sum() + 1e-12)
    s = np.roll(s, -int(np.argmax(s))); assert abs(s[0]) < 1.2, s[0]; spur = max(s[24:-24]); assert spur < -92, spur
    n = 10 * np.log10(np.sum(10 ** (s[24:-24] / 10)) * np.sum(w)**2 / np.sum(w*w) / len(w)); assert n < -69.5, n;            # 13 bits of phase and its dither: 2 (2 pi / 2^13)^2 / 12 = -70.1 dBc
    return 'oscillator: worst spur %.1f dBc, noise %.1f dBc over the whole band' % (spur, n)
CASES = dict(
    osc=osc,
    all14=lambda n: slices(n, 14, 3, [18, 20, 24, 30, 28, 32, 40, 36, 64, 90, 80, 100, 110, 120], 60000, 0x3fff & ~0x210, 0x1108),
    fast=lambda n: slices(n, 12, 3, [18] * 9, 40000, 0x1ff),
    slow=lambda n: slices(n, 8, 2, [600, 40, 300], 90000, 0b101, 0b110, 7),
    snap=snaps, low=lambda n: wband(n, 0, 0, 3000), high=lambda n: wband(n, 1, 0, 14500), test=lambda n: wband(n, 0, 1, 100))
if len(sys.argv) > 2:
    print(sys.argv[2], CASES[sys.argv[2]](sys.argv[2])); sys.exit(0)
ps = [(c, subprocess.Popen([sys.executable, __file__, D, c])) for c in CASES]
bad = [c for c, p in ps if p.wait()]; print('FAILED: ' + ' '.join(bad) if bad else 'all right'); sys.exit(bool(bad))
