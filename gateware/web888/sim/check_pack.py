#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
# check_pack.py <folder laid out by stage.sh>: the Web-888's packer against the Kiwi's (tb_pack.v), eight random runs
import sys, os, subprocess
D = sys.argv[1]; HERE = os.path.dirname(os.path.abspath(__file__)); V = 'pack.vvp'
subprocess.run(['iverilog', '-g2012', '-s', 'tb', '-o', V, HERE + '/tb_pack.v', HERE + '/../../stream/wb_pack.v', D + '/rtl/w8_pack.v'], check=True)
ps = [subprocess.Popen(['vvp', '-n', V, '+seed=%d' % s, '+out=pack%d.out' % s], stdout=subprocess.DEVNULL) for s in range(1, 9)]
tot = dict(data=0, marker=0, sync=0, raw=0, frame=0, cut=0); bad = 0
for s, p in enumerate(ps, 1):
    assert p.wait() == 0; a = [{}, {}]; drops = [0, 0]
    for l in open('pack%d.out' % s):
        q = l.split(); u = int(q[0]); assert q[1] != 'FULL'
        if q[1] != 'G': drops[u] += 1; continue
        w = [int(v, 16) for v in q[3:]]; t = w[0] >> 28; e = w[0] >> 24 & 15; o = a[u]
        if t == 15: o.setdefault(('raw' if e == 1 else 'frame', w[0] >> 16 & 255 if e == 1 else w[0] >> 14 & 1023), []).append((q[2], w)); continue
        if e == 15: o['ep', t] = w[0] >> 16 & 255; tot['marker'] += u
        elif e == 14: tot['sync'] += u
        else: tot['data'] += u
        o.setdefault((t, o['ep', t]), []).append((q[2], w))
    for k in set(a[0]) | set(a[1]):
        if k[0] == 'ep': continue
        x, y = a[0].get(k, []), a[1].get(k, []); n = min(len(x), len(y))
        if k[0] == 'raw':       # captured a clock or so apart: the numbering only
            tot['raw'] += n; ok = [v[1][0] for v in x[:n]] == [v[1][0] for v in y[:n]]
        else: ok = x[:n] == y[:n]
        # a retune cuts a receiver off: at that moment either may have sent one group more
        if not ok or (k[0] == 'frame' and len(x) != len(y)) or (k[0] not in ('raw',) and abs(len(x) - len(y)) > 1): bad += 1; print('seed', s, k, len(x), len(y), ok)
        if k[0] == 'frame': tot['frame'] += n
        elif k[0] != 'raw': tot['cut'] += len(x) != len(y)
    if drops[0] or drops[1]: print('seed', s, 'dropped', drops)
if tot['data'] < 5000 or min(tot[k] for k in ('marker', 'sync', 'raw', 'frame')) < 100: bad += 1; print('too little to compare')
print(tot, 'FAILED' if bad else 'the same'); sys.exit(bool(bad))
