#!/usr/bin/env python3
"""tb_delay_fit.py: C(R) from tb_delay's output files, and a straight-line fit over R.

tb_delay feeds 2R impulses, one ADC clock later in phase each time, and logs each impulse ("I i t_imp", ticks after
the reset release) and every DDC output ("O k value"). Output k of an impulse at t_imp samples the chain's full-rate
impulse response at offset tau = 2R k - t_imp; together the impulses sample it at every clock. The response (CIC +
linear-phase FIR) is symmetric, so its energy centroid is its centre tau0, and sample k is the ADC signal at tick
t_release + 2R k + C(R) with C(R) = -tau0. kbridge's sample times use C(R) - (the ADC's pipeline + 2 input registers).
usage: tb_delay_fit.py /tmp/kiwi-offload-delay-R*.txt"""
import sys

def c_of(path):
    imps, outs, R = [], {}, None
    for line in open(path):
        p = line.split()
        if not p: continue
        if p[0] == "I": imps.append(int(p[2]))
        elif p[0] == "O": outs[int(p[1])] = int(p[2])
        elif p[0] == "R": R = int(p[1])
    assert R and imps and outs, path
    num = den = 0.0
    for t in imps:                      # each response lasts well under the impulse spacing (2R*70+1)
        k0 = (t // (2 * R))
        for k in range(k0 - 40, k0 + 60):
            v = outs.get(k)
            if not v: continue
            tau = 2 * R * k - t
            num += tau * v * v; den += v * v
    return R, -num / den

pts = sorted(c_of(f) for f in sys.argv[1:])
for R, c in pts: print(f"R {R:4d}: C = {c:10.3f}")
if len(pts) >= 2:
    n = len(pts); sx = sum(r for r, _ in pts); sy = sum(c for _, c in pts)
    sxx = sum(r * r for r, _ in pts); sxy = sum(r * c for r, c in pts)
    b = (n * sxy - sx * sy) / (n * sxx - sx * sx); a = (sy - b * sx) / n
    res = max(abs(c - (a + b * r)) for r, c in pts)
    print(f"fit: C(R) = {a:.3f} + ({b:.3f}) R   (max residual {res:.3f})")
