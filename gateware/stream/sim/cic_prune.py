#!/usr/bin/env python3
"""cic_prune.py: Hogenauer LSB pruning for WB_CIC_IQ (N = 5 stages, M = 1, runtime R from RMIN to 2^LOG2_MAXR).

Output truncation: the CIC keeps bits [shift + BOUT - 1 : shift] of the full-precision sum, shift = floor(5 log2 R) - 5,
so B_T(R) = shift(R) LSBs are discarded at the output (15 at R = 18). An error injected at integrator j (1..N) reaches the
output through H_j(z) = (1 - z^-R)^(j-1) (1 + z^-1 + ... + z^-(R-1))^(N-j+1); with F_j^2 = sum h_j^2, Hogenauer's bound
    B_j = floor(-log2 F_j + log2 sigma_T + 1/2 log2(6 / N)),   sigma_T = 2^B_T / sqrt(12)
keeps every pruned stage's error variance below 1/N of the output truncation's. R varies at run time, so each stage gets
the minimum over all R, made non-decreasing. The comb engine runs at stage N's width (the combs' own F_j are smaller
than integrator N's, so that is conservative).
usage: cic_prune.py [LOG2_MAXR ...]   (prints the per-stage LSBs dropped for each)"""
import math, sys
import numpy as np

N, RMIN = 5, 18

def shift(R): return math.floor(5 * math.log2(R)) - 5

def F2(j, R):
    box = np.ones(R)
    h = np.array([1.0])
    for _ in range(N - j + 1): h = np.convolve(h, box)
    comb = np.zeros(R + 1); comb[0], comb[R] = 1, -1
    for _ in range(j - 1): h = np.convolve(h, comb)
    return float(np.dot(h, h))

def prune(log2_maxr):
    rmax = 1 << log2_maxr if log2_maxr < 10 else 1023
    rs = sorted(set([RMIN, 19, 20, 24, 32, 48, 64, 96, 128, 192, 256, 384, 511, 512, 768, 1023]) | set(range(RMIN, 40)))
    rs = [r for r in rs if r <= rmax]
    B = []
    for j in range(1, N + 1):
        b = min(math.floor(-0.5 * math.log2(F2(j, R)) + math.log2(2 ** shift(R) / math.sqrt(12)) + 0.5 * math.log2(6 / N))
                for R in rs)
        B.append(max(0, b))
    for j in range(1, N): B[j] = max(B[j], B[j - 1])      # non-decreasing (a stage can't regain dropped LSBs)
    return B

for l in [int(a) for a in sys.argv[1:]] or [8, 9, 10]:
    W = 18 + N * l
    B = prune(l)
    print(f"LOG2_MAXR {l:2d} (W = {W}): LSBs dropped per integrator stage {B}; integrator bits saved per rail "
          f"{sum(B)} of {N * W}; comb engine width {W - B[-1]} (was {W})")
