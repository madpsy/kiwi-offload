#!/usr/bin/env python3
"""make-icon.py: krec's icon, drawn without any libraries: kweb's wave (its favicon, kweb/www/index.html: the
path M1 12 Q4 2 8 9 T15 4 in #5ec4ff) on a dark rounded tile, with a red record dot. Writes icon.png (512 px)
and icon.ico (16-256 px) next to itself. Run it again only to change the icon; the outputs are committed."""
import math, os, struct, zlib

here = os.path.dirname(os.path.abspath(__file__))

TILE = (22, 32, 42)
WAVE = (0x5e, 0xc4, 0xff)
REC = (255, 70, 70)

def bezier(p0, c, p1, n=400):
    return [((1 - t) ** 2 * p0[0] + 2 * (1 - t) * t * c[0] + t * t * p1[0], (1 - t) ** 2 * p0[1] + 2 * (1 - t) * t * c[1] + t * t * p1[1])
            for t in (k / n for k in range(n + 1))]

def draw(n):
    tile = [[0.0] * n for _ in range(n)]     # coverage of the tile
    wave = [[0.0] * n for _ in range(n)]     # coverage of the wave stroke
    dot = [[0.0] * n for _ in range(n)]      # coverage of the record dot
    r, pad = n * 0.2, n * 0.03
    lo, hi = pad, n - pad
    for y in range(n):
        for x in range(n):
            cx = min(max(x + 0.5, lo + r), hi - r)
            cy = min(max(y + 0.5, lo + r), hi - r)
            d = math.hypot(x + 0.5 - cx, y + 0.5 - cy)
            if lo <= x + 0.5 <= hi and lo <= y + 0.5 <= hi:
                tile[y][x] = max(0.0, min(1.0, r - d + 0.5))
    # kweb's wave, scaled from its 16 x 16 box into the tile's middle
    s = (hi - lo) * 0.82 / 14.0
    ox, oy = n / 2 - 8 * s, n / 2 - 8.6 * s
    P = lambda x, y: (ox + x * s, oy + y * s)
    pts = bezier(P(1, 12), P(4, 2), P(8, 9)) + bezier(P(8, 9), P(12, 16), P(15, 4))
    w = max(1.0, s * 1.25)                   # stroke half-width (kweb's is 1 of 16; a little bolder for an icon)
    for (px, py) in pts:
        for y in range(max(0, int(py - w - 2)), min(n, int(py + w + 3))):
            for x in range(max(0, int(px - w - 2)), min(n, int(px + w + 3))):
                c = max(0.0, min(1.0, w - math.hypot(x + 0.5 - px, y + 0.5 - py) + 0.5))
                if c > wave[y][x]:
                    wave[y][x] = c
    # the record dot, with a tile-coloured ring so it stands off the wave
    dx, dy, dr = n * 0.74, n * 0.74, n * 0.13
    for y in range(n):
        for x in range(n):
            d = math.hypot(x + 0.5 - dx, y + 0.5 - dy)
            dot[y][x] = max(0.0, min(1.0, dr - d + 0.5))
            ring = max(0.0, min(1.0, dr + n * 0.035 - d + 0.5))
            wave[y][x] *= 1.0 - ring
    px = [[(0, 0, 0, 0)] * n for _ in range(n)]
    for y in range(n):
        for x in range(n):
            a = tile[y][x]
            if a <= 0:
                continue
            col = [TILE[i] + (WAVE[i] - TILE[i]) * wave[y][x] for i in range(3)]
            col = [col[i] + (REC[i] - col[i]) * dot[y][x] for i in range(3)]
            px[y][x] = (int(col[0]), int(col[1]), int(col[2]), int(255 * a))
    return px

def png(px):
    n = len(px)
    raw = b"".join(b"\0" + bytes(c for p in row for c in p) for row in px)
    def chunk(t, d):
        return struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xffffffff)
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", n, n, 8, 6, 0, 0, 0)) + chunk(b"IDAT", zlib.compress(raw, 9)) + chunk(b"IEND", b"")

big = png(draw(512))
open(os.path.join(here, "icon.png"), "wb").write(big)
sizes = [16, 24, 32, 48, 64, 128, 256]
imgs = [png(draw(s)) for s in sizes]
head = struct.pack("<HHH", 0, 1, len(sizes))
off = 6 + 16 * len(sizes)
dirs = b""
for s, d in zip(sizes, imgs):
    dirs += struct.pack("<BBBBHHII", s % 256, s % 256, 0, 0, 1, 32, len(d), off)
    off += len(d)
open(os.path.join(here, "icon.ico"), "wb").write(head + dirs + b"".join(imgs))
print("icon.png, icon.ico written")
