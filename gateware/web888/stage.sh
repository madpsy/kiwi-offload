#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-or-later
# stage.sh <folder>: lay out the sources for Vivado or a simulation. The block design takes no `include, so the two
# coefficient tables are written into their modules.
set -e
here=$(cd "$(dirname "$0")" && pwd); out=$1; mkdir -p "$out/rtl"
cp "$here"/rtl/*.v "$here"/../stream/wb_snap.v "$out/rtl/"
cp "$here"/vivado/* "$out/"
python3 "$here/gen_coef.py" "$out/hb_coef.vh"
python3 - "$out" "$here/../stream/wb_fir_coefs.vh" <<'P'
import sys
o, fir = sys.argv[1:]
for f, inc, src in (('w8_dec2.v', 'hb_coef.vh', o + '/hb_coef.vh'), ('w8_bank.v', 'wb_fir_coefs.vh', fir)):
    p = o + '/rtl/' + f; s = open(p).read(); i = '`include "%s"' % inc
    assert i in s, f
    open(p, 'w').write(s.replace(i, open(src).read()))
P
