# HamNoise

Neural noise reduction for radio audio (CW and voice), by e04: https://github.com/e04/HamNoise (MIT, see LICENSE).

These files are that repository's at commit 67ba309e4fef7e1438bce1a6de246d5907bed4c8 (2026-11-02), unchanged:

- `core/`: the first models (a GRU over the spectrum's bins) and their weights: `core/generated/`.
- `v2/`: the second models (band-split recurrent networks) and their weights: `web/wasm/v2/` there.

ko-nr builds them (build.rs) and calls them through shim/ko_nr.c.
