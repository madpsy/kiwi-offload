# Prebuilt FPGA images

| file | what | md5 |
|---|---|---|
| `kiwi-offload.bit` | the stream gateware (v27, built 2026/12/01 16:29:16): 14 DDCs, shared FIR, block-floating-point packing, SPI + PRU lanes, full-band waterfall snapshots, GPS channels and sample timing, plus the GPS 1 PPS on P9_26 (`pps_gen.v`: high for 100 ms from an ADC tick kbridge arms each second, for the Beagle's pps-gpio and chrony) and the FPGA monitor (`xadc_mon.v`: XADC die temperature and supplies in the SYNC groups' spare bits, tagged with a read count; on the KiwiSDR the XADC answers but converts nothing, its analog supply apparently unpowered). New in v25: DDC snapshots for the zoomable waterfall (`wb_snap.v`): while no listener or host uses one of the last four DDCs (9–12), kbridge can borrow it for single frames of 2048–8192 complex samples at any centre and width, retuned for each user's view in turn. A listener or the host enabling that DDC takes it back at once. New in v26: timing fixes for 125 MHz (shared with the FlyDog build: pipelined mixer and FIR output, a registered FIFO level and PPS compare, a CIC reset that drives a few registers: the integrators and combs need none) and Hogenauer-pruned CICs (within 1 LSB of full precision), which free ~1100 LUTs; C(R) = 11.5 - 32.5 R. New in v27: a 14th DDC (DDC 13, a normal one like 4-12), so DDC snapshots borrow DDCs 10-13 and their command moves to `CmdSetWFDecim` channel 16 (channel 13 is DDC 13's cfg; the channel decodes 5 bits); the image reports its DDC count in status[9:4], which kbridge reads at start (older images read 0 there: 13). 99.0 % LUTs as logic (20 599), 49/50 block RAM, 55 DSP, WNS +0.439 ns. | `d8f2709bcc9a717b391e7d3e481c5dc6` |
| `kiwi-offload-flydog.bit` | the same stream gateware built for the **FlyDog SDR** (`make_proj.tcl --flydog`, `tools/vivado_build.sh gateware flydog <name>`; v27, built 2026/12/01 16:30:52): a 16-bit LTC2208 at 125 MHz (0-62.5 MHz), 13 DDCs (R up to 1023 on DDCs 0-3 and 511 on the rest), Hogenauer-pruned CICs, an 8K-word SPI stream FIFO for the Raspberry Pi's spidev reader, no PRU lanes, no XADC monitor, the GPS 1 PPS on EWP (FPGA H1, the Pi's GPIO 23). Constraints: `gateware/KiwiSDR_flydog.xdc`, generated from `KiwiSDR.xdc` by `gateware/flydog_xdc.py`. New in v27: it reports its DDC count (13: no room for a 14th) in status[9:4], as the KiwiSDR image does; otherwise as v26 (the DDC-snapshot command stays on channel 13). 98.3 % LUTs as logic (20 440), 48/50 block RAM, WNS +0.274 ns. kbridge loads it by default on a Pi. | `f270420f1b654911d6daef54851c7657` |
| `kiwi-offload-web888.bit` | the **Web-888**, `mode = wideband` (built 2026/12/30 19:54:11, Vivado arguments `8 2 1 2`): 8 receivers in two filter banks and the whole-band stream (64.8 MS/s real, 14 bits, 0-32.4 or 32.4-64.8 MHz; the ADC runs at 129.6 MHz), the network and local rings, ADC peak meter, GPS pulse capture, the ADC's gain and dither pins, six antenna lines, the LED. 65 % LUTs as logic (11 503), 38.5/60 block RAM, WNS +0.106 ns at 7.7 ns with 0.4 ns of margin. (Built with the KiwiSDR's packer, `wb_pack.v`; a rebuild takes `w8_pack.v`, whose output is the same.) | `cef448f4b64b4aa857213e5219d44111` |
| `kiwi-offload-web888-slices.bit` | the **Web-888**, `mode = slices` (built 2026/12/31 08:11:17, arguments `14 3 0 14`, strategy `Performance_NetDelay_high`): 14 receivers in three filter banks, no whole-band stream, otherwise the same, with a smaller packer (`w8_pack.v`). 89 % LUTs (15 691), 52/60 block RAM, 74/80 DSP, WNS +0.157 ns. | `1029d4dfbc221ca8b0cfad6598362796` |

The Web-888's two images are built by `gateware/web888` ([The FPGA image](../README.md#the-fpga-image)); kbridge loads the one
for `[kbridge] mode`. They need no eCPU code.

The eCPU code that goes with it is the stock `upstream/bitstreams/KiwiSDR.rx8.wf3.aout`
(md5 `fc36f6076cb2d527433199bb45440258`).

Every release installs it under this one name, so a new gateware version needs no configuration change:
`tools/install.sh` copies it (and the eCPU code) to the Beagle's kiwi-offload directory (e.g. `/home/debian/ko/`), and
kbridge loads `kiwi-offload.bit` and `KiwiSDR.rx8.wf3.aout` unless the `[kbridge]` section names others
(`bitstream = …`, `aout = …`). The build date and time in the image's header tell the versions apart: kbridge prints
them when it loads the image (`FPGA image built …`) and reports them as `fpga_build` in its info record. Each new
version gets a row here, with its build date.

Rebuilding: `tools/vivado_build.sh gateware stream <name>` (Vivado 2024.2; see the top-level README).
