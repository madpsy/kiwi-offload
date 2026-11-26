# How it works: the FPGA and the Beagle

[README](../README.md) · [the FPGA and the Beagle](hardware.md) · [the software](software.md) · [example configurations](examples.md)

How the gateware makes and packs the receivers, how the data reaches the single-core BeagleBone, and why that
needs a kernel module. The software that runs on it is in [part two](software.md). The FlyDog SDR, a KiwiSDR clone on
a Raspberry Pi that runs the same software from the same gateware source, is described where it differs in
[The FlyDog SDR](#the-flydog-sdr) at the end. The Web-888, a different design on a Zynq, follows it:
[The Web-888](#the-web-888).

## 1. The FPGA

The stream gateware is KiwiSDR's design with its receiver replaced: `gateware/stream/receiver_stream.v` takes the
place of `rx/receiver.v`. It is built with `RX_CFG = 2` and `USE_STREAM` (`make_proj.tcl --stream`). The stock
eCPU, its SPI command port and the GPS correlators are kept. The same source builds the FlyDog's image
(`make_proj.tcl --flydog`); everything in this section is the KiwiSDR's unless it says otherwise.

**The data path:**

```mermaid
%%{init: {"theme": "base", "themeVariables": {"fontSize": "16px", "lineColor": "#8a9bb8", "edgeLabelBackground": "#ffffff", "clusterBkg": "#f5f7fb", "clusterBorder": "#9aa8c2", "titleColor": "#1b2433"}}}%%
flowchart TB
    classDef fpga fill:#dbe8ff,stroke:#2f5fb3,color:#0d1f40
    classDef pru fill:#dcf3e4,stroke:#2e8b57,color:#0f2e1c
    classDef ext fill:#ffffff,stroke:#6b7a90,color:#1b2433
    ANT(["Antenna"]):::ext --> ATT["Step attenuator<br/>PE4312, set by kbridge"]:::ext
    ATT --> ADC["ADC, LTC2248"]:::ext
    ADC --> REG["Input register<br/>14 → 18 bit"]:::fpga
    subgraph DDC["× 14 DDCs (FlyDog: 13)"]
        MIX["NCO + mixer<br/>IQ_MIXER"]:::fpga --> CIC["CIC, ÷R<br/>WB_CIC_IQ"]:::fpga
    end
    REG --> MIX
    CIC --> FIR["FIR, ÷2, shared<br/>WB_FIR_SHARED"]:::fpga
    FIR --> PACK["Packer<br/>WB_PACK"]:::fpga
    REG -- "raw ADC" --> PACK
    CIC -- "DDCs 10–13, while<br/>not streaming" --> SNAPD["DDC snapshots<br/>WB_SNAP_DDC"]:::fpga
    SNAPD -- "one frame at a time" --> PACK
    TICK["ADC tick counter<br/>(GPS block)"]:::fpga -- "tick" --> PACK
    XADC["Monitor<br/>XADC_MON"]:::fpga -- "monitor readings" --> PACK
    PACK -- "route = SPI" --> SF["SPI FIFO<br/>STREAM_SPI"]:::fpga
    PACK -- "route = lanes" --> LF["Lanes FIFO<br/>LANE_TX"]:::fpga
    SF -- "MISO" --> P1(["PRU1"]):::pru
    LF -- "3 pins" --> P0(["PRU0"]):::pru
```

| Block | Verilog | Details |
|---|---|---|
| ADC (on the board) | LTC2248 | 14-bit samples at 66.6666 MHz (`ADC_DATA`, `ADC_CLKIN`) and an overrange flag (`ADC_OVFL`) |
| Overload counter | `receiver_stream` | counts samples with `ADC_OVFL` set; kbridge reads it 4 times a second (`CmdGetADCCtr`) |
| Input register | `kiwi.v`, `receiver_stream.v` | `ADC_DATA` registered twice on `adc_clk` (66.6666 MHz) in `kiwi.v`, then widened to 18 bits (four zero LSBs) in `receiver_stream.v` |
| NCO + mixer (×14) | `IQ_MIXER` | 48-bit phase increment, 15-bit sin/cos, 18 × 18 multiply → 18-bit I/Q; v26: the multiply registered twice in the DSP block (MREG, PREG) and the rounding registered |
| CIC (×14) | `WB_CIC_IQ` | 5 stages, decimation R = 18..256 (DDCs 0–3: up to 511), then a shift → 24-bit I/Q. v26: Hogenauer-pruned, integrators never reset ([below](#gateware-v26-timing-and-the-pruned-cic)) |
| FIR (one for all) | `WB_FIR_SHARED` | 63-tap CIC-compensating filter, ÷2, gain 0..8 → 16-bit I/Q with a 4-bit DDC tag. Delay lines in block RAM, 4 copies × 2 multipliers: about 6 M outputs/s shared by all DDCs. v26: the output's sum, round-and-shift and saturation in three clocks instead of one |
| Packer | `WB_PACK` | block-floating-point groups, marker and SYNC groups, raw-ADC snapshots and DDC snapshots; puts each DDC's groups in its FIFO |
| DDC snapshots (v25) | `WB_SNAP_DDC` | borrows one of the last four DDCs (10–13; FlyDog 9–12) while it isn't streaming: a second CIC stage (÷1..32) after its own and a 2048–8192-sample frame into the packer's snapshot buffer, for the zoomable waterfall ([below](#ddc-snapshots-v25)) |
| SPI FIFO | `STREAM_SPI` | 4K × 32-bit (FlyDog: 8K), dual clock, read on the Beagle's SCLK while only CS1 is low |
| Lanes FIFO | `LANE_TX` | 4K × 32-bit, dual clock, out on three pins (P8_16, P8_15, P9_24), clocked by PRU0's `LCLK` (P8_11) and `LREQ` (P8_12), oversampled at 200 MHz from an MMCM. Not in the FlyDog image |
| Monitor | `XADC_MON` | die temperature and VCCINT/VCCAUX/VCCBRAM, carried in SYNC groups. On the KiwiSDR the XADC answers but converts nothing (its analog supply appears unpowered), so the readings carry no information ([firmware/README.md](../firmware/README.md)). Not in the FlyDog image |

A DDC's output rate is 66.6666 MHz / (2R): from 1.85 MS/s (R = 18) down to 130 kS/s (R = 256), or 65 kS/s
(R = 511) on DDCs 0–3. R starts at 18 because each CIC's shared comb engine needs 16 clocks per output pair (2 (N + 3)
for N = 5 stages), and the shared FIR's input latches assume a DDC delivers at most once every 18 clocks; kbridge
refuses R < 18. (On a FlyDog the clock is 125 MHz and R goes up to 511, or 1023 on DDCs 0–3: 3.47 MS/s down to
122 kS/s, or 61 kS/s.)

**Control.** The Beagle never writes the DDC registers directly: everything goes through the stock eCPU.

```mermaid
%%{init: {"theme": "base", "themeVariables": {"fontSize": "16px", "lineColor": "#8a9bb8", "edgeLabelBackground": "#ffffff", "clusterBkg": "#f5f7fb", "clusterBorder": "#9aa8c2", "titleColor": "#1b2433"}}}%%
flowchart TB
    classDef fpga fill:#dbe8ff,stroke:#2f5fb3,color:#0d1f40
    classDef pru fill:#dcf3e4,stroke:#2e8b57,color:#0f2e1c
    classDef ext fill:#ffffff,stroke:#6b7a90,color:#1b2433
    P1(["kbridge, via PRU1<br/>(spidev at start-up)"]):::pru -- "SPI, CS0" --> HOST["SPI port<br/>host.v"]:::fpga
    HOST --> CPU["eCPU<br/>KiwiSDR code"]:::fpga
    CPU -- "frequency, cfg" --> DDC["14 DDCs"]:::fpga
    CPU -- "flush, format, snapshots" --> PACK["Packer"]:::fpga
    CPU -- "DDC snapshot (ch 16)" --> SNAPD["WB_SNAP_DDC"]:::fpga
    SNAPD --> PACK
    CPU -- "next second's tick" --> PPS["PPS_GEN"]:::fpga
    GFE(["GPS front end<br/>MAX2769B"]):::ext --> GPS["GPS correlators<br/>4 channels"]:::fpga
    CPU --- GPS
    PPS -- "P9_26" --> PG(["Beagle pps-gpio"]):::ext
    CPU -- "CmdCtrlClrSet" --> CTRL["ctrl register<br/>serial port"]:::fpga
    CTRL -- "DA_DACLK, DA_DADAT, DA_DALE" --> ATT(["Step attenuator<br/>PE4312"]):::ext
    CTRL -- "configuration" --> GFE
```

The eCPU runs on `cpu_clk`: ADC_CLKIN / 4 at power-up, then the 16.368 MHz GPS TCXO once kbridge has programmed the
MAX2769B (with `gps = on`, or `ext_clock = on`). At start-up, before PRU1 owns McSPI, kbridge sends its eCPU commands
itself over `spidev0.0`: the MAX2769B programming, the clock switch, the DNA read, the first attenuator setting and
the overload counter's mode. Once the stream runs, every command goes through PRU1's mailbox.
Its existing commands are reused: its code (`KiwiSDR.rx8.wf3.aout`) is the KiwiSDR's, with one change in how it decides
the GPS navigation bits (see the GPS section below). `CmdSetRXFreq` sets
a DDC's phase increment, and `CmdSetWFDecim` writes its 24-bit cfg word and resets that DDC:

| cfg bits | meaning |
|---|---|
| `[8:0]` | R, the CIC decimation |
| `[14:9]` | CIC output shift (`floor(5·log2 R) − 5`) |
| `[18:15]` | output gain 0..8 (+6 dB per step) |
| `[21:19]` | mantissa bits: 0 → 12, 1 → 10, 2 → 8, 3 → 14, 4 → 16 |
| `[22]` | enable |
| `[23]` | route to the PRU lanes (else SPI) |
| `[24]` | FlyDog image only (v26): R bit 9, for R up to 1023. The KiwiSDR image ignores it; kbridge writes 0 there |

The RF step attenuator (PE4312 on the KiwiSDR 2: 0–31.5 dB in 0.5 dB steps) has no command of its own. kbridge
bit-bangs it through the FPGA's global `ctrl` register with `CmdCtrlClrSet`. It selects the attenuator on the
register's serial port, shifts in 6 bits MSB first (16, 8, 4, 2, 1 and 0.5 dB) on `DA_DACLK` and `DA_DADAT`, and
pulses `DA_DALE` to latch them. The same serial port programs the MAX2769B GPS front end and reads the FPGA's DNA. Other bits of the register select
`cpu_clk`'s source and can switch off the on-board ADC oscillator for an external clock (`CTRL_OSC_DIS`).
kbridge sets the attenuator at start (`rf_attn`). kweb's admin page can change it: kweb passes the setting to kbridge
as a ring-C request (op 6, admin only) and saves it to the configuration as `rf_attn`. kbridge drives it only on boards
that have one, using kiwid's rule: a KiwiSDR 2 with a serial number from 20000 to 22999 (`rf_attn_fitted` overrides).

Channel 14 of the same command configures the ADC snapshots (enable, route, period). Channel 15 flushes both FIFOs
and selects the word format. Channel 16 (v27; 13 on 13-DDC images, where channel 13 is not a DDC) takes DDC
snapshots for kweb's zoomable waterfall: see [DDC snapshots](#ddc-snapshots-v25) below. The channel number is the
command's whole 16-bit parameter, which the eCPU passes on as it is: the gateware decodes 5 bits on a 14-DDC image. `CmdSetGenAttn`, unused in stream builds, arms `PPS_GEN` with the ADC tick of the next
GPS second; it then raises P9_26 for 100 ms.

Before any of this runs, `kbridge load` configures the FPGA over the same SPI pins in slave-serial mode (PROG_B and
INIT_B on Beagle GPIOs). It then loads the eCPU code with both chip selects low. From then on, CS0 alone is the eCPU's
command port. The design (v27) uses 99.0 % of the XC7A35T's LUTs as logic, and 49 of its 50 block-RAM tiles
([utilisation](#gateware-v26-timing-and-the-pruned-cic)).

The image reports its DDC count (v27): bits 9:4 of the status word (`CmdGetStatus`) carry it, 14 in the KiwiSDR's
image and 13 in the FlyDog's. Stock builds and earlier stream images have 0 there, which kbridge reads as 13, so one
kbridge drives every image: it reads the count when the stream starts, logs it (`FPGA: 14 DDCs`) and uses the image's
last four DDCs for snapshots and the snapshot channel that goes with them (16 with 14 DDCs, else 13). `tb_cfgch.v`
checks the channel decode, as the eCPU drives it, for 13 and 14 DDCs.

#### Gateware v26: timing and the pruned CIC

v26 is one gateware source for two images: the KiwiSDR's (`--stream`) and the FlyDog's (`--flydog`, 125 MHz). At
125 MHz the v25 design failed timing by 5.1 ns (7137 failing endpoints, with the lanes removed to make it fit). The
changes that close it are shared, so the KiwiSDR image carries them too:

| Where | Before | v26 |
|---|---|---|
| CIC reset (`WB_DDC_CIC`, `WB_CIC_IQ`) | one combinational reset cleared the 2 × 5 integrators and the 10 comb delays: a single net to 717 register pins, 8.6 ns of wire at 125 MHz | the reset is registered and clears only the decimation counter (the sample timing), the comb engine's sequencer and a 3-bit mute count; the integrators and comb delays run free |
| Mixer (`IQ_MIXER`) | multiply into one register, rounding combinational on the output | multiply into the DSP block's MREG and PREG, rounding registered: +2 clocks (`rx/iq_mixer.v` is also used by the stock receiver builds) |
| Shared FIR output | sum, round, shift and saturate in one clock | three clocks (sum; round and shift; saturate): +2 clocks of output latency, the same throughput |
| SPI FIFO level (`STREAM_SPI`) | the read pointer decoded from Gray code and subtracted in the same clock as the packer's room check | the decoded pointer and the level registered; the level reads high by at most one word (the FIFO's own full check still guards every write) |
| 1 PPS (`PPS_GEN`) | a 48-bit compare of the tick counter | two registered 24-bit compares against tick − 1: the pulse starts on the same tick as before |
| Packer (`WB_PACK`) | room flags, the snapshot chunk's base address and the next group's pick (a priority encoder over 26 banks) combinational; round, shift, saturate and pack in one stage | all registered (the pick one clock ahead, re-checked before it starts a group); the packing stage split in two |
| Constraints (`KiwiSDR.xdc`) | | 2-cycle paths for the quasi-static settings the eCPU writes microseconds apart: each DDC's cfg and NCO increment, the snapshot settings, the PPS tick |

**Why the CIC needs no reset.** N integrators started from any state add to their output a polynomial of degree at
most N − 1 in the sample index. Each comb is a difference over one decimated sample, which lowers a polynomial's
degree by one, so the N combs remove it entirely: from the N-th output after a reset on, the output equals that of a
CIC reset to zero. The first N = 5 output pairs after a reset are sent as zeros instead (v25 sent the filters' fill
ramp there; `WB_SNAP_DDC` drops its first 5 outputs anyway). `tb_cic_iq` confirms it: against the reference CICs, the
only differences are output indices 1–4 after each reset, the intended zeros.

**Hogenauer pruning.** A CIC's integrators need W = 18 + N·log2(R_max) bits (58 for R ≤ 256, 63 for 511, 68 for 1023)
so that their wrap-around arithmetic stays exact, but the output keeps only 24 bits from bit `shift` up, with
`shift = floor(5·log2 R) − 5`, at least 15 at R = 18: the lowest 15 or more bits are thrown away at the end anyway.
An error made in integrator j reaches the output through a filter without feedback,
H_j(z) = (1 − z^−R)^(j−1) · (1 + z^−1 + … + z^−(R−1))^(N−j+1), so it does not accumulate; it is only scaled by that
filter's gain F_j. Hogenauer's rule (1981) drops in each stage as many LSBs as keep its error variance, times F_j²,
below 1/N of the output truncation's own. R is set at run time, so each stage takes the minimum over every R from 18
up (`gateware/stream/sim/cic_prune.py`): integrators 1 to 5 drop 0, 0, 2, 5 and 8 LSBs, and the comb engine runs
8 bits narrower, one table that holds for all three decimation ranges (R up to 256, 511 and 1023). Simulated, the output is within 1 LSB of the
full-precision CIC, rms 0.15 LSB, at R ranges 256, 511 and 1023 (`tb_cic_iq`; `-DEXACT` checks bit for bit instead).
It frees about 940 LUTs.

**Utilisation.** Vivado 2024.2, the builds in `firmware/`:

| image | LUTs as logic | block RAM | worst slack |
|---|---|---|---|
| v25, KiwiSDR | 20 571 (98.9 %) | 48 of 50 | +0.233 ns |
| v26, KiwiSDR | 19 441 (93.5 %) | 48 of 50 | +0.248 ns |
| v26, FlyDog | 20 446 (98.3 %) | 48 of 50 | +0.075 ns |
| v27, KiwiSDR (14 DDCs) | 20 599 (99.0 %) | 49 of 50 | +0.439 ns |
| v27, FlyDog (13 DDCs) | 20 440 (98.3 %) | 48 of 50 | +0.274 ns |

**The 14th DDC (v27).** The room the pruning freed on the KiwiSDR went to one more DDC: DDC 13, a normal one like
4–12 (R up to 256), costs about 1160 LUTs (its CIC ~900, its mixer the rest), one block RAM tile (the mixer's) and
2 DSP slices, and takes the image back to 99.0 % of its LUTs, about where v25 was. Timing still closes, with the worst
slack in the lanes' 200 MHz logic as before (ADC clock domain +2.79 ns). The FlyDog image keeps 13: at 125 MHz its
wider decimation and 8K-word FIFO leave no room for another.

On the KiwiSDR the timing fixes alone (before the pruning) took the ADC clock domain's slack from +0.61 to +2.52 ns,
but the image's worst slack is still set by the lanes' 200 MHz logic (`LANE_TX`), which they don't touch. What the
KiwiSDR gains is room: about 1100 LUTs in all (for more GPS channels, or wider decimation as on the FlyDog) and one
source shared with the FlyDog. The FlyDog image spends its room on the wider decimation and an 8K-word SPI FIFO
([below](#the-flydog-sdr)).

**The sample-time constant moves.** The mixer's two extra clocks delay every sample by 2; the registered CIC reset
starts the count one clock later, which takes 1 back. The FIR's extra clocks don't count, because samples are counted
from the marker, which the packer sends in order with them. So v26's delay is C(R) = 11.5 − 32.5·R clocks, one less
than v25's 12.5 − 32.5·R (`gateware/stream/sim/tb_delay_fit.py`; see
[How a sample is timestamped](software.md#6-gps-the-adc-clock-and-time)). kbridge carries the constant for the image
it ships, so a kbridge and an image from different releases put sample times one ADC clock apart.

**The eCPU and the GPS receiver.** Both are kept from the stock KiwiSDR gateware, unchanged. They descend from
Andrew Holme's [Homemade GPS Receiver](http://www.aholme.co.uk/GPS/Main.htm) (2013), whose embedded CPU, GPS
correlators, C/A code generator and sampler are the basis of `cpu.v` and `gateware/gps/`. John Seamons
(ZL4VO/KF6VO) extended them into the KiwiSDR's eCPU, its SPI host interface and its GPS firmware
(`upstream/e_cpu/`, 2014–2026). kbridge's GPS engine (`bridge/kgps_run.c`, `bridge/kgps_core.h`) is a port of
kiwid's acquisition, tracking, decoding and solution code. All of this is GPL; see each file's header.

```mermaid
%%{init: {"theme": "base", "themeVariables": {"fontSize": "16px", "lineColor": "#8a9bb8", "edgeLabelBackground": "#ffffff", "clusterBkg": "#f5f7fb", "clusterBorder": "#9aa8c2", "titleColor": "#1b2433"}}}%%
flowchart TB
    classDef fpga fill:#dbe8ff,stroke:#2f5fb3,color:#0d1f40
    classDef pru fill:#dcf3e4,stroke:#2e8b57,color:#0f2e1c
    classDef arm fill:#efe5ff,stroke:#7c4dcc,color:#2a1452
    classDef ext fill:#ffffff,stroke:#6b7a90,color:#1b2433
    KB(["kbridge"]):::arm
    HOST["SPI port<br/>host.v"]:::fpga
    CPU["eCPU<br/>cpu.v + KiwiSDR code"]:::fpga
    SAMP["Sampler, 64K bits<br/>sampler.v"]:::fpga
    SNAP["Clock snapshot<br/>tick + code phases"]:::fpga
    subgraph CHS["4 channels, demod.v"]
        NCO["Carrier and code NCOs"]:::fpga
        CA["C/A code generator<br/>cacode.v"]:::fpga
        CORR["Correlators<br/>early, prompt, late I/Q"]:::fpga
    end
    GFE(["MAX2769B GPS front end"]):::ext
    KB -- "CS0, PRU1 mailbox" --> HOST
    HOST --- CPU
    SAMP --> CPU
    SNAP --> CPU
    CPU -- "loop filters, NCO rates" --> NCO
    NCO --> CA
    CA --> CORR
    CORR -- "every 1 ms code epoch" --> CPU
    GFE -- "1-bit samples" --> CORR
    GFE --> SAMP
```

**Why 4 GPS channels are enough.** GPS correlators cost FPGA logic, and the logic is what limits the number of
receivers. KiwiSDR's own firmware made the same trade. Its configuration allows up to 12 channels
(`GPS_MAX_CHANS`, limited by block RAM), but its 8-receiver build, `rx8.wf3`, has only 8: `GPS_RX83_CHANS 8`,
noted in `upstream/kiwi.config` as "rx83: need more logic cells to fit FPGA". The stream build goes further and
keeps 4 (`RX_CFG = 2`), leaving the rest of the XC7A35T to the DDCs, the shared FIR, the packer and the DDC
snapshots, which filled 98.9 % of its LUTs until the pruned CICs of v26 (93.5 %); v27 spends that room on a 14th DDC
(99.0 %). The channels are for GPS L1 C/A only. Galileo E1B code memory is present, but the
demodulators are built without it (`E1B = 0`).

Four are enough because of how kbridge uses GPS. What it needs is time and the ADC clock's frequency, not
navigation:

- **Time from one satellite.** Once the antenna's position is known, each tracked satellite gives the time by itself
  (`kg_time_only`). The signal's travel time follows from the satellite's orbit and the fixed antenna position.
  The satellites' times are averaged, weighted by signal power, and one that disagrees by more than 1 ms (a bad
  subframe) is left out. One channel is the minimum; the other three add accuracy and margin. kbridge keeps a known
  position for exactly this: `gps_location`, or a survey built from its own fixes.
- **Fixes when four are up.** A full position fix needs four satellites (`kgps_core.h`), so with 4 channels all of
  them must be tracking. Fixes are used to build the survey and to get time before a position is known. They are not
  needed once the survey has 300 fixes or `gps_location` is set.
- **The ADC clock** is measured from successive time solutions, so it needs only time, not fixes.
- **Channels go to the best satellites.** The targeted search puts free channels on the highest healthy satellites
  first, in a narrow Doppler window. A channel whose satellite never gave a good subframe is freed after 60 s (or
  sooner when weak or without navigation bits) and refilled. A satellite whose data has been decoded on that track
  is kept while its code is strong, even when its subframes stop: it still gives time from its code phase
  ([Tracking, and keeping satellites](software.md#tracking-and-keeping-satellites)). One dropped while strong is
  searched for again at once.

The cost of having only 4 channels: a first fix without `gps_location` waits until four satellites are tracked at
once, and there are fewer spare satellites to average over than with 8 or 12.

- **Front end.** The MAX2769B delivers 1-bit samples (only `I_sign` is used) at the 16.368 MHz TCXO rate, which is
  also `cpu_clk`.
- **Each channel** has a carrier NCO and a code NCO, a C/A code generator (the satellite's PRN, set by the eCPU) and
  six 20-bit accumulators: early, prompt and late, I and Q. At each 1 ms code epoch it latches them and raises a
  service request.
- **The eCPU** is a small stack CPU: 16-bit instructions and a 32-bit data stack, its code loaded over SPI at boot.
  It services each request in its main loop and runs both tracking loops in assembly (`kiwi.gps.asm`):
  - the carrier loop, from the prompt I × Q error, writes the carrier NCO;
  - the code loop, from early power minus late power, writes the code NCO.

  Both loops use a proportional-integral filter made of shifts. The eCPU also decides the navigation data bits
  (50 bit/s) into a per-channel bit buffer, by integrate-and-dump: each bit is the sign of the sum of its 20 prompt I
  values. (The stock code kept a bit only when all 20 ms had the same sign, so one noisy millisecond lost it.) The
  bit edges come from the data's own sign changes, by a vote: a sign change at place p (ms within the bit) votes for
  an edge there, and the bit timing moves only when a place other than 0 has won by 4 (`ch_NAV_SLIP` counts the
  moves). Noise changes the sign twice at neighbouring places (there and back) and every data edge at place 0 votes
  against, so noise does not move it. A sign change inside a bit is still counted (a "glitch": noise, or a carrier
  that isn't locked) but loses nothing. `CmdGetGlitches` returns the bit-sync moves; the glitch count is in the
  channel's state (`CmdGetChan`). An IQ logger records one channel's prompt I and Q every millisecond for 255 ms
  (`CmdIQLogReset`, `CmdIQLogGet`).
- **The sampler** captures 64K bits of raw samples for the satellite search.
- **The clock snapshot** latches every channel's code phase together with the 48-bit ADC tick (a copy resynchronised
  into `cpu_clk`, a few clocks behind the live counter: a fixed offset). Position and time are solved from it.
- **kbridge** talks to all of this through eCPU commands, sent through PRU1's mailbox once the stream runs (what it does
  with the results is in [GPS, the ADC clock and time](software.md#6-gps-the-adc-clock-and-time)):
  - Its I/O thread reads each busy channel's state every 250 ms (`CmdGetChan`) and decodes subframes into
    ephemerides.
  - Every 1.5 s it takes a clock snapshot (`CmdGetClocks`), solves position and time, and measures the ADC clock
    against GPS.
  - When a channel is free, it captures 4 ms of samples for the acquisition thread. That thread searches one PRN per
    capture with FFTs, at idle priority (`SCHED_IDLE`), so it only ever uses spare CPU. It sends no eCPU commands.
  - The results go to chrony (time), to `PPS_GEN` (the 1 PPS) and to the ADC-tick-to-UTC map that timestamps every
    sample.

**The search's CPU cap.** The satellite search is the one heavy GPS job: correlating 4 ms of samples against a PRN
over a range of Doppler bins with FFTs. Tracking costs little, because the FPGA and eCPU do it. The Beagle has one
core. Running at idle priority (`SCHED_IDLE`) keeps the search from delaying anything else, but on its own that is
not enough: an idle-priority thread still uses every spare cycle. Without an antenna, or with no satellite yet to
find, the search would run without stopping. kweb's CPU guard measures spare CPU from the system's idle time, so it
would see the Beagle as fully loaded and refuse web listeners. So the search has a budget of its own:

- **A duty cycle.** kbridge measures each search's own CPU time (`CLOCK_THREAD_CPUTIME_ID`). It waits
  `cpu × (1 / duty − 1)` before starting the next one, so on average the search uses `gps_search_cpu` (default 10 %)
  of the core, whatever each search costs. For example, a search that takes 0.2 s of CPU is followed by 1.8 s of
  nothing. On a board with more than one core (a FlyDog's Pi) the default is 100 %: the search may use a whole core,
  still at idle priority and never the core of kbridge's SPI reader. It finds satellites sooner, and a fix needs four
  at once.
- **Only while a channel is free.** With all 4 channels tracking, there is no search, except after a swap for
  geometry (below).
- **Search only where it can find something.** Once kbridge has a position and an almanac covering 8 or more
  satellites, it searches only healthy satellites above 5° elevation. The first is the highest; each next one is
  the one that gives the satellites already on channels the best geometry (the largest volume their line-of-sight
  directions span, which is what DOP measures; below 15° it counts for less, as such satellites are weaker). Each search covers a narrow
  Doppler window around the prediction: ±1.5 kHz while the TCXO's offset is unknown, ±750 Hz with the last run's value,
  ±500 Hz once it has been measured. PRNs missing from a partial almanac are tried blind, in turn. When nothing is left to find, the search
  stops. A PRN that wasn't found is not tried again for 60 s, doubling up to 300 s; one dropped while strong in the
  last 10 minutes is retried every 15 s instead. A blind sweep of all
  32 PRNs that finds nothing is followed by a 20 s pause. A full blind sweep runs as a safety net at most every
  10 minutes: with no channel tracking, no acquisition for 5 minutes, and not in the first 5 minutes after start.
- **Swap for geometry.** Four satellites are the minimum for a fix, and four close together (all high, say) give
  a PDOP in the hundreds: fixes hundreds of metres apart, the height worst. Every 10 s, with all 4 channels tracking
  for a minute or more and a predicted PDOP over 6, kbridge looks for one swap of a tracked satellite for a visible
  one (10° or higher, not missed in the last 10 minutes) that brings PDOP under 6 and at least halves it. If there is
  one, it drops that satellite and searches the new one first; at most one swap every 3 minutes. Fixes pause until
  the new one is tracked (time carries on from the other three at the known position); if it is not found, the
  channel takes the best satellite due, which may be the one it dropped.
- **Confirm before tracking.** A hit is checked once more on fresh samples, over ±1 Doppler bin, before a channel
  starts tracking it. The confirmation does not wait for the duty cycle. One that comes close (SNR 10 or more) is
  tried once more: a data bit edge inside the 4 ms capture costs much of its gain.

kweb's admin page shows the search's actual CPU use.

**Packing (`WB_PACK`).** kbridge selects the block-floating-point format (`pack = on`). Each DDC's samples are
collected into groups of 512 bits (16 words) that share one exponent. The mantissa size sets how many samples fit
in a group:

| mantissa | samples per group | bits per complex sample |
|---|---|---|
| 16 | 15 | 34.1 |
| 14 | 18 | 28.4 |
| 12 | 21 | 24.4 |
| 10 | 25 | 20.5 |
| 8 | 31 | 16.5 |

Every group starts with `[511:508]` the DDC tag and `[507:504]` the exponent: 0 up to 16 − mantissa bits (0–8). The
values `E` and `F` mark special groups that share the same stream:

- **Marker (`F`).** Sent when a DDC leaves reset, before its first new sample. It carries an epoch, the new cfg word
  and the 48-bit ADC tick of the release. The receiver therefore knows exactly where a retune or resize takes effect,
  and the precise time of every later sample. The spare byte between the cfg word and the tick carries cfg bit 24
  (R bit 9, FlyDog image) in its bit 0; it is 0 from the KiwiSDR image, so readers take R from both on either board.
- **SYNC (`E`).** Sent before a DDC's first group and then every 128 groups. It carries the group number, so sample
  counting and timing survive a dropped group. Its spare bits carry the XADC readings (see the Monitor row above).
- **Snapshot (tag 15, type 1).** Every 100 ms (`snapshots = 100`), 16 384 raw ADC samples are captured into block
  RAM. They are sent as 547 groups of up to 30 samples at the lowest priority, and kbridge turns them into the full-band
  waterfall (see [The full-band spectrum](software.md#5-the-full-band-spectrum)).

- **DDC snapshot (tag 15, type 2, v25).** A frame of 2048, 4096 or 8192 complex samples from a borrowed DDC (below),
  sent through the same buffer and at the same low priority as type 1. kbridge always asks for 2048.

A data group is written only if its FIFO has room for all 16 words; otherwise the whole group is dropped and counted,
so the stream always stays aligned to 16-word groups. Markers and SYNC groups are never dropped: they wait for room.

#### DDC snapshots (v25)

A raw snapshot gives the full band in 4 kHz bins. For a zoomed view, kbridge can borrow one of the last four DDCs
(10–13; 9–12 on a 13-DDC image) while it is disabled (not streaming) and take a decimated snapshot from it: a frame of complex samples at any
centre and width, captured into the same snapshot buffer and drained as chunk type 2 (`wb_snap.v`, `WB_SNAP_DDC`).
One frame per command, so one DDC can serve many users' views in turn, retuned for each.

Per frame kbridge sends: `CmdSetRXFreq` for the DDC (its centre), its cfg word with enable = 0 (R1 and the CIC shift
only; no stream, marker or epoch follows), and `CmdSetWFDecim` channel 16 (13 on a 13-DDC image):

| ch 16 bits | meaning |
|---|---|
| `[0]` | go: 1 = capture one frame (a new go while busy restarts), 0 = stop |
| `[2:1]` | the DDC: the image's DDC count − 4 + this (10–13; 9–12 with 13 DDCs) |
| `[7:3]` | R2 − 1: a second CIC stage (5 stages, R2 = 1..32) after the DDC's own; total decimation R1 × R2 up to 8192 |
| `[13:8]` | output shift: sample = sat16(v >> shift). Unity gain: 8 (R2 = 1), 8 + 5·log2 R2 (R2 a power of two); lower = more gain |
| `[15:14]` | frame size: 0 → 2048, 1 → 4096, 2 → 8192 complex samples |
| `[16]` | route the chunks to the PRU lanes (else SPI) |

The DDC's CIC is reset when the capture starts and its first 5 outputs are dropped (the filters' fill). A frame is
dropped at once, with nothing sent, on a stop, a FIFO flush, or an enabling cfg write to that DDC: the host or a
listener taking the DDC preempts the snapshot with no extra command. The second stage runs sequentially, so R1 must
leave it time: R1 ≥ 7 + 2(c + f) with R2 = 1, R1 ≥ 27 + 2(c + f) with R2 > 1 (c = shift / 8, f = shift mod 8).
With R2 = 32 the DDC's CIC shift must be at least the unity one, so the 48-bit second stage cannot overflow.

Chunk word 0 is `{4'hF, 4'h2, frame id[7:0], shift[5:0], chunk[9:0]}`; words 1–15 are one complex sample each,
`{I[15:0], Q[15:0]}`, zero past the end of the frame (137, 274 or 547 chunks). The frame id counts completed frames.
Only the inner half of a frame's spectrum is clean (aliases 48 dB down at its edge), and the CIC droop there is
4.6 dB, which kbridge corrects per bin. Spans wider than about 2 MHz stay on the raw snapshot.

**How kbridge uses them.** The four DDCs are dual-purpose: a listener or the host can have any of them as a normal
streaming receiver, and while none does, kbridge uses the highest free one for snapshots. It asks for frames of 2048
samples (1024 clean bins) at R = ⌊66.67 MHz / (2 × span)⌋, from R = 17 (a 1.96 MHz view) to 8192 (about 4.1 kHz),
retuned for each user's view in turn, and turns each frame into one waterfall row
([The zoomable waterfall](software.md#the-zoomable-waterfall-ddc-snapshots)). A frame lasts 2048 R / 66.67 MHz,
about 1024 / span seconds: 1 ms for a 1 MHz view, 16 ms for 65 kHz, 250 ms for 4 kHz. Its 137 chunks are 70.1 kbit
on SPI, so 100 frames a second, kbridge's limit, take 7.0 Mbit/s at the packer's lowest priority. They need the
raw snapshots on SPI as well (`snapshots = 100`, not `100:L`), since kbridge only takes snapshot chunks out of the
SPI stream.

**Bit depth: 8 to 16 bits, and why 12 is usually enough.** Each DDC has its own mantissa size: 8, 10, 12, 14 or
16 bits for I and for Q (cfg bits `[21:19]`). The input to the packer is always the FIR's 16-bit I/Q. For each group,
`WB_PACK` picks the smallest exponent e that makes the group's largest |I| or |Q| fit an M-bit signed mantissa.
Every sample in the group is then sent as `round(x / 2^e)`, saturated to M bits. Three things follow:

- **Small groups are exact.** If a group's peak already fits in M bits, then e = 0 and the samples go out unchanged.
  At 12 bits that is every group whose peak is below 2047, 24 dB under the FIR's full scale. At 10 bits the
  threshold is 36 dB under; at 14 bits 12 dB under; at 16 bits, always.
- **Big groups lose only relative precision.** When e > 0, the rounding error is at most half a step, 2^(e − 1),
  against a peak of about 2^(M − 1 + e). Each group therefore carries about 6 dB per mantissa bit of range below its
  own peak (about 72 dB at 12 bits), and that range follows the signal from group to group (15–31 samples).
- **A narrow channel sees only part of the error.** Rounding noise spreads over the whole slice. A 3 kHz channel cut
  from a 192 kS/s slice sees about 18 dB less of it (10·log10(192/3)) than the full slice does.

So 12 bits loses nothing on quiet groups and keeps roughly 72 dB under the strongest signal of each group, more in a
narrow channel. That is why 12 is the default for the host (`--bits`, `:b<bits>` on a slice) and what kbridge gives
kweb's DDCs. It costs 24.4 bits per complex sample, against 32 for plain 16-bit I/Q. The other sizes are for the
cases at either end:

- **10 bits** (20.5 bits per sample) suits narrow or quiet bands where link capacity matters more. The example
  configuration uses it for 2200 m, 630 m and several others.
- **14 bits** (28.4) suits a slice that holds very strong and very weak signals in the same instant, such as a
  broadcast band next to a weak one.
- **16 bits** (34.1) is the FIR's output exactly, for measurements, at 40 % more link than 12.
- **8 bits** (16.5) is the cheapest, for monitoring.

The cost of each size on the links is in the table under [Flexible bandwidth and bit depth](#1-the-fpga).

**Leaving the FPGA.** Each DDC's groups go to one of the two FIFOs, chosen by cfg bit 23:

- **SPI (`STREAM_SPI`).** It is read by the Beagle's McSPI at 48 MHz, using the chip-select combination stock
  firmware never uses (CS1 low, CS0 high). Each transfer starts with a header (overflow flag, drop count, words
  available) and the read index.
- **PRU lanes (`LANE_TX`).** Three spare pins carry one bit each per clock, clocked by the PRU through `LCLK`/`LREQ`.
  A 200 MHz clock from an MMCM oversamples them, because none of these pins is clock-capable. Transfers use the same
  header and the same consumption rules as SPI.

**Flexible bandwidth and bit depth.** Each DDC has three settings of its own: R (its bandwidth), the mantissa size
(its bit depth) and its route (SPI or lanes). Any of them can change while the stream runs, without disturbing the
other DDCs.

**Why only 80 % of a DDC's rate is used.** The CIC's response droops across its band, and its edges are not steep.
The FIR after it is designed to fix both (`gateware/stream/wb_fir_coefs.vh`). It corrects the droop and is flat over
0–0.2 of its input rate, rolls off between 0.2 and 0.3, and stops from 0.3 to 0.5. After it decimates by 2, that is a
flat band of ±0.4 of the DDC's output rate: 80 % of it. Its transition band (0.4–0.6 of the output rate) folds back
only onto the outer 10 % at each edge, which nothing uses. Every part of the software therefore asks for, and uses,
only the middle 80 %:

- **kbridge** takes a *usable* width in every request and picks the smallest rate that holds it:
  `R = floor(33.3333 MHz / (width / 0.8))` (half the ADC clock: 62.5 MHz on a FlyDog, so the same width takes
  about twice the R there).
- **kweb** gives band windows and receiver widths in the configuration as usable kHz, and converts them with the
  same formula, with the clock of the board kbridge runs on. A host slice counts as covering a band only if the band lies inside its ±0.4 × rate. A VFO plays only
  if its whole filter passband lies inside the source's ±0.4 × rate; otherwise it is parked and muted.
- **kiwi-hpsdr-bridge** asks for a usable width equal to the HPSDR client's sample rate, so the rate it gets is 1.25×
  higher or more. It then resamples to the client's exact rate with a 64-tap Kaiser-windowed sinc, flat to 0.45 of
  the output rate:

  | client rate | slice | R |
  |---|---|---|
  | 48 kHz | 65.2 kS/s | 511 |
  | 96 kHz | 120.3 kS/s | 277 |
  | 192 kHz | 241.5 kS/s | 138 |
  | 384 kHz | 483 kS/s | 69 |

  48 and 96 kHz receivers need R > 256, which only DDCs 0–3 can do. When those four are taken, the bridge asks for
  a 104 kHz slice (R 256) instead, which any DDC serves, and still resamples it to the client's exact rate.

The cost of a DDC on its link is its rate × 512 / S bits, where S is the number of samples per group (the table is
the KiwiSDR's; on a FlyDog the same R gives 1.875 times the rate and the same width about twice the R):

| R | rate | usable width | 8 bit | 10 bit | 12 bit | 14 bit | 16 bit | FIR: DDCs at this R |
|---|---|---|---|---|---|---|---|---|
| 18 | 1852 kS/s | 1481 kHz | 30.6 | 37.9 | 45.1 | 52.7 | 63.2 | 2 |
| 24 | 1389 kS/s | 1111 kHz | 22.9 | 28.4 | 33.9 | 39.5 | 47.4 | 3 |
| 32 | 1042 kS/s | 833 kHz | 17.2 | 21.3 | 25.4 | 29.6 | 35.6 | 4 |
| 43 | 775 kS/s | 620 kHz | 12.8 | 15.9 | 18.9 | 22.0 | 26.5 | 6 |
| 64 | 521 kS/s | 417 kHz | 8.6 | 10.7 | 12.7 | 14.8 | 17.8 | 9 |
| 87 | 383 kS/s | 307 kHz | 6.3 | 7.8 | 9.3 | 10.9 | 13.1 | 13 |
| 128 | 260 kS/s | 208 kHz | 4.3 | 5.3 | 6.3 | 7.4 | 8.9 | 13 |
| 174 | 192 kS/s | 153 kHz | 3.2 | 3.9 | 4.7 | 5.4 | 6.5 | 13 |
| 256 | 130 kS/s | 104 kHz | 2.2 | 2.7 | 3.2 | 3.7 | 4.4 | 13 |
| 511 | 65 kS/s | 52 kHz | 1.1 | 1.3 | 1.6 | 1.9 | 2.2 | 4 (DDCs 0–3) |

The bit-depth columns are Mbit/s. The last column is how many DDCs all at that R the shared FIR can serve.

Before kbridge programs a DDC, the new set of DDCs has to pass these checks:

- **A DDC.** There are 14 in all (13 on a FlyDog or an older image), and R > 256 needs one of DDCs 0–3. Each user
  (host or web) is also held to its `[pool]` share. The last four DDCs count as free while they only take DDC snapshots: enabling one for a slice stops the
  snapshot at once.
- **The FIR's schedule.** The shared FIR takes about 10 clocks per output and serves the lowest-numbered DDC first.
  Every DDC must be served before its next output is due, 2R clocks later. kbridge checks this with a response-time
  analysis (`fir_sched_ok`) for the whole set, and picks the DDC number so that it passes. If none passes, a web
  request is refused; a host slice is still programmed on the first possible DDC, with a warning ("expect drops"). The table's last column is
  the result for identical DDCs; mixed sets are checked as they are.
- **The link.** Each link has a budget: SPI 39 Mbit/s (`spi_max`), lanes 45 Mbit/s (`lane_max`), and 84 Mbit/s for
  both together (no more than the two carry; the Ethernet would take ~87). The waterfall snapshots take about 2.8 Mbit/s of SPI. The zoomable waterfall's DDC
  snapshots are not in the budget: they use what is left of SPI at the lowest priority, so they can slow down but
  never push a slice out, and kbridge cuts them to 20 frames/s while the budgeted SPI traffic is over 33 Mbit/s. A slice must fit on one link, so
  the widest one (R = 18) fits at 10 bits (37.9 Mbit/s) on the lanes, or on SPI only with the snapshots off or moved to
  the lanes (2.8 + 37.9 > 39), and not at 12 bits (45.1) on either. (A FlyDog has SPI alone, budget 52 Mbit/s:
  with the snapshots on, its widest slice is about 1.6 MHz usable at 12 bits, R 31, or 2.4 MHz at 8 bits, R 21.)
- **For web DDCs, nothing the host needs.** If a web DDC would make the FIR late, it is refused. If a host request is
  refused while kweb holds DDCs, kbridge takes back all of kweb's DDCs and tries again; the host's first slice on
  the lanes also takes back every web DDC there. kweb's DDCs use SPI, and the lanes only when SPI is full and the
  host isn't using them.

A change then reaches the FPGA, and the stream, like this:

```mermaid
%%{init: {"theme": "base", "sequence": {"actorFontSize": 16, "messageFontSize": 16, "noteFontSize": 15}, "themeVariables": {"fontSize": "16px", "actorBkg": "#dbe8ff", "actorBorder": "#2f5fb3", "actorTextColor": "#0d1f40", "actorLineColor": "#8a9bb8", "signalColor": "#5b6f94", "signalTextColor": "#1b2433", "labelBoxBkgColor": "#efe5ff", "labelBoxBorderColor": "#7c4dcc", "labelTextColor": "#2a1452", "loopTextColor": "#2a1452", "noteBkgColor": "#dcf3e4", "noteBorderColor": "#2e8b57", "noteTextColor": "#0f2e1c"}}}%%
sequenceDiagram
    participant C as kweb or host
    participant K as kbridge
    participant P as PRU1
    participant E as eCPU
    participant D as DDC d
    participant W as Packer
    rect rgb(245, 247, 251)
    C->>K: slice: centre, width, bits
    K->>K: R from the width
    K->>K: DDC, FIR, link checks
    alt refused
        K-->>C: refused, with the reason
    else accepted
        K->>P: CmdSetRXFreq d (mailbox)
        P->>E: on CS0, between stream reads
        E->>D: new phase increment
        K->>P: CmdSetWFDecim d, cfg (mailbox)
        P->>E: on CS0, between stream reads
        E->>D: R, shift, gain, bits, route
        Note over D: reset for 15 clocks
        D->>W: drop its unsent groups
        K-->>C: ok: DDC, R, rate, bits, link
        W->>K: marker: epoch, cfg, ADC tick
        W->>K: SYNC, then data groups
        K->>K: new segment from the marker
        K-->>C: samples in the new setting
    end
    end
```

`CmdSetRXFreq` changes the NCO at once (in two writes, the high and low halves), so the few samples between it and the
cfg write are already at the new frequency but still belong to the old segment. The cfg write resets that DDC alone,
and the packer drops the DDC's partial and unsent groups and sends a marker before the DDC's first new group. The marker carries the epoch, the new cfg word
and the ADC tick of the reset release, so whoever reads the stream switches rate and bit depth at exactly that point.
That is kweb through its tap's segments, and the PC from the marker itself. The changed DDC loses the groups it
dropped, and its first ~16 outputs after the release are filter start-up: the CIC's first 5 outputs are zeros (v26:
its integrators are not reset, [above](#gateware-v26-timing-and-the-pruned-cic)) and the FIR's delay line is not
cleared (the HPSDR bridge discards 40 samples for this). The other DDCs carry on: PRU1 slots the
eCPU commands between its stream reads, and the FPGA's FIFOs hold the stream in the meantime. When a slice moves to another DDC (to keep the FIR schedule), the
new DDC is started before the old one is stopped.

## 2. Into the BeagleBone

```mermaid
%%{init: {"theme": "base", "themeVariables": {"fontSize": "16px", "lineColor": "#8a9bb8", "edgeLabelBackground": "#ffffff", "clusterBkg": "#f5f7fb", "clusterBorder": "#9aa8c2", "titleColor": "#1b2433"}}}%%
flowchart TB
    classDef fpga fill:#dbe8ff,stroke:#2f5fb3,color:#0d1f40
    classDef pru fill:#dcf3e4,stroke:#2e8b57,color:#0f2e1c
    classDef arm fill:#efe5ff,stroke:#7c4dcc,color:#2a1452
    SF["SPI FIFO"]:::fpga -- "McSPI0, 48 MHz" --> P1["PRU1<br/>kpru"]:::pru
    LF["Lanes FIFO"]:::fpga -- "3 pins" --> P0["PRU0<br/>klanes"]:::pru
    P1 --> R0[("DDR ring 0<br/>4 MB")]:::pru
    P0 --> R1[("DDR ring 1<br/>4 MB")]:::pru
    R0 --> ARM["ARM: kbridge<br/>drain loop"]:::arm
    R1 --> ARM
    ARM -. "eCPU commands<br/>(mailbox)" .-> P1
    P1 -. "clocks SCLK, drives CS1" .-> SF
    P0 -. "clocks LCLK, LREQ" .-> LF
```

(A FlyDog's Raspberry Pi has no PRUs and no lanes: kbridge reads its SPI stream with a thread of its own, on a core of
its own. See [The FlyDog SDR](#the-flydog-sdr) and
[the SPI reader](software.md#the-stream-on-a-flydog-kbridges-spi-reader).)

The BeagleBone's AM335x has a **single Cortex-A8 core** (1 GHz), shared by kbridge, kweb and Linux. It also has two
200 MHz PRUs, small real-time cores with their own memory and direct access to pins. Moving 80 Mbit/s with the ARM,
through SPI interrupts or by bit-banging pins, would use up that one core. Instead the PRUs run small C programs
(`pru/`) that do all the per-word and per-bit work:

- **PRU1 (`kpru.c`, built for PRU1; with `lanes = off` the SPI stream runs on PRU0 instead)** drives McSPI0 directly
  at 48 MHz, using channel 1 with its FIFOs. It drives the FPGA's CS1 itself on GPIO1_19 (P9_16), because McSPI's own
  CS1 pin isn't wired to the FPGA. It probes the FPGA's header (2 words); once at least 1024 words are waiting, it
  reads the header, the read index and up to 2048 words in one CS1 transfer. It also performs the eCPU commands the
  ARM places in a mailbox, driving CS0 itself so that a command never overlaps a stream transfer. While the stream
  runs, only the PRU touches McSPI. Short commands go at 12 MHz between stream reads. Long ones (GPS sample reads,
  about 4 kB, at 24 MHz) stop the stream while they run and are spaced at least 8 ms apart, so the 4K-word FIFO never
  fills. On some boards the replies come back shifted left by one bit (a KiwiSDR 2, in SPI mode 1; a KiwiSDR 1, in
  mode 0, does not shift them). kbridge measures this when the mailbox starts, short and long transfers separately,
  from replies whose content is known (`CmdPing`'s 0xcafe, `CmdTestRead`'s 512-word count), undoes the shift where it
  happens, and logs it: `eCPU mailbox: short replies intact (measured: intact 3, shifted 0, neither 0)`.
  `KB_MB_SHIFT=0|1` forces it.
- **PRU0 (`klanes.c`)** raises and lowers `LCLK`, samples the three lane pins on each clock and packs 10 samples
  (30 bits) into each 32-bit word. It samples into the PRUs' on-chip shared RAM and copies each finished record to
  DDR, because a DDR write inside the sampling loop would stall it.

Both write records into physically contiguous 4 MB DDR rings from the `kodma` kernel module (ring 0 for SPI, ring 1
for the lanes): about 0.84 s of SPI at 40 Mbit/s, and 0.7 s of lanes at 45 Mbit/s (each ring word carries 30 data
bits). The PRUs pull the data, since they clock both links; the FPGA cannot push. There are no interrupts. The ARM polls
the PRUs' write counters and accepts a record only once its trailer word has landed (writes from one bus master
arrive in order).
Each record carries the FPGA's read index, so the ARM can see any gap. The PRUs only ever write DDR: a PRU read from
DDR once froze the whole SoC.

How the rings are allocated, and why they are mapped cached, is in [The kernel module](#3-the-kernel-module-kodma).

What is left for the ARM is reading memory, and as little of it as possible:

- **SPI records**: the drain loop finds the 16-word group boundaries, checks the read indices, takes out the snapshot
  chunks (raw and DDC) and forwards the rest.
- **Lanes records** go to the host as they are (`'KOL2'` frames), and only while the host has a lanes slice. The PC
  turns the 3-bit samples back into words. On the Beagle, kbridge decodes only each group header's top byte (tag and
  exponent) and the groups of the slices kweb taps, about 25 ns per word with NEON. With no tap on a lanes slice it
  decodes nothing.

Everything else in kbridge, and all of kweb, uses the time that remains.

**Why the drain loop runs at real-time priority.** The stream never stops: the FPGA produces it whether or not anyone
reads it. Each buffer along the way has a fixed depth, and only the last one is the ARM's to empty:

```mermaid
%%{init: {"theme": "base", "themeVariables": {"fontSize": "16px", "lineColor": "#8a9bb8", "edgeLabelBackground": "#ffffff", "clusterBkg": "#f5f7fb", "clusterBorder": "#9aa8c2", "titleColor": "#1b2433"}}}%%
flowchart TB
    classDef fpga fill:#dbe8ff,stroke:#2f5fb3,color:#0d1f40
    classDef pru fill:#dcf3e4,stroke:#2e8b57,color:#0f2e1c
    classDef arm fill:#efe5ff,stroke:#7c4dcc,color:#2a1452
    classDef lim fill:#ffe3e0,stroke:#c0392b,color:#4a1010
    FIFO["FPGA FIFOs: 4K words<br/>≈3 ms at full rate"]:::fpga -- "PRUs read without a break" --> RING[("DDR rings: 4 MB each<br/>≈0.7–0.84 s at full rate")]:::pru
    RING -- "drain loop empties" --> DR["kbridge drain loop<br/>SCHED_FIFO 40"]:::arm
    DR -. "late by more than the ring" .-> FULL["Ring full"]:::lim
    FULL --> STOP["PRU stops reading<br/>the FPGA"]:::lim
    STOP --> DROP["FIFO full within ≈3 ms:<br/>whole groups dropped"]:::lim
```

Who runs first on the one core, highest first:

```mermaid
%%{init: {"theme": "base", "themeVariables": {"fontSize": "16px", "lineColor": "#8a9bb8", "edgeLabelBackground": "#ffffff", "clusterBkg": "#f5f7fb", "clusterBorder": "#9aa8c2", "titleColor": "#1b2433"}}}%%
flowchart TB
    classDef arm fill:#efe5ff,stroke:#7c4dcc,color:#2a1452
    P1["Kernel threaded IRQs<br/>SCHED_FIFO 50"]:::arm --> P2["kbridge drain loop<br/>SCHED_FIFO 40"]:::arm
    P2 --> P3["Linux, kbridge's other threads<br/>normal priority"]:::arm
    P3 --> P4["kbridge waterfall thread<br/>nice 10"]:::arm
    P4 --> P5["kweb, the GPS search<br/>SCHED_IDLE"]:::arm
```

- **The PRUs never wait for the ARM, until the ring is full.** A PRU writes a record only if the ring has room. When it
  doesn't, the PRU stops reading the FPGA. The FPGA's 4K-word FIFO then fills in about 3 ms (4096 words at 38–45
  Mbit/s), and the packer starts dropping whole groups. They are counted in the header's drop count, and downstream
  sees a gap.
- **So the ARM may be late by up to about a second, but never longer.** A 4 MB ring holds about 0.84 s of SPI at
  40 Mbit/s. On the lanes it holds about 0.7 s at 45 Mbit/s, because each ring word carries 30 data bits. At normal priority, a
  busy second on the single core is enough to cross that. One such stall was logged on 2026-11-26 (the SPI ring full,
  4881 groups dropped, nothing else wrong), and that is why real time is on by default (`[kbridge] realtime`).
- **kweb sits below everything.** kweb runs every thread at `SCHED_IDLE`, so if the CPU runs short its audio
  stutters, not the host's stream. At nice 5 it still took about 25 % against the drain loop, which then fell behind
  on the lanes ring until it overflowed. The GPS search is `SCHED_IDLE` too, and the waterfall thread runs at
  nice 10.
- **Real time without starving the system.** An earlier real-time drain loop that spun starved the network softirqs:
  the Beagle stopped answering pings. The loop now:
  - sleeps whenever the rings are empty, for 10 ms at a time, which the rings easily cover;
  - runs at priority 40, below the kernel's threaded interrupt handlers (50), so the kernel's interrupt threads (the network's among them) still
    preempt it;
  - lives under the kernel's real-time throttling (`sched_rt_runtime_us` 950000), which keeps 50 ms of every second
    for everything else;
  - locks its memory (`mlockall`), so a page fault never stalls it.

  Threads it starts go back to normal priority.

## 3. The kernel module (kodma)

`kodma` (`kmod/kodma.c`, about 150 lines) is the one piece that has to run in the kernel. It gives the two PRUs
somewhere large to write: two 4 MB rings in DDR that user space can read. (A FlyDog needs none: its stream is read by
an ordinary thread into ordinary memory.)

```mermaid
%%{init: {"theme": "base", "themeVariables": {"fontSize": "16px", "lineColor": "#8a9bb8", "edgeLabelBackground": "#ffffff", "clusterBkg": "#f5f7fb", "clusterBorder": "#9aa8c2", "titleColor": "#1b2433"}}}%%
flowchart TB
    classDef pru fill:#dcf3e4,stroke:#2e8b57,color:#0f2e1c
    classDef arm fill:#efe5ff,stroke:#7c4dcc,color:#2a1452
    classDef kern fill:#fff4cc,stroke:#a07800,color:#3a2c00
    KM["kodma.ko, at boot<br/>2 × 4 MB contiguous, DMA-mapped"]:::kern -- "bus addresses<br/>phys, phys1" --> KB["kbridge"]:::arm
    KB -- "ring address and size" --> PRU["PRU0, PRU1"]:::pru
    PRU -- "records over the L3 bus" --> RING[("Rings in DDR")]:::pru
    KB -- "ioctl KODMA_INVAL<br/>before each read" --> KM
    RING -- "mmap /dev/kodma<br/>cached loads, NEON" --> KB
```

**Why it is needed.**

- **On-chip memory is far too small.** Without kodma, a PRU's ring is the 12 KB of PRU shared RAM: 3072 words,
  about 0.6 ms of SPI stream at 38.4 Mbit/s. The ARM would have to empty it every half millisecond, which a
  single-core Linux system cannot guarantee. 4 MB in DDR gives it 0.7–0.84 s (see
  [why the drain loop is real-time](#2-into-the-beaglebone)).
- **The PRUs need physical memory that nothing else uses.** They write to bus addresses, so the buffer must be
  physically contiguous, known by address and owned by nobody else. User space cannot allocate such memory. The
  alternatives through `/dev/mem` are both worse:
  - memory outside Linux's RAM maps strongly ordered, about 60 MB/s;
  - any fixed address inside Linux's RAM would let the PRUs write over the kernel.
- **The caches have to be handled.** The PRUs write DDR behind the Cortex-A8's caches, which do not see those writes.
  Someone has to invalidate the cache lines before the ARM reads them, and only the kernel can do that.

**What it does.**

- At load time it allocates each ring with `alloc_pages` (order 10: 4 MB, physically contiguous, zeroed) and maps it
  for DMA once.
- It publishes the bus addresses as the read-only module parameters
  `/sys/module/kodma/parameters/phys` and `phys1`. kbridge passes them to the PRUs' control blocks.
- It offers `/dev/kodma`, which kbridge maps (8 MB, both rings) and reads directly.
- Its only call is `ioctl(KODMA_INVAL, {offset, length})`, which runs `dma_sync_single_for_cpu` on exactly that
  range. kbridge makes it for each range before reading it.
- There is no write path: the ARM never writes the rings.

**Cached, not uncached, DDR.** The obvious way to share a DMA buffer is to map it uncached (`dma_alloc_coherent`), and
the first versions did. It has two problems on the Cortex-A8:

- **NEON loads hang the ARM.** NEON loads from Normal non-cacheable memory freeze the Cortex-A8 outright: the ARM
  stops dead with no oops, no log and no watchdog message, while the PRUs keep running. Before this was understood,
  the freezes were blamed on the PRUs' SPI and GPIO handling.
- **Plain loads are too slow.** 32-bit uncached loads are safe but cost about half the CPU at 77 Mbit/s.

`kodma` therefore allocates each ring as ordinary cacheable memory (physically contiguous, DMA-mapped once), and
kbridge maps it cached. Before reading a range the PRU has written, kbridge invalidates exactly those cache lines
(`ioctl(KODMA_INVAL)`, `dma_sync_single_for_cpu`). The ARM never writes the rings, so no line is ever dirty. Cached
loads are fast, and NEON is safe on them. If the 4 MB allocations fail when the module loads, it falls back to the
uncached buffer. kbridge then reads it with plain 32-bit loads only, never NEON.

A kernel module must match the running kernel exactly, so releases carry kodma's source, not a binary.
`tools/install.sh` builds it on the Beagle against the installed kernel headers, installs it as
`/lib/modules/<kernel>/extra/kodma.ko` and loads it at boot through `/etc/modules-load.d/kodma.conf`. After a
kernel update, run the installer again; building it by hand is described under [The kernel module](../README.md#the-kernel-module)
in Building. kbridge uses the rings when `ddr = on` (the default) and stops with a clear message if the module is
missing.

## The FlyDog SDR

The FlyDog SDR is a KiwiSDR clone on a Raspberry Pi. It has the same FPGA (XC7A35T, FTG256; no speed grade is marked,
so the build assumes −1), the same pin map for SPI, the eCPU, GPS and control, and the same MAX2769B GPS front end.
kiwi-offload runs on it with the same kbridge, kweb and release, and an image built from the same gateware source
(`make_proj.tcl --flydog`, `tools/vivado_build.sh gateware flydog <name>`). Support is experimental: it was developed
on one board, a Pi 3B with Raspberry Pi OS 11 (32-bit).

| | KiwiSDR | FlyDog SDR |
|---|---|---|
| ADC | LTC2248, 14 bit, 66.6666 MHz, 5-clock pipeline | LTC2208, 16 bit, 125 MHz (rated 130), 7-clock pipeline |
| Coverage | 0–33.3 MHz (the front end is low-passed at 30) | 0–62.5 MHz: 6 m is in reach (a slice at 50.15 MHz was received on the test board) |
| Host | BeagleBone: one Cortex-A8 core, two PRUs | Raspberry Pi (tested: Pi 3B, four Cortex-A53 cores at 1.2 GHz), no PRUs |
| Link to the host | SPI at 48 MHz and three PRU lanes | SPI alone, at 66.7 MHz |
| Ethernet | 100 Mbit/s | 100 Mbit/s over USB (Pi 3B); 1 Gbit/s on a Pi 4 |
| Cape EEPROM | model and serial number | none |
| RF attenuator | PE4312 on the KiwiSDR 2 | none (31.5 dB over the control port changed nothing at the ADC) |

**Wiring to the Pi** (measured on the board):

| Signal | FPGA pin | Pi (BCM GPIO) |
|---|---|---|
| SPI SCLK, MOSI, MISO | as on the KiwiSDR | SPI0: 11, 10, 9 |
| CS0, CS1 | as on the KiwiSDR | CE0 = 8 (`spidev0.0`: the eCPU), CE1 = 7 (`spidev0.1`: the stream FIFO) |
| PROG_B, INIT_B | | 5, 6 |
| CMD_READY | M16 | 13 |
| SND_INTR (FlyDog's own design) | K15 | 26. In kiwi-offload's KiwiSDR image K15 is lane 2 (P9_24); the FlyDog image, without lanes, holds it low. R15 and R16 (the KiwiSDR's SND_INTR and WF_INTR) are left undriven: they are inputs in FlyDog's design and their routing on the board is unknown |
| EWP | H1 | 23: the GPS 1 PPS in the FlyDog image (it drives no EEPROM write-protect: there is no EEPROM) |
| P9_26 (the KiwiSDR's 1 PPS) | K16 | none found |
| P8 lane pins | N1, N2, R1, R2 | unknown (FPGA inputs in FlyDog's design); left as inputs |

kbridge drives these through `/dev/gpiomem` (no `/dev/mem` on a Pi). CE1 is the SPI driver's own chip select there,
where the Beagle drives CS1 as a GPIO; kbridge takes CE1 over as a GPIO only for the eCPU boot, which needs both chip
selects low, and gives it back.

**The ADC's pins.** The LTC2208 has two more bits at the bottom: the FlyDog's `ADC_DATA[n + 2]` is on the KiwiSDR's
`ADC_DATA[n]` ball (E16 … A12 carry bits 15 to 2), and A10 and B11 carry bits 0 and 1. The constraints file,
`gateware/KiwiSDR_flydog.xdc`, is generated from `KiwiSDR.xdc` by `gateware/flydog_xdc.py` on every FlyDog build, so
the two cannot drift: it renumbers the ADC pins and adds the two new ones, sets the ADC clock to 8 ns with FlyDog's
input delays (1.3 / 4.0 ns), the SPI clock to 15 ns (66.7 MHz) with MOSI delays for the Pi (4 / 8 ns), and drops the
lanes' constraints. Every line it changes is asserted, so a change to `KiwiSDR.xdc` it doesn't know stops the build.
Its pins were checked against FlyDog's own constraints.

**What the FlyDog image changes** (`ifdef FLYDOG` in `kiwi.v`, and `receiver_stream`'s `WIDE = 1`, `MON = 0`):

- **A 16-bit ADC port.** The raw snapshots carry the samples as they are (the KiwiSDR's 14 bits are sign-extended to
  16), and the overload counter's level is 0x8000, the ADC's width.
- **No PRU lanes.** `LANE_TX`, its 200 MHz MMCM and its FIFO are left out; the lanes FIFO reads as empty, nothing is
  routed to it, and the P8 pins stay FPGA inputs.
- **An 8K-word SPI FIFO** (`STREAM_AW = 13`), in the lanes FIFO's block RAM: 4.8 ms at 54 Mbit/s, the slack the Pi's
  reader needs ([its pacing](software.md#the-stream-on-a-flydog-kbridges-spi-reader)). The packer's "a quarter full"
  rule for the snapshots scales with it (2048 words).
- **Wider decimation.** At 125 MHz the same width needs about twice the R (a 52 kHz slice is R 961, 104 kHz R 480), so
  DDCs 0–3 take R up to 1023 (`LOG2_MAXR = 10`) and the others up to 511 (9). R bit 9 is cfg bit 24 and bit 0 of
  the marker's spare byte ([above](#1-the-fpga)); decimation counters are 10 bits wide in both images. The pruned
  CICs paid for it: it would not have fitted otherwise.
- **No XADC monitor.** It was diagnostics only, and at 125 MHz its converter clock (`adc_clk` / 4 = 31.25 MHz) would
  exceed the XADC's 26 MHz. The SYNC groups' monitor tag is 0, which kbridge reads as "no monitor data".
- **The 1 PPS on EWP** (H1), to the Pi's GPIO 23, where the Pi's `pps-gpio` overlay makes it `/dev/pps0`. The pulse
  is 6 666 667 ticks long, as on the KiwiSDR: 53 ms at 125 MHz instead of 100 (pps-gpio uses the rising edge).
- **The sample-time constant** is the same C(R) = 11.5 − 32.5·R, counted in 125 MHz ticks (checked in simulation up
  to R = 961), less the LTC2208's 7-clock pipeline and the 2 input registers: 9 clocks instead of the KiwiSDR's 7.

**On the test board** (2026-12-01): the raw snapshots show a real 16-bit spectrum, broadcast and amateur signals
with peaks to ±15 000, the floor about −78 dBFS per 7.6 kHz bin below 30 MHz and −87 dBFS from 30 to 62 MHz. The ADC
overload counter shows real, occasional clipping (snapshot peaks to 28 518 of 32 767); kiwi-offload flags any clipped
sample, as on the KiwiSDR, where FlyDog's own software flags only 1024 or more per window. Before GPS correction the
DDCs' peaks sat about 19 ppm low, the board's 125 MHz oscillator. GPS tracked satellites but had not reached a fix
during the tests, so the clock correction and the 1 PPS are not yet proven on a FlyDog.

## The Web-888

The Web-888 is not a KiwiSDR clone: a Zynq XC7Z010 holds the FPGA and two Cortex-A9 cores (667 MHz) in one chip, so there
is no SPI, PRU or eCPU. The same kbridge and kweb run on it. It has been tested on one unit
([what works, and how to install it](../README.md#web-888)).

| | KiwiSDR | Web-888 |
|---|---|---|
| ADC | 14 bit, 66.6666 MHz | LTC2208, 16 bit, 122.88 MHz (`mode = slices`) or 129.6 MHz (`mode = wideband`) |
| Coverage | 0–33.3 MHz | 0–61.44 or 0–64.8 MHz on the HF connector |
| Receivers | 14, to 1.48 MHz wide | 14 (`mode = slices`) or 8 beside the whole-band stream, to 2.73 MHz wide |
| Slice rate for R | 66.6666 MHz / 2R | 122.88 MHz / 2R: 3.41 MS/s (R 18) to 120 kS/s (R 511), or 60 kS/s (R 1023) on receivers 0–3; 5.5 % more at 129.6 MHz |
| FPGA to ARM | SPI and three PRU lanes | the memory bus: two rings in DDR (`bridge/w8ring`) |
| Ethernet | 100 Mbit/s | 1 Gbit/s |
| GPS | a front end, correlated in the FPGA | a receiver module: NMEA on a serial port, and a pulse each second |
| Attenuator | PE4312 on the KiwiSDR 2 | PE4312, 0–31.5 dB (`rf_attn`): 20 dB measured as 19 on strong bands |
| ADC gain, dither, antenna lines, LED | – | bits of the FPGA's control register (`w8_top.v`, 0x00), set by `bridge/kw888_front.c` |

**The data path.** The FPGA (`gateware/web888/rtl/w8_top.v`) writes finished network datagrams into one ring, and kbridge
hands them to the kernel by reference, without copying (`bridge/kw888.c`). The web SDR's receivers and the snapshots go
through a second, smaller ring that kbridge reads as it reads the others. That is what lets these two cores fill a
gigabit link. The receivers are filtered by two or three banks instead of one shared FIR, so three of the widest
fit on each bank.

**The input switch.** MIO 10 connects the ADC to the HF connector (low) or to VHF (high), and it powers up high. kbridge sets it to
HF each time it loads the FPGA.

**The whole band.** A half-band filter takes the ADC's 129.6 MS/s to 64.8 MS/s, the lower or the upper half, and
`w8_hlw1.v` packs it in the Hermes-Lite 2 gateware's `HLW1` blocks: 816 samples of 14 bits and an exponent. The
filter needs a transition band, so the lower half is flat to 31.3 MHz and the upper from 33.5. The rate is an RX888's, so FFT plans made for one fit. That
clock is only for this image: the 14-receiver one, which fills the FPGA, is built for 122.88 MHz. No image holds this stream and
14 receivers at once.

Web listeners cost this stream a little. Sending it takes 84 % of one of the two cores and about 97 % of the gigabit
link, so the sender can hardly catch up once it is held up; when it falls 35 ms behind (its 4 MB ring) it skips to the
newest and that piece is lost. Alone it lost nothing in most 15 to 20 s runs (0.07 % in one); with four web listeners between 0 and 1.2 % in
12 to 20 s, mostly such 35 ms pieces. The cause is the memory, not the CPU time: a busy loop beside the stream lost
0.01 %, a program writing memory all the time 64 % (2026-12-31). For an unbroken whole band, keep web listeners off it.

**The automatic attenuator** (`rf_attn = auto`) works from the FPGA's ADC peak meter, read 60 times a second, and its count of
clipped samples, which misses none. The rules are in `bridge/kattn.h`, and `make kattn_test` runs them against simulated bands:
none of the static crashes it is given moves it, and a neighbour's transmitter that comes on for 20 seconds in every 2 minutes
costs 15 changes in an hour. On the board only the way down has been tested (20 dB to 0 after 30 s of a quiet band); it hasn't
yet met a real signal strong enough to clip. Measured with a real antenna: 10 dB of attenuation lowered the ADC's peaks by 9.3 dB, and
`adc_pga` raised them by 3 to 4 dB.

### Its clocks and EXT CLK

An Si5351A makes every clock from a 24.576 MHz oscillator, or from the EXT CLK connector. kbridge sets it up from any
state, a cold start included, when it loads the FPGA, and leaves it alone if it is already right
(`bridge/kw888_clk.c`).

- **The ADC clock** is PLL A, 30 × 24.576 = 737.28 MHz, divided by 6. Both are whole numbers, for the least jitter.
- **EXT CLK in** (`ext_clock`, `ext_clock_hz`) switches the chip's reference: 10 MHz, or 10–40 MHz. It is a reference, not the ADC
  clock itself as on a KiwiSDR. The lock must hold for 0.3 s to count, because a weak signal locks for moments. Tested with a
  generator at 10 MHz: a steady lock from 0.7 V peak to peak (set for a high-impedance load) to 2.5 V, none at 0.6 V; and with
  the generator moved by 1 ppm, GPS saw the ADC clock move by 1.01 ppm. While running, kbridge checks the lock every
  second and moves to the on-board oscillator if it is lost, without stopping the ADC clock: part of a second of data is
  lost, and GPS has measured the clock again after about 8 s.
- **EXT CLK out** (`clock_out`) is PLL B divided by an even number from 8 up. PLL B runs at 600–900 MHz, which gives 0.5
  to 112 MHz. kbridge looks for a divider that makes PLL B a whole multiple of 24.576 MHz, an even one if there is one:

  | Output (MHz) | Divider | PLL B |
  |---|---|---|
  | 24.576 | 26 | 26 × 24.576 |
  | 19.2 | 32 | 25 × 24.576 |
  | 30.72 | 24 | 30 × 24.576 |
  | 76.8 | 8 | 25 × 24.576 |
  | 10 | 60 | 24.414… × 24.576: a fraction |

  A fraction adds jitter. By calculation the setting itself is within 0.0001 Hz, so the oscillator or GPS decides the accuracy.
- **GPS correction** (`clock_out_gps`) changes only PLL B's fraction, by the ADC clock's measured error, so the ADC clock isn't
  touched. It turns a whole ratio into a fraction, which is why `auto` leaves those frequencies uncorrected.

Measured on the test unit with a 1 GS/s oscilloscope:

- **Level, high-impedance input:** about 0.25 V peak to peak with no DC, ringing with the echoes of an unterminated cable.
- **Level into 50 Ω:** each edge is a step of about 0.2 V that dies away with a time constant of about 9 ns, which fits a
  series capacitor of roughly 100 pF on the board (inferred from the waveform, not from a circuit diagram).

  | MHz | 1 | 10 | 24.576 | 27 | 61.44 | 100 |
  |---|---|---|---|---|---|---|
  | at that frequency, into 50 Ω | −32 dBm | −13 dBm | −8 dBm | −8 dBm | −5 dBm | −8 dBm |

- **Jitter** (rms over 14 µs, into 50 Ω, the oscilloscope's own included): 29 ps at 61.44 MHz (a whole ratio) against 45 ps at
  61.5 MHz (a fraction), the same twice; 36 ps at 76.8 MHz against 40 ps at 76.9 MHz.
- **GPS correction:** kbridge applied −0.246 ppm at 10 MHz and the oscilloscope saw −0.18 ± 0.03, against its own drifting clock. A
  run without the correction showed no step. A better check needs a 10 MHz reference.

### Its GPS and time

kbridge reads the GPS module itself (`gps_port`, default `/dev/ttyPS1`; gpsd must not hold it), and the FPGA notes the ADC
tick of each pulse. A straight line through the last 64 pulses gives the ADC clock's true rate and the UTC of every
tick; on the test unit the pulses lay within 5 ns rms of it. A pulse far off the line is left out, and the map holds
for 120 s without pulses. The module's time sentence says which second a pulse was. It can be a second old, never early, so
kbridge only ever moves its second forward (but for the hour in which a leap second can fall). chrony gets the time through shared memory, as on the other boards
(`bridge/kw888_gps.c`).

Left as it starts, the module sends more than its 9600-baud line carries when many satellites are in view. Its sentences then queue up
(5 seconds late, measured), and a port opened in the middle of that finds no sentence at all. So kbridge asks it for less (`$PCAS03`: GGA,
GSA and RMC each second, the satellites every 3), again whenever the line has had no pause for 10 seconds, and takes the time only from a
sentence that comes after a pause. The module doesn't keep the setting.

### Its SD card

`card/web888/build.sh` makes the card's image from four parts:

| Part | What |
|---|---|
| Boot loader | Debian's U-Boot 2023.01. Its first stage sets up the clocks, pins and memory (`ps7_init_gpl.c`) |
| Kernel | mainline Linux 6.6, for the Zynq only, with `zynq-web888.dts` |
| System | Debian 12 (armhf), from Debian's own packages |
| kiwi-offload | a release tarball in `/opt/kiwi-offload`, which the first start installs |

- **Loading the FPGA:** Linux 6.6 has no `/dev/xdevcfg`, so kbridge writes the `.bit` file to `/dev/w8ring`, and the
  module (`bridge/w8ring`) passes it to the kernel's FPGA manager: about 0.1 s. Where `/dev/xdevcfg` exists, kbridge uses that.
- **MIO 48 resets both the USB and the Ethernet chip.** Given to the USB driver as its reset line, it holds Ethernet in
  reset until USB starts, so the device tree holds it high instead. That also keeps the GPIO block's clock on, which
  Linux otherwise stops, and kbridge reads the clock chip's state through that block.
- **MAC address:** U-Boot reads it from the EEPROM and hands it to Linux.
- **No DHCP server:** systemd-networkd takes 169.254.88.88 (`IPv4LLStartAddress`), after checking by ARP that nobody has it, else another
  169.254 address, and drops it when a lease comes. A Hermes-Lite 2 does the same with 169.254 and the last two bytes of its MAC.
- **CPU frequency scaling is off:** the kernel's driver stops the board when it finds a speed that isn't in its table.
- **The first start** (`files/firstboot.sh`) writes its progress to `first-start.txt` on the small partition, readable on
  any PC. `started.txt` there means that the boot loader ran.

`build.sh pack` refuses an image that holds SSH keys, a machine ID or the build machine's network settings.
