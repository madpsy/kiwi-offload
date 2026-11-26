# How it works: the software

[README](../README.md) · [the FPGA and the Beagle](hardware.md) · [the software](software.md) · [example configurations](examples.md)

kbridge, the full-band spectrum, GPS and time, kweb, the network, the HPSDR bridge, NEON and the bottlenecks. The
FPGA and the data path into the Beagle are in [part one](hardware.md). The same programs run on a FlyDog SDR's
Raspberry Pi; where it differs, it says so (the board itself: [The FlyDog SDR](hardware.md#the-flydog-sdr)).

## 4. The ARM: kbridge

```mermaid
%%{init: {"theme": "base", "themeVariables": {"fontSize": "16px", "lineColor": "#8a9bb8", "edgeLabelBackground": "#ffffff", "clusterBkg": "#f5f7fb", "clusterBorder": "#9aa8c2", "titleColor": "#1b2433"}}}%%
flowchart TB
    classDef fpga fill:#dbe8ff,stroke:#2f5fb3,color:#0d1f40
    classDef pru fill:#dcf3e4,stroke:#2e8b57,color:#0f2e1c
    classDef arm fill:#efe5ff,stroke:#7c4dcc,color:#2a1452
    classDef ext fill:#ffffff,stroke:#6b7a90,color:#1b2433
    RINGS[("DDR rings")]:::pru --> DR["Drain loop"]:::arm
    DR -- "raw snapshots (SPI)" --> WF["Full-band FFT"]:::arm
    DR -- "DDC snapshots (SPI)" --> SS["DDC snapshots:<br/>scheduler, FFT"]:::arm
    SS --> SHM
    DR -- "host groups, packed;<br/>lanes records, raw" --> UDP["UDP sender"]:::arm
    DR -- "web slices and the host<br/>slices kweb listens to" --> DEC["Decoder"]:::arm
    WF --> UDP
    WF --> SHM[("Shared memory")]:::arm
    DEC --> SHM
    SHM -- "kweb requests:<br/>DDCs, attenuator" --> AL["DDC allocator"]:::arm
    SHM -- "kweb's zoomed views" --> SS
    HC(["Host control, TCP"]):::ext --> AL
    AL -- "eCPU commands, via PRU1" --> FPGA(["FPGA"]):::fpga
    SS -- "eCPU: retune, go (ch 16)" --> FPGA
    AL -- "replies, host slice list" --> SHM
    AL -- "host replies" --> UDP
    UDP --> NET(["Ethernet"]):::ext
```

kbridge loads the bitstream and the eCPU code, then runs the stream. Its drain loop sorts the groups:

- **Snapshot chunks** (on SPI) go to a low-priority thread that computes the full-band waterfall: a 16 384-point real
  FFT (pffft, NEON), an average, and 8192 bins in 0.5 dB steps. They are removed from the stream rather than forwarded
  (a host can ask for the raw chunks as well).
- **DDC snapshot chunks** (v25, on SPI) are removed too and assembled into frames for the zoomable waterfall. Their
  scheduler runs in the drain loop: it retunes a spare DDC of 10–13 to each user's view in turn and turns each frame
  into a row for kweb ([The zoomable waterfall](#the-zoomable-waterfall-ddc-snapshots)).
- **Groups of host slices** stay packed and go to the processing host in UDP datagrams (`'KOD1'`): SPI data as
  word frames (`'KOW2'`), lanes records raw (`'KOL2'`). kbridge's replies to the host (`'KOS1'`) travel in the same
  stream, and so do the time frames (`'KOT1'`, only for a host that asks: [Sample timing](#6-gps-the-adc-clock-and-time)). TCP on
  the same port (9073) carries control; a host can also take the data over TCP instead, but the HPSDR bridge uses UDP.
- **Groups of kweb's slices**, and of host slices kweb listens to, are decoded to int16 I/Q into shared-memory taps.
  (The host slices' groups are copied: they still go to the host.) Each tap has segments saying which DDC, epoch,
  rate, bit depth and centre frequency apply from which sample, and whether a gap came before; its timing anchors are
  kept beside them.

The shared memory (`/kiwi-offload-kweb`, layout in `bridge/kshm.h`) holds the I/Q taps, the waterfall rows (ring B
for the full band, ring E for the DDC snapshots), kweb's requests (ring C, also its zoomed views), kbridge's replies
(ring D), the list of the host's slices, the GPS status and the time map.
One allocator serves requests from the host (TCP) and from kweb, with the checks described under
[Flexible bandwidth and bit depth](hardware.md#1-the-fpga), and answers on ring D, for example "link full: …". Host slices take
precedence: kweb's DDCs are taken back ("preempted") when the host needs them. kbridge's GPS I/O thread tracks
satellites through eCPU commands and solves time and position; its acquisition thread only runs FFTs. Arming the
1 PPS and retuning the DDCs to the measured ADC clock happen in the drain loop's housekeeping (`gps_tick`).

### The board: KiwiSDR or FlyDog

One kbridge binary (static ARMv7) runs on both boards. Before it touches any hardware, `plat_init` reads
`/proc/device-tree/model`: a Raspberry Pi is taken as a FlyDog SDR, anything else as a KiwiSDR's BeagleBone (an
unknown board too, so the Beagle's paths are exactly what they were). `[kbridge] board = auto | beaglebone | rpi`
(`KB_BOARD`) overrides it. (A third board, the Web-888, is found by its Zynq in `/proc/device-tree/compatible`, or named with
`board = web888`: [The Web-888](hardware.md#the-web-888).) Everything else (the protocol, the allocator, the DSP, GPS, the shared memory) is the same
code; what differs is one table, `struct plat` in `bridge/kbridge.c`:

| | KiwiSDR (BeagleBone) | FlyDog SDR (Raspberry Pi) |
|---|---|---|
| ADC clock, nominal (`[kbridge] adc_hz`) | 66.6666 MHz | 125 MHz |
| ADC bits, pipeline + input registers | 14, 5 + 2 clocks | 16, 7 + 2 clocks |
| Highest `ext_clock_hz` | 80 MHz | 130 MHz |
| SPI words, clock (`spi_hz`) | 32-bit words, 48 MHz | 8-bit words (each 32-bit word byte-swapped, NEON `vrev32q_u8`), 66.7 MHz in SPI mode 1 (the FPGA load and eCPU boot at 50) |
| The stream | PRUs into kodma's DDR rings | kbridge's own reader thread ([below](#the-stream-on-a-flydog-kbridges-spi-reader)) |
| eCPU commands while streaming | through PRU1's mailbox | straight to `spidev0.0` |
| SPI FIFO (`fifo_words`) | 4096 words | 8192 |
| Largest R, DDCs 0–3 / the rest | 511 / 256 | 1023 / 511 |
| SPI budget (`spi_max`) | 39 Mbit/s | 52 Mbit/s (45 with a 4K-word FIFO or 4096-byte spidev transfers) |
| GPIO | sysfs and the GPIO banks through `/dev/mem` | `/dev/gpiomem` (BCM 5, 6, 7, 13) |
| EEPROM, attenuator, status LEDs | read, driven, driven | none; the Pi's two LEDs are left to Linux |
| Default FPGA image | `kiwi-offload.bit` | `kiwi-offload-flydog.bit` |
| DDCs (from the image, below) | 14 (v27; 13 with an older image) | 13 |

Every `/dev/mem` mapping (the GPIO banks, McSPI, the PRUs) is behind a Beagle check, and on a Pi the PRU-only switches
(`ddr`, `lanes`, `pru`) are ignored with a note in the log; a `:L` slice goes on SPI. The info JSON
([What kbridge is](#6-gps-the-adc-clock-and-time)) gains `board`, `adc_bits`, `cores`, `narrow_max_r` and `max_r`, and
the shared memory (version 18) a `board` block, written once when kbridge opens it: the board, the ADC's bits, the R
limits and how many DDCs take the larger one, the FIFO's size, the nominal ADC clock (`ext_clock_hz` with
`ext_clock = on`), the DDC count and, for a Web-888, its mode. kweb takes its frequency axis, its R limits and the DDC count from there
([section 7](#the-board-in-kweb)).

**The DDC count comes from the FPGA image.** From v27 the stream gateware puts its DDC count in bits 9:4 of the
eCPU's status word (`CmdGetStatus`, `kiwi.v`), which stock builds and the stream build kept at 0. kbridge reads it
when the stream starts, next to the `fpga_id` check, and logs it: `FPGA: 14 DDCs; DDC snapshots on DDCs 10..13
(channel 16)`. An image from before v27 reads 0 there and counts as 13 (`FPGA: 13 DDCs (an image from before v27: it
does not report its count)`). The count sets the allocator's range, the DDCs the DDC snapshots may borrow (the
image's last four) and the snapshot command's channel (16 with 14 DDCs, where channel 13 is a DDC's own; 13
otherwise). `[kbridge] nddc` is now only an override that lowers it (`auto`, the default, uses them all); the
installer comments out the `nddc = 13` that every earlier example configuration carried. The count goes to the info
JSON (`ddcs`), so the HPSDR bridge, kradio and krec follow it, and to the shared memory for kweb.

### The stream on a FlyDog: kbridge's SPI reader

A Raspberry Pi has no PRUs, so a thread of kbridge's own, `kb-spi-read`, does the SPI PRU's job. It reads the FPGA's
stream FIFO over `spidev0.1` and writes the same ring records as the PRU (a mark with the word count, the FIFO header,
the read index, the words, a trailer with the record count) into a 4 MB ring in ordinary memory, so the drain loop
is the same code on both boards. It runs on the last core, pinned there, at `SCHED_FIFO 45`, above the drain loop's 40.
The SPI controller's kernel thread (`spi0`), which runs any transfer that finds the bus busy, is raised to
`SCHED_FIFO 48` while kbridge runs and put back when it stops; `realtime = off` leaves both at normal priority.

- **What a transfer costs.** About 0.1 ms of overhead per `ioctl`, plus 0.48 µs per word at 66.7 MHz. Fewer, longer
  transfers carry more, so the stream needs spidev's buffer raised from 4096 bytes to 64 KB (`spidev.bufsiz=65536`,
  which the installer sets).
- **How much to read.** There are no probe transfers. Each read clocks about as many words as should be waiting by
  now (95 % of the estimate, at least 128): the arrival rate is measured between successive FIFO headers, and right
  after a retune kbridge's allocator gives the new rate at once. The header says how many words are real; the ones
  past them read as filler and are not consumed. A transfer carries at most 3072 words (`[kbridge] chunk_max`; 2048
  with a 4K FIFO; 1022 with spidev's 4096-byte buffer). Longer was worse: with a 4K FIFO a 2048-word cap carried
  53.7 Mbit/s cleanly where whole-FIFO transfers dropped groups, because the FIFO fills behind a long transfer.
- **When to read.** After each read the thread sleeps until about 1536 words wait (`[kbridge] chunk`; 768 with a 4K
  FIFO), at most 2 ms. That keeps the FIFO under a quarter full most of the time, which the packer needs to send the
  snapshot chunks.
- **eCPU commands** go straight to `spidev0.0` beside the reader, with no mailbox; GPS works without kodma's DDR ring.
  A long run of back-to-back commands (about 3 ms each) once filled a 4K FIFO at 52.8 Mbit/s: the reason for the 8K
  one.

Measured on the FlyDog's Pi 3B (2026-12-01, 66.7 MHz, GPS and the snapshots on): with the 8K FIFO and 64 KB
transfers, clean 10-minute runs at 53.8 and 54.8 Mbit/s (the FIFO's peak 5677 of 8192 words), and about 58–59 Mbit/s
for short runs, with the bus 99 % busy: the link is bound by the bus, not the CPU. kbridge took about 27 % of one core
at 54 Mbit/s. With the 4K FIFO: 50.8 Mbit/s clean for 10 minutes. The default budget, `spi_max = 52`, keeps a margin
under the soaks; more needs a faster SPI clock (a Pi 4) or fewer eCPU commands while streaming. The log's 5-second
statistics include the reader's transfers, their length, the longest gap, its CPU and any stall (a gap 3 ms longer
than the sleep it chose).

### The `kiwi-offload` command

`bridge/kctl.c` is a static program of its own. It maps kbridge's shared memory read-only, and takes the rest from kbridge's log (the GPS
antenna's state, a Web-888's network counters) and `/proc` (the browsers are the TCP connections to kweb's port), so it runs as any user
who can read the settings file and costs the stream nothing. `judge()` makes the verdict from those facts alone: `make kctl_test` checks
it against made-up faults. A mode change writes `mode` in `[kbridge]` and restarts kbridge. It can't ask kbridge over shared memory as
the admin page does, because that ring has one producer, kweb.

## 5. The full-band spectrum

The full 0–33.3 MHz waterfall comes from the same two links as everything else. The ADC's raw stream (14 bits at
66.67 MS/s, about 933 Mbit/s) could never leave the board, so the FPGA sends short raw snapshots instead, at the
lowest priority, and the ARM does the FFT. This works with the snapshots on SPI, the default; kbridge takes them
out of the SPI stream only. (The figures here are the KiwiSDR's. On a FlyDog the same 16 384 samples are 16-bit and
131 µs of signal at 125 MHz, and the row is 8192 bins of 7.63 kHz from 0 to 62.5 MHz, scaled to the 16-bit full
scale.)

```mermaid
%%{init: {"theme": "base", "themeVariables": {"fontSize": "16px", "lineColor": "#8a9bb8", "edgeLabelBackground": "#ffffff", "clusterBkg": "#f5f7fb", "clusterBorder": "#9aa8c2", "titleColor": "#1b2433"}}}%%
flowchart TB
    classDef fpga fill:#dbe8ff,stroke:#2f5fb3,color:#0d1f40
    classDef pru fill:#dcf3e4,stroke:#2e8b57,color:#0f2e1c
    classDef arm fill:#efe5ff,stroke:#7c4dcc,color:#2a1452
    classDef ext fill:#ffffff,stroke:#6b7a90,color:#1b2433
    ANT(["Antenna"]):::ext --> ATT["Step attenuator<br/>PE4312"]:::ext
    ATT --> ADC(["ADC, 66.67 MS/s"]):::ext
    subgraph FPGA["FPGA, WB_PACK"]
        CAP["Every 100 ms: capture<br/>16 384 raw samples"]:::fpga --> BUF["Snapshot buffer<br/>block RAM"]:::fpga
        BUF -- "547 chunks, lowest priority" --> SF["SPI FIFO"]:::fpga
    end
    ADC --> CAP
    SF -- "≈2.8 Mbit/s, in the stream" --> DR
    subgraph KB["kbridge"]
        DR["Drain loop: takes the chunks<br/>out of the stream"]:::arm --> FFT["16 384-point real FFT<br/>Blackman, NEON"]:::arm
        FFT --> AVG["Power, average<br/>8192 bins, 0.5 dB codes"]:::arm
    end
    AVG -- "ring B" --> KW["kweb: per-client rows<br/>zoom, deltas"]:::arm
    AVG -- "'KWF1' rows by UDP" --> PC(["Host client"]):::ext
    KW -- "WebSocket" --> BR(["Browsers"]):::ext
```

- **Capture.** Every 100 ms (`snapshots = 100`), `WB_PACK` captures 16 384 consecutive raw ADC samples at the full
  rate (about 246 µs of signal) into a block-RAM buffer, two 16-bit samples per word.
- **Trickle.** It sends them as 547 chunk groups (tag 15, type 1, up to 30 samples each), only when no data group,
  marker or SYNC is waiting and its FIFO is at most a quarter full (1024 words), so the DDCs always keep three
  quarters of it. A snapshot is 280 kbit, so 10 a second cost about 2.8 Mbit/s of
  SPI: 7 % of that link, for a view of the whole HF spectrum.
- **Out of the stream.** kbridge's drain loop finds the chunks by content and removes them from each record in
  place. It then lowers the record's FIFO index by the words it removed, so the host still sees an unbroken word
  stream with the group phase unchanged.
- **The FFT.** A complete snapshot goes to a low-priority thread (`kb-waterfall`, below the drain loop and the UDP
  sender). It removes DC, applies a Blackman window and runs a 16 384-point real FFT (pffft, NEON). The result is
  8192 bins of 4.07 kHz from 0 to 33.3 MHz. Power is averaged from row to row (an exponential average, α = 0.35) and
  coded as `round((dBFS + 140) × 2)`, 0.5 dB per step. If the thread is still busy when the next snapshot completes,
  that snapshot is dropped and the next row says so.
- **Out to the users.** Each row goes into ring B for kweb. kweb reduces it to each browser's pixel width (the
  maximum of the bins under each pixel) and sends full rows or deltas. For the host, rows go out as `'KWF1'` frames
  in the UDP stream: a full row (8192 bytes) at the start, after at most 50 deltas, on request, and whenever a delta
  would be no smaller; otherwise a delta. A delta is a 1-bit-per-bin mask plus one byte for each bin that changed by 3 dB or more, and names the row it
  applies to, so a client that lost a row asks for a full one and never shows a wrong row.

A snapshot is about 246 µs of signal every 100 ms, so the waterfall samples the band rather than watching it
continuously. A short burst between snapshots can be missed. The narrow waterfalls and the audio come from the
DDCs and see everything.

### The zoomable waterfall: DDC snapshots

The full-band rows have 4.07 kHz bins. kweb's zoomable waterfall (`[kweb] zoom_waterfall`, [section 7](#the-waterfall-on-the-page))
needs finer detail wherever a user zooms in. Inside a running receiver it uses that receiver's own samples. Everywhere
else the detail comes from **DDC snapshots** (stream gateware v25): the last four DDCs, 10–13 (9–12 on a FlyDog or
with an older 13-DDC image), are dual-purpose. A
listener or the host can have any of them as an ordinary receiver, and while one is not streaming, kbridge borrows it
to capture single frames, retuned to each user's view in turn.

```mermaid
%%{init: {"theme": "base", "themeVariables": {"fontSize": "16px", "lineColor": "#8a9bb8", "edgeLabelBackground": "#ffffff", "clusterBkg": "#f5f7fb", "clusterBorder": "#9aa8c2", "titleColor": "#1b2433"}}}%%
flowchart TB
    classDef fpga fill:#dbe8ff,stroke:#2f5fb3,color:#0d1f40
    classDef arm fill:#efe5ff,stroke:#7c4dcc,color:#2a1452
    classDef ext fill:#ffffff,stroke:#6b7a90,color:#1b2433
    KW["kweb: each zoomed view no<br/>running receiver covers"]:::arm -- "ring C: centre, span,<br/>frames/s (op 8)" --> SCH["kbridge: view scheduler<br/>(drain loop)"]:::arm
    SCH -- "eCPU: NCO, cfg with enable off,<br/>ch 16 go" --> DDC["A free DDC of 10–13<br/>+ second CIC stage"]:::fpga
    DDC -- "2048 complex samples" --> BUF["Snapshot buffer<br/>WB_PACK"]:::fpga
    BUF -- "137 chunks, lowest priority:<br/>70 kbit on SPI" --> DR["Drain loop: takes them<br/>out of the stream"]:::arm
    DR --> FFT["2048-point FFT, Blackman<br/>inner 1024 bins, droop corrected"]:::arm
    FFT -- "ring E: one row per frame" --> KW2["kweb: into every view<br/>the row covers"]:::arm
    KW2 -- "WebSocket" --> BR(["Browsers"]):::ext
```

- **The views.** kweb sends kbridge every zoomed view that is finer than 2 kHz per pixel, 4.1 kHz to 1.96 MHz wide,
  and not covered entirely by a running receiver: its centre, its span and the frames per second it wants (op 8 on
  ring C). It repeats the request every 5 s; kbridge forgets a view after 15 s without one. Up to 64 views.
- **The frame.** (66.67 MHz in this list is the KiwiSDR's ADC clock; on a FlyDog every formula takes 125 MHz.) Every
  frame is 2048 complex samples at R = ⌊66.67 MHz / (2 × span)⌋, from 17 to 8192 (R1 ≤ 256 on
  the DDC, the rest in the second CIC stage), so the frame's clean inner half, 1024 bins, is the view. Every user
  gets the same 1024 bins whatever their screen, so views of the same place merge. The bins are
  66.67 MHz / (2048 R) wide: 196 Hz for a 200 kHz view, 64 Hz for 65 kHz. For each frame kbridge sends the DDC's NCO
  (when the centre moved), its cfg word with enable off (when R1 changed) and the go (`CmdSetWFDecim` channel 16; 13 on a 13-DDC image).
  A frame lasts 2048 R / 66.67 MHz, about 1024 / span seconds: 1 ms for a 1 MHz view, 5 ms for 200 kHz, 16 ms for
  65 kHz, 250 ms for 4 kHz. Narrow views keep the DDC busy longest. Like the raw snapshots, a frame samples its view
  rather than watching it: a 200 kHz view at 10 frames/s sees 5 ms of every 100. Inside a running receiver, the
  rows instead sum that receiver's FFTs over up to 10 blocks each: every block on a 200 kHz window.
- **The schedule.** The next frame goes to the view that is due and was served longest ago. A nearby view shares a
  frame when it still gets bins no wider than 1.3 times its own, and a finished frame serves every other view it
  covers. Each view gets up to the rate kweb asks (`zoom_fps`, 10 by default); all views together get up to 100
  frames/s on average, with 50 ms of allowance so short frames catch up after long ones. While the slices on SPI take
  more than 33 Mbit/s of its budget, the limit is 20 frames/s.
- **The DDC.** kbridge uses the highest of DDCs 12, 11, 10 and 9 that is not streaming. A listener or the host can take
  it at any time: enabling it for a slice aborts the frame inside the FPGA at once, with no extra command, and the next
  frame goes to the next free one. With all four streaming, there is no detail, and kweb shows such views the full
  band's rows (it drops back after 2 s without a row and tries again 10 s later).
- **The link.** A frame is 137 chunks, 70.1 kbit, always on SPI, at the packer's lowest priority: 7.0 Mbit/s at 100
  frames/s. It is outside the link budget, so it can slow down but never delays a receiver's groups. It needs the raw
  snapshots on SPI as well (`snapshots = 100`, not `100:L`): kbridge takes snapshot chunks out of the SPI stream only,
  and turns the DDC snapshots off without it. A host never sees them. Without v25 gateware no frame arrives, and
  kbridge turns them off by itself.
- **The row.** kbridge removes DC, applies a Blackman window and runs a 2048-point FFT (pffft, NEON). It keeps the
  inner 1024 bins, corrects both CIC stages' droop per bin (4.6 dB at the edges), averages each view's rows
  (α = 0.5) and codes them like the full-band rows, 0.5 dB per step. It sets each view's gain (the output shift) from
  the frame's peak. The rows go to kweb on ring E.
- **The cost.** Measured with ten zoomed views at about 84 frames/s in all: 5.7 Mbit/s more on SPI (68 kbit per
  frame), and kbridge 22 % more of the CPU, about 0.26 % per frame/s. kbridge's own count is about 1.35 ms per frame
  for the commands and the FFT; the rest is the drain loop handling the extra words and waking more often while a
  frame is due. kweb adds about 0.5 % per view, composing and sending its rows.

One DDC serves every view in turn, so how often a view updates depends on how many views there are and how narrow
they are. Ten users zoomed in at once, each somewhere different (seven views of 260 kHz to 1 MHz, three of 65 kHz),
each also listening to 40 m, measured 84 frames/s in all: 8.3 rows a second each. The three 65 kHz views took about
half of the DDC's time. The DDC alone gave about 88 frames/s; the CPU guard held the rate where the CPU allowed (see
below). Views of the same place share frames, so ten users looking at the same stretch of band cost one view.

## 6. GPS, the ADC clock and time

Every sample, every GPS measurement and the 1 PPS are timed by one clock: the FPGA's 48-bit ADC tick counter
(`gps.v`), which counts at the ADC's 66.67 MHz and wraps every 49 days (a FlyDog's at 125 MHz, every 26 days). GPS
supplies the rest: how fast that clock really runs, and which UTC instant a given tick is.

```mermaid
%%{init: {"theme": "base", "themeVariables": {"fontSize": "16px", "lineColor": "#8a9bb8", "edgeLabelBackground": "#ffffff", "clusterBkg": "#f5f7fb", "clusterBorder": "#9aa8c2", "titleColor": "#1b2433"}}}%%
flowchart TB
    classDef fpga fill:#dbe8ff,stroke:#2f5fb3,color:#0d1f40
    classDef pru fill:#dcf3e4,stroke:#2e8b57,color:#0f2e1c
    classDef arm fill:#efe5ff,stroke:#7c4dcc,color:#2a1452
    classDef ext fill:#ffffff,stroke:#6b7a90,color:#1b2433
    SAT(["GPS satellites"]):::ext --> FPGA["FPGA: correlators, eCPU,<br/>ADC tick counter"]:::fpga
    FPGA -- "channel state, clock snapshots" --> KG["kbridge GPS<br/>solution every 1.5 s"]:::arm
    KG -- "measured ADC clock<br/>(retune via the mailbox)" --> DDC["DDC tuning"]:::fpga
    KG -- "tick → UTC map" --> SHM[("Shared memory")]:::arm
    SHM --> KW["kweb: sample<br/>and audio times"]:::arm
    KG -- "GPS UTC, system time" --> NTP[("NTP SHM unit 0")]:::arm
    NTP --> CHR["chrony"]:::arm
    KG -- "tick of the next second" --> PPS["PPS_GEN"]:::fpga
    PPS -- "P9_26" --> DEV["/dev/pps0<br/>pps-gpio"]:::arm
    DEV --> CHR
    CHR --> CLK["Linux clock"]:::arm
    CHR -- "NTP" --> LAN(["LAN"]):::ext
```

- **The clock snapshot.** Every 1.5 s, kbridge takes a clock snapshot (`CmdGetClocks`). The FPGA latches every
  channel's code phase together with the ADC tick. Solving the satellites' transmit times at that instant gives the
  receiver's GPS time at that tick. One satellite is enough when the antenna's position is known, which is why
  kbridge keeps one. In order of preference:
  - `gps_location` with the ground elevation and the antenna's height;
  - a survey (the mean of 300 or more of its own fixes);
  - `gps_location` at sea level;
  - a short survey or the latest fix.

  Each metre of height error moves the time by up to 3.3 ns.
- **The ADC clock** is measured from successive solutions (see below).
- **The tick → UTC map** (`kshm_time_t` in shared memory, behind a seqlock) is rewritten after every snapshot. It holds
  a tick, its UTC and the measured ADC clock rate: UTC at tick T = `map_utc + (T − map_ticks) / adc_hz`. Its
  source is the GPS solution (`src = 2`, sub-microsecond) or, while there is none, the system clock read around the
  same snapshot (`src = 1`, about 0.1 ms, as good as chrony's clock).
- **chrony, from GPS time.** Each precise GPS time is posted to the NTP shared-memory refclock, unit 0 (`refclock SHM
  0`), as a pair: GPS UTC and the system clock at the snapshot. The record is chrony's 80-byte layout with 32-bit
  seconds, matching chrony 4.0 on Debian 11 armhf. Its precision is set to about 1 ms, because the snapshot's timing
  passes through the PRU mailbox. The system clock is read on either side of the snapshot command; when that round
  trip took over 2 ms (now and then the command waits several milliseconds for the PRU) the pair is not posted, as
  the reading could be off by half of it.
- **chrony, from the 1 PPS.** While it has a precise GPS time less than 30 s old, kbridge arms `PPS_GEN` with the ADC
  tick of the next GPS second, at least 0.3 s ahead,
  as two 24-bit halves through `CmdSetGenAttn`. At that tick the FPGA raises P9_26 for 100 ms. A device-tree overlay
  (`kiwi-offload-pps.dts`, loaded at run time through configfs) makes it `/dev/pps0` with the kernel's `pps-gpio`
  driver. `kiwi-offload-pps.service` loads the overlay before chrony starts (kbridge also loads it if it is missing). It writes chrony's `refclock PPS
  /dev/pps0 lock GPS` line only if the device exists, because chronyd exits on a missing PPS device. It loads `pps-gpio`
  itself and waits up to 30 s for the device: at boot udev loaded the driver about 24 s after the overlay, past the
  old 2 s wait, and chrony ran without the PPS. If kbridge finds `/dev/pps0` but no refclock file, it re-runs the
  service and restarts chrony (`GPS PPS: /dev/pps0 present but chrony has no PPS refclock`). The GPS refclock
  numbers the pulses; the pulses' edges then hold the clock. On a FlyDog the pulse comes out on EWP, wired to the
  Pi's GPIO 23 (53 ms long at 125 MHz), and its `kiwi-offload-pps.service` loads the Pi's own overlay there
  (`dtoverlay pps-gpio gpiopin=23`) instead.
- **NTP out.** chrony serves the resulting time to the RFC 1918 networks (see below).

**Correcting the ADC clock in software.** The ADC runs from an on-board oscillator, nominally 66.6666 MHz (a
FlyDog's 125 MHz). Every
frequency a DDC tunes to and every timestamp depend on it. A real oscillator is off by a few ppm and drifts with
temperature. On the KiwiSDR this was written on, GPS measures it at 66 666 345 Hz, 3.83 ppm slow. Uncorrected, a
signal at 28 MHz would appear 107 Hz from where it is, and one at 7 MHz 27 Hz. kbridge corrects for it entirely in
software, without touching the hardware:

- **Measuring.** The ADC ticks counted between two GPS solutions, divided by the GPS time between them, give the
  clock's true frequency. kbridge rejects outliers (more than 1 ppm off; 100 ppm at first) and averages the rest
  exponentially, each new measurement weighted 1/32. On this board successive averages agree to within 0.003 ppm,
  about 0.1 Hz at 28 MHz.
- **Tuning with it.** Every DDC's 48-bit phase increment is computed from the measured frequency, not the nominal one
  (`set_rx_freq`). Once there are 4 measurements, whenever the average has drifted 0.02 ppm (0.6 Hz at 30 MHz) from
  the value in use, the drain loop retunes every DDC with it, so a signal stays where it belongs as the board warms
  up.
- **Timing with it.** The tick → UTC map above converts ticks with the measured rate too, so timestamps stay exact
  between snapshots.
- **An external reference.** With `ext_clock = on` the ADC runs from the external clock input, for example a GPSDO,
  at `ext_clock_hz`. GPS then only measures and shows its offset, unless `ext_clock_gps` is set.

The GPS front end's own TCXO is measured separately, from the satellites' carrier against their predicted Doppler.
On this board it is 822 Hz low at L1 (0.52 ppm). That narrows the satellite search; it does not affect the
receivers.

**A stratum 1 NTP server for the LAN.** chrony combines the two GPS sources in the usual way for a GPS-disciplined
server:

- the shared-memory GPS time says which second it is, to within about a millisecond;
- the 1 PPS edge says exactly when each second starts;
- `refclock PPS … lock GPS` ties the two together and prefers the PPS.

With its own reference clocks, chrony runs at stratum 1 and serves NTP to the private (RFC 1918) networks; other
networks can be added with `allow` lines in a site file. Measured on this KiwiSDR with `chronyc tracking` and
`chronyc sourcestats`:

| | value |
|---|---|
| Stratum | 1, locked to the PPS |
| System clock against GPS time | 1.6 µs fast |
| RMS offset | 2.0 µs |
| The shared-memory GPS time on its own | −0.25 ms (standard deviation 65 µs): which is why the PPS is preferred |
| Internet servers (stratum 2) seen at the same time | within about 1 ms |

A client on the LAN gets the Kiwi's time as accurately as its network path and its own NTP client allow. The Kiwi's
own clock is not the limit.

**How a sample is timestamped.** A sample's time is the moment the ADC saw the signal, not the moment the sample came
out of a filter. Every delay along the way is known and taken off.

```mermaid
%%{init: {"theme": "base", "themeVariables": {"fontSize": "16px", "lineColor": "#8a9bb8", "edgeLabelBackground": "#ffffff", "clusterBkg": "#f5f7fb", "clusterBorder": "#9aa8c2", "titleColor": "#1b2433"}}}%%
flowchart TB
    classDef fpga fill:#dbe8ff,stroke:#2f5fb3,color:#0d1f40
    classDef pru fill:#dcf3e4,stroke:#2e8b57,color:#0f2e1c
    classDef arm fill:#efe5ff,stroke:#7c4dcc,color:#2a1452
    classDef ext fill:#ffffff,stroke:#6b7a90,color:#1b2433
    MK["Marker: the reset<br/>release tick"]:::fpga --> CNT["Sample k: release tick + 2R·k<br/>(SYNC keeps k exact)"]:::arm
    CNT --> DLY["− FPGA delay:<br/>CIC + FIR + ADC pipeline"]:::arm
    DLY --> AN[("Tap anchors:<br/>ring index → tick")]:::arm
    AU["kweb: a frame's first<br/>audio sample"]:::arm --> KD["− kweb's own delays:<br/>channel filter, demodulator"]:::arm
    KD -- "input-sample index" --> AN
    AN -- "ADC tick" --> MAP["tick → UTC map"]:::arm
    MAP --> FR(["Audio frame header:<br/>UTC of its first sample"]):::ext
```

- **I/Q.** Each marker carries the 48-bit tick at which its DDC left reset. After it the DDC's samples come one every
  2R ticks exactly, so sample k after the release is at `t_release + 2R·k`. SYNC groups carry group numbers, so k
  stays exact across dropped groups. The CIC, the FIR, the ADC's pipeline and the FPGA's input registers delay the
  signal by a fixed amount for each R, and kbridge takes it off:
  `tick(k) = t_release + 2R·k + C(R) − L`, where `C(R) = 11.5 − 32.5·R` ADC clocks (gateware v26).
  - `C(R)` was measured in simulation: `gateware/stream/tb_delay.v` feeds impulses at every clock phase, and
    `gateware/stream/sim/tb_delay_fit.py` takes the centre of the symmetric response. It fits R = 18..961 with
    residuals of at most 0.003 clocks. It is made up of the CIC's 2.5 (R − 1), the FIR's centre tap at 31 R, the
    decimation phase and register latencies. v25 had 12.5 − 32.5·R: v26's mixer adds 2 clocks and its registered CIC
    reset takes 1 back ([Gateware v26](hardware.md#gateware-v26-timing-and-the-pruned-cic)). kbridge's constant
    (`KWF_DELAY_A` in `bridge/kwf.c`) matches the images it ships with.
  - L is the ADC's pipeline plus the FPGA's 2 input registers: 7 for the KiwiSDR's LTC2248 (5 + 2), 9 for the FlyDog's
    LTC2208 (7 + 2). On a FlyDog the ticks are 125 MHz clocks.

  kbridge writes the result into each tap as anchors, pairs of (ring index, tick), after every marker and every SYNC
  group.
- **I/Q to a host.** A host gets the markers and SYNC groups in its stream as they are, so it can count every
  sample's tick itself. For UTC it asks for time frames (`KOQ1` op 9, slice 255, `center_hz` −1, `width_hz` 1 on or
  0 off). kbridge answers with a `KOS1` for slice 255 ("time frames on") and then sends a 48-byte `'KOT1'` frame in the stream at once and
  every second after. It holds the tick → UTC map with its source (GPS, the system clock, or none yet), its age, the
  measured ADC clock (so a slice's true rate is `adc_hz / 2R`) and the delay above as `t_off_c0 + t_off_c1·R`:
  4.5 − 32.5·R on a KiwiSDR, 2.5 − 32.5·R on a FlyDog (5.5 − 32.5·R from a kbridge for the v25
  gateware). A kbridge without time frames refuses the request ("centre outside 0..33.3 MHz") instead of making a
  slice, and clients that don't ask never see the frame. The layout is `ko_time_msg_t` in `bridge/kbridge.c`.
- **What kbridge is.** A client can ask kbridge to describe itself, as one line of JSON:
  - kbridge's version, and the FPGA image loaded (`fpga`) with its build date and time (`fpga_build`, from the
    image's header: every release installs its image as `kiwi-offload.bit`, or `kiwi-offload-flydog.bit` on a
    FlyDog, so the date is what tells them apart).
  - The board (`board`: `beaglebone` or `rpi`), the ADC's bits, the cores, and the largest R on DDCs 0–3 and on the
    others (`narrow_max_r`, `max_r`).
  - The receiver pool (`host_ddcs`, `web_ddcs`), the DDCs and narrow DDCs, and the link budgets: `spi_max_bps`,
    `lanes_max_bps` (0 when the lanes are off, and on a FlyDog, which has none) and `total_max_bps`, the allocator's
    ceiling for everything together (84 Mbit/s with the lanes on a KiwiSDR, what the two links carry: 39 + 45;
    without them SPI's budget: 52 on a FlyDog).
  - The snapshots' rate and link, the ADC clock, and the time source and UTC.
  - GPS state (never the antenna's position, since the probe needs no login), ADC overload and the attenuator, and
    FPGA drops.
  - Who holds the host port.

  There are two ways to ask:
  - **A probe.** Send the TCP hello `KIWI-OFFLOAD-INF\n` on 9073. kbridge answers with the line and closes. Nothing is
    attached, and it is answered while a host is attached too. Another host's hello, while one is attached, is now
    closed at once instead of waiting in the listen backlog.
  - **From an attached host.** Send op 10 (slice 255, `center_hz` −1). The answer comes as a `'KOJ1'` record
    (`{magic, length}` then the JSON) on the control connection.

  **Switching a Web-888's mode.** kweb's admin page writes `mode` to the configuration, then sends op 67 (`width_hz` 1
  slices, 0 whole band) through the shared memory; a network host can't. kbridge refuses if `[kbridge] bitstream` is set
  or the image isn't installed, and kweb then puts the old value back. Otherwise kbridge stops its streams and replaces
  itself (`exec`, the same process) with `kbridge load`, then `kbridge wb2`, using the environment and CPU settings it was
  started with. No service manager is involved, and it takes 1.6 to 2.6 s.

  **A host that needs the slices image asks for it.** It sends the TCP hello `KIWI-OFFLOAD-SLC\n` on 9073 before it
  attaches. kbridge answers with one JSON line and closes: `{"kiwi_offload":1,"ok":true,"switching":true,"why":""}`.
  `ok` false means no, and `why` says it in words: another host is attached, `mode_request = off`, `bitstream` is set, or the
  image is missing or didn't load. `switching` false with `ok` true means the image is loaded already. After `switching` true,
  port 9073 is gone for about 2 s; probe until `host_ddcs` is enough, then attach.
  - The info JSON tells a host beforehand: `mode` (`wideband` or `slices`), `mode_temporary`, and `slices_ddcs`, the receivers
    a host would get on the slices image (0: not to be had by asking; missing: an older kbridge, or not a Web-888).
  - The configuration isn't written. The switch lives in the environment kbridge hands itself (`KB_MODE_TMP`), so a service
    restart, a crash or a power cut brings back the configured mode. A host that reconnects should look at `host_ddcs`
    and ask again.
  - With no host attached for 60 s, kbridge goes back by itself. Probes don't count as a host. If `mode = slices` is saved
    meanwhile, from the admin page or the `kiwi-offload` command, it stays, without a restart.
  - If the slices image doesn't load, kbridge goes back to the configured one and offers no slices (`slices_ddcs` 0) until it
    is restarted.

  **A host that vanishes** (power cut, cable pulled) is noticed by TCP keepalive on the control connection, after about 30 s.
  Until then it counts as attached.

  **Its front end** goes the same way, from the admin page only: op 6 sets the attenuator (`width_hz` in dB, or `bits` 1 for auto),
  and op 68 the rest (`bits` 1 ADC gain, 2 dither, 3 the antenna lines, with the value in `width_hz`). The info JSON's `hw` has
  `attenuator_auto`, `adc_gain_db` and `adc_peak_dbfs`.

  Keys are only ever added; `ko_info_json` in `bridge/kbridge.c` lists them. krec uses the JSON for its calculator
  (the board's nominal ADC clock, R limits, frequency range, DDCs and link budgets) and status line.
- **Counting on the right link.** When a DDC moves between SPI and the lanes, the previous configuration's last
  groups can still arrive on the old link after the new marker has arrived on the new one. kbridge (and krec) count a
  DDC's groups only on the link its current marker names. A SYNC correction is a signed 16-bit difference, so a small
  over-count is corrected back instead of reading as a 2¹⁶-group gap.
- **Audio.** kweb carries each VFO's input-sample time through its chain and subtracts each stage's exact delay:
  - the channel filter: linear phase, so (M − 1)/2 input samples, its centre tap;
  - the optional sharper second stage: its own centre tap;
  - the Catmull-Rom resampler: none, as it interpolates at the output point;
  - the demodulator: 15 samples for SAM (its 31-tap Hilbert transform), half a sample for FM plus the de-emphasis
    (12.3 samples at DC, so exact only for slow modulation), none for AM, SSB and CW.

  The time of each 20 ms frame's first audio sample becomes an input-sample index. The tap's anchors turn it into a
  tick, and the tick → UTC map into UTC. It goes into the frame header as seconds and nanoseconds, with flags for its
  source: bit 2 GPS, bit 3 the system clock through the ticks. The header also gives the age of the GPS snapshot.
  The browser's FT8/FT4/FT2/WSPR decoders cut the audio into UTC periods with these stamps, averaged over about a
  second.

### Tracking, and keeping satellites

The FPGA's correlators and the eCPU's loops track each satellite (see the hardware page); kbridge starts them, pulls
the carrier in, decodes the data and decides when a satellite is lost. kiwid's own rules dropped satellites that were
still strong: on this KiwiSDR and on a FlyDog, satellites at rssi 400-700 went with "no data for 60 s". Two causes,
seen in the eCPU's per-millisecond prompt I/Q (`gps_debug = on`):

- **The carrier never locked.** kiwid sets the carrier once, 5 s after acquisition, from the code loop's frequency
  times 1540. That loop is slow and noisy: the carrier landed 50-100 Hz off, often where the Costas loop had already
  locked, and took 10 s or more to pull back in, or never did. Prompt I then turns at the error frequency, every bit
  has a sign change inside it (hundreds of glitches a second), no bit is kept, and after 60 s the channel is dropped.
- **Weaker signals lost bits.** kiwid's eCPU code kept a bit only when all 20 ms agreed, so at rssi below about 450
  (the noise is about 150 here) a few bits a minute were lost, and a subframe with a lost bit failed parity: at
  350-400 two thirds of them, at 300-350 more than 80 %, though the code and carrier were still tracked.

What kbridge does instead:

- **Bits by integrate-and-dump (the eCPU).** Each bit is the sign of the sum of its 20 prompt I values, so a few noisy
  milliseconds no longer lose it. The bit edges come from the data's own sign changes, by a vote (the bit timing moves
  only when a place other than the current edge has won by 4; noise votes there and back, so it doesn't move it); the
  hardware page has the details. On this receiver subframes now decode at the full 10 a minute down to rssi 200-250,
  with no parity errors, where before they stopped below about 300.
- **Carrier pull-in from the I/Q.** From 0.5 s after acquisition kbridge reads the channel's prompt I/Q for 255 ms
  through the eCPU's IQ logger. The frequency they turn at, measured on the squared samples (which removes the data),
  is the carrier error itself, to about 1 Hz (`kgps_iq_beat`). It retunes the carrier NCO by that much and measures
  again, until the error is under 3 Hz: typically tracking within 1-2 s. Without the logger it falls back to kiwid's
  way.
- **Re-lock.** A tracked carrier that lets go (more than 8 glitches in 2 s) while its code is strong is measured and
  retuned the same way, at most every 5 s. If it turns out to be within 5 Hz (the glitches are noise on a weak signal)
  it is left alone for 30 s.
- **Time from the code phase.** A satellite's transmit time is its last subframe's time of week plus the bits and
  milliseconds since, plus the code phase. Those are right only while the eCPU's bit timing holds, so kbridge counts
  bits only while it has not moved since that subframe nor around the snapshot (`CmdGetGlitches` returns the moves;
  kiwid checked glitches, which lost bits, in the second around the snapshot). After
  that it carries the transmit time forward by the ADC ticks at the satellite's Doppler and snaps it to the measured
  code phase (`kgps_code_time`: the prediction is good to microseconds, the code repeats every millisecond). That
  needs no bits at all, so a satellite keeps giving time while its subframes fail. Where both are available they must
  agree; when the bits disagree twice on different subframes they win.
- **Which satellites are kept.** A track that has never given a good subframe is dropped as before: after 60 s, or
  after 30 s when weak, or 90 s without bits. A track that has decoded this satellite's own data is no false track:
  it is kept while its code power stays above rssi 230, and dropped after 30 s below that, or after 10 minutes with
  no subframe at all.
- **Quick retries.** A satellite dropped while strong is searched for again at once, then every 15 s for 10 minutes,
  not after kiwid's 60-300 s back-off.
- **The search gives way to the stream.** Each search reads 3 × 4 kB of GPS samples from the eCPU, and on a KiwiSDR
  each read stops the SPI stream for about 2.5 ms while PRU1 does the transfer: the FPGA's SPI FIFO (4K words) has to
  hold the stream meanwhile. So a search starts only if the FIFO can take that at the stream's rate (with SPI's slices
  over about 33 Mbit/s it can't: "N searches put off (SPI too busy for GPS sample reads)" in the minute's GPS line),
  and each read waits until the stream has caught up from the one before. Tracking satellites already found needs no
  such reads, so it carries on. (Before 2026-12-07 a search near SPI's budget dropped the host's data: about one gap
  every 5 s across 13 slices.)
- **After a restart.** The ephemerides are saved (`gps_ephemeris`, once a minute when one changes) and loaded when
  the system clock is synchronised (each within 4 h of its reference time). A satellite's ephemeris is also kept when
  it is lost and found again. Either way the first subframe (its time of week, within 6 s) is enough for time, not
  subframes 1-3 (18-36 s).
- **Subframe search.** A preamble pattern in the data whose first word fails parity moves the search on one bit, not
  30 (which could step over the real preamble), and is not counted as a parity error.

`gps_debug = on` logs, every 10 s, each channel's glitches, bits, frames, parity errors and bit-sync moves; every 15 s one channel's
millisecond I/Q (phase, the turning frequency, the sign pattern); and every minute the GPS time against the system
clock and against itself (each time against the previous one carried forward by the ADC ticks).

## 7. The ARM: kweb

```mermaid
%%{init: {"theme": "base", "themeVariables": {"fontSize": "16px", "lineColor": "#8a9bb8", "edgeLabelBackground": "#ffffff", "clusterBkg": "#f5f7fb", "clusterBorder": "#9aa8c2", "titleColor": "#1b2433"}}}%%
flowchart TB
    classDef arm fill:#efe5ff,stroke:#7c4dcc,color:#2a1452
    classDef ext fill:#ffffff,stroke:#6b7a90,color:#1b2433
    SHM[("Shared memory")]:::arm -- "I/Q" --> FFT["FFT, 2048 points"]:::arm
    FFT --> CH["Channel per VFO"]:::arm
    CH --> DEM["Demodulator + AGC"]:::arm
    DEM --> COD["Audio codec"]:::arm
    FFT -- "a receiver's rows" --> VIEW["Each user's waterfall:<br/>full band + detail"]:::arm
    SHM -- "I/Q: captures,<br/>4096–16384 points" --> VIEW
    SHM -- "full-band rows (ring B),<br/>DDC snapshot rows (ring E)" --> VIEW
    VIEW --> ENC["Waterfall encoder:<br/>full rows, deltas"]:::arm
    COD --> NET["Network thread:<br/>one write per 40 ms"]:::arm
    ENC --> NET
    NET -- "WebSocket 8073" --> BR(["Browsers"]):::ext
```

kweb owns no hardware. It reads I/Q and waterfall rows from shared memory and asks kbridge for DDCs through ring C.
A listener can use any of these sources:

- a **fixed band window** (one shared DDC, started on demand and stopped 30 s, `linger`, after the last listener
  leaves);
- the **free-tuning window**, moved by its owner;
- **their own receiver**, moved to wherever they tune that no window or host slice already covers (with
  `default_source = own` a new user starts on one, like a KiwiSDR channel);
- **a host slice that already covers the band**, which costs no extra DDC or link capacity. When a band can't get a
  DDC of its own, listeners are moved onto a host slice that covers at least 20 kHz of it.

One DSP thread processes all of them (on a board with several cores it shares the heavy work out to helper threads:
[kweb on several cores](#kweb-on-several-cores)). It runs a 2048-point FFT with overlap-save. The source's waterfall rows come
from it (20 a second), and each VFO's channel is cut from it and brought down to 24 kS/s. That channel is demodulated
(AM, SAM, SSB, CW or FM), with AGC except for FM, and encoded as Opus (CELT), IMA ADPCM or 12 kS/s PCM. A CPU guard
predicts the cost of each new source, VFO or mode from a measured model and admits it only if it fits in the idle
time (averaged over about 10 s) minus `cpu_reserve` and what was admitted recently (see [Bottlenecks](#11-bottlenecks); on
several cores it also checks the DSP's own load: [kweb on several cores](#kweb-on-several-cores)). `cpu_reserve = 0` turns it off: everything is admitted, and an overloaded Beagle shows up as gaps in the audio instead of refusals. Each browser gets one
WebSocket carrying JSON status, waterfall rows (full rows and deltas) and the audio of each VFO. A network thread
writes everything queued for a browser in one write every 40 ms (two 20 ms audio frames): the kernel's TCP work is
paid per write and per packet, and going from 20 to 40 ms took kweb from 49.1 to 45.6 % of the CPU with ten
listeners. A reply to something the user just did (status, zoom, notes) goes at once instead (measured: 5–19 ms from
a command to its status). FT8/FT4/FT2/WSPR decoding runs in the browser (WebAssembly).

### The board in kweb

kweb follows the board kbridge runs on, from the shared memory's `board` block, read when it attaches to kbridge
(until then, and with an older kbridge, it assumes a KiwiSDR). The DDC count it works out free DDCs from comes from
there too (14 on a KiwiSDR with the v27 image, 13 on a FlyDog or with an older image; the admin page's DDC table
follows it). On a KiwiSDR nothing else changes. On a FlyDog:

- **The band** is 0 to half the ADC clock: the full-band waterfall spans 0–62.5 MHz (the status message's `top` tells
  the page), and tuning, "go to" and the zoomable waterfall reach 62.5 MHz.
- **Widths stay in kHz.** Everything configured as a width (`free_width`, `max_width`, `own_width`, the windows'
  `width`) is worked out again as R with the board's clock and limits, so a 208 kHz window is 208 kHz on either
  board, at R 128 on a KiwiSDR and R 240 on a FlyDog. kweb's own figures in R (the five width presets, the zoom
  windows, and the defaults when the configuration gives neither a width nor an R) are the KiwiSDR's scaled by the
  clock ratio, so they keep their widths too. An R set explicitly (`default_R`, `max_R`, `own_R`) stays as it is.
  The R limits are the board's: up to 1023 on DDCs 0–3, 511 on the others.
- **The admin page** shows the board's nominal ADC clock (and the measured one against it).

### Listen along and "On air"

A listener can hear another listener's VFO instead of having one of their own, like camping on a channel of a stock
KiwiSDR. kweb doesn't demodulate it a second time. Each 20 ms frame of the followed VFO is encoded once, and a copy
goes into each follower's queue as VFO id 200, with the same sequence number and GPS timestamp. Every frame can be
decoded on its own (an ADPCM frame carries its predictor, PCM has no state, Opus settles within a few ms), so a
follower can join at any time.

- **What it costs:** measured with 5, 10 and 20 listeners following one VFO on the 40 m window, kweb took about
  0.65 % of the core per follower, against 3.3 % per listener with their own VFO there. 21 listeners, 20 of them
  following, ran at 39 % busy; 21 with their own VFOs reached the CPU guard at 15 and 76 % busy
  (`bench/results/2026-11-28-along`). A follower needs no DDC and no link capacity.
- **The follower sees what the owner sees:** frequency, mode, passband, AGC, squelch, noise blanker and the signal
  meter from kweb's VFO state, and the owner's waterfall view (their zooms and pans, rows made at the follower's
  width). The owner's page also reports what only the browser knows (notch, noise reduction, the digital-mode
  decoder, the waterfall's levels) and kweb passes it on, so the follower's browser runs the same notch, noise
  reduction and decoder on its copy of the audio. A change on the owner's page shows on the follower's within about
  40 ms (measured: 8–40 ms). Volume, pan and mute stay the follower's own.
- **When it ends:** if the owner removes the VFO or leaves, the follower is told, and kweb offers them a VFO of their
  own when the CPU guard admits one. Starting to listen along releases the follower's own VFOs and source.
- **Admission:** listening along is admitted by the CPU guard like anything else, at 0.8 % of the core per
  follower (kweb's 0.65 % plus the kernel's network work). Followers may also use part of the reserve:
  `along_reserve = 5` (the default) admits them until 90 % busy instead of 85 %. While the CPU is past the usual
  line, kweb pauses followers' waterfalls, newest first, one a second, and their audio goes on; the waterfalls come
  back, oldest first, when there is room (`along_reserve = 0`: followers stop at the usual line). When the guard
  refuses someone a VFO, the note suggests listening along instead.
- **How many fit:** in the "like a KiwiSDR" set-up (9 listeners on their own receivers anywhere in 0–30 MHz), 14
  more listened along beside a PC's 192 kHz HPSDR receiver (23 listeners, 88 % busy, stopped by the guard), and 31
  more without it (40, the test's `max_users`, 89 % busy). No frames lost, at most 0.3 % late; the PC lost no
  packets. With `along_reserve = 0`: 1 and 8 more (`bench/results/2026-11-28-kiwialong`).

The users pill in the page's top bar opens **On air**: every listener as "listener N" (a label per session, never an
address, name or browser), each VFO's frequency, mode, width and how many listen along, with "tune here" and
"listen along" buttons; the PC's stream (its kind, receivers, widths and links, never its address); and the board
(band windows, own receivers in use, the zoomed-detail receiver, free DDCs, CPU). kweb builds it only while someone
has the panel open, sends it at most once a second and only when it changed, and at once after someone starts or stops
listening along. `onair = on | owner | off` in `[kweb]` turns the panel and listening along on for everyone, for the
owner and admin only, or off; `along_max` limits the followers per VFO (0, the default: no limit).

### The waterfall on the page

With `zoom_waterfall = on`, as the example configuration ships, each user has one main waterfall that zooms from all
of 0–33.3 MHz (a FlyDog: 0–62.5 MHz) down to 2 kHz across. With it off (or no line), each has two: the full band,
and the narrow waterfall of the window they listen to, 20 rows a second.

Zoomed in finer than 2 kHz per pixel, kweb picks what feeds the view, in this order, always over the full band's rows,
which fill in around and behind it:

| Feeds the view | When | Bins | Rows/s |
|---|---|---|---|
| a running receiver's own rows | it covers at least 90 % of the view (any part, finer than 100 Hz per pixel) | its FFT's, fs / 2048: 122 Hz on the 40 m window | 10 |
| captures (`zoom_capture`) | zoomed past 0.7 × those bins per pixel | FFTs of 4096 to 16384 of the receiver's newest samples: down to 15 Hz on 40 m | `zoom_fps` (10) |
| DDC snapshots (`zoom_snapshots`) | no running receiver covers all of the view, 4.1 kHz to 1.96 MHz across | 1024 over the view | up to `zoom_fps`, shared ([section 5](#the-zoomable-waterfall-ddc-snapshots)) |
| the full band alone | none of these: wider than 1.96 MHz, or none of the last four DDCs free | 4.07 kHz | 10 |

A zoom viewer is not a listener: watching a band keeps no window running, and a receiver that stops or moves sends the
view on to the next best source. Captures are shared by every view on the same receiver and size, admitted by the CPU
guard and the first thing it sheds. (`zoom_windows` can also start streaming spare DDCs for zoomed views, the older
way; it is 0, off, by default, since the snapshots replace it.)

**The snapshots give way.** kweb asks kbridge for each view at `zoom_fps` while the CPU guard has room. Each second it
looks at the guard's headroom. Short of it, kweb lowers the rate by what is missing, from the measured cost per frame,
and counts the change at once rather than waiting for the ten-second idle average to show it. With room again it raises
the rate one step every 2 s, or straight back to `zoom_fps` with plenty. A listener who would not fit otherwise slows
every view to 2 frames/s at once. kbridge, for its part, gives the DDC to any listener or host slice that needs it.

**Each user can turn their waterfall off**, with the page's "waterfall" box. kweb then sends them no rows of any kind and
holds nothing for their view: no snapshot view, no capture, no zoom window. The page hides the spectrum and the
waterfall; tuning works from "go to kHz" and the VFO's frequency box. A browser tab that is hidden does the same. **A
user can also have the waterfall alone**, with the "audio" box (or the × on their last VFO): their VFOs go, and kweb
does not give them one back until they ask with "+ VFO" or the box. The browser remembers both choices and sends them
when the page connects (`/ws?nowf`, `/ws?noaudio`), so kweb never starts rows, or the default VFO, for that user.

What a user's waterfall costs, measured with ten users who each also listen to 40 m (USB, ADPCM audio), each process's
CPU over 40 s, two or three runs averaged:

| Each user's waterfall | kweb | kbridge | rows/s each | waterfall data each |
|---|---|---|---|---|
| off | 38.9 % | 12.0 % | 0 | 0 |
| the full band | 41.9 % | 11.8 % | 10 | 71 kbit/s |
| zoomed in inside their own receiver | 44.0 % | 12.0 % | 10.2 | 26 kbit/s |
| zoomed in elsewhere: DDC snapshots | 46.7 % | 34.1 % | 8.3 | 41 kbit/s |
| the classic layout: full band and narrow | 46.8 % | 13.1 % | 30.3 | 119 kbit/s |

So each user who turns their waterfall off saves about 0.3 % of the CPU on the full band, 0.5 % zoomed into their own
receiver, 0.8 % in the classic layout, and about 3 % zoomed in on DDC snapshots (0.5 % in kweb and 2.2 % in kbridge,
plus about 0.6 Mbit/s of SPI). Their connection saves 26 to 119 kbit/s; their audio is 107 kbit/s with ADPCM, and
status about 23. Ten users with the waterfall alone, zoomed in on snapshots and no audio, took kweb 17.7 % and
kbridge 33 %.


### Decoders and noise reduction run in the browser

The Beagle has one core, shared by everyone. A listener's computer has many cores, and only that listener uses it.
So anything that only one listener needs, and that can work on the audio they already receive, runs in their
browser. It costs the Beagle nothing, and it scales with the number of listeners instead of against it.

```mermaid
%%{init: {"theme": "base", "themeVariables": {"fontSize": "16px", "lineColor": "#8a9bb8", "edgeLabelBackground": "#ffffff", "clusterBkg": "#f5f7fb", "clusterBorder": "#9aa8c2", "titleColor": "#1b2433"}}}%%
flowchart TB
    classDef arm fill:#efe5ff,stroke:#7c4dcc,color:#2a1452
    classDef web fill:#e0f2f1,stroke:#00796b,color:#00332c
    classDef ext fill:#ffffff,stroke:#6b7a90,color:#1b2433
    subgraph BEAGLE["On the Beagle, once per VFO"]
        CH["Channel filter, noise blanker"]:::arm
        DEM["Demodulator, squelch, AGC"]:::arm
        COD["Audio codec:<br/>Opus, ADPCM or 12 kS/s PCM"]:::arm
    end
    subgraph BROWSER["In the listener's browser"]
        DEC["Audio decoding<br/>(Opus: WASM libopus or WebCodecs)"]:::web
        NR["Notch and noise reduction<br/>(NLMS, per listener)"]:::web
        OUT(["Speakers"]):::ext
        CAP["UTC periods, from<br/>the GPS timestamps"]:::web
        WK["Web Worker: jt9 and wsprd<br/>in WebAssembly"]:::web
        DW(["Decodes window"]):::ext
    end
    CH --> DEM
    DEM --> COD
    COD -- "WebSocket" --> DEC
    DEC --> NR
    NR --> OUT
    DEC -- "12 kS/s PCM" --> CAP
    CAP --> WK
    WK --> DW
```

**Digital decoders: FT8, FT4, FT2 and WSPR.** These are VFO modes on the page. A decoding VFO receives USB as
12 kS/s PCM rather than a lossy codec, because lossy coding can cost the weakest decodes. The page cuts the audio
into UTC periods using the frames' GPS-based timestamps, smoothed over about a second, with sequence numbers to place
each frame. It decodes each period in a Web Worker, so decoding works even with the audio not playing.

The decoders come from [ubersdr_wsprd](https://github.com/madpsy/ubersdr_wsprd), a C++ rewrite of WSJT-X's `jt9`
and `wsprd` that gives the same decodes to the bit for a fraction of the CPU. Its README measures:

- **wsprd:** about a tenth of WSJT-X's CPU on x86-64 and a sixth on a Raspberry Pi 5, with AVX2 or NEON doing many
  lanes at once;
- **jt9:** under half for FT8.

Its WebAssembly builds, `jt9-wasm` (FT8, FT4, FT2 and MSK144) and `wsprd-wasm`, run the same decoders in any
browser. On its test recordings, 299 of 305 cases match WSJT-X's own output exactly. In the other six a few weak or
crowded-band decodes differ, because WebAssembly has no fused multiply-add and FFTW has no WebAssembly SIMD. `make
wasm` fetches the latest release (`make wasm-update` fetches it again), and kweb serves the modules from
`kweb-www/wasm/`. If periods start to queue up, the page skips one and says so, rather than falling ever further
behind.

**Noise reduction and the notch** run in the browser too: an NLMS predictor of 32 taps on the decoded audio, set by
each listener for their own VFO.

- **The notch** keeps the predictor's error, predicting 24 samples ahead. Steady tones are predictable, so they are
  removed.
- **Noise reduction** keeps the prediction itself, which is the part of the audio that is predictable: the signal.

These used to run on the Beagle. The code is still in `dsp.hpp`, but the page no longer switches it on, so a
listener's NR costs the Beagle nothing.

**What stays on the Beagle, and why.** Some things can only be done before the audio leaves:

- **The noise blanker** works on the channel's I/Q, before demodulation, removing impulses and the next two samples.
  Once the narrow filter and the AGC have spread an impulse into the audio, it can no longer be cut out cleanly, and
  the browser only ever sees the audio.
- **The AGC** sets the level before the audio is coded. Every codec, PCM included, is 16-bit or less, so the level
  has to be right before coding.
- **The squelch** decides from the channel's own measurements: level, SNR against the noise floor percentile around
  the VFO, or FM's noise. Those exist only where the channel does.

## 8. Ethernet

```mermaid
%%{init: {"theme": "base", "themeVariables": {"fontSize": "16px", "lineColor": "#8a9bb8", "edgeLabelBackground": "#ffffff", "clusterBkg": "#f5f7fb", "clusterBorder": "#9aa8c2", "titleColor": "#1b2433"}}}%%
flowchart TB
    classDef arm fill:#efe5ff,stroke:#7c4dcc,color:#2a1452
    classDef ext fill:#ffffff,stroke:#6b7a90,color:#1b2433
    subgraph BB["BeagleBone, 100 Mbit/s"]
        KB["kbridge"]:::arm
        KW["kweb"]:::arm
        CHR["chrony"]:::arm
    end
    KB -- "UDP + TCP 9073" --> HB["HPSDR bridge<br/>on a PC"]:::ext
    HB -- "openHPSDR, UDP 1024–1044" --> CL(["Thetis, SparkSDR …"]):::ext
    KW -- "WebSocket 8073" --> WB(["Browsers"]):::ext
    CHR -- "NTP" --> LAN(["LAN"]):::ext
```

The heavy stream (up to about 80 Mbit/s, the two FPGA links combined) goes to one host client as UDP. Each datagram
fits one unfragmented 1500-byte packet and carries a sequence number and the offset of the first frame start in it,
so a lost datagram costs only the frames it touched. The samples go over the wire undecoded: SPI data as the FPGA's
packed groups, lanes data as the PRU's raw records. They are decoded on the PC, which also resamples them to each
HPSDR receiver's rate and frames them as 24-bit samples: up to 10 receivers with openHPSDR protocol 2, one with
protocol 1, on UDP ports 1024–1044 (protocol 2 sends DDC n's I/Q from port 1035 + n). Browsers get only audio, status and waterfall rows. Measured
per listener with ADPCM audio: 107 kbit/s of audio (96 kbit/s of samples plus framing; Opus is 32 kbit/s), 23 of
status, and 0 to 119 for the waterfall: none when they turn it off, 26 zoomed into their own receiver, 41 on DDC
snapshots, 71 on the full band, 119 in the classic two-waterfall layout. chrony serves GPS time by NTP. A FlyDog's
Pi 3B also has 100 Mbit/s, through USB; its link from the FPGA (about 52 Mbit/s) is the tighter limit there.

## 9. The HPSDR bridge (on a PC)

`kiwi-hpsdr-bridge` (`host/hpsdr/`) makes the Kiwi look like an openHPSDR radio (Hermes or Hermes Lite 2) to Thetis,
SparkSDR, piHPSDR and other HPSDR software. It runs on a PC, not on the Beagle: resampling every receiver to the
client's exact rate would load the Beagle's one core, and HPSDR's 24-bit samples make the stream to the client
larger than the Kiwi's own. It is UberSDR's HPSDR bridge, itself built on Rick Koch's (N1GP) ka9q_hpsdr, with its
source swapped: the protocol side is unchanged and `ko_source.c` takes the stream from kbridge. Its own
[README](../host/hpsdr/README.md) has the details.

```mermaid
%%{init: {"theme": "base", "themeVariables": {"fontSize": "16px", "lineColor": "#8a9bb8", "edgeLabelBackground": "#ffffff", "clusterBkg": "#f5f7fb", "clusterBorder": "#9aa8c2", "titleColor": "#1b2433"}}}%%
flowchart TB
    classDef arm fill:#efe5ff,stroke:#7c4dcc,color:#2a1452
    classDef pc fill:#e0f2f1,stroke:#00796b,color:#00332c
    classDef ext fill:#ffffff,stroke:#6b7a90,color:#1b2433
    CL(["Thetis, SparkSDR, piHPSDR …"]):::ext -- "discovery, frequency, rate" --> CTRL["Receiver control"]:::pc
    CTRL -- "TCP 9073: slice requests,<br/>centre + width = rate" --> KB(["kbridge on the Kiwi"]):::arm
    KB -- "UDP: 'KOD1' datagrams" --> RO["Reorder window<br/>64 datagrams"]:::pc
    RO --> FR["Frames: SPI words, lanes<br/>records → words, slice messages"]:::pc
    FR --> GR["Groups by DDC tag<br/>block-floating-point decode"]:::pc
    GR -- "a marker: new rate" --> RS["Resampler per receiver<br/>64-tap Kaiser sinc"]:::pc
    RS --> OUT["openHPSDR, 24-bit I/Q<br/>protocol 2: 10 receivers"]:::pc
    OUT -- "UDP 1024–1044" --> CL
```

- **One slice per receiver.** Receiver k is kbridge's host slice k. When the client enables it, the bridge asks for a
  slice at the client's frequency with a usable width equal to the client's rate, so the whole HPSDR span lies in
  the slice's flat 80 % (48 kHz → R 511, 96 → R 277, 192 → R 138, 384 → R 69). A retune is the same slice with a new
  centre: kbridge resets the DDC, which leaves a gap of a few milliseconds, one marker, where a real Hermes would
  retune without one. A rate change resizes the slice; disabling the receiver deletes it. Ten receivers need
  `[pool] host_ddcs = 10`. A refused receiver is logged with kbridge's reason and asked for again every 5 s.
- **Getting the samples back.** The datagrams pass through a 64-datagram reorder window; a gap that stays is a loss,
  and the stream resyncs at the next frame start. SPI words come in `'KOW2'` frames. Lanes records (`'KOL2'`) are
  turned back into words here, on the PC, not on the Beagle. The words are split into groups by DDC tag and decoded
  from block floating point. A marker group starts the DDC's new configuration: the resampler restarts and the
  filters' 40-sample start-up transient is dropped.
- **Resampling.** Each receiver is resampled from its slice's rate to exactly the client's: a 64-tap Kaiser-windowed
  sinc at 256 phases, linearly interpolated, flat to ±0.45 of the output rate, with aliases only outside it. The
  sample clock is the Kiwi's own, GPS-measured.
- **Levels and orientation.** The DDC's full scale is put at the 24-bit field's full scale, as a Hermes puts its
  ADC's there, so a client's dBFS is the Kiwi's. HPSDR clients read each sample pair the other way round from the
  textbook I + jQ, so the bridge sends the imaginary part in the "I" field.
- **Protocols.** Both protocol 2 and protocol 1 ("Metis") are answered on UDP 1024; a client picks one by its
  discovery packet. Protocol 2 serves all ten receivers, sending DDC n's I/Q from port 1035 + n. Protocol 1 serves
  one. One client is served at a time. A client silent for 10 s (protocol 1: 3 s) is taken as gone and its slices
  are deleted, so a crashed client doesn't hold the Kiwi's DDCs. Rates are 48, 96, 192 and 384 kHz.
- **The bandscope** (protocol 2 wideband data) is the Kiwi's raw ADC snapshots, the same ones the full-band waterfall
  is computed from. kbridge forwards them to the host only while a client asks for them (about 2.6 Mbit/s).
- **Who it serves.** The bridge labels itself and each receiver (`'KOL1'` on the control connection), and kweb's
  admin page shows the client's address, its receivers and their events.
- **Not carried:** the Kiwi's GPS sample timestamps. HPSDR's I/Q packet has a timestamp field, but clients ignore it,
  so the bridge sends zeros.

Measured on 2026-11-26: 10 receivers at 192 kHz on 40 m for 60 s (protocol 2), 0 packets lost on all ten, each
delivering 191.9 kS/s, 58.9 Mbit/s from the Kiwi with no overflows or FPGA drops, and the bridge using 38 % of one
PC core.

**On a FlyDog** the bridge can run on the board itself: the Pi has cores to spare, which the Beagle does not. The
installer puts a static armhf build there with `kiwi-offload-hpsdr.service` (`--kiwi 127.0.0.1`, the board's own
kbridge), installed but not enabled; it is never installed on a Beagle. The bridge learns the ADC clock from
kbridge's slice replies (a slice's rate × 2R), so it resamples correctly at 125 MHz, and it reads R bit 9 from the
markers. Measured on the Pi 3B (protocol 2, 2026-12-01): about 45 % of one core for 192 kS/s of receivers in all
(1 × 192, 2 × 96 or 4 × 48 kHz, none lost); 2 × 192 kHz took 81 % and lost a few packets, and 4 × 192 kHz saturated
the core and delivered 62 % of the rate. So a Pi 3B serves one 192 kHz receiver, or two of 96 kHz, cleanly
(`--receivers` in `/etc/default/kiwi-offload-hpsdr` caps what a client can open). Its README has the details.

## 10. NEON SIMD

The Beagle's Cortex-A8 has a slow scalar floating-point unit: its VFP is not pipelined, so each float operation
waits for the one before. Its NEON unit is pipelined and works on 128-bit vectors: four floats, eight int16 values
or four 32-bit words per instruction. On this core NEON is the difference between DSP that fits and DSP that
doesn't, so every hot loop that handles floats or bulk data uses it. Everything for the Beagle is built with
`-march=armv7-a -mtune=cortex-a8 -mfpu=neon -mfloat-abi=hard` (`Makefile`, `kweb/Makefile`,
`tools/build_opus.sh`). kweb's DSP and the waterfall code also have plain C versions (`#ifdef __ARM_NEON`), so the host-side tests
(`./build.sh test`) build and run on a PC; kbridge itself is built for the Beagle only. The same static binaries run
on a FlyDog's Pi, whose Cortex-A53 runs ARMv7 code in 32-bit mode: kweb's DSP and codec benchmarks, built for the A8,
ran 2.4 to 3.4 times faster per core on a Pi 3B than on the Beagle (Opus about 1.5 times).

```mermaid
%%{init: {"theme": "base", "themeVariables": {"fontSize": "16px", "lineColor": "#8a9bb8", "edgeLabelBackground": "#ffffff", "clusterBkg": "#f5f7fb", "clusterBorder": "#9aa8c2", "titleColor": "#1b2433"}}}%%
flowchart TB
    classDef neon fill:#dcf3e4,stroke:#2e8b57,color:#0f2e1c
    classDef scalar fill:#ffffff,stroke:#6b7a90,color:#1b2433
    RING[("DDR rings")]:::scalar --> CP["Record copy<br/>128-bit loads"]:::neon
    CP --> LD["Lanes decode<br/>bit gathering"]:::neon
    CP --> BFP["Block-floating-point<br/>unpack (unrolled scalar)"]:::scalar
    LD --> BFP
    CP --> WIN["Snapshot: DC, window<br/>8 samples per step"]:::neon
    WIN --> F16["16K real FFT<br/>pffft"]:::neon
    F16 --> PW["Power, average, dB codes<br/>4 bins per step"]:::neon
    BFP --> F2["kweb: 2048-point FFT<br/>pffft"]:::neon
    F2 --> CM["Channel filter<br/>complex multiply"]:::neon
    F2 --> NW["Narrow waterfall<br/>window, power, dB codes"]:::neon
    CM --> RSM["Resampler<br/>Catmull-Rom"]:::neon
    RSM --> DEM["Demodulators, AGC<br/>scalar"]:::scalar
    DEM --> OP["Opus, fixed point<br/>NEON assembly"]:::neon
```

Green is NEON; white is scalar.

| Where | What NEON does | Why |
|---|---|---|
| kbridge, record copy (`pru_copy`) | 128-bit loads: four words per bus transaction instead of one | copying records out of the rings |
| kbridge, lanes decode (`klanes_dec.h`) | gathers every third bit of the PRU's packed words for each lane, four words at a time | about 25 ns per word against 58 for the scalar block decoder; gcc would not vectorise the loop because it cannot rule out aliasing |
| kbridge, waterfall (`kwf.c`) | int16 → float, DC removal and Blackman window, 8 samples per step; pffft's NEON FFT; power, the exponential average and the dB codes, 4 bins per step, with log2 from the float's exponent plus a polynomial | a 16 384-point FFT 10 times a second, plus 8192 bins of post-processing, on the one core |
| kweb, the DSP engine (`dsp.hpp`) | pffft's complex FFTs (2048-point forward, each VFO's inverse, the optional second filter stage); complex multiply-accumulate on de-interleaved re/im vectors (`vld2q`) for the filters and the per-block rotation; power sums; the Catmull-Rom resampler; int16 → float | each stage runs over a whole block in a tight loop, as 2- or 4-lane vectors, because the scalar VFP is not pipelined |
| kweb, narrow waterfall | the frequency-domain Hann window and power, 4 bins per step; the dB codes by the same fast log2 | 2048 `log10f` calls per row had cost about 1.5 % of the CPU on their own |
| Opus (`tools/build_opus.sh`) | the fixed-point libopus build with its ARMv7 NEON/EDSP assembly | measured 4.3 % of the core against 17–23 % for the float build; kweb's CELT-only mode costs 1.4–2.5 % per stream |

Where NEON is not used, and why:

- **The block-floating-point unpack** is scalar, but one fully unrolled loop body per mantissa size, so every shift
  is a constant. That is about 3 times faster than a running bit accumulator: 21 ns against 68 ns per sample at
  10 bits.
- **The SAM carrier PLL** is a complex rotator, with no `cos`, `sin` or `atan2` per sample, to keep work off the
  slow VFP.
- **The waterfall's DC sum** is done in integers, because the A8's integer ALU is far faster than its VFP.

Two A8 pitfalls shaped the code:

- **NEON loads from uncached memory hang the core**, with no oops and no log. That is why the DDR rings are mapped
  cached (see [The kernel module](hardware.md#3-the-kernel-module-kodma)). On the uncached fallback buffer, kbridge copies with
  plain 32-bit loads only.
- **Reading back data that NEON has just stored stalls the A8** on the first touch of each cache line. The lanes
  scanner therefore reads the cached ring directly rather than the copy that NEON has just written.

## 11. Bottlenecks

Everything in both parts of How it works is shaped by these limits. kbridge and kweb check them before taking on new work and refuse what
would exceed one, with the reason, so what is already running is not degraded. The one exception: a host slice that
the shared FIR cannot schedule is still set, with a warning, and any lateness shows up as counted drops.

```mermaid
%%{init: {"theme": "base", "themeVariables": {"fontSize": "16px", "lineColor": "#8a9bb8", "edgeLabelBackground": "#ffffff", "clusterBkg": "#f5f7fb", "clusterBorder": "#9aa8c2", "titleColor": "#1b2433"}}}%%
flowchart TB
    classDef lim fill:#ffe3e0,stroke:#c0392b,color:#4a1010
    classDef ok fill:#ffffff,stroke:#6b7a90,color:#1b2433
    ATT["Step attenuator<br/>0–31.5 dB, set by software"]:::ok --> ADC
    ADC["ADC: 933 Mbit/s raw<br/>can't leave the board"]:::lim --> FPGA["FPGA: 99.0 % of its LUTs, 14 DDCs<br/>one FIR, ≈6.7 M outputs/s"]:::lim
    FPGA --> SPI["SPI: 39 Mbit/s budget"]:::lim
    FPGA --> LAN["Lanes: 45 Mbit/s budget"]:::lim
    SPI --> RING[("DDR rings<br/>≈0.7–0.84 s each")]:::ok
    LAN --> RING
    RING --> CPU["ARM: one Cortex-A8 core<br/>CPU guard, 15 % kept free"]:::lim
    CPU --> ETH["Ethernet: 100 Mbit/s<br/>(the links' 84 are less)"]:::lim
    ETH --> PC(["Host client"]):::ok
    ETH --> BR(["Browsers"]):::ok
```

| Limit | Size | Enforced by | At the limit |
|---|---|---|---|
| ADC | 14 bit × 66.67 MS/s ≈ 933 Mbit/s | the design | nothing raw leaves the board except the 100 ms snapshots (≈2.8 Mbit/s) |
| FPGA logic | the stream gateware (v27) uses 99.0 % of the XC7A35T's LUTs as logic and 49 of 50 block-RAM tiles (v26, 13 DDCs: 93.5 %, 48) | the design | 14 DDCs; DDCs 0–3 alone take R > 256 |
| DDC snapshots | one DDC at a time (the highest free one of 10–13), a frame of about 1024 / span seconds; 100 frames/s on average for all views, 20 while the slices on SPI take more than 33 Mbit/s | kbridge's view scheduler (`ksnap.c`) and kweb's CPU guard (the frame rate per view) | views update less often; with none of 10–13 free, zoomed views show the full band's rows |
| Shared FIR | about 10 clocks per output, lowest DDC first: ≈6.7 M outputs/s for all DDCs | `fir_sched_ok` (see [Flexible bandwidth](hardware.md#1-the-fpga)) | a web DDC is refused; a host slice is set with a warning and any lateness shows as counted drops |
| FPGA FIFOs | 4K words each, about 3 ms at full rate | the PRUs draining them without a break | whole groups are dropped and counted (header drop count); downstream sees a gap |
| SPI | 48 MHz clock; allocator budget `spi_max` = 39 Mbit/s, snapshots included (measured 2026-12-07 with 13 host slices: 39.05 clean; from 39.35 the FPGA FIFO filled every few seconds; it had been 40) | `slice_request_one` | "link full: …", or the lanes if the route allows; with both full, the host's own request moves one of its unpinned slices to the other link |
| PRU lanes | measured about 45 Mbit/s; budget `lane_max` = 45 Mbit/s | `slice_request_one` | as SPI |
| Both links | 84 Mbit/s in total on a KiwiSDR (`TOT_MAX`: the two links' budgets; the Ethernet's ~87 of payload is never reached) | `slice_request_one` | "over budget: …" |
| DDR rings | 4 MB each, ≈0.7–0.84 s of stream at full rate | the drain loop at `SCHED_FIFO 40` | if the ARM stalls longer, the full ring stops the PRU, the FPGA FIFO fills and whole groups are dropped (counted) |
| ARM CPU | one 1 GHz Cortex-A8 for Linux, kbridge and kweb | kweb's CPU guard: the ~10 s average idle time minus `cpu_reserve` (15 %) | a new source, VFO or mode is refused with a note: "the Beagle's CPU is busy: … needs ~x %, y % is free" (`cpu_reserve = 0`: never refused; the audio gets gaps instead) |
| Ethernet | 100 Mbit/s | the links' 84 Mbit/s above; browsers are small | — |

What uses the ARM, from the guard's cost model (`kweb/src/main.cpp`, % of the core). It was fitted to 271
measurements on the Beagle (`bench/costfit.mjs`, rms error 3.5 % of the core):

| Item | Cost |
|---|---|
| a web source (kweb's FFT and its waterfall rows, plus kbridge decoding its groups); also a host slice kweb listens to | 0.7 + 2.3 per 100 kS/s (+0.1 on the lanes) |
| a VFO, by mode, with ADPCM | 2.35 (AM) · 2.5 (IQ) · 3.05 (FM) · 3.2 (SSB) · 3.4 (CW) · 4.45 (SAM) · 4.8 (SAM stereo) |
| its codec, on top of that | ADPCM 0 · PCM 12k 0.5 · Opus 2.3 · Opus HQ 2.5 (stereo: 1.2, 3.6, 3.9) |
| a user (networking, waterfall rows, status) | 1.0 |
| a zoom capture, shared by its viewers | 0.43 (2048 points) · 0.85 (4096) · 3.0 (8192) · 7.2 (16384), at `zoom_fps` = 10 |
| a zoom window (`zoom_windows`) | 0.3 + 0.6 per 100 kS/s |
| the GPS satellite search | at most `gps_search_cpu` = 10 on average, only while a channel is free (a multi-core board: a whole core by default) |

How the model compares with the Beagle (bench run `bench/results/2026-11-27-21-57-modes+waterfall+usecases`): on a
lightly loaded core it errs high. Four listeners on the 40 m window each cost 0.5 to 0.9 of what it says (USB with
ADPCM 2.9 % against 4.2 %, SAM with Opus 6.6 against 7.75). Each listener costs more as the core fills, and the
ramps match it closely: listeners added one at a time on 20 m took about 4.0 % each (the model: 4.2), own receivers
of 104 kHz 6.8 % each (6.9 with their VFO) and of 417 kHz 16.8 % (17.1). So the guard refuses a little early rather
than late.

DDC snapshots are not in the model: they are worth having only with CPU to spare, so the guard measures what they
take and sets their rate from what is left (see [The waterfall on the page](#the-waterfall-on-the-page)).

Host slices cost the ARM little: their groups are forwarded still packed, without decoding, in batches of datagrams
(`sendmmsg`). Measured (`bench/results/2026-11-28-lanecost`): one 192 kHz HPSDR receiver (5.9 Mbit/s) takes about 4 % of
the core, four about 18 %, on the lanes or on SPI alike. The lanes cost more ARM time per sample than SPI because the ARM turns the PRU's 3-bit samples back into
words.

### On a FlyDog SDR

The same checks run with the board's figures (`struct plat`, [section 4](#the-board-kiwisdr-or-flydog)). The
measurements are from the FlyDog's Pi 3B, 2026-12-01:

| Limit | Size | At the limit |
|---|---|---|
| ADC | 16 bit × 125 MS/s = 2 Gbit/s | as on the KiwiSDR: nothing raw leaves the board but the snapshots |
| FPGA logic | 98.3 % of the LUTs as logic, 48 of 50 block-RAM tiles | 13 DDCs; DDCs 0–3 alone take R > 511 |
| Shared FIR | the same ≈10 clocks per output, at 125 MHz: ≈12.5 M outputs/s. `fir_sched_ok` counts clocks, so its results by R hold | as on the KiwiSDR |
| FPGA FIFO | 8K words, about 4.8 ms at 54 Mbit/s | whole groups dropped and counted |
| SPI, the only link | 66.7 MHz in SPI mode 1 (the Pi's 400 MHz core clock / 6; 100 MHz failed), bound by the bus: about 0.1 ms per transfer plus 0.48 µs per word. Clean for 10 minutes at 53.8 and 54.8 Mbit/s, about 58–59 for short runs; budget `spi_max` = 52 Mbit/s (45 with a 4K-word FIFO or 4096-byte spidev transfers), snapshots included. No lanes | "link full: …" |
| The ring | 4 MB in ordinary memory, about 0.6 s at 52 Mbit/s | the reader waits for the drain loop; meanwhile the FPGA's FIFO fills and drops whole groups (counted) |
| CPU | four Cortex-A53 cores at 1.2 GHz; kbridge about 27 % of one at 54 Mbit/s, its reader on the last core | kweb's guard, with two limits (below) |
| Ethernet | 100 Mbit/s, through USB (Pi 3B) | the FPGA link is lower |

Host slices given as R (`[host] slices`) run 1.875 times faster on a FlyDog than the same R on a KiwiSDR: the
example's slices, about 85 Mbit/s over a KiwiSDR's two links, would come to about 150 Mbit/s, so the installer leaves
them commented out in a new FlyDog configuration. Slices asked for by width (kweb, the HPSDR bridge, kradio, krec)
cost about the same link per kHz on both boards; the FlyDog has one link of 52 Mbit/s where the KiwiSDR has 40 + 45.

#### kweb on several cores

**The threads.** One thread owns all of kweb's state, on every board. On one core (the Beagle) it does all the work and
no other DSP thread is started. On several cores it shares out the heavy, independent pieces of each pass, and the
pass goes on once all of them are done (`kweb/src/pool.hpp`):

- each receiver's samples: its FFT and waterfall rows;
- in each receiver, its listeners' VFOs: channel filter, demodulator, AGC and audio encoder;
- each listener's waterfall row, and the zoomed waterfall's finer FFTs.

There are as many threads as cores (`[kweb] dsp_threads`: 0 = that, 1 = never more than one). They are used only when
they are needed: from 50 % of a core of DSP work, until its 10 s average is back under 35 %. The log says when. A few
listeners are cheaper on one thread (5 of them: 38 % of a core, 41 % shared out), and the other cores stay free for
kbridge. The output is the same either way, bit for bit (`make -C kweb test`; `make -C kweb tsan` runs it under the
thread sanitizer).

Measured on a Web-888 (two cores, 2026-12-31) with `mode = slices` (14 receivers) and 14 listeners, 13 on their own
receiver and one on a shared band, the CPU guard off for the first row:

| kweb | CPU | Audio |
|---|---|---|
| one thread | its core 95 % busy, the other mostly idle | 45 to 50 frames/s of 50, cut up to twice in 15 s; the last listener 12/s |
| two threads | 61 % and 60 %, a quarter of the board idle | 50 frames/s for the 13, 48 to 50 on the shared band, longest wait 0.1 s |

kweb runs below everything else on the board (SCHED_IDLE), so other programs' bursts still hold it up: an ssh login and
a scan of every process stopped the audio for up to 1.2 s, with one thread or two.

**The CPU guard.** Its costs stay in % of the Beagle's one core (the fitted model above). On a
board with more than one core it first measures how fast one of them is: at start it times a short run of its own
DSP (half a second of a 250 kS/s source with a USB VFO, the best of five) against the Beagle's time for the same run,
29.6 ms; a Pi 3B took 12.5 ms, 2.36 times faster (`[kweb] cpu_speed` sets the factor instead). It then admits new
work only if it fits under two limits, both less `cpu_reserve`:

- **the system:** the idle time of all the cores, times the number of cores and the speed factor (kbridge, the
  network, the GPS search and everything else run there);
- **kweb's DSP:** the share of the time its main loop has left (not asleep = at work, until the last thread is done),
  times the number of its threads and the speed factor. With `dsp_threads = 1`: what is left of that thread's one core
  (`CLOCK_THREAD_CPUTIME_ID`), however many others are idle.

The lower of the two is what is free; the page and the admin page show it as % of one of the board's cores. On one
core (the Beagle) the two limits are the same thing, and nothing changes.
