# kiwi.so and web888.so: radiod front ends for kiwi-offload

| Driver | Board | What radiod gets | Network |
| --- | --- | --- | --- |
| `kiwi.so` | KiwiSDR, FlyDog, Web-888 | the bands you name, from the board's slices | 40–85 Mbit/s on a KiwiSDR |
| `web888.so` | Web-888 only | one half of 0–64.8 MHz, whole | 930 Mbit/s |

Most of this page is about `kiwi.so`. For the other, see [web888.so](#web888so-a-web-888s-whole-band).

A front-end driver for [ka9q-radio](https://github.com/ka9q/ka9q-radio)'s `radiod`. It runs on a PC, connects to
kbridge on a KiwiSDR (or FlyDog) running kiwi-offload, and gives radiod the bands you name, all at once, as one
front end. radiod's channels, spectrum and status then work as they do with any other receiver, at the bands' true
frequencies.

It is an ordinary radiod plug-in: `kiwi_setup`, `kiwi_startup`, `kiwi_shutdown` and `kiwi_tune`, loaded by
`hardware = kiwi`. It builds against unmodified upstream ka9q-radio. No patches to radiod and no other program are
needed.

## How the data gets into radiod

The driver does not give radiod time-domain samples to transform. **It fills radiod's input-filter blocks (the
frequency-domain blocks radiod's channels read) directly, from the Kiwi's slices**, and publishes them the way radiod's
own input code does. radiod's large input FFT (1,666,665 points every 20 ms on a KiwiSDR) never runs.

- radiod sees a real front end sampled at the Kiwi's ADC clock: 0 to 33.3 MHz on a KiwiSDR, 0 to 62.5 MHz on a FlyDog.
  Inside the configured bands the blocks hold the Kiwi's signal. Everywhere else they are zero, so a channel tuned
  outside the bands hears silence.
- The driver asks kbridge for one slice per band. A band wider than one slice can be (about 1.2 MHz) gets several
  slices that overlap by 20 kHz and are crossfaded, so it is seamless.
- For each slice and each 20 ms block, the driver does four things:
  - Resamples the slice, in the Kiwi's GPS-measured time, to a rate at which its blocks line up exactly with radiod's
    (same block time, same overlap).
  - Does one small FFT over the same time window as radiod's block.
  - Rotates the result by the phase the band's centre has at the start of that window, so the blocks are FFTs of one
    consistent signal, as overlap-save filtering needs.
  - Scales it to the ADC's units and copies its bins into the block.
- A channel whose passband lies inside a band gets what radiod would have produced from the same signal as samples.
  The tests check this against radiod's own sample path: same level to within 0.01 dB, continuous phase across blocks.
- radiod's spectrum reads time-domain samples instead when its resolution bandwidth is above its crossover (200 Hz
  by default: wide views). The driver writes the Kiwi's raw ADC snapshots (16384 samples each, about 3 a second) into
  radiod's time-domain buffer, so a wide waterfall shows the whole HF range as the ADC sees it.
  - At resolutions of 4 kHz or coarser, the spectrum comes from a single snapshot.
  - Finer resolutions span several snapshots. Each snapshot is tapered at its ends so the joins don't splatter.
  - Narrower views (below the crossover) use the channel path, so they come from the slices.
- radiod's IF power comes from the snapshots. Its A/D overrange count comes from the Kiwi's ADC overload counter.

## Building and installing

You need a ka9q-radio source tree, the radiod you will load the driver into, built as usual (`make` in its `src/`).

    radiod/build.sh /path/to/ka9q-radio                  # builds kiwi.so and web888.so in /path/to/ka9q-radio/src
    radiod/build.sh /path/to/ka9q-radio install          # ...and installs them in /usr/local/lib/ka9q-radio
    radiod/build.sh /path/to/ka9q-radio install /usr/lib/ka9q-radio   # (a packaged radiod's directory)

`build.sh` copies `kiwi.c`, `web888.c` and `bridge/klanes_dec.h` into the tree's `src/` and runs `make kiwi.so web888.so`,
so the drivers are compiled with that radiod's own headers and flags. Instead of installing, you can name the file with
`library =` in the `[kiwi]` or `[web888]` section.

## Configuration

The least you need:

    [global]
    hardware = kiwi
    status = hf.local

    [kiwi]
    device = kiwi
    address = 192.168.1.50          # the Kiwi (kbridge's port 9073)
    bands = ham

`bands = ham` is every amateur band from 2200 m to 10 m at once (IARU Region 1, 10 m as its CW and digital part,
28.0–28.2 MHz), the skim [docs/use-cases.html](../docs/use-cases.html) shows fitting a KiwiSDR: 12 slices at 12 bits,
65 Mbit/s.

`bands` takes any mix of items, separated by spaces or commas:

| Item | Example | Meaning |
| --- | --- | --- |
| a band name | `40m` | `2200m 630m 160m 80m 60m 40m 30m 20m 17m 15m 12m 10m`, Region 1's widths (80 m 3.5–3.8, 40 m 7.0–7.2, 60 m 5351.5–5366.5 kHz, 10 m all of 28.0–29.7) |
| `ham` | `ham` | the 12 bands above, with 10 m as 28.0–28.2 MHz |
| a range | `5.9M-6.2M`, `472k-479k` | any frequencies from 0 to 33.3 MHz (62.5 MHz on a FlyDog, 61.44 MHz on a Web-888): broadcast bands, utility, anything |
| centre/width | `14.074M/50k` | the same, by centre and width |

Any item can take options after colons: its link (`spi`, `lanes`) and its bits (`8`, `10`, `12`, `14`, `16`).
For example: `bands = ham 28.3M-28.8M:lanes 5.9M-6.2M:10 9.4M-9.9M:8`. Overlapping or adjacent items are merged (the
first one's options kept). A range wider than one slice (about 1.2 MHz) is split into several, crossfaded seamlessly.

| Key | Meaning |
| --- | --- |
| `address` | kbridge: `host` or `host:port` (port 9073). Required. |
| `bands` | what to receive, as above. Required. |
| `bits` | `auto` (default): 12 bits per sample if every slice (and the snapshots) fits what kbridge's links carry, otherwise 10, otherwise 8; items with their own bits keep them. Or `8`, `10`, `12`, `14`, `16` for all. |
| `link` | `auto` (default: the driver splits the slices between the links to fit the most), `spi` or `lanes`, for items without their own |
| `gain` | the DDCs' output gain step, 0..8 (+6 dB each). Default: kbridge's (4). |
| `gaincal` | dBm at the antenna for 0 dBFS, as radiod's other drivers |
| `snapshots` | the raw ADC snapshots for radiod's wide spectrum (default `yes`) |
| `keep-slices` | leave host slices kbridge already has (its configured `[host]` slices) alone. By default the driver deletes them to free their DDCs and link capacity. |
| `samprate` | the ADC clock, `66666600` (KiwiSDR), `122880000` (Web-888) or `125000000` (FlyDog), used only if kbridge doesn't answer when radiod starts. With it, radiod starts anyway and the driver keeps trying to connect. Without it, radiod's start fails. |
| `ddc-gain` | dB: overrides the DDCs' design gain (below). Not normally needed. |
| `description`, `library` | as for radiod's other drivers |

radiod's `blocktime` and `overlap` should stay at their defaults (20 ms, 5). The driver needs the slices' rates to be
multiples of a unit that divides radiod's block exactly; it says so at start if they don't.

Run radiod with enough UDP receive buffer: the driver asks for 32 MB and logs a warning if it gets less than 4 MB
(raise `net.core.rmem_max`, or give radiod `CAP_NET_ADMIN`).

### Examples

Both were run on a KiwiSDR with 13 DDCs for the host; the driver's plan matched what ran.

**The CW and digital parts of every band, at 12 bits** (IARU Region 1's band plan; FT8, FT4 and WSPR included):

    [global]
    hardware = kiwi
    status = hf.local

    [kiwi]
    device = kiwi
    address = 192.168.1.50
    bands = 2200m 630m 1.81M-1.91M 3.5M-3.6M 60m 7.0M-7.1M 30m 14.0M-14.101M 17m 21.0M-21.151M 12m 28.0M-28.225M
    bits = 12

12 slices, 39.8 Mbit/s (SPI 17.0 of 39, lanes 22.8 of 45). It is chosen so each DDC carries all it can at no extra cost:

- Only DDCs 0..3 go narrower than 104 kHz (down to 52); on the others 104 kHz is the least, and costs no more than
  a narrower band would. The four smallest bands take DDCs 0..3 (2200 m, 630 m, 60 m and 30 m, each whole in
  52 kHz).
- Every other band fills its 104 kHz: 160 m to 1.910 MHz, 80 m's CW and digital part, 40 m to 7.100 (FT8 on 7.074 and
  some room above), 20 m's up to the beacons on 14.100, and 17 m and 12 m whole, since they are only 100 kHz wide.
- Only 15 m (to the beacons on 21.150) and 10 m (CW, digital and beacons to 28.225) cost more than 104 kHz.

That leaves half the links free: room for the Kiwi's web listeners' own DDCs, and SPI below the ~33 Mbit/s above
which kbridge holds off GPS satellite searches.

**Every band whole, at 12 bits**, with 10 m from 28.0 to 28.66 MHz (CW, digital, beacons and the busy part of SSB):

    bands = 2200m 630m 160m 80m 60m 40m 30m 20m 17m 15m 12m 28.0M-28.66M
    bits = 12

12 slices, 82.0 Mbit/s: both links full (SPI 38.1 of 39, lanes 43.9 of 45), and SPI above 33 Mbit/s, so a Kiwi
without a GPS fix doesn't search for satellites while it runs. Wider than this needs fewer bits: `bits = auto` takes 8
for the whole of 80 m (to 4.0), 40 m (to 7.3) and 10 m (to 29.6) as well (83.5 Mbit/s, [What fits](#what-fits)).

### The slices of a Web-888

`kiwi.so` works with a Web-888 as it does with a KiwiSDR; nothing in `[kiwi]` differs but the address. With
`mode = slices` in the board's `[kbridge]` there are 12 receivers, each up to 2.7 MHz wide, shared with its web
listeners; with `mode = wideband`, 8. The budget is what gigabit Ethernet carries (900 Mbit/s), so there is no reason to go
below 12 bits. Use it when the network can't carry the whole band, or the PC can't transform it.

Tested with a Raspberry Pi 5 running radiod: nine bands from 80 m to 10 m, 571 FT8 decodes in three time slots, no gaps.

## What it logs

At start, the plan: each slice's band, the centre it asks for, the DDC's usable width and sample rate (from its
decimation R), its bits, link and cost, and the total against kbridge's budget. Once kbridge has answered for every
slice, what runs: the same with what kbridge granted (and on which DDC), or why a slice was refused. The running
table is logged again whenever that changes (a refused slice granted later, a reconnect).

    kiwi: bits = auto: 12 bits per sample
    kiwi: plan: 12 slices, 67.9 Mbit/s (with 2.8 for the snapshots) of kbridge's 84 (and 13 DDCs)
    kiwi:   slice  band (MHz)                 centre (kHz)  DDC: usable width, rate     R  bits  link    Mbit/s
    kiwi:       0  0.1357-0.1378                   136.760      52.2 kHz,    65.2 kS/s  511    12  SPI       1.6
    ...
    kiwi:      11  28.0000-28.2000               28100.000     203.6 kHz,   254.5 kS/s  131    12  SPI       6.2
    kiwi: links: SPI 30.9 of 39 Mbit/s, lanes 36.9 of 45
    kiwi: running: 12 of 12 slices, 67.9 Mbit/s with the snapshots
    kiwi:   slice  band (MHz)                 centre (kHz)  DDC: usable width, rate     R  bits  link    Mbit/s  DDC
    kiwi:       0  0.1357-0.1378                   136.760      52.2 kHz,    65.2 kS/s  511    12  SPI       1.6    0
    ...

## What fits

kbridge decides what it can serve, and says how much in its info record, which the driver reads: on a KiwiSDR 39 Mbit/s
on SPI and 45 on the lanes, 84 in all, of which the full-band snapshots take 2.8 (kbridge before 2026-12-07 said 40
and 87, more than SPI carries without dropping data); on a FlyDog 52 on SPI alone. The host also gets only as many DDCs
as the Kiwi's `[pool]` gives it (`host_ddcs`). A slice's cost is its sample rate (the usable width / 0.8) times 24.4
bits per sample at 12 bits, 20.5 at 10 and 16.5 at 8.

- The plan counts all of that, and warns when the total or the number of slices is more than kbridge has.
- With `link = auto` the driver splits the slices between the two links itself, trying every split for the one
  that leaves the most room. (kbridge, placing them one at a time, now moves one of the host's slices to the other link
  when neither has room for the next; the driver's split avoids even that brief gap.)
- When kbridge refuses a slice ("over budget", "link full", "no DDC free"), the running table says so and the driver
  asks again every 30 s. That band is silent meanwhile; the others are unaffected.
- Bands narrower than about 80 kHz need one of DDCs 0..3 (2200 m, 630 m, 60 m, 30 m); the driver asks for those
  first, narrowest first. Wider ones up to 104 kHz ask for 104 kHz and take any DDC. With more than four narrow
  bands, the narrowest four get DDCs 0..3 and the plan gives the rest 104 kHz from the start (the log says which).
- With SPI's slices over about 33 Mbit/s, kbridge doesn't search for GPS satellites (each search stops SPI for a few
  ms, which the FPGA's FIFO can't hold at that rate); it keeps tracking the ones it has. If the Kiwi's GPS matters
  to you and has no fix yet, keep SPI below that until it has one, e.g. with `:lanes` on a band or two.

Measured on a KiwiSDR (13 DDCs for the host):

| `bands` | Slices | Bits (auto) | Mbit/s | Result |
| --- | --- | --- | --- | --- |
| `ham` | 12 | 12 | 68 | all running; no loss, no gaps |
| `ham 5.9M-6.2M:10 9.4M-9.9M:8` | 14 | 12, 10, 8 | 86 | 13 running: one more slice than DDCs |
| `2200m 630m 1.8M-2.0M 3.5M-4.0M 60m 7.0M-7.3M 30m 20m 17m 15m 12m 28.0M-29.6M` (every band at its widest anywhere, 10 m to 29.6) | 13 | 8 | 83.5 | all running, SPI 38.8 of 39, lanes 44.7 of 45; 5 minutes with no data dropped on the Kiwi (the GPS search held off) |
| the same with 10 m to 29.7 | 13 | 8 | 85.8 | more than the links carry: 12 m refused |

(The Mbit/s include the snapshots' 2.8.) The few gaps left in those runs came with datagrams lost on the network
between the Kiwi and the PC.

kbridge serves one host client, so the driver can't run alongside the HPSDR bridge or kradio on the same Kiwi.

## Levels

The slices are scaled to the ADC's units from the DDC's design gain (`gateware/stream/wb_ddc.v`):
- the ADC sample, left-justified to 18 bits;
- the mixer (unity gain);
- the CIC: R^5 over its shift, i.e. 32 × 2^frac(5 log2 R);
- the CIC-compensating FIR (DC gain 222453/2^18);
- the output shift (8 − gain step).

At 14 bits and gain step 0 that is +4.6 dB. On a KiwiSDR, comparing each slice's band power with the raw ADC
snapshots gave the same value: they agreed to within 0.2 dB at every R from 30 to 511, with and without an antenna.
Run radiod with `-v` and the driver logs this comparison every minute (the first after 15 s).

## Timing

Each slice's samples are placed by the capture time of their ADC tick, using kbridge's time frames for the ADC clock
and the DDCs' delays (GPS-measured when the Kiwi has a GPS fix, its system clock otherwise). The bands are therefore
time-aligned with each other and with the snapshots, and the block rate follows the Kiwi's clock.

A slice that falls more than 150 ms behind the others is given zeros for the blocks it misses, and picks up again from
its next samples. If nothing arrives for 2 s (the Kiwi away), the driver publishes blocks of zeros at the block rate
so radiod keeps running. After 5 s it reconnects, and asks for its slices again.

## Limits

- **Lost datagrams:** one costs the rest of its link frame (up to one SPI transfer, 64 KB) for every slice on that
  link, because the stream resynchronises at the next frame. The gap is filled with zeros, so levels, timing and
  phase are unaffected. kradio behaves the same. On a clean LAN there were no losses.
- **No retuning:** `kiwi_tune` does nothing, because the whole span is always there. To cover other frequencies,
  change `bands` and restart radiod.
- **FlyDog:** the driver handles its 125 MHz clock and 16-bit ADC, but it has only been tested on a KiwiSDR and a Web-888.

## CPU

On a Ryzen (AVX2), the driver's single thread used 5–9 % of a core for 4–5 slices on a KiwiSDR (up to 4.7 MS/s),
and 12–14 % for six slices including three 1.2 MS/s ones. That covers decoding, resampling, the per-slice FFTs and
writing the blocks. radiod's own input FFT, which would otherwise be its largest cost, doesn't run.

## Tests

    radiod/test/run.sh /path/to/ka9q-radio                 # against a fake kbridge: clean, loss and reconnect
    radiod/test/run.sh /path/to/ka9q-radio 80 real 192.168.1.50 "5.9M-6.2M 40m 20m"   # against a real Kiwi

`kiwi_test` links the driver with radiod's own `filter.c`. It runs the driver as radiod does (setup, radiod's input
filter, startup) and tunes channels as `radio.c` does.

- **Against the fake kbridge:** kbridge's protocol over loopback, with tones at true time, an ADC 3 ppm fast,
  capture delays, a random NCO phase per DDC, the DDCs' design gain, 12-bit mantissas and ADC snapshots. Per tone,
  it checks SNR, level against radiod's own sample path, and phase continuity between blocks, across single slices,
  a narrow slice and a band split into three. It also checks that the snapshots reach radiod's time-domain buffer and
  that no blocks are dropped. It does this three ways: clean, with 1 datagram in 2000 lost, and with kbridge dropping
  the host mid-run.
- **Against a real Kiwi:**
  - The driver's level check.
  - Dropped blocks.
  - CPU.
  - Each range band's spectrum from the blocks against the ADC snapshots', both as-is and mirrored. It must match
    as-is, which proves the slices aren't mirrored. On broadcast bands the correlation was 0.81–0.88, against about 0
    mirrored, with the strongest station at the same frequency.

## web888.so: a Web-888's whole band

A Web-888's FPGA can send half of its ADC's 0–64.8 MHz in one piece: 64.8 MS/s (an RX888's rate), real, 14 bits with an exponent for
each block of 816 samples. `web888.so` puts those samples in radiod's input filter, as an RX888's driver does, so radiod
does its own large FFT and channels can go anywhere in the half, with no bands to choose. Lost datagrams are replaced
with zeros, so sample timing never slips. It builds against unmodified upstream ka9q-radio.

The board needs `mode = wideband` in `[kbridge]` (the default) and the matching FPGA image. The driver asks kbridge at
start and refuses a board without the stream. The Web-888's own web page goes on working meanwhile.

    [global]
    hardware = web888
    status = hf.local
    fft-threads = 2                 # see below

    [web888]
    device = web888
    address = web-888.local         # the Web-888 (kbridge)

| Key | Meaning |
| --- | --- |
| `address` | kbridge's host name or address (default `web-888.local`). Unlike in `[kiwi]`, the port is a key of its own. |
| `port` | kbridge's port (default 9073) |
| `half` | `low` (default): 0–32.4 MHz, usable to 31.3. `high`: 32.4–64.8 MHz, usable from 33.5, for 6 m. **`high` has only been tested in simulation.** |
| `gaincal` | dBm at the antenna for 0 dBFS, as radiod's other drivers |
| `rcvbuf` | the UDP receive buffer to ask for, MB (default 64) |
| `latency` | seconds from the antenna to the datagram's arrival (default 0.0006), used only for the capture times of an UberSDR radiod |
| `samprate` | accepted and ignored: the driver takes the rate from the board, 64.8 MS/s (61.44 from a kiwi-offload from before 30 December 2026). UberSDR reads this key and needs `64800000` |
| `description`, `library` | as for radiod's other drivers |

### What the PC needs

- **A gigabit path with nothing else on it.** The stream is 930 Mbit/s of the 957 a gigabit link can carry in
  such datagrams, so anything else crossing the same links, even briefly, can cost some. Connect both to one good
  switch, or to each other. Tested through a home network: runs of a minute or more without a loss, and others with bursts
  of up to 0.02 %, which the driver fills with zeros.
- **Receive buffers.** The driver warns below 8 MB: raise `net.core.rmem_max`, or give radiod `CAP_NET_ADMIN`.
- **FFTW wisdom for `rof1620000`**, radiod's input FFT here and an RX888's at 64.8 MS/s, so wisdom made for one on the same
  computer fits. radiod must do 50 a second. A Raspberry Pi 5 is near its limit: with "patient" wisdom made on another Pi 5
  it managed 54 while idle and fell behind once the stream ran. With a plan measured on the computer itself it managed 70,
  and kept up:

      fftwf-wisdom -n -v -m -T 1 -o wisdom rof1620000      # "measure": 11 minutes on a Pi 5

  Name the file with `wisdom-file =` in `[global]`, and set `fft-plan-level = measure` there too: radiod asks for "patient"
  plans unless told otherwise, and ignores these. Leave out both `-m` and that line for "patient" wisdom, which takes hours.
- **`fft-threads = 2`** in `[global]` on a computer like the Pi 5. Three are slower there.
- **CPU for the driver itself:** about 40 % of one core on a Pi 5, half of it receiving the 79,500 datagrams a second. radiod's FFT
  is the larger part: two threads at about 83 % each.

**Update the driver with the board.** A `web888.so` or `kiwi.so` from before 30 December 2026 doesn't know the 129.6 MHz clock:
rebuild both (`radiod/build.sh`) when you update a Web-888.

With these, a Pi 5 decoded FT8 on four bands at once in the evening, 267 messages in three time slots, with no gaps in the audio.

### Levels, clock and limits

- **Attenuator and ADC gain:** the driver asks the board for them every 5 seconds and corrects radiod's levels, so a signal
  reads the same after a change (measured: within 0.3 dB on two medium-wave stations). Until then, up to 5 seconds, levels
  are off by the change; that includes changes `rf_attn = auto` makes.
- **ADC clock:** the driver asks the board for its GPS-measured clock when it connects and every 10 seconds, and radiod's
  tuning follows it while it runs, so it doesn't matter which is started first. In a test that began with the clock 3 ppm
  wrong, a broadcast carrier at 12 MHz went from 2.7 ppm off to within 0.1 ppm once GPS had measured the clock.
- **Mode:** when the board is switched to slices, the driver says so and waits, leaving the board free for another host. It
  connects again by itself when the whole band is back. It fills the time in between with zeros (up to 20 s), and while
  catching up it can lose about a second more, logged as `times the ring was full`.
- **EXT CLK**, in or out, is set on the board, not here: [README, Web-888](../README.md#web-888). Neither changes the
  sample rate radiod sees.
- **No retuning:** the whole half is always there. To change halves, edit `half` and restart radiod.
- **One host at a time**, as on the other boards: not together with `kiwi.so`, the HPSDR bridge or krec.
- **VHF** isn't supported yet.
- `radiod/test` covers `kiwi.so` only. `web888.so` has been tested against the real board.

It logs gaps, unexpected blocks and the ADC's peak once a minute when something was lost (always with `-v`), and
reconnects by itself after 3 s without data.
