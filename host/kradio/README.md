# kradio: the Kiwi's slices as shared-memory I/Q streams

kradio runs on a Linux PC next to the programs that use the Kiwi. It is kbridge's host client (as the HPSDR bridge
is, so one or the other), and it hands each slice to a local program through POSIX shared memory: a continuous stream
of complex float samples at exactly the rate asked for, with capture times from the Kiwi's GPS.

The programs ask for what they want themselves. Each one claims a slot of the shared-memory object and writes a
request (centre, sample rate, usable width, options); kradio gets kbridge to make a slice for it, and gives the slice
back when the program goes. kradio's command line says only where the Kiwi is.

The interface is [`sharedmem.h`](sharedmem.h): generic (nothing in it knows about a Kiwi) and header-only, so other
producers and consumers can be built on it. The consumer it was written for is ka9q-radio's `sharedmem` front-end
driver: one radiod per slice.

```
Kiwi (kbridge) --TCP control, UDP data--> kradio --shared memory--> radiod (sharedmem driver), one per slice
                                                                --> kr_probe, or any program using sharedmem.h
```

## Build and run

    make                                  # build/kradio_<arch>, build/kr_probe_<arch>
    ./build/kradio_amd64 --kiwi 192.168.1.50

| Option | |
|---|---|
| `--kiwi HOST[:PORT]` | the Kiwi running kbridge (port 9073). Required. |
| `--shm NAME` | the shared-memory object (default `/kradio`; one kradio per Kiwi, each its own name) |
| `--slots N` | slots, 1..15 (default 15: kbridge's host slice ids) |
| `--ring N` | samples per slot ring, a power of two (default 1048576: 8 MiB, 4.4 s at 240 kS/s; only slots in use take memory) |
| `--bits N` | mantissa bits on the Kiwi's links when a request does not say (8/10/12/14/16, default 12) |
| `--keep-slices` | leave host slices kbridge already has (e.g. `[host] slices`) alone; by default they are deleted |
| `--debug` | log markers and resampler designs |

Try it with the probe, which asks for a stream and reports on it (rate, gaps, level, capture times, the strongest
carriers against a channel grid):

    ./build/kr_probe_amd64 --freq 9650000 --rate 240000 --seconds 30
    ./build/kr_probe_amd64 --status       # every slot: owner, generation, positions, level, state

## What a consumer asks for

`sm_req_t`: the centre (`freq_hz`), the sample rate (`samprate`, complex samples per second: 1 k to 4 M), the usable
width (`width_hz`, centred, below the rate; 0: 0.8 × the rate) and `options`:

| Option | |
|---|---|
| `bits=8\|10\|12\|14\|16` | mantissa bits on the Kiwi's links: fewer bits, more slices fit (see the README's link budget) |
| `link=auto\|spi\|lanes` | which link the slice takes (default: kbridge picks the emptier one) |
| `gain=0..8` | the DDC's output gain step (default: kbridge's) |

kradio asks kbridge for a slice whose flat 80 % covers the width, so the rate kbridge picks (the ADC clock / 2R:
66.67 MHz on a KiwiSDR, 125 MHz on a FlyDog) is a little above the width / 0.8, and resamples it to the rate asked
for: exactly, in the Kiwi's GPS-measured time. Samples are scaled to 16 bits (full scale ±32767). A new centre is a
retune (kbridge restarts the DDC: a hole of 2-5 ms, filled with zeros of the right length); a new rate or width starts
the stream again (a new generation).

New slices are not asked for one at a time as requests come in: kradio waits until no new request has come for half a
second, then asks for all of them in the order kbridge's allocator packs best (the narrow ones first: only DDCs 0..3
take them; then the widest first, each on the emptier link). Programs started together (radiods at boot) get the
layout they would have got by asking at once; a program started later gets what fits.

## Time

Every DDC configuration starts with a marker group carrying the ADC tick of its release, SYNC groups keep the group
count exact, and kbridge's `KOT1` frames map ADC ticks to UTC and give the ADC clock measured against GPS. From these
kradio knows when each input sample was captured:

- data that never arrived (a lost datagram, groups the FPGA dropped) becomes zeros of exactly its length, and a
  retune's hole likewise: sample n of a stream is always the n-th sample period after its start;
- the rate is exact in the Kiwi's time, not the nominal clock's (the ADC runs a few ppm off);
- each slot publishes anchors: output sample `anchor_n` was captured at `anchor_ns` (UTC). Any other sample's time
  follows from the rate. A new configuration is anchored at its first sample.

How good the times are is kbridge's time map's: sub-microsecond with a GPS fix (`KOT1` carries UTC as a double, so
in 2026 its resolution is 238 ns), about 0.1 ms on the system clock. With few satellites the map can step between
renewals; the anchors follow it.

## Losses

Datagrams wait in a 64-datagram window for late ones. A missing one that stays missing costs only itself and the
rest of the frame it cut: the datagrams queued behind it are replayed, each DDC's groups are held until its next SYNC
group (one per 128) places them, and the hole is filled with zeros of its exact length.

## CPU

One thread, nothing allocated per packet. Measured on a Ryzen 9 3900X with the use-cases page's heaviest set-up (all
13 slices, every amateur band 2200 m to 10 m, 87 Mbit/s in, 3.26 MS/s out): **5.4 % of one core**, about a quarter of
it the kernel's UDP receive. Where it goes and why it is small:

- datagrams: `recvmmsg`, 64 at a time, after a 2 ms nap so each wake-up takes many (`KRADIO_NAP_US`); only
  out-of-order ones are copied;
- groups: an unpacker per mantissa width, unrolled by the compiler (constant shifts); groups nobody reads are not
  decoded; the lanes go through kbridge's own block decoder (`bridge/klanes_dec.h`);
- resampling (about 40 % of kradio): one polyphase FIR per slot, 256 phases linearly interpolated, taps sized from
  the transition band actually there ((rate − width) / input rate) and the sample bits (typically 32); real and
  imaginary parts apart, so each coefficient is interpolated once for both; 8-wide vector code, AVX2 + FMA picked at
  run time on x86-64; a 32.32 fixed-point position (no floating conversions per sample); each slot run once per 10 ms
  of input;
- consumers are woken by futex once per sleep, only when the samples they wait for are there.

## radiod

ka9q-radio's `sharedmem` front end (`src/sharedmem.c`, with a copy of this `sharedmem.h`; on the `sharedmem-driver`
branch until upstream has it) makes each slice a radiod: one radiod per slice, each with its own config.

```ini
[global]
hardware = sharedmem
status = kiwi40-status.local
data = kiwi40-pcm.local

[sharedmem]
device = sharedmem
shm = /kradio                 # kradio's object (the default)
samprate = 240000             # complex samples/s (required): kradio resamples to exactly this
frequency = 7.1M              # the slice's centre; given, the front end is locked to it
description = kiwi-40m
#width = 192000               # usable bandwidth, centred (default 0.8 x samprate)
#options = bits=12 link=auto  # handed to kradio as they are: bits=, link=, gain=
#slot = 3                     # a particular slot (default: the first free one)
#lock = no                    # channels may retune the slice

[ft8]                         # ordinary channels, anywhere in the slice's usable band
preset = usb
freq = 7074000
```

Pick a rate radiod's filter can divide: multiples of 200 Hz at the default 20 ms block and overlap 5 (240000,
192000, 96000, 48000, ...). radiod finds `sharedmem.so` in its library directory, or through `library = /path` in the
`[sharedmem]` section. A radiod that has no channels gives its slot back (kradio frees the Kiwi's DDC) and claims it
again when one comes; a refusal (a rate or width kradio can't do, no DDC left) stops radiod's start with kradio's reason.

## Tests

    test/run.sh               # its group framing (kr_framing.c), then kradio against a fake kbridge, under the
                              # sanitizers and as built

The fake kbridge speaks the real protocol (both links, three bit depths, a waterfall frame of odd length, a dropped
datagram, a retune, an ADC 3 ppm fast) and makes tones whose phase follows absolute time, so the consumers can check
each block's gain, SNR and capture time (to the nanosecond) against what was sent. A second consumer blocks in
`sm_wait` (the futex path). `kr_test <kradio> 15 bench` runs the 13-slice skim and reports kradio's CPU.
