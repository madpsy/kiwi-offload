# kdiversity

kdiversity is a diversity receiver built from two receivers at the same place, each on its own antenna. Either receiver
can be a **KiwiSDR** (or FlyDog) running kiwi-offload, or an **UberSDR**, so a mixed pair works too. It puts both
receivers' I/Q on one timeline and keeps them in phase. You can then:

- **null** something both antennas pick up (a local noise source, an interfering station);
- **peak** a wanted signal (the two add in phase: up to 3 dB against unrelated noise, more against fading);
- listen to **A**, **B**, or **A in one ear and B in the other**.

It runs on macOS, Windows and Linux.

## The problem it solves

Each receiver samples with its own clock. Even GPS-corrected, two Kiwis differ by a few hundredths of a ppm, and the
crystals wander. A Kiwi against a GPSDO-locked UberSDR differs by about 1 Hz at 10 MHz. At 14 MHz, 0.02 ppm turns the
phase between two receivers a full circle every few seconds. A null needs that phase steady to a degree or two: 1°
allows about 35 dB, 5° about 21 dB.

The fix is a **reference**: a steady carrier that both receivers hear. The leak of a GPSDO's 25 MHz output into the
antennas is ideal. Each receiver follows the carrier's phase. The phase difference between the receivers drifts in
proportion to frequency, so the drift measured at 25 MHz, scaled by f_listen / 25 MHz, is the drift at the listening
frequency. kdiversity removes it from receiver B before combining.

The carrier doesn't need to be accurate or stable. It only has to be the **same** carrier at both receivers.

## What you need

- **Two receivers.** Each one is either:
  - **a KiwiSDR or FlyDog running kiwi-offload**, with time frames (any kbridge from late 2026). kdiversity becomes
    its host client, so krec or the HPSDR bridge can't use it at the same time. kweb keeps working.
  - **an UberSDR**, at its web port (8080). kdiversity is an ordinary listener there, with two channels:
    - the **listening channel**: `iq48` to `iq384`;
    - a 12 kHz `iq` channel on the reference, as a second VFO.

    The wide I/Q modes need this machine to be on the UberSDR's bypass list, or its bypass password (there's a field
    for it).
- **A reference carrier both receivers hear well**: 40 dB or more in 1 Hz.
  - 25 MHz from a GPSDO is the default. A little coupling is enough: the test Kiwi gets about −64 dBFS from stray
    leakage, and the test UberSDRs −44 to −47 dBFS.
  - Any strong, steady, **local** carrier works: set its frequency in the window. A distant station's skywave carrier
    arrives at two antennas with a phase between them that wanders, which would be taken for drift.
  - Avoid a frequency where something else, such as a time station, sits on top of it.
- **Recommended for Kiwis: manual clock correction.** In `kiwi-offload.conf`, `[kbridge]`, set
  `adc_clock_ppm = <the value GPS measured>`. With GPS correction, kbridge retunes every DDC whenever its estimate
  moves 0.02 ppm. Each retune restarts the slices and briefly upsets the phase. The window warns when a Kiwi tunes
  that way.

Each Kiwi gives kdiversity two slices:
- the **reference slice**: narrow, centred on the carrier;
- the **listening slice**: 48 to 384 kHz.

On a KiwiSDR, slices narrower than about 104 kHz need DDCs 0–3. The reference is one of those, and so is a 48 or
96 kHz listening slice.

## Using it

1. Run `kdiversity`.
   - For **A** and **B**, choose **KiwiSDR** or **UberSDR** and enter the host (host or host:port). For an UberSDR,
     add the password if it needs one.
   - Set the **Reference** frequency and press **Connect**.
   - Leave B empty to test the chain with one antenna: a Kiwi runs as both receivers, an UberSDR as two sessions. Null
     should then give a deep, steady null.
2. **Check the reference panel.** Each receiver shows a picture of its carrier (±250 Hz), with level, SNR and offset.
   Underneath is the verdict, worked out from the carrier's measured phase noise:
   - **✓ Good**: the phase error it adds at your listening frequency, and the null depth that allows (better than
     −30 dB).
   - **⚠ Usable**: limits a null to between −20 and −30 dB.
   - **✗** and the reason: not found, faded, or too noisy. **A + B is then paused**: you hear A alone, and Null, Peak
     and the automatic modes are off. It starts again by itself once the reference is good on both receivers.
3. **Tune.** Click the waterfall or type in the dial (Enter or **Go** takes it); the receiver is kweb's (modes, AGC,
   NB, notch). **NR** is krec's: neural networks for voice and for Morse on what you hear (see krec's README), on
   each ear separately in A-left/B-right.
   - Tuning outside the listening slice moves the slice on both receivers. That resets the phase setting, and the
     window asks you to press Null or Peak again.
4. **Null or Peak.** Put the passband on what you want to cancel (or keep) and press **Null** (or **Peak**).
   - **Keep adjusting** (null / peak) re-computes continuously. It follows a changing noise, fading, and slice moves.
   - Fine tuning: the **B gain** and **phase** sliders, or drag the point in the circle (distance = gain, angle =
     phase).
   - The circle also shows the passband as it is now. Its shading is what each setting would let through against A:
     the bright well is the null (the brighter, the deeper), red is louder than A. A ring marks where Null would put
     the point and a cross where Peak would; the ring trails its last ten seconds. The chart under it is the null's
     phase (dots) and the phase in use (line) over the last minute. A local noise holds still; a station by skywave
     wanders. All this is for one weight over the whole passband: Null and Peak then shape it by frequency, and reach
     deeper.
   - **Reset** puts B at A's level in the passband. A fresh connection starts that way: a Kiwi and an UberSDR differ by
     20 dB or so in sample scale.
5. **Read the meter line.** "In the passband" shows:
   - the levels of A, B and the output;
   - how far the output is below A;
   - how alike A and B are (coherence). A null can only remove what is alike: 90 % allows about 10 dB, 99 % 20 dB,
     99.9 % 30 dB.

6. **Decode** (FT8, FT4 or WSPR). Choose the mode beside the slice. The receiver goes to USB with the decoder's
   passband; the mode's usual dials inside the slice appear as buttons that tune there. The decodes come in the
   **Decodes** window, a window of its own (move it, resize it, close it and reopen it with **Decodes**), a cycle at a
   time, newest first, with search and "CQ only". These are krec's decoders, the same as ubersdr-skimmer's (FT8 with
   its neural network), fed as the skimmer feeds them (see "Decoding with two receivers"). Beside the mode: the
   **depth** (fast, normal, deep; default deep) for FT8 and FT4, and the FT8 network's level (**NN 1**, the default,
   or **NN 2**, about 0.5 % more decodes for more CPU). With two receivers, "A + B decoded as" offers:
   - **diversity** (the default): four decoders. They decode A, B, A with B added in and B with A added in, and
     their lists are merged. Each signal gets its own weight, up to +3 dB where both receivers have it. The merged
     list is never shorter than A's and B's together. See "Decoding with two receivers" below for why and how much.
   - **what you hear**: one decoder on the output of Null or Peak. Those are made for one signal; in a band full
     of signals they can cancel some.
   - **Compare A · B · A+B** (in the Decodes window) runs the decoder three times on the same cycles: on A alone, on B
     alone (lined up and drift-corrected, as it's combined) and on what you hear. Each message gets one row with its
     dB in each (a dot where it wasn't decoded), the gain over the better receiver, and a colour:
     - **gained** (green): only A + B decoded it;
     - **A missed / B missed** (blue): one receiver missed it, combining kept it;
     - **lost** (red): A or B decoded it, A + B didn't.

     Above the list:
     - the last cycle's counts, as they come;
     - the running totals since **reset**: decodes each, net against the better receiver, gained, lost, and the
       median SNR gain;
     - a chart of decodes per cycle for A, B and A + B, with what combining made of each cycle (bars) and the
       running net (line).

     Hover the chart for a cycle's figures. With diversity decoding, A + B contains A's and B's decodes, so nothing
     is lost; "gained" is what combining added. "differences only" hides the messages all three decoded. A
     low-confidence decode (`?`) and a hashed call the decoders resolved differently (`<...>` against the call)
     count as the same message.

Settings are kept between runs. `kdiversity --connect [A [B]]` opens the window connected; write an UberSDR as
`uber:host[:port]`.

**Advanced** holds:
- drift correction on/off (turn it off to watch a null drift away);
- the tracking bandwidth (default 5 Hz);
- the averaging for Null, Peak and the meters;
- the automatic fine alignment.

## Without the window

```
kdiversity check A [B] [--ref MHZ] [--freq KHZ] [--width KHZ] [--secs N] [--as-two] [--auto] [--no-drift]
```

This connects and waits for the reference and the alignment. Then it nulls whatever is within ±250 Hz of `--freq`
(once, or continuously with `--auto`). It prints a status line every second, then the null's median, worst and best.

- A or B is a Kiwi's `host[:port]`, or `uber:host[:port]` for an UberSDR.
- `--as-two` treats one Kiwi as two separate Kiwis, which exercises the whole two-receiver path.
- `--no-drift` turns the reference's correction off, to see what it does.
- `--decode ft8|ft4|wspr` decodes with `--freq` as the dial and prints the decodes (diversity decoding; `--heard`
  decodes what you hear instead). `--compare` prints each cycle's counts and differences, then the totals.
  `--depth 1|2|3` (default 3, deep) and `--nn-level 1|2` (default 1) set the decoder. `KDIV_SPOTS=FILE` writes the
  decodes (A's, B's, A + B's) as JSON at the end; `KREC_DEBUG_LEVELS=1` prints each cycle's audio level and how long
  its decode took.

```
KDIV_DUMP=FILE kdiversity check ...      then      kdiversity digitest FILE [ft8|ft4|wspr]
```

`KDIV_DUMP` records A and B' as they are combined, with each sample's UTC. `digitest` replays a recording through
the decoders: A, B, each combined stream, and all four merged. Each is compared with A and B on the same signals, so
a change to the combiner can be judged on real signals. "A through the chain" checks the replay itself: it must
decode exactly as A does.

```
kdiversity combtest FILE --band LO_KHZ HI_KHZ [--peak] [--sig FILE2] [--avg S] [--once T]
```

`combtest` replays a recording through the listening combiner (the analyser, Null's or Peak's weights, the filter) and
measures what really came out, from the output itself:
- **Null** (the default): the passband's power in what is heard against A's, beside what the meters said, and the
  delay left between A and B'.
- **Peak with `--sig FILE2`**: FILE holds a signal plus the band, FILE2 that signal alone at both receivers. The
  weights are worked out from FILE only and the same filters run on FILE2, so the output's signal and noise are known
  apart: its true SNR, beside A's and B's.
- `--once T` presses Null or Peak once at T seconds instead of adjusting all the time.

```
kdiversity uberprobe HOST[:PORT] [KHZ] [SECS] [--mode iqNN] [--scan] [--trace]
```

This opens one channel on an UberSDR and reports the carrier nearest `KHZ` (default 25000: the reference): its offset,
level and SNR. It also reports how the stream's timing held up (gaps, re-anchors) and the server's own power and noise
readings. `--scan` also lists the span's strongest carriers. `--trace` prints every packet whose timestamp strays from
the sample count.

**Do two receivers share an antenna?** Run `check` on the pair and watch "alike". On one antenna the band's noise and
signals are identical at both: 100 % alike, levels fading together, and a deep, steady null. On separate antennas only
some of it is alike.

## How it works

`src/core.rs` is the DSP, `src/net.rs` the Kiwi, `src/uber.rs` the UberSDR, and `src/pcm4.rs` the PCM v4 decoder.

- **Time.** Each sample is placed on its own receiver's timeline, exactly:
  - a Kiwi's ADC tick count (every DDC configuration starts at a known tick, and a sample is 2R ticks);
  - an UberSDR's nanoseconds, counted by samples (1e9 / rate apiece) from a packet's capture timestamp. A timestamp
    within 3 samples of the count is taken as the count; one further ahead is a gap the server left (packets dropped),
    and fills with silence.
- **Lining up.** B's ticks map onto A's as `tick_B = b0 + α (tick_A − a0)`.
  - b0 comes first from the two receivers' times: sub-microsecond for a Kiwi on GPS, about 0.1 ms on NTP. Between
    UberSDR hosts, about 1 ms: their capture latency is not calibrated (1.12 ms between two of the test servers).
  - b0 is then refined from the delay measured between the listening slices. The measurement uses the cross-spectrum,
    and only where it tells something:
    - bins where A and B clearly share a signal, cut into segments of at least 16 bins: wide signals or band noise;
    - one delay slope fitted to all the segments together, with a phase offset of its own for each. Each station
      reaches the two antennas from its own direction, with its own phase between them;
    - left out: carriers (one frequency, no slope) and bins that are mostly a strong signal's window leakage (they
      carry that signal's phase, not their own).

    A large delay is found first, to the nearest sample, as the peak of the cross-correlation; the fit then finds
    what is left. Unwrapping the phase bin to bin alone can't follow one: two receivers 116 samples apart read −32.

    The first good measurement (the fit's error, scaled by its measured scatter, under 0.05 sample, or the delay eight
    times clear of an error under half a sample) is applied in full. After that, "keep lined up" does two things:
    - **A gross offset** (50 µs or more) is applied whole once the median of the last five to nine measurements stands
      five times clear of their own scatter. Two UberSDRs' sample times were found 0.2 to 0.6 ms apart, a different
      figure each session. On fading short-wave stations each measurement of that is only good to tens of
      microseconds, so none is ever "good" by itself. Left in, 0.5 ms turns the phase between A and B a full circle
      every 2 kHz: on a medium-wave station the null was 20 dB shallower.
    - **Slow drift** between the clocks is followed on the median of 6 or more good measurements, when that stands
      clear of how much they actually scatter, and then by half. Receivers whose antennas differ give measurements
      that wander more than each one's own error says, and acting on each would chase that.

    A move that turns the passband's phase by more than a few degrees marks a weight set once as stale (press Null or
    Peak again); one kept adjusted follows by itself.
  - α (B's clock over A's) comes from the clocks the receivers tune with and the reference's frequency difference.
    It is about 15 for an UberSDR's nanoseconds against a Kiwi's ADC ticks.
  - B is interpolated (32-tap Kaiser-windowed sinc, flat to 0.42 fs) at A's sample instants.
- **Drift.** Each receiver measures the carrier's phase every 5 ms: a 10 ms Hann-windowed sum after mixing it to 0 Hz,
  with the mixing then put back.
  - A − B at the same instant is tracked by a second-order loop (ζ 0.707, bandwidth 5 Hz).
  - B's listening samples are rotated by e^{+jD·f_L/f_R}.
  - A fade of under 100 ms (or a lost datagram) is bridged.
  - An outage of over a second marks the phase setting stale, since the carried phase may be a cycle out.
- **Combining, per frequency bin.** Output Y(k) = A(k) + W(k)·B′(k), with bins of about fs / 47 Hz (4096 at most).
  W is run as a filter on B′ (its impulse response kept to half a frame, by overlap-save: about 16 ms of delay). With
  one weight across the band this is exactly A + w·B′.
  - A single weight cancels exactly at only one frequency, because two antennas and receivers never respond quite
    alike across a passband. So Null and Peak give each bin over the passband its own weight. Gain and phase set by
    hand are one weight across the band.
  - **Null:** W = −S_AB / S_BB (Wiener: the least output). On antennas whose responses differ across a station, the
    per-bin null held −36 to −48 dB across a 7 kHz passband in simulation, where one weight managed −12 to −27 dB.
    Each bin's weight is its own as far as the bin holds a signal both receivers share (its coherence), and the
    passband's one weight for the rest.
  - **Peak:** maximal-ratio combining. Each bin's weight is its own as far as the bin holds a signal at all, at
    either receiver (its combined SNR r: r / (1 + r)). Where a signal has faded out of one receiver the two aren't
    alike, and that is where the bin most needs its own weight. On fading broadcast stations this gave up to 0.5 dB
    more SNR than weighing by coherence, and about 1 dB in the deepest fades. With A = s + n_A and B = h·s + n_B, the weight is h*·N_A / N_B =
    S_AB·N_A / ((S_AA − N_A)·N_B), the noise floors N taken from the slice. Each receiver counts by its own SNR, so
    Peak is never worse than the better receiver alone: with B ten times noisier it kept A's 54.6 dB, where equal gain
    would have given 37.6 dB.
  - The cross-spectra are averaged over 4096-point Blackman-Harris frames, for the averaging set in Advanced. A short
    averaging (0.1–0.2 s) follows a changing interferer best. Weights glide over a few frames.
- **What is heard is measured.** With Null's or Peak's per-bin weights, the output's level in the meters, the SNR
  and the null's profile come from the combiner's output itself, averaged as A's and B's spectra are. Worked out
  from the weights it read deeper than what was heard: the weights were fitted to the very spectra they were then
  judged on. With one weight (set by hand) it is worked out, which is exact and follows the sliders at once.
- **What the meters show.** Levels, and SNRs measured the same way for A, B and the output: passband power against
  the slice's noise floor. "SNR: out vs the better of A and B" is Peak's yardstick. A large drop there while nulling
  is the point.
- **The reference's quality.** The phase noise per measurement is σ² = ⟨(second difference of the phase)²⟩ / 6. The
  loop passes 2·B_L·T of it, and f_L / f_R scales it to the listening slice. The resulting phase error ε gives the
  null limit 20·log₁₀(ε).
- **UberSDR.**
  - The handshake is `POST /connection` with a fresh v4 UUID and a User-Agent (the server refuses a socket without
    one), then `/ws?…&format=pcm-zstd&version=4`. The password goes in both.
  - The I/Q is the lossless profile: kdiversity never asks for `min_margin`.
  - **Gain.** UberSDR's I/Q presets have AGC on, which would make the two receivers' gains wander independently.
    kdiversity lets the AGC settle each channel's level (the strongest signal about 15 dB below full scale) for about
    3.5 s, then turns it off, so the gain stays put. It levels a channel again after a retune, or when it clips or
    goes too quiet.
  - **Timing.** A packet's timestamp more than half a packet ahead of the sample count is a dropped packet, and the
    gap is filled with silence. A smaller jump is radiod re-estimating its capture time while the samples run on, so
    the count is kept.
  - A `ping` goes every 20 s.
  - Retuning keeps the channel. A new width reopens it.
- **PCM v4.** A port of ubersdr-iq's reference decoder:
  - the header;
  - the Rice-coded residuals (a unary run of 63 bits is a shift by the whole register, which is zero, as in Go);
  - the integer sign-sign LMS predictor, with its order-16 complex stage in NEON (arm64) or AVX2 (x86-64, chosen at
    run time).

  It is checked bit for bit against ubersdr-iq's eight conformance vectors through both the SIMD and the scalar path,
  on arm64 and on x86-64. 384 kHz I/Q decodes at about 100 times real time.

## Decoding with two receivers

**Fed as ubersdr-skimmer feeds them.** The decoders are ubersdr-skimmer's (the same source, the same network model,
fast subtraction, the 41/47/50 calls a cycle, one decoder a stream carrying its state from cycle to cycle). Their audio
is made as the skimmer makes it (`ftaudio.rs`, its front end ported): the passband shifted to 0 Hz, a short filter
down to 12 kS/s, a sharp one at ±1.7 kHz, held at an RMS of about 1000 in 16 bits over 5 s. That needs IQ at a
multiple of 12 kS/s, which every UberSDR rate is; a Kiwi's other rates go through krec's demodulator, levelled the
same way. Two things mattered: krec's fixed +60 dB decoder gain (right for a Kiwi's raw IQ) clipped an UberSDR's
audio, which cost about a third of the decodes, and at 192 kS/s krec's demodulator lost about 6 % to the skimmer's front
end. Fed this way, at the skimmer's settings (deep), one receiver decodes what the skimmer running on that receiver
does: 1696 to its 1697 over 20 cycles of 40 m FT8 at 48 kS/s, 1085 to 1102 over 14 at 192 kS/s (it used NN 2, we
NN 1), with the same SNRs and DTs (within 0.03 s).

**Why the decoders get their own combiner.** Null and Peak set one weight per ~100 Hz band, which is right for one
signal at a time. In a band of FT8 signals, each 100 Hz holds several stations from different directions, each
reaching A and B in its own proportion. One weight adds one of them in phase and the others at whatever phase they
happen to have, so weak ones partly cancel. On 40 m, Peak decoded 1049 to the better receiver's 1122 over 15 cycles,
and lost 130 messages one receiver had.

The decoders' combiner (`digi.rs`) gives each signal its own weight:
- covariances in 3 Hz bins (FT8; FT4 6 Hz, WSPR 0.75 Hz), averaged over a second and the bins either side;
- the maximum-SNR ratio between the receivers, used only where it can be measured (the bin's SNR from −5 to 0 dB,
  A and B from 5 to 20 % alike, one signal in the bin);
- applied as a filter of at most ±25 ms by overlap-save, with each bin's output scaled to the reference's noise.

Each combined stream keeps one receiver as it is and adds the other in. Choosing a receiver bin by bin failed: the
filter's smoothing adds a signal's A and B parts at an arbitrary phase where the choice changes (−3 dB). Two streams,
one referenced to A and one to B, decoded with A and B themselves and merged, can't lose what either receiver
decodes.

| 40 m FT8, deep | A | B | A or B | **A + B (four merged)** |
|---|---|---|---|---|
| UberSDR 1 + 2 (10 m apart), recording, 16 cycles | 1043 | 1034 | 1130 | **1136** (+93 on the better, +6 on A or B) |
| UberSDR 3 + 1, live, 20 cycles, 48 kS/s | 1696 | 1583 | 1759 | **1779** (+83, +20) |
| UberSDR 3 + 1, live, 14 cycles, 192 kS/s | 1085 | 988 | 1121 | **1130** (+45, +9) |

Most of the gain comes from decoding both receivers; combining adds a little more (up to about 1 %). In the last
two runs, ubersdr-skimmer on UberSDR 3 alone decoded 1697 and 1102.

## How it was checked

- **The PCM v4 decoder** (`cargo test -p kdiversity pcm4`, with ubersdr-iq beside this repository or `UIQ_TESTDATA`
  set): every vector exact, SIMD and scalar, on arm64 (NEON) and x86-64 (AVX2).
- **Simulated receivers** (`cargo test -p kdiversity`):
  - **Two Kiwis 0.05 ppm apart**, with different tuning corrections:
    - With the reference the null holds at −46 dB for 40 s: the limit set by a signal only A hears.
    - Without the reference it is gone within a second.
    - The estimated drift (−1.500 Hz at 25 MHz) and clock ratio (+0.0500 ppm) match the simulated ones.
  - **The other pairs:**
    - two UberSDRs (nanosecond timing, a 12 kHz reference, 192 kHz listening) with 50 µs between their clocks;
    - a Kiwi with an UberSDR (191.6 and 192 kS/s, ADC ticks against nanoseconds, a 3.7 ppm clock difference), 20 µs
      apart.

    Both, with wide noise-like stations from three directions: lined up to within 0.06 µs, and the null held at
    −46 dB.
  - **The reference's quality:**
    - On a weak reference (50 dB in 1 Hz), the live SNR agrees with the search's within 1 dB, and the predicted limit
      (−46.6 dB) matches the null measured (−43 dB with the test's −46 dB floor).
    - A reference too weak at one receiver pauses A + B and refuses Null.
- **Real receivers** (the 25 MHz GPSDO leak; null held once, then left alone):

  | A | B | antennas | alike | null (median, worst) | notes |
  |---|---|---|---|---|---|
  | KiwiSDR | the same Kiwi (`--as-two`) | one | 100 % | −42 dB (198 kHz), −49 dB (25 MHz) | limited by the passband's noise floor |
  | UberSDR 2 | UberSDR 3 | one | 100.0 % | −37.4 dB, −31.6 dB (9630 kHz, 34 s) | hosts' capture times 1.12 ms apart, found by correlation |
  | KiwiSDR | UberSDR 1 | one | 99.9–100 % | −41.7 dB, −31.7 dB (9630 kHz, 23 s) | the Kiwi drifts +1.08 Hz against the GPSDO: corrected |
  | KiwiSDR | UberSDR 1, `--no-drift` | one | 3–17 % | none (+0.5 dB) | the same pair without the reference's correction |
  | KiwiSDR | UberSDR 2 | two | 48–70 % | none | |
  | UberSDR 1 | UberSDR 2 | two | 0.1–84 % | none | 9630 kHz skywave: independent fading, spatial diversity |
  | UberSDR 1 | UberSDR 2 | two (10 m apart) | 98.5–99 % across the sidebands | −43.4 dB median; carrier −52 dB, sidebands −16 to −27 dB (909 kHz, ±5 kHz, 44 s) | the sidebands' limit is the antennas' own difference (1 − coherence ≈ −20 dB) |
  | UberSDR 2 | UberSDR 3 | one | 100 % | −54 dB across ±5 kHz for a minute, down to the noise floor (909 kHz) | |

  Those runs also showed which receivers share antennas: the Kiwi and UberSDR 1 share one, and UberSDR 2 and 3 share another.

## Limits

- **Moving the listening slice** gives each receiver's mixer a new, unknown phase, so Null or Peak has to be found
  again. Tuning within the slice keeps it (apart from the antennas' own differences with frequency).
- **A null is only as deep as the two antennas' signals are alike**, and only as wide as that stays true across the
  passband.
  - Two antennas far enough apart to fade independently (as UberSDR 1 and 2 do on 31 m) can't null a skywave station. A
    local noise source, which reaches both the same way, is the case nulling is for.
  - The same independence is what Peak and the one-in-each-ear mode use.
- **The fine alignment needs a wide signal both antennas share** (band noise, an AM or SSB station's sidebands).
  Carriers alone leave it on the receivers' clocks, and so does a narrow slice holding only FT8 (each signal is a few
  bins wide, from its own direction). That is fine for nulling a carrier, less so for something wide when the sample
  times are 0.2 to 0.6 ms apart (UberSDR hosts: radiod's capture-time estimate) or 0.1 ms apart (NTP). A wider slice
  that takes in a broadcast or SSB station lines up within seconds.
- **A null leaves what isn't alike, and the demodulator's AGC turns it back up to full loudness.** Set AGC to
  Manual to hear a null as the depth it is. Nulling the station you're listening to leaves its remainder; a null is
  for clearing an interferer or a local noise from under something else.
- **Signals spaced exactly evenly** would make the delay measurement repeat at 1 / spacing. Real band content doesn't
  do that.
- **On a Kiwi, kdiversity is the one host client**: while it runs, krec and the HPSDR bridge can't use that Kiwi.
- **ubersdr-iq's licence.** The decoder is a port of ubersdr-iq (AGPL-3.0) into this GPL-3.0-or-later code. That is
  for the copyright holder to settle.
