# krec

krec records amateur bands from a KiwiSDR or a FlyDog SDR running kiwi-offload, and lets you listen to them, live
or later, through kweb's own demodulators. It runs on macOS, Windows and Linux, with a GUI or headless.

It takes each band as one slice of the Kiwi's I/Q stream (kbridge's host protocol, TCP and UDP port 9073). Every
band is cut to its own width and bit depth, and nothing is resampled. A file holds exactly what the Kiwi sent, with
the band's frequency and the GPS time of its first sample.

Its sibling, **kdiversity** ([kdiversity/README.md](kdiversity/README.md)), takes two receivers (KiwiSDRs running
kiwi-offload, or UberSDRs) as one: null an interferer, peak a station, and decode FT8, FT4 and WSPR from both. It is
released beside krec.

## The GUI

Run `krec` with no arguments.

- **Record.** Pick the Kiwi and a folder, then the bands (IARU Region 1, 2 or 3, how much of 10 m, and on a FlyDog
  6 m). For each band, set its edges and bit depth (8 to 16), whether it streams ("on") and whether it is recorded
  ("rec").
  - The calculator shows each band's decimation R and rate, what the plan costs on the Kiwi's links against your
    own ceiling, and which receiver each band gets. It warns about anything kbridge would refuse. Its figures are
    the board's, from what kbridge reports about itself (until it has answered, a KiwiSDR's):

    | | KiwiSDR | FlyDog SDR |
    |---|---|---|
    | ADC clock | 66.6666 MHz | 125 MHz |
    | Frequencies | 0–30 MHz (its input filter; kbridge tunes to 33.3) | 0–62.5 MHz, 6 m too |
    | Largest R, DDCs 0–3 / the rest | 511 / 256 (one slice narrower than ~104 kHz needs DDCs 0–3) | 1023 / 511 (~98 kHz) |
    | Widest slice (R 18) | 1.48 MHz | 2.78 MHz |
    | Receivers (DDCs) | 14 (v27 image; 13 older) | 13 |
    | Links | SPI 40 Mbit/s, lanes 45, 87 in all | SPI 52, no lanes |

    The same width costs more on a FlyDog (52 kHz is R 961 there, 65 kS/s), and everything shares its one link: a
    whole band plan at 12 bits is over its 52 Mbit/s, at 8 bits it fits.
  - The disk line shows the free space on the folder's disk and how long it lasts at this plan's rate. Recording
    stops cleanly when free space falls below your limit (10 GB or 5 % by default).
  - Configurations: save the whole setup under a name, load it, export it or import it.
  - **Schedule…** records a saved configuration at set times: once (from - to), weekly (chosen days, a start time
    and a length), or a contest weekend (Saturday 00:00 to Sunday 23:59 UTC) in one click, in UTC or local time. It
    shows when each runs next and how much disk the window needs against the free space. While a schedule
    records, the Record tab shows its configuration. A recording you started yourself is never interrupted: a
    schedule due meanwhile starts when you stop, if its window is still open. Stopping a scheduled recording ends
    it until its next window.
  - **If the Kiwi goes away** (kbridge restarted, the Kiwi rebooted, the network down), krec closes the files,
    retries after 5, 10, 20 s and then every 30 s, and carries on in new files when the Kiwi is back. Outages are
    shown and logged with their times.
- **Live.** Listen to any band that is streaming, with as many VFOs as you like across the bands. Each VFO has its
  own mode, passband, AGC, noise blanker, notch, noise reduction and squelch, and goes to the left ear, the right ear
  or both. The waterfall is computed on the PC from the I/Q, with an FFT size you choose; zoom and pan it.
  - **Noise reduction** (on what you hear, in Live and in Play; the decoders take their audio before it). Neural
    networks trained on radio audio ([HamNoise](https://github.com/e04/HamNoise), built in), one kind for Morse and one
    for voice, each in two sizes:
    - **NR: voice** and **NR: CW**: the larger networks. On real receiver noise, SSB voice gained 5 to 9 dB with its
      intelligibility up at every level, and 25 wpm Morse 9 to 12 dB (key-down over key-up from 3 dB to 16 dB for a
      signal 6 dB under the noise in 600 Hz). 12 to 30 % of one core each (an Apple M-series to a Ryzen 3900X); two
      can run at once (a third VFO gets the small one), and a machine that can't keep up lets the audio through
      uncleaned rather than fall behind.
    - **NR: voice (light)** and **NR: CW (light)**: the small networks: 5 to 7 dB, for next to no CPU.
    - The slider is how much of the cleaned audio is heard (the rest is the audio as it came).
    - They keep what they were trained to keep: neither is for music or data. The audio they return reaches to
      4.3 kHz. Measured against them and left out: DeepFilterNet3 (made SSB-width voice worse and muted Morse: it is
      trained on full-band speech) and libspecbleach's adaptive denoiser (4 dB on voice, 0 to 5 dB on Morse).
  - **Decode FT8 · FT4 · WSPR**: tick the bands to decode (or All). Each band is decoded on every dial in it as the
    periods end, and the band in view shows its decodes, an area a mode; click one to tune the selected VFO to it.
  - **Decode CW** on a VFO (on by itself in CW mode): the CW decoder of UberSDR's morse panel (see
    [Decoding](#decoding)), its text under the VFO, the surer the brighter.
- **Play.** A browser by day, like a CCTV recorder: one row per band against UTC or local time. Click a moment to
  play it, or switch band at the same moment.
  - The player has the same demodulators, waterfall and tuning as Live, and the same CW decoder.
  - **Decodes**: FT8, FT4 and WSPR on every dial in the recording, an area a mode, found in the background when it
    opens (many times faster than real time). "As it plays" shows each period's decodes once playback has passed it,
    as a receiver would; click one to play from its period, tuned to its dial.
  - **Decode day** decodes every recording of the day shown; **Find** searches every decoded recording for a
    callsign. The timeline marks the periods with decodes.
  - **Export as WAV** turns a KIQ recording into a WAV for other software.
  - `krec FILE` opens the window with that recording playing; `krec --start` opens it with the Record tab's session
    started (at login, say).

## Decoding

krec decodes with the same code as UberSDR and its skimmer, built in (nothing else to install):

| What | Decoder | Where |
|---|---|---|
| FT8, FT4 | ubersdr_wsprd's (jt9's decoders: its decodes, to the bit), FT8 with its neural network (level 1, depth 2: the skimmer's defaults) | Live (the bands ticked) and Play: every FT8 / FT4 dial |
| WSPR | ubersdr_wsprd's wsprd (`-C 500 -o 4 -d`, the skimmer's depth) | Live and Play: every WSPR dial |
| CW | UberSDR's morse panel's decoder (the skimmer's `cw-decoder`): the CW neural network, any speed, any note from 400 to 1200 Hz | Live and Play: a VFO's audio |

- A recording is decoded on its own time: each FT8, FT4 and WSPR period is cut where it starts by the GPS time of
  the samples, so every decode has the UTC it was sent. The spots are kept beside the recording
  (`KO_..._IQ.kiq.spots.json`), so a recording is decoded once; one still being recorded is decoded as far as it goes,
  and again as it grows.
- The neural networks run through Microsoft's ONNX Runtime, which each package carries (macOS: inside the app;
  Windows: beside krec.exe, with the Visual C++ runtime it needs; Linux: krec's lib folder). Without it, CW still runs
  (the network's forward pass built in, with more CPU) and FT8 decodes as WSJT-X does, without its network.
- Like the released ubersdr_wsprd binaries, the Windows and Linux x86-64 builds need a CPU with AVX2 (2013 on).

## Recordings

Files go into `<folder>/YYYY/MM/DD/` by UTC date. A new file starts at UTC midnight, and every N minutes if you ask.
Names look like `KO_20261129_081530Z_14175000Hz_20m_12b_IQ.kiq`: the start time in UTC, the centre frequency, the
band and the bit depth received.

| Format | What it is | Size, compared with WAV | Opens in |
|---|---|---|---|
| **KIQ** (default) | the Kiwi's packed groups, exactly as received | 76 % at 12 bits, 64 % at 10, 52 % at 8 | krec (or export to WAV) |
| **WAV** | 16-bit stereo (I left, Q right) at the slice's own rate; RF64 past 4 GB | 100 % whatever the bit depth | any SDR program (SDR#, HDSDR, SDRuno …) |

Both formats are lossless. Both carry the same metadata: frequency, band edges, the exact sample rate (the
GPS-measured ADC clock / 2R), bit depth, the UTC time of the first sample and its source (GPS or system clock), and
any samples that never arrived. Missing samples are written as zeros, so time stays exact. A WAV also has an `auxi`
chunk, so other programs show its frequency.

Writes are buffered at 4 MB per file, so the disk sees large sequential writes. A file cut short by a crash or a
power cut still opens, to its last sample.

## Headless

```
krec configs                                   the configurations saved in the GUI
krec plan    --config "My Kiwi"                 what it costs, and whether the Kiwi takes it
krec record  --config "My Kiwi"                 record with it until stopped
krec record  --config contest.json --bits 10 --dir /srv/rec --secs 172800
krec record  --kiwi kiwi.local --bands "160,80,40,20,15,10" --band-bits "160 m=12" --format kiq
krec decode  --dir ~/krec                       FT8, FT4 and WSPR in every recording (or name files); spots beside each
krec schedule                                  run the schedules made in the GUI, until stopped
krec schedule --list                           the schedules, and when each runs next
krec play    FILE --freq 7074000 --mode usb --out audio.wav
```

- `--config` takes a configuration saved in the GUI, by name or as a `.json` file. Any other option overrides it:
  `--kiwi`, `--port`, `--dir`, `--bands`, `--bits`, `--band-bits`, `--region`, `--ten`, `--six off|cw|500` (6 m:
  50.0–50.35 or 50.0–50.5 MHz), `--cap`, `--split`, `--format kiq|wav`, `--min-free-gb`, `--min-free-pct`,
  `--keep-standing`, `--secs`.
- `plan` and `record` ask the Kiwi (`--kiwi`, or the configuration's) what board it is and what it allows, and plan
  with that; so does every recording, scheduled ones too, before it starts. `krec plan --board kiwisdr|flydog` plans
  offline with that board's usual limits (without an answer or `--board`: a KiwiSDR's).
- `krec schedule` reads the schedules file again whenever it changes, so schedules edited in the GUI take effect
  without a restart. Run schedules either there or in the GUI, not both: the Kiwi takes one PC program at a time.
  For unattended recording, prefer the service: a minimised window may not run a schedule on time.
- Ctrl-C, SIGTERM or SIGHUP stops cleanly, with every file closed. A second one quits at once.
- On Windows, krec.exe is a GUI program, so opening it shows no console window. A command prints into the Command
  Prompt or PowerShell window it was started from, but the prompt does not wait for it. To have it wait, use
  `start /wait krec record ...`. Task Scheduler is not affected.
- On Linux, krec needs only `libasound` (ALSA), which nearly every distribution has. The graphics libraries are
  loaded only for the GUI.

### As a service

For a fixed recording, the service runs `krec record --config NAME`; to follow schedules, `krec schedule` instead.

- **Linux (systemd):** `contrib/krec.service`. Copy it to `/etc/systemd/system/`, set the user, the path and the
  configuration, then run `systemctl enable --now krec`. Progress goes to `journalctl -u krec -f`.
- **macOS (launchd):** `contrib/uk.krec.record.plist`. Copy it to `~/Library/LaunchAgents/` and run
  `launchctl load` on it.
- **Windows (Task Scheduler):** for example
  `schtasks /Create /TN krec /SC ONSTART /RU SYSTEM /TR "\"C:\Program Files\krec\krec.exe\" record --config C:\krec\contest.json"`.

krec itself reconnects when the Kiwi goes away. The service also restarts krec if it exits, for example when
the disk is full.

## Building

```
cd host/krec
cargo build --release          # target/release/krec (krec.exe on Windows)
cargo test --workspace
```

Everything krec needs is in this repository: the decoders and their models, the noise reduction's networks (HamNoise,
MIT: `ko-nr/third_party/hamnoise`, built into the program), FFTW's release (built here), and
Microsoft's ONNX Runtime for macOS (Apple Silicon), Linux (x86-64, arm64) and Windows (x86-64), each checked by its
SHA-256 (`ko-decode/third_party`). The build puts ONNX Runtime beside krec, so `cargo build` and `cargo run` have the
decoders' neural networks, and `build.sh` puts it in each package. Only Rust's crates are downloaded (crates.io, as
`Cargo.lock` pins them).

It needs a Rust toolchain, a C++ compiler and `make`. On Linux it also needs `pkg-config` and the ALSA and
X11/Wayland development packages.

The workspace has six crates:

| Crate | What it does |
|---|---|
| `ko-proto` | kbridge's host protocol: requests, the stream, unpacking, sample timing, the info probe |
| `ko-plan` | band plans and kbridge's allocation rules (the calculator) |
| `ko-wav` | the recording formats (WAV, KIQ) |
| `ko-dsp` | kweb's DSP, through a small C shim |
| `ko-decode` | the decoders (FT8, FT4, FT2, WSPR; CW), copied from ubersdr_wsprd and ubersdr-skimmer by `ko-decode/sync.sh`, which records the commits in `ko-decode/UPSTREAM` |
| `krec` | the application |

## What it asks of the Kiwi

- **The Kiwi lets one PC program at a time take its I/Q.** That is krec, or the HPSDR bridge, not both at once.
- **`[pool] host_ddcs`** in the Kiwi's `kiwi-offload.conf` sets how many receivers a PC may use. Raise it to 12-14
  (a KiwiSDR has 14 DDCs from the v27 image, a FlyDog 13) to record every band, then restart kbridge. krec reads the value and checks against it.
- **Sample times** come from kbridge's time frames (`KOT1`, opt-in). **The Kiwi's status and limits** come from its
  info probe (`KIWI-OFFLOAD-INF`) and op 10: the board (`board`, `adc_hz`, `narrow_max_r`, `max_r`), the receivers
  (`ddcs`, `narrow_ddcs`, `host_ddcs`) and the links (`spi_max_bps`, `lanes_max_bps`, `total_max_bps`,
  `snapshot_bps`). The ADC clock there is GPS's measurement; kbridge picks R with the board's nominal clock, so krec
  does too. A kbridge without these still works: krec then uses a KiwiSDR's limits and the PC's clock. Each file's
  rate and R are kbridge's own (its slice messages and markers), whatever the plan said.
