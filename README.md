> [!WARNING]
> **Work in progress: not ready for general use.** kiwi-offload is under active development and has been tested on
> one KiwiSDR and one FlyDog SDR only. Its interfaces, configuration and behaviour may still change without notice. Until a stable
> release is announced here, please don't install it on a receiver you depend on. If you want to experiment, keep
> the official KiwiSDR software ready to restore (`sudo systemctl enable --now kiwid`).

# kiwi-offload

**[Use cases →](https://madpsy.github.io/kiwi-offload/use-cases.html)** what a Kiwi running it can do, set-up by set-up,
drawn as diagrams with measured numbers.

**Install or update**, on the Kiwi (ssh in as `debian`), after reading the notes below. It needs Debian 11 on the
Beagle (a FlyDog: Raspberry Pi OS 11, 32-bit) and stops without changing anything on any other system: upgrade an
older Kiwi first with the [official KiwiSDR process](https://forum.kiwisdr.com/index.php?p=/discussion/3096/debian-11-upgrade-for-kiwis-using-beaglebone-green-black/p1).

    curl -fsSL https://github.com/madpsy/kiwi-offload/releases/download/latest/setup.sh | sudo bash

Run it again to update. `sudo systemctl enable --now kiwid` brings the official KiwiSDR software back
([details](#installing-on-the-beagle-or-a-flydog)). The same command installs on a **FlyDog SDR** (a KiwiSDR clone
on a Raspberry Pi; experimental, see [FlyDog](#flydog-sdr-raspberry-pi)). A **Web-888** has [an SD card image](#web-888).

> **Please read this first.** kiwi-offload is not an update or an add-on for the KiwiSDR software. It replaces the
> whole stack, from the FPGA gateware to the software on the Beagle, with a different architecture. A Kiwi running it
> stops being the KiwiSDR its creator designed: no public listing, no kiwid web interface, no extensions, and none of
> the official support that comes with them. It becomes a wideband receiver for its owner's own use and software.
> The official software stays installed, and `sudo systemctl enable --now kiwid` turns the board back into a KiwiSDR
> at any time. Questions about kiwi-offload belong in this project, not on the KiwiSDR forum.

> **Run it on the same system as the Kiwi it was tested on.** kiwi-offload has been developed and tested only on
> **BeagleBoard.org's Debian 11 (bullseye) Minimal Image 2023-10-07**, Debian 11.8, kernel **5.10.168-ti-r76**
> (armv7l), on a BeagleBone Green with a KiwiSDR 2. Its kernel module (kodma) is built for the running kernel, and the PRU and
> device-tree setup assume that image, so flash that image (or bring your Beagle to the same Debian and kernel)
> before installing. Other images and kernels are untested and may not work at all. (A FlyDog: Raspberry Pi OS 11,
> 32-bit, see [FlyDog](#flydog-sdr-raspberry-pi).)

> **Keep it on your own network.** kiwi-offload is flexible because its capacity is shared, not divided into fixed
> public slots, and that makes it unsuited to being opened to the internet. One listener's wide receiver takes link
> and CPU from everyone else, and kweb admits listeners on what the CPU can take, not on a promised number of
> channels. kbridge's host port (TCP and UDP 9073) has no authentication: it serves the raw stream to one client
> at a time, whoever connects. kweb serves plain HTTP, and its passwords protect only the owner and admin roles. It is
> meant for its operator, on their own network, within the known limits under
> [Bottlenecks](docs/software.md#11-bottlenecks) and [Example configurations](#example-configurations).

Replacement firmware and software for the **KiwiSDR** (1 or 2) that put its whole hardware to work. The FPGA runs new
gateware with up to 14 freely tunable wideband DDCs (13 on a FlyDog). The BeagleBone runs a small bridge (`kbridge`)
that drains them at the SPI link's full rate, plus a lightweight multi-user web SDR (`kweb`). Heavier processing can run on a
separate, faster host on the network. The same release also runs, experimentally, on the **FlyDog SDR**, a KiwiSDR
clone on a Raspberry Pi with a 16-bit 125 MHz ADC ([FlyDog](#flydog-sdr-raspberry-pi)); the rest of this page
describes the KiwiSDR.

The stock KiwiSDR software (kiwid, its web UI and extensions) is not used. The installer disables it, and it can
be re-enabled at any time.

**Built on the KiwiSDR.** None of this would exist without the people who made the KiwiSDR 1 and 2. John Seamons
(ZL4VO/KF6VO) created the KiwiSDR: its FPGA design, the eCPU and its firmware, and kiwid, which is based on OpenWebRX
by András Retzler (HA7ILM). He has kept the project going for years, across both boards, with many FPGA images,
platforms and extensions and a large community of public receivers. Others' work is in it too: Andrew Holme's
software-defined GPS receiver; Christoph Mayer's (DL1CH) GPS, TDoA and CIC compensation filter work (the filters are
behind the new 8-channel mode); the openHPSDR work of Alex Shovkoplyas (VE3NEA) and Phil Harman (VK6APH), the CIC
filters among it; and contributions from the CuteSDR, WDSP and Teensy-ConvolutionSDR projects, and many more.
kiwi-offload stands on all of it:

- **The gateware** is a modified copy of the KiwiSDR's Verilog. Its receiver is replaced, but the eCPU, its SPI host
  interface and the GPS correlators are kept. The eCPU runs its stock code with one change: it decides the GPS
  navigation bits by integrate-and-dump.
- **The eCPU and the GPS receiver** descend from Andrew Holme's
  [Homemade GPS Receiver](http://www.aholme.co.uk/GPS/Main.htm).
- **kbridge** re-implements kiwid's FPGA and eCPU protocol and ports its GPS engine: acquisition, tracking, decoding,
  the solution and the clock correction. Its LEDs, RF attenuator and board identification follow kiwid's
  conventions.
- **The HPSDR bridge** is UberSDR's, built on Rick Koch's (N1GP) ka9q_hpsdr.
- **Libraries:** civetweb, pffft and libopus, and the GNU PRU toolchain (dinuxbg/gnupru) to build the PRU firmware.

Licences are under [Licence](#licence).

**How much of the hardware goes unused.** The official software is built for an open web SDR, and it uses a small
part of what the board can deliver:

- **Spectrum:** in its 8-channel mode it carries eight 12 kS/s receivers, about 86 kHz of continuous spectrum out of
  the 30 MHz the ADC sees.
- **The link:** it moves about 4.6 Mbit/s of receiver audio over an SPI link that kiwi-offload measures carrying
  38.4 Mbit/s.
- **Idle parts:** the Beagle's two PRUs aren't used, and the header pins that kiwi-offload turns into a second link
  are kept for an antenna switch.

kiwi-offload carries about 80 Mbit/s from 14 receivers of up to 1.48 MHz each. That is not a judgement on the official
design: it does what it was built for very well. [Two designs for one board](#two-designs-for-one-board) explains why
it is built that way and what each approach gives up.

**Why it can use the whole board.** The capacity has always been in the hardware:

- a 14-bit ADC at 66.67 MS/s that sees all of HF;
- an FPGA that can make wide receivers;
- a 48 MHz SPI link and three spare pins to the Beagle;
- two real-time PRU cores beside the Beagle's ARM.

What holds a Beagle-only design back is the ARM. It is a single core that has to demodulate, draw waterfalls and serve
the web, and on the BeagleBone it also moves every SPI word itself, so each extra bit of data costs it time it needs
elsewhere. kiwi-offload takes that cost off the ARM:

- the FPGA makes 14 wide receivers and packs them into 8–16-bit groups;
- the PRUs pull both links, SPI and the three lanes, into DDR, so the ARM only reads memory;
- the heavy processing moves to a PC on the network, which gets the raw I/Q.

That takes the link from a few Mbit/s to about 80 Mbit/s: every amateur band from 2200 m to 10 m at once, from
hardware that has been able to do it for years.

## Two designs for one board

The KiwiSDR's own software and kiwi-offload run on the same hardware, but they are built for different people.

**The official software is built for an open web SDR on the internet.** Anyone can connect, from anywhere, without
an account, and every listener gets the same thing: one audio channel of fixed width and a waterfall of their own.
The Kiwi can therefore promise a fixed number of channels and keep that promise, whatever mix of strangers turns up.
That is a hard and admirable goal, and the design serves it well. **kiwi-offload is built for the owner** who wants the
whole board under their own control: wide receivers placed where they choose, every band at once, and the data
handed to software of their choice on their own network. Neither design is better in general; each gives up things
that the other keeps. What follows compares them with the official software at v1.902 (July 2026), from its source:
`verilog/`, `kiwi.config`, `e_cpu/`, `rx/`, `platform/`.

### How the official software uses the hardware

```mermaid
%%{init: {"theme": "base", "themeVariables": {"fontSize": "16px", "lineColor": "#8a9bb8", "edgeLabelBackground": "#ffffff", "clusterBkg": "#f5f7fb", "clusterBorder": "#9aa8c2", "titleColor": "#1b2433"}}}%%
flowchart TB
    classDef fpga fill:#dbe8ff,stroke:#2f5fb3,color:#0d1f40
    classDef pru fill:#dcf3e4,stroke:#2e8b57,color:#0f2e1c
    classDef arm fill:#efe5ff,stroke:#7c4dcc,color:#2a1452
    classDef ext fill:#ffffff,stroke:#6b7a90,color:#1b2433
    ADC(["ADC, 14 bit, 66.67 MS/s"]):::ext
    subgraph FPGA["FPGA, 8-channel mode"]
        RX["8 receivers, 12 kS/s each<br/>CIC + CIC + FIR, ±5.35 kHz"]:::fpga
        WF["3 waterfall DDCs,<br/>shared by 8 users (snapshots)"]:::fpga
        ECPU["eCPU: copies each 16-bit word<br/>into the 2K-word SPI buffer"]:::fpga
    end
    KIWID["kiwid on the Beagle, per user:<br/>demodulation, waterfall FFT,<br/>compression, extensions, web"]:::arm
    USERS(["Internet listeners"]):::ext
    ADC --> RX
    ADC --> WF
    RX --> ECPU
    WF --> ECPU
    ECPU -- "SPI 48 MHz, moved by the ARM,<br/>about 4.6 Mbit/s of audio" --> KIWID
    KIWID --> USERS
```

- **Narrow receivers, made in the FPGA.** Each receiver mixes to baseband and decimates to the audio rate in the FPGA:
  12 kS/s in the 4-, 8- and 14-channel modes (the filter cuts off at ±5.35 kHz), or 20.25 kS/s in the 3-channel
  mode (±8 kHz). Each one has its own CIC chain, plus Christoph Mayer's (DL1CH) CIC-compensating FIR.
- **A waterfall for each user.** In the "Full 8 channel" mode (`RX_CFG = 83`, new in v1.900), 3 waterfall DDCs are
  time-shared between the 8 users. Each takes a block of samples at the user's zoom, the Beagle runs an FFT on it
  with FFTW, and the user gets their own zoomable waterfall, from z0 (0–30 MHz) to z11. The 4-channel mode has 4
  dedicated waterfall DDCs and zooms to z14.
- **Every word passes through the eCPU, then the ARM.** For each buffer the eCPU executes one instruction per 16-bit
  word (`GET_RX_SAMP`), moving the receivers' samples into the SPI host interface's 2K-word buffer: 24-bit I and Q
  in three 16-bit words per complex sample. An interrupt line from the FPGA wakes the Beagle, which reads the buffer
  with the ARM itself. On the BeagleBone Green and Black it does this by programmed I/O, polling McSPI's status
  register for every word (`platform/beaglebone_black/spi_pio.cpp`); on the other boards it goes through the kernel's
  `spidev` driver. In the 8-channel mode this happens about every 7 ms (141 Hz, 85 samples per channel per transfer).
- **Everything else happens on the Beagle,** in one program, `kiwid`, with its own cooperative task scheduler. It
  does per-user demodulation, AGC and noise processing, the waterfall FFTs and compression, the extensions (FT8, WSPR,
  DRM, FAX, NAVTEX, HFDL, CW skimmer, TDoA and more), GPS, and the web server. It is built for NEON (`-mfpu=neon-vfpv3`
  on the BeagleBone), which its fast-convolution filters use (`support/simd.cpp`). It runs on the BeagleBone
  Green and Black, BeagleBone AI and AI-64, BeagleY-AI and Raspberry Pi (`platform/`).

**Why this is right for an open web SDR:**

- **Costs are predictable.** Every connection costs the same: one fixed-rate channel, one waterfall, one share of the
  CPU. The number of public slots is a property of the FPGA image, so the Kiwi can't be overloaded by any combination
  of users, and the public listing can state exactly what is available.
- **It is fair.** Each listener gets an equal slot. No one user can take the whole band away from the others.
- **It suits the internet.** A 12 kS/s channel and a 1024-bin waterfall row are what a remote listener's browser and
  connection can carry. Making the narrow channels in the FPGA keeps the per-user cost on the Beagle small.
- **It is self-contained.** One box does everything, including decoders that many users depend on. No second
  computer is needed, and it does not depend on any one board's PRUs or on a kernel module, so the same software
  runs on all the boards above.
- **The FPGA is spent on listeners.** The logic goes into narrow receivers and waterfall chains, because that is
  what public listeners use. The new 8-channel mode gives up GPS channels (12 → 8, "need more logic cells to fit
  FPGA") to give 8 users a waterfall each.

**What that leaves unused.** Plainly, the official software uses a small part of what the hardware can deliver.
This follows from its goals and from one constraint of the Beagle, not from oversight:

- **Moving data costs the ARM.** On the single-core BeagleBone Green and Black, programmed-I/O SPI keeps the ARM busy
  for the whole of every transfer, so CPU time grows in step with the data moved. At 48 MHz, the 8-channel mode's 4.6 Mbit/s of
  receiver audio already takes about a tenth of the core's time (4.6 / 48), before any waterfall data. Carrying the
  link's full capacity this way would leave almost nothing for demodulation or the web server. For a design that
  does all its processing on the Beagle, moving as little data as possible is the right choice. It is also the main
  reason the rest goes unused:

- **The link.** The SPI link runs at 48 MHz in both designs. In the 8-channel mode the official software moves about
  4.6 Mbit/s of receiver audio (8 × 12 kS/s × 48 bits), plus the waterfall blocks. kiwi-offload measures the same
  link carrying 38.4 Mbit/s.
- **The spectrum.** The ADC sees all of 0–30 MHz. Eight 12 kS/s receivers carry about 86 kHz of it at once (8 ×
  10.7 kHz). The waterfalls see more, but as snapshots, not continuous I/Q.
- **The Beagle's real-time cores and spare pins.** The two PRUs are not used. The P8 header pins that kiwi-offload
  turns into a second link are left as FPGA inputs in the official build, so the Beagle can drive an antenna switch
  on them ("for compatibility with antenna switch extension", `verilog/kiwi.v`). P9_24 is its audio interrupt line.
- **I/Q for other software.** The official software gets data out through each channel's audio and I/Q streams and
  its extensions. In the shipped FPGA images each channel is 12 or 20.25 kS/s. The source also has a wideband
  configuration (`RX_CFG = 1`: one receiver at 72–300 kS/s), but no FPGA image is shipped for it. Nothing takes
  several wide slices to a PC at once.

### How kiwi-offload uses it

```mermaid
%%{init: {"theme": "base", "themeVariables": {"fontSize": "16px", "lineColor": "#8a9bb8", "edgeLabelBackground": "#ffffff", "clusterBkg": "#f5f7fb", "clusterBorder": "#9aa8c2", "titleColor": "#1b2433"}}}%%
flowchart TB
    classDef fpga fill:#dbe8ff,stroke:#2f5fb3,color:#0d1f40
    classDef pru fill:#dcf3e4,stroke:#2e8b57,color:#0f2e1c
    classDef arm fill:#efe5ff,stroke:#7c4dcc,color:#2a1452
    classDef ext fill:#ffffff,stroke:#6b7a90,color:#1b2433
    ADC(["ADC, 14 bit, 66.67 MS/s"]):::ext
    subgraph FPGA["FPGA, stream gateware"]
        DDC["14 DDCs, each 52 kHz–1.48 MHz,<br/>retuned and resized at run time;<br/>10–13 also snapshot the zoomed waterfall"]:::fpga
        PK["Shared FIR, packer:<br/>8–16 bit block floating point"]:::fpga
    end
    PRU["PRUs: SPI + 3 lanes<br/>into DDR rings"]:::pru
    KB["kbridge: forwards the stream,<br/>waterfalls, GPS time"]:::arm
    KW["kweb: a light web SDR<br/>on the Beagle"]:::arm
    PC(["The owner's PC: HPSDR software,<br/>or any program"]):::ext
    ADC --> DDC
    DDC --> PK
    PK -- "about 80 Mbit/s" --> PRU
    PRU --> KB
    KB --> KW
    KB -- "UDP" --> PC
```

**What it gives an owner:**

- **The whole band at once.** 14 wide receivers can cover every amateur band from 2200 m to 10 m at the same time,
  with one to spare.
  Each is placed, widened and given its bit depth at run time.
- **Data for your own software.** Raw I/Q goes to a PC on your network at up to about 80 Mbit/s: to HPSDR programs
  through `kiwi-hpsdr-bridge`, or to anything that speaks kbridge's protocol. The heavy processing moves to a
  computer that can afford it.
- **The rest of the board, used.** Both PRUs carry the stream, the spare pins become a second link, and the Beagle's
  one core is left almost entirely for kweb and Linux.
- **Decoders run in the browser, by design.** Anything only one listener needs runs on that listener's own
  computer: FT8/FT4/FT2/WSPR decoding (`jt9` and `wsprd` built for WebAssembly) and the notch and noise reduction.
  The Beagle only demodulates the VFO, as for any listener, so decoding costs its one core nothing however many
  listeners decode (a decoding VFO's audio comes as 12 kS/s PCM, about half a percent of the core more than ADPCM).
  See [Decoders and noise reduction run in the browser](docs/software.md#decoders-and-noise-reduction-run-in-the-browser).
- **Listen along.** A listener can hear another listener's VFO and see their waterfall, like camping on a stock
  KiwiSDR's channel. kweb copies the VFO's encoded audio, so it costs about 0.65 % of the Beagle's core per
  follower instead of 3.3 % for a VFO of their own. Beside nine listeners on their own receivers and a PC's
  HPSDR receiver, 14 more listened along with clean audio. The "On air" list shows every listener's frequency and mode (as
  "listener N", never an address or a name) and what the PC and the board are doing. See
  [Listen along and "On air"](docs/software.md#listen-along-and-on-air).
- **Precise timing.** Samples carry ADC-tick timestamps tied to GPS. The board serves NTP and a 1 PPS to chrony.
- **A zoomable waterfall for every web user**, from all of 0–33 MHz down to 2 kHz across. Zoomed in, it shows a
  running receiver's own rows where one covers the view, and elsewhere frames from whichever of DDCs 10–13 nobody is
  using at that moment, retuned to each user's view in turn. Each user can turn their waterfall off, or listen to
  the waterfall alone.

**What it gives up**, so that this is clear before anyone switches:

- **Built for an owner, not for an open public service.** One host client is served at a time. kweb admits listeners
  only as the CPU allows; it does not promise a fixed number of slots.
- **A PC for the heavy work.** The Beagle alone does far less with the stream than the PC can.
- **Zoomed detail is shared, and it gives way.** Away from running receivers, one spare DDC serves every zoomed view
  in turn. Ten users zoomed in at once, each somewhere different, measured about 8.5 rows a second each (narrow views
  take the DDC longest), and when listeners or the host hold all of DDCs 10–13 there is no detail until one is free.
  The official software's 8-channel mode also takes turns, on three waterfall DDCs kept for its eight users.
- **None of the official extensions.** kweb decodes FT8/FT4/FT2/WSPR in the browser; the rest are not available.
- **Fewer GPS channels:** 4 rather than 8–12 (see [Why 4 GPS channels are enough](docs/hardware.md#1-the-fpga)).
- **A narrow choice of platforms:** a KiwiSDR 1 or 2 with an XC7A35T, on a BeagleBone Green or Black, with the PRUs and a kernel
  module; and, experimentally, a FlyDog SDR on a Raspberry Pi running Raspberry Pi OS 11, 32-bit.
- **No antenna switch.** kiwid's antenna switch (`pkgs/ant_switch`) is part of kiwid, which isn't running. Its
  network backends (KMTronic, the MS-S series, Snaptekk, an Arduino on a network shield) could still be driven by
  your own software, but kiwi-offload doesn't drive them. Its Beagle GPIO backend can't work at all. That backend
  drives antennas 1–10 from the Beagle on P8_11–P8_19 and P8_26, which is why the official build leaves those pins
  as FPGA inputs. The stream build needs them for itself:
  - P8_11 and P8_12 carry PRU0's lane clock and request;
  - P8_15 and P8_16 carry two of the lanes, driven by the FPGA;
  - the FPGA drives the other six from an unused control bit.

  Two outputs on one wire is no way to treat a Beagle. Until someone moves the lanes, the antennas get switched by
  hand.

**What it kept from home.** Some of kiwid's small comforts made the move:

- **The four LEDs** on the Beagle still say what is going on: stream, GPS, host client, web listener. They use
  kiwid's own brightness settings, from brightest down to dimmest, the dimmer ones by the same crude 1 ms PWM. They
  don't do the Cylon sweep or flash the IP address digit by digit, so finding the Kiwi on the network is a job for
  your router.
- **A failed FPGA load** shows kiwid's own error code in binary on the LEDs, so the familiar troubleshooting codes
  still mean the same thing.
- **The RF step attenuator** is driven the same way kiwid drives it, and is assumed fitted by the same rule: a
  KiwiSDR 2 with a serial number from 20000 to 22999.
- **The board's identity**: kbridge reads the cape EEPROM's model and serial number and the FPGA's DNA, and counts
  ADC overloads, as kiwid does.
- **GPS** still keeps time, with four channels instead of eight to twelve, and it has learned to serve NTP and a
  1 PPS.

The official software stays installed. `sudo systemctl enable --now kiwid` brings it back, so an owner can choose
between the two designs at any time.

## What you get

- **Stream gateware** (`gateware/`, prebuilt in `firmware/` for the KiwiSDR and the FlyDog): 14 independent DDCs (a FlyDog: 13), each
  tunable anywhere in 0–30 MHz (a FlyDog: 0–62.5 MHz) with its own rate (65 kS/s … 1.85 MS/s), with a shared
  CIC-compensating FIR and block-floating-point packing (8–16 bit mantissas). It also sends raw-ADC snapshots for a
  full-band 0–33 MHz waterfall, lets the last four DDCs (10–13; a FlyDog: 9–12) double as snapshot receivers for the
  zoomed waterfall while they aren't streaming, has a GPS front end and generates a GPS 1 PPS output. The image
  reports its DDC count, which kbridge reads at start, so one kbridge drives either image (and older 13-DDC ones).
  Data leaves the FPGA over two links at once: SPI, driven by a PRU, and three
  spare pins sampled by the second PRU. Together they carry about 80 Mbit/s (measured: 38.4 + 41.6; the allocator's
  budgets are 40 + 45), enough for every amateur band from 2200 m to 10 m simultaneously.
- **kbridge** (`bridge/`, runs on the Beagle, or a FlyDog's Pi): loads the FPGA, drives both links through DMA rings (`kmod/kodma`),
  computes the full-band waterfall and the zoomed waterfall's DDC snapshots, does GPS (time, position, ADC clock calibration, chrony and PPS), and serves
  the I/Q stream to one host client over TCP (control) and UDP (data). It also shares DDCs with kweb through shared
  memory.
- **kweb** (`kweb/`, runs on the Beagle, or a FlyDog's Pi): a multi-user web SDR on port 8073. Each user has a waterfall that zooms
  from the full band to 2 kHz across (or can turn it off, or listen to it alone), several VFOs, AM/SAM/SSB/CW/FM modes, ADPCM/PCM/Opus audio, in-browser
  FT8/FT4/FT2/WSPR decoding, a GPS panel and an admin page (`/admin.html`).
- **kiwi-hpsdr-bridge** (`host/hpsdr/`, runs on a PC, or on a FlyDog's Pi): makes the Kiwi look like an openHPSDR radio (Hermes /
  Hermes Lite 2) to Thetis, SparkSDR, piHPSDR and other HPSDR software, with up to 10 receivers (openHPSDR protocol 2;
  protocol 1 offers one). See its
  [README](host/hpsdr/README.md).
- **kiwi.so** (`radiod/`, runs on a PC): a front-end driver for [ka9q-radio](https://github.com/ka9q/ka9q-radio)'s
  radiod, unmodified upstream. The bands you name, all at once, become one receiver for radiod's channels and
  spectrum. The driver fills radiod's frequency-domain input blocks straight from the Kiwi's slices, so radiod's large
  input FFT never runs. See its [README](radiod/README.md).
- **web888.so** (`radiod/`, runs on a PC): the radiod driver for a [Web-888](#web-888)'s whole-band stream, 0–32.4 MHz in
  one piece. See [its section](radiod/README.md#web888so-a-web-888s-whole-band).

## How it works

The signal goes from the antenna to the network in five stages. The analog front end is simplified here: only the
parts the software controls or reads are shown, and only the data path: control, time and the 1 PPS have diagrams
of their own in the two parts below.

```mermaid
%%{init: {"theme": "base", "themeVariables": {"fontSize": "16px", "lineColor": "#8a9bb8", "edgeLabelBackground": "#ffffff", "clusterBkg": "#f5f7fb", "clusterBorder": "#9aa8c2", "titleColor": "#1b2433"}}}%%
flowchart TB
    classDef fpga fill:#dbe8ff,stroke:#2f5fb3,color:#0d1f40
    classDef pru fill:#dcf3e4,stroke:#2e8b57,color:#0f2e1c
    classDef arm fill:#efe5ff,stroke:#7c4dcc,color:#2a1452
    classDef ext fill:#ffffff,stroke:#6b7a90,color:#1b2433
    ANT(["Antenna"]):::ext
    subgraph KIWI["KiwiSDR board"]
        ATT["Step attenuator, PE4312<br/>0–31.5 dB, set by software"]:::fpga --> ADC["ADC, LTC2248<br/>14 bit, 66.67 MS/s"]:::fpga
        ADC --> FPGA["FPGA<br/>14 DDCs"]:::fpga
    end
    ANT --> ATT
    subgraph BB["BeagleBone"]
        PRU1["PRU1"]:::pru
        PRU0["PRU0"]:::pru
        DDR[("DDR rings")]:::pru
        KB["kbridge"]:::arm
        KW["kweb"]:::arm
        PRU1 --> DDR
        PRU0 --> DDR
        DDR --> KB
        KB -- "shared memory" --> KW
    end
    FPGA -- "SPI, ≤ 39 Mbit/s" --> PRU1
    FPGA -- "3 lanes, ≤ 45 Mbit/s" --> PRU0
    KB -- "UDP" --> PC["HPSDR bridge<br/>on a PC"]:::ext
    KW -- "WebSocket" --> BR["Browsers"]:::ext
    KB -. "attenuation, via the eCPU" .-> ATT
```

The details are in two parts:

**[How it works: the FPGA and the Beagle](docs/hardware.md)**

- [1. The FPGA](docs/hardware.md#1-the-fpga)
- [2. Into the BeagleBone](docs/hardware.md#2-into-the-beaglebone)
- [3. The kernel module (kodma)](docs/hardware.md#3-the-kernel-module-kodma)
- [The FlyDog SDR](docs/hardware.md#the-flydog-sdr)

**[How it works: the software](docs/software.md)**

- [4. The ARM: kbridge](docs/software.md#4-the-arm-kbridge), and on a FlyDog
  [its SPI reader](docs/software.md#the-stream-on-a-flydog-kbridges-spi-reader)
- [5. The full-band spectrum](docs/software.md#5-the-full-band-spectrum), and
  [the zoomable waterfall's DDC snapshots](docs/software.md#the-zoomable-waterfall-ddc-snapshots)
- [6. GPS, the ADC clock and time](docs/software.md#6-gps-the-adc-clock-and-time)
- [7. The ARM: kweb](docs/software.md#7-the-arm-kweb)
- [8. Ethernet](docs/software.md#8-ethernet)
- [9. The HPSDR bridge (on a PC)](docs/software.md#9-the-hpsdr-bridge-on-a-pc)
- [10. NEON SIMD](docs/software.md#10-neon-simd)
- [11. Bottlenecks](docs/software.md#11-bottlenecks)

## Hardware

- **A KiwiSDR 1 or 2** with an Artix-7 XC7A35T, on a BeagleBone Green or Black. Both boards are built around the same
  core: the XC7A35T, an LTC2248 14-bit ADC at 66.67 MHz, a MAX2769 GPS front end and the same Beagle cape header. The
  official software ships one set of FPGA images for both, and kiwi-offload treats them the same way. kiwi-offload
  was developed and tested on a KiwiSDR 2.
- **What differs between the two** is handled as kiwid handles it:
  - **The model** is read from the cape EEPROM; kbridge recognises both (`bridge/khw.c`).
  - **The PE4312 RF step attenuator** exists only on KiwiSDR 2 boards. It is assumed fitted on serial numbers 20000 to
    22999, as kiwid decides; `rf_attn_fitted` overrides. A KiwiSDR 1 gets no attenuator writes.
  - **The GPS TCXO start-up workaround:** the gateware starts `cpu_clk` on ADC_CLKIN / 4 and switches to the TCXO once
    the MAX2769 is programmed. It was added for the KiwiSDR 2 and is harmless on a KiwiSDR 1.
- **Not supported: boards with an XC7A50T.** The official software ships separate `KiwiSDR_a50.*` images for them, and
  the prebuilt image here is for the XC7A35T only. A rebuild for the A50 would need the part changed
  (`tools/vivado_build.sh … xc7a50tftg256-1`) and has not been tried.
- **Debian 11 on the Beagle** (kernel 5.10-ti), the system kiwi-offload was developed and tested on.
- **A FlyDog SDR (experimental)**: the KiwiSDR clone on a Raspberry Pi, with the same XC7A35T and a 16-bit 125 MHz
  ADC (LTC2208: 0–62.5 MHz, 6 m included). The same release, kbridge and kweb run on it (kbridge finds the board from
  the device tree), with its own FPGA image (`kiwi-offload-flydog.bit`, the gateware built with `--flydog`). It has
  no PRUs, so the stream comes over SPI alone (a 52 Mbit/s budget, against the KiwiSDR's 40 + 45), and no EEPROM or
  attenuator. Tested on a Pi 3B with **Raspberry Pi OS 11 (bullseye), 32-bit (armhf)**, kernel 5.10; the installer
  refuses other systems. How it differs: [The FlyDog SDR](docs/hardware.md#the-flydog-sdr) and
  [Bottlenecks](docs/software.md#on-a-flydog-sdr). The changes of 30 December 2026 (Web-888 support, and the HPSDR bridge's
  bandscope level for 16-bit ADCs) were tested on a KiwiSDR 2 and a Web-888, not on a FlyDog.

- **A Web-888 (new, tested on one unit)**, from [an SD card of its own](#web-888): a Zynq-7010 (FPGA and two 667 MHz ARM cores in one chip) with a
  16-bit ADC and gigabit Ethernet. It has a mode the other boards can't have: **the whole of 0–32.4 MHz
  as one 14-bit stream** to radiod at an RX888's 64.8 MS/s, 930 Mbit/s. See [Web-888](#web-888) for what works today.

## Installing on the Beagle or a FlyDog

Every push to `main` is built by GitHub Actions and published as the release
[`latest`](https://github.com/madpsy/kiwi-offload/releases/tag/latest). On the Kiwi's Beagle (or a FlyDog's Pi: one
release for both, the installer finds the board), download and install it with:

    curl -fsSL https://github.com/madpsy/kiwi-offload/releases/download/latest/setup.sh | sudo bash -s -- --dry-run   # show what it would do
    curl -fsSL https://github.com/madpsy/kiwi-offload/releases/download/latest/setup.sh | sudo bash                   # install or update

[`tools/setup.sh`](tools/setup.sh) downloads `kiwi-offload-beagle.tar.gz`, checks it against the release's
`SHA256SUMS`, and runs its `tools/install.sh`. Options after `bash -s --` go to `install.sh` (`--dir`, default
`/home/debian/ko`, FlyDog `/home/pi/ko`; `--user`, default `debian`, FlyDog `pi`; `--no-start`; `--keep-logs`;
`--dry-run`). Run it again to update.

Or build the release yourself on a Linux PC (see [Building](#building)), copy it to the Kiwi, and install it there:

    ./build.sh beagle     # -> build/kiwi-offload-<version>.tar.gz
    tar xzf kiwi-offload-<version>.tar.gz                         # on the Kiwi
    sudo ./kiwi-offload-<version>/tools/install.sh --dry-run      # show what it would do
    sudo ./kiwi-offload-<version>/tools/install.sh                # options as above

What `tools/install.sh` does:

- **Stock software:** disables kiwid without removing it. `sudo systemctl enable --now kiwid` brings it back; the
  two conflict, so starting one stops the other.
- **Packages:** installs chrony (replacing systemd-timesyncd) and the kernel headers.
- **Files:** puts the binaries, web page, FPGA image and eCPU code in `/home/debian/ko`, and the PRU firmware in
  `/lib/firmware`.
- **Kernel module:** builds `kodma` on the Beagle for its running kernel and loads it at boot (see
  [The kernel module](#the-kernel-module)).
- **Time:** adds the chrony configuration. kbridge supplies GPS time, and NTP is served to the RFC 1918 ranges
  and 169.254 only; put `allow` lines for other networks in a site file such as `/etc/chrony/conf.d/local.conf`.
- **Watchdog:** turns on the hardware watchdog.
- **Services:** enables and starts `kiwi-offload.target`, which runs kbridge (as root) and kweb (as `debian`).
  systemd restarts either one if it fails.
- **Admin page:** if `admin_password` in `[kweb]` is unset or empty, sets a random one (such as `k7m3-q9xd-4tpw-h2ve`).
  A password that is already set is kept. Every run prints the admin page's address and its password last, new or
  kept, so running the installer again is the way to find it.

It is safe to run again: only changed files are replaced, and an existing `/home/debian/ko/kiwi-offload.conf` is
never replaced (only an empty `admin_password` is filled in). **Re-run it after a kernel update**, because kodma has to
be rebuilt for the new kernel.

### FlyDog SDR (Raspberry Pi)

The installer does the same on a FlyDog, minus what is the Beagle's own (PRU firmware, kodma and its kernel
headers, `config-pin`, the Beagle's PPS overlay), plus:

- **FPGA image:** installs `kiwi-offload-flydog.bit` and sets `bitstream = kiwi-offload-flydog.bit` in `[kbridge]` when
  the line is unset or names a KiwiSDR image (the file before kept as `kiwi-offload.conf.bak-<version>`).
- **Configuration:** a new `kiwi-offload.conf` gets the example's `[host] slices` commented out. They are the
  KiwiSDR's (rates for its 66.67 MHz ADC, spread over SPI and the PRU lanes) and come to ~150 Mbit/s at the FlyDog's
  125 MHz, against its one SPI link's 52 Mbit/s budget: every host client would overflow. Set your own.
- **SPI:** the stream needs 64 KB SPI transfers. The installer sets `options spidev bufsiz=65536` in
  `/etc/modprobe.d/kiwi-offload-spidev.conf` and applies it at once by reloading the `spidev` module while kbridge is
  stopped (no reboot). Only if that can't work (spidev built into the kernel, `/dev/spidev*` held open, the reload
  failing) does it fall back to `spidev.bufsiz=65536` on the kernel command line (`/boot/cmdline.txt`; its first
  version kept as `cmdline.txt.bak-kiwi-offload`; never twice, a different value replaced; one already there is
  kept). If the SPI devices are missing it also adds `dtparam=spi=on` to `/boot/config.txt`. Boot settings take
  effect at the next boot: **the summary says `REBOOT NEEDED` until the running kernel has them; reboot yourself**
  (`sudo reboot`), the installer never does. Until then kiwi-offload runs with 4 KB transfers (less stream
  throughput). Every run checks again.
- **GPS 1 PPS:** the FlyDog image puts the pulse on the Pi's GPIO 23; `kiwi-offload-pps.service` loads the Pi's
  `pps-gpio` overlay there at run time (`dtoverlay pps-gpio gpiopin=23`; no change to `config.txt`) for chrony.
- **Watchdog:** 15 s (the Pi's longest) instead of 30.
- **The HPSDR bridge** ([host/hpsdr](host/hpsdr/README.md)): the Pi has the CPU to host it, so it is installed as
  `/usr/local/bin/kiwi-hpsdr-bridge` with `kiwi-offload-hpsdr.service`, which serves HPSDR clients on the LAN from
  the board's own kbridge (`--kiwi 127.0.0.1`). The service is **installed but not enabled or started**:

      sudo systemctl enable --now kiwi-offload-hpsdr     # on (and at every boot)
      sudo systemctl disable --now kiwi-offload-hpsdr    # off again

  Options (`--bits`, `--receivers`, `--keep-slices` …) go in `HPSDR_OPTS` in `/etc/default/kiwi-offload-hpsdr`. While
  it runs it is kbridge's one host client, and it deletes the standing `[host]` slices when it connects (unless
  `--keep-slices`). It is never installed on a KiwiSDR's Beagle, which has no CPU to spare for it. On a Pi 3B it
  takes ~45 % of one core per 192 kS/s of receivers in all (measured: 1 x 192, 2 x 96 and 4 x 48 kHz clean; 2 x 192
  kHz lost a few packets, 4 x 192 kHz delivered only 62 % of the samples), so set `--receivers` to match.

### Web-888

**Status: new, and tested on one unit.** It runs from an SD card of its own: Debian 12 with kiwi-offload on it and nothing
from the official Web-888 software. The official card isn't changed; put it back to return to the official system.

1. Download [`kiwi-offload-web888.img.xz`](https://github.com/madpsy/kiwi-offload/releases/download/web888-card/kiwi-offload-web888.img.xz)
   (about 70 MB; its checksum and the sources are in the [release](https://github.com/madpsy/kiwi-offload/releases/tag/web888-card)).
2. Write it to an SD card of 4 GB or more with [Raspberry Pi Imager](https://www.raspberrypi.com/software/) ("Use custom", and no
   to its customisation settings) or [balenaEtcher](https://etcher.balena.io/). Neither needs it unpacked. **This erases the card**, so
   use another one than the official card.
3. Put the card in the Web-888 with the power off, connect the network cable and switch it on. The first start takes a few
   minutes: it makes the unit's own SSH keys, grows the system to the card's size and installs kiwi-offload.
4. Open `http://web-888.local:8073/`. If the name isn't found, look up the address of `web-888` in your router; without a
   router, see [below](#its-address-with-and-without-dhcp). Logging in
   over SSH shows the admin page's password and where the settings are.

| | |
|---|---|
| Log in | `ssh debian@web-888.local`, password `web888` |
| Change the password | `passwd`. **Everyone who reads this page knows the default one**, so change it, and keep the board off the internet |
| Log in with an SSH key | put the public key in a file `authorized_keys` on the card's small partition (`WEB888`, readable on any PC) |
| The admin page (`http://web-888.local:8073/admin.html`) | its password is random, and shown when you log in as above |
| Is all well? Which mode? | `kiwi-offload`, `kiwi-offload gps`, `kiwi-offload mode`: see [the command](#the-kiwi-offload-command) |
| The settings | `~/ko/kiwi-offload.conf`; after a change run `sudo ~/ko/kiwi-offload.sh restart`. More: [Using it](#using-it-the-pages-the-admin-password-the-settings) |
| Update kiwi-offload | the same command as on a KiwiSDR: `curl -fsSL https://github.com/madpsy/kiwi-offload/releases/download/latest/setup.sh \| sudo bash` |
| Update Debian | `sudo apt update && sudo apt upgrade`. The Linux kernel and the boot loader are the card's own and stay as they are |

How the card is made: [Its SD card](docs/hardware.md#its-sd-card).

#### Its address, with and without DHCP

- **With a router (DHCP)**, the usual case: the address the router gives it. Your router lists it as `web-888`.
- **Without DHCP**, such as a cable straight from the board to a PC: **`169.254.88.88`**. The web page is then
  `http://169.254.88.88:8073/` and the login `ssh debian@169.254.88.88`. The board takes this address by itself when no DHCP server
  answers, and goes over to DHCP by itself when one does. If another device has the address already, the board picks a different
  `169.254.x.y`; `web-888.local` finds it either way.
  - The PC needs a `169.254.x.y` address too. Windows and macOS give themselves one when their network port is set to automatic (DHCP)
    and nothing answers, which can take a minute. On Linux set the connection to "Link-Local Only".
  - There is no internet over such a cable, so no updates.
- **A fixed address of your own:** log in and edit `/etc/systemd/network/eth0.network` (`sudo nano`). Replace the line `DHCP=yes` with these,
  using your network's numbers:

      DHCP=no
      Address=192.168.1.50/24
      Gateway=192.168.1.1
      DNS=192.168.1.1

  Then run `sudo reboot`. The `169.254` address is then an extra one beside yours, so a mistake here doesn't lock you out.

A card written from the image of 30 December 2026 has no address without DHCP. To add it, put these two lines under `[Network]` in
the same file and reboot: `LinkLocalAddressing=yes` and `IPv4LLStartAddress=169.254.88.88`.

**Two FPGA images**, one per mode. Switch between them on the admin page, under **Receiver hardware**: reception stops for
about 2 seconds, web listeners come back by themselves, and the choice is saved as `mode` in `[kbridge]`. (If you edit
`mode` in the file instead, restart kiwi-offload.)

| `mode` | To the network | Receivers | Use it with |
|---|---|---|---|
| `wideband` (default) | one 64.8 MS/s real stream, 14 bits, 0–32.4 MHz (flat to 31.3) or 32.4–64.8 MHz, 930 Mbit/s; or slices | 8 | radiod with [web888.so](radiod/README.md#web888so-a-web-888s-whole-band) |
| `slices` | slices as on a KiwiSDR, up to 2.7 MHz wide each, 900 Mbit/s budget | 14 | radiod with [kiwi.so](radiod/README.md#the-slices-of-a-web-888) and the other host programs |

The web SDR runs in both. While a host has the whole band it can't have slices too; web listeners keep theirs.

**The four SMA connectors:**

| Connector | What it does | State |
|---|---|---|
| HF | 0–61.44 MHz (0–64.8 with `mode = wideband`), through a 0–31.5 dB attenuator (`rf_attn`) | works; 0–30 MHz tested on air |
| VHF | 118–150 MHz. One ADC serves both inputs: HF or VHF, never both | **not supported yet** |
| GPS | an active antenna (3.3 V on the connector): time, position, the ADC clock's correction | works |
| EXT CLK | a reference clock in, **or** a clock out: one connector, so one or the other | see below |

**The front end** is on the admin page under **Receiver hardware**; each setting is saved in `[kbridge]` and can be written there
instead:

| Setting | What it does |
|---|---|
| `rf_attn` = 0 to 31.5, or `auto` | the attenuator, in 0.5 dB steps. `auto` adds only what keeps the ADC from clipping, and takes it off again once the band has been quiet enough for 30 seconds (longer if that made it clip before) |
| `adc_pga` = on | 3.5 dB more gain in the ADC, which then clips 3.5 dB sooner |
| `adc_dither` = on | spreads the ADC's own spurs into noise |
| `antenna` = 1,3 | which of the six 3.3 V outputs on the EXTIO header are high, for an antenna switch. All are low while the FPGA loads (a mode switch or restart) |

The page also shows the ADC's peak level, the clipped samples, and the chip's temperature and voltages.

**The green status light.** There are three green LEDs between the network and USB sockets; kiwi-offload drives one of them:

| The light | What it means |
|---|---|
| on, steady | everything works: streaming, and it has GPS time |
| on, with a short gap every 4 seconds | streaming, but **no GPS time**: see below. Reception works as usual |
| blinking evenly, once a second | samples were lost inside the board in the last 10 seconds |
| off | kiwi-offload isn't running (or still starting), or `leds = off` |

kiwi-offload doesn't use the other two green LEDs.

**The blue light** is on while the FPGA, the chip that does the receiving, is loaded. It comes on when kiwi-offload starts, about half a minute after
power-on, and then stays on. If it stays off, the FPGA was never loaded: the board didn't start from the card, or kiwi-offload didn't
start (`systemctl status kiwi-offload-kbridge` says why). It stays on if kiwi-offload stops later, so look at the green status light for that.

**The two lights on the network socket** are the network chip's own:

| The light | What it means |
|---|---|
| green, a slow blink (about 0.4 seconds on, 2 seconds off) | connected, and both ends have agreed to save power when the line is idle (Energy Efficient Ethernet). Not a fault: it depends on what the cable goes to, so the same board can blink on a PC's port and be steady on a switch |
| green, steady | connected, without that power saving |
| orange, flickering | data is passing: rapid while a program receives the whole band or slices |
| both off | no connection: check the cable, and that the other end is on |

No GPS time is normal for the first minutes after power-on, and without a GPS antenna or with `gps = off`. Otherwise look at the GPS box
at the top of the web page. "Searching" or "tracking" means it hears no satellites, or too few: the antenna needs a view of the sky.
"No GPS data" means the GPS module itself is silent: unplug the Web-888's power for 10 seconds. Until there is GPS time, the receiver uses
the clock correction it measured last time.

**EXT CLK as an input** (`ext_clock = on`): a 10 MHz reference in place of the on-board oscillator, or another frequency
from 10 to 40 MHz named in `ext_clock_hz` (only 10 MHz has been tested). Give it about 1 V peak to peak or more, and no more than 3 V:
a signal generator needed 0.7 V (as set for a high-impedance load) for a steady lock. Without a usable signal, or when
it goes away while running, kbridge says so in its log and runs on the on-board oscillator; it goes back to EXT CLK when the
FPGA is next loaded (switch the mode, or restart kiwi-offload).

**EXT CLK as an output** (`clock_out = <Hz>`): any one frequency from **500 000 to 112 000 000 Hz**. Off by default.

| | Frequencies (MHz) | `clock_out_gps = auto` does |
|---|---|---|
| Cleanest: a whole-number ratio to the 24.576 MHz oscillator | 6.144, 7.68, 12.288, 15.36, 18.432, 19.2, 24.576, 30.72, 38.4, 49.152, 61.44, 76.8, 98.304 and others | leaves them as accurate as the oscillator (0.26 ppm high on the test unit) |
| Everything else: a fractional ratio, with slightly more jitter | 5, 10, 25, 26, 27, 48, 100, or any other value | corrects them by GPS once it has time |

`clock_out_gps = on` corrects the clean ones too, at the cost of that jitter; `off` corrects none.

> **The output is weak, most of all at low frequencies.** Measured on one unit: about 0.25 V peak to peak into a high-impedance input.
> Into 50 Ω it behaves as if it came through a capacitor of about 100 pF, so below about 20 MHz the square wave shrinks to short
> spikes: −32 dBm at 1 MHz, −13 dBm at 10 MHz, −8 dBm at 24.576 and 27 MHz, −5 dBm at 61.44 MHz, −8 dBm at 100 MHz (at the frequency
> itself). To use it as a 10 MHz reference, feed a high-impedance input over a short cable, or add an amplifier.

**Time server:** with a GPS fix, kbridge gives chrony the time as on a KiwiSDR, and the board serves NTP to the local
network, at `web-888.local` or its address, and over a cable straight to a computer at 169.254.88.88. The pulse is timed in the
FPGA, so no PPS device is needed. Without GPS it takes the time from `time.cloudflare.com` and Debian's servers if it can reach the
internet; until one of them has set its clock, its answers say
so, and a computer that asks it uses its other servers. To see which one it
follows: `chronyc sources`.

Details: [The Web-888](docs/hardware.md#the-web-888).

## Using it: the pages, the admin password, the settings

The same on every board, and **shown each time you log in over SSH**, with the admin password itself. `<board>` is the board's name or address (a Web-888:
`web-888.local`). On a FlyDog the folder is `/home/pi/ko` instead of `/home/debian/ko`.

| | |
|---|---|
| Web SDR | `http://<board>:8073/` |
| Admin page | `http://<board>:8073/admin.html` |
| **The admin page's password** | log in to the board over SSH: it is in the message you get (or run `grep ^admin_password /home/debian/ko/kiwi-offload.conf`). The installer makes a random one, different on every board |
| Change that password | on the admin page, or `admin_password` in the settings file |
| **The settings file** | `/home/debian/ko/kiwi-offload.conf`. Most settings are on the admin page too |
| Edit it | `nano /home/debian/ko/kiwi-offload.conf`, then `sudo /home/debian/ko/kiwi-offload.sh restart` |
| **Is all well? Who is connected?** | `kiwi-offload`: see [below](#the-kiwi-offload-command) |
| Logs | `/run/kiwi-offload/kwb.log` (the receiver) and `/run/kiwi-offload/kweb.log` (the web pages) |
| GPS time | `chronyc sources`: `#*` in front of GPS means the clock follows it |
| Update | `curl -fsSL https://github.com/madpsy/kiwi-offload/releases/download/latest/setup.sh \| sudo bash`. Your settings are kept |

### The `kiwi-offload` command

Log in over SSH and type:

| | |
|---|---|
| `kiwi-offload` | the overall health (**GOOD**, **NEEDS ATTENTION** or **PROBLEM**, with the reason and what to do), the mode, the connected program, the computers with the web page open, receivers in use, input level, GPS, lost samples, clock, network link, temperature |
| `kiwi-offload gps` | GPS time, position and precision, and each satellite's signal, elevation and azimuth |
| `kiwi-offload mode` | a Web-888: the mode it is in, and what the other one offers |
| `kiwi-offload mode slices` | change to 14 receivers without the whole band. It asks first, reception stops for a few seconds, and the choice is kept |
| `kiwi-offload mode wideband` | back to the whole band (the default; UberSDR needs it) |

**You often needn't change the mode yourself.** A program that needs more than 8 receivers can ask a Web-888 for the `slices`
mode while it runs, and [ubersdr-skimmer](https://github.com/madpsy/ubersdr_skimmer_public) does when it has more than 8 bands. The
change takes about 2 seconds and cuts off anyone listening on the web page. It is refused while another program is connected.
Your own setting isn't touched: the receiver goes back to it a minute after the program leaves, and whenever it restarts.
Meanwhile `kiwi-offload` and the admin page say that the mode is temporary; choosing `slices` there then keeps it. To forbid
it, set `mode_request = off` under `[kbridge]` and restart.

If the other mode doesn't start, it puts the old one back. For scripts: `kiwi-offload` ends with 0 for good, 1 for attention and 2 for a
problem, and `mode … -y` doesn't ask. `kiwi-offload gps` shows the position, so look before you post its output. Tested on a Web-888;
on a KiwiSDR and a FlyDog the command is the same without the modes, and not tested yet.

## Configuration

Everything is in one file, `/home/debian/ko/kiwi-offload.conf` (a FlyDog: `/home/pi/ko/`), created from
[`config/kiwi-offload.conf.example`](config/kiwi-offload.conf.example), which documents every key:

| Section | What it sets |
|---|---|
| `[kbridge]` | FPGA image, links, GPS |
| `[host]` | the host's standing slices |
| `[pool]` | how many DDCs the host and the web SDR may use |
| `[kweb]` | users, VFOs, passwords, the waterfall, defaults |
| `[window …]` | the web SDR's band windows |

`tools/kiwi-offload.sh start|stop|restart|status` controls the services. The admin page can also edit the file. Its
password is `admin_password` in `[kweb]`, which the installer sets to a random one if it is empty.

### How the host and the web SDR share the board

- **`[host] slices`** are the host's standing receivers: `<kHz>:<R>[:<gain>][:L][:b<bits>]`. Here R sets the rate
  (66.6666 MHz / 2R; a FlyDog: 125 MHz / 2R), `:L` puts the slice on the lanes (otherwise SPI) and `:b` sets the bit
  depth (default 12). kbridge puts slices with R > 256 (a FlyDog: R > 511) on DDCs 0–3 and the rest in ascending R,
  so the shared FIR keeps up. They are
  programmed when a host client connects and deleted when it leaves. A host program can also ask for slices of its
  own at run time; the HPSDR bridge does, and clears the standing ones first.
- **`[pool] host_ddcs` and `web_ddcs`** cap how many DDCs each side may hold.
  - If the two add up to the DDC count or less (14 on a KiwiSDR, 13 on a FlyDog), it is a fixed split: each side
    always has its own DDCs.
  - If they add up to more, they overlap, and the host takes DDCs back from the web SDR when it needs them.

  Either way, a host request refused for link or FIR budget also takes back kweb's DDCs and is tried again. The host
  always comes first.
- **kweb** starts a band window or an own receiver only when a listener picks one, and only if the DDC, the link,
  the FIR and its CPU guard all have room. Wherever a host slice already covers the band, it uses that instead, at no
  cost to the link.
- **Listeners within the bands only:** set `free_window = off`, `own_max = 0` and `host_tuning = off` in `[kweb]`.
  Tuning and "go to" then reach only the `[window …]` bands; elsewhere a listener is told no source covers it. The
  full-band waterfall still shows everything. `host_tuning = off` stops tuning from landing on a host slice outside
  the bands (`show_host_slices = off` only takes them off the list), and hides them from the list; a band the host
  covers is still heard through its slice.
- **The zoomed waterfall** holds no DDC. Between frames, kbridge borrows the highest of DDCs 10–13 (a FlyDog: 9–12)
  that no slice is using; a listener or the host that needs it takes it at once, and the snapshots move to the next
  free one. Their frames use what SPI has left, outside the link budget, at the lowest priority.

### Example configurations

Practical set-ups drawn as diagrams for anyone, with what each leaves for web listeners and what runs out first, are in
**[use cases](https://madpsy.github.io/kiwi-offload/use-cases.html)** (the page is `docs/use-cases.html`, served by GitHub Pages).

Six configurations, each checked against kbridge's rules and drawn with what it uses, are in
**[Example configurations](docs/examples.md)**:

1. Every amateur band to a PC, at once
2. Ten HPSDR receivers at 192 kHz, with web users to spare
3. The widest slices: two of 1.48 MHz
4. A fixed split: FT8 on ten bands for a decoder, three DDCs for the web
5. A web SDR only
6. Skim every band, and share the listening

## Building

On a Linux PC (x86-64 or arm64), install the compilers once (Debian/Ubuntu):

    sudo apt install build-essential curl xz-utils gcc-arm-linux-gnueabihf g++-arm-linux-gnueabihf

then, from the repository root:

    ./build.sh            # the board release (Beagle and FlyDog) and the HPSDR bridge for this PC
    ./build.sh beagle     # only the board release: build/kiwi-offload-<version>.tar.gz
    ./build.sh hpsdr      # only the HPSDR bridge: build/host/kiwi-hpsdr-bridge_<arch> (and its test client)
    ./build.sh kradio     # only kradio: build/host/kradio_<arch> (and kr_probe_<arch>)
    HOST_CC=arm-linux-gnueabihf-gcc HOST_ARCH=armhf ./build.sh hpsdr   # (or kradio) cross-built for 32-bit ARM
    ./build.sh test       # host-side tests (GPS maths, kweb DSP, HPSDR framing, kradio)

On first use `build.sh` downloads the GNU PRU toolchain (no distribution packages it) from
[github.com/dinuxbg/gnupru](https://github.com/dinuxbg/gnupru) into `vendor/gnupru/`, checksum verified. The
individual make targets it runs:

| Target | Needs | Builds |
|---|---|---|
| `make bridge` | `gcc-arm-linux-gnueabihf` | `build/arm/kbridge` (static ARMv7) |
| `make -C kweb` | `g++-arm-linux-gnueabihf`, `curl` (fetches and cross-builds libopus 1.4 the first time) | `build/arm/kweb/kweb` |
| `make pru` | the GNU PRU toolchain in `vendor/gnupru/` (`build.sh` fetches it) | `build/pru/*.elf` |
| `make wasm` | `curl` | the FT8/FT4/FT2/WSPR WebAssembly decoders for the web page, from [ubersdr_wsprd](https://github.com/madpsy/ubersdr_wsprd)'s releases |
| `make hpsdr-pi` | `gcc-arm-linux-gnueabihf` | `build/arm/kiwi-hpsdr-bridge_armhf`: the HPSDR bridge for a FlyDog's Pi (static armhf, runs on Raspberry Pi OS 11) |
| `make dist` | all of the above | the release tarball (with `firmware/kiwi-offload-flydog.bit` when it is there) |
| `make -C host/hpsdr` | `gcc` | the HPSDR bridge for this machine (`host/hpsdr/build/`) |
| `make -C host/kradio` | `gcc` | kradio and kr_probe for this machine (`host/kradio/build/`) |
| `make` | `g++` | the eCPU assembler and eCPU code (`build/gen/`) |

You can override the cross-compiler prefix with `CROSS=` and the PRU compiler with `PRU_CC=` (for `build.sh` too).

### The FPGA image

You don't need to build it: the images are prebuilt in `firmware/` and every release includes them. Rebuilding one
needs Vivado 2024.2 (a large install; the free edition covers the XC7A35T): `tools/vivado_build.sh gateware stream
<name>` builds the KiwiSDR's into `build/vivado/<name>/` in about 15 minutes, and `tools/vivado_build.sh gateware
flydog <name>` the FlyDog's, from the same source (its constraints, `gateware/KiwiSDR_flydog.xdc`, are generated from
`KiwiSDR.xdc` by `gateware/flydog_xdc.py` on every such build). A rebuild of this repository matches
`firmware/kiwi-offload.bit` except for the build date in the header. The testbenches in
`gateware/stream/tb_*.v` run with Icarus Verilog (`iverilog -g2012`).

The Web-888's two images have a source tree of their own, `gateware/web888/`, which takes the snapshots from
`gateware/stream/` and has a smaller version of its packer (`sim/check_pack.py` compares the two). Both are prebuilt in `firmware/`. The numbers are receivers, filter banks, whole band (1 or 0) and
oscillators in DSP blocks. Each needs a folder of its own, and Python with numpy; the image comes out as `build/web888.bit`
in it:

    gateware/web888/stage.sh /tmp/w8wide      # -> firmware/kiwi-offload-web888.bit (mode = wideband)
    (cd /tmp/w8wide && vivado -mode batch -source build.tcl -tclargs 8 2 1 2)
    gateware/web888/stage.sh /tmp/w8slices    # -> firmware/kiwi-offload-web888-slices.bit (mode = slices)
    (cd /tmp/w8slices && W8_STRAT=Performance_NetDelay_high vivado -mode batch -source build.tcl -tclargs 14 3 0 14)

### The kernel module

`kodma` (`kmod/`) gives the PRUs DMA-able rings in DDR. A kernel module must be built against the exact kernel it
runs on, so it is not part of the release as a binary: the release carries its source, and `tools/install.sh`
builds it on the Beagle. It installs `linux-headers-$(uname -r)` from the Beagle's package sources, builds the
module with the Beagle's own gcc (a few seconds), installs it as `/lib/modules/<kernel>/extra/kodma.ko` and
loads it at boot. After a kernel update, run `tools/install.sh` again and it rebuilds the module. By hand, on the
Beagle:

    sudo apt install linux-headers-$(uname -r)
    make -C /home/debian/ko/kmod
    sudo insmod /home/debian/ko/kmod/kodma.ko

Cross-building it on a PC is possible (`make -C kmod KDIR=<that kernel's build tree> ARCH=arm
CROSS_COMPILE=arm-linux-gnueabihf-`) but needs the configured source tree of the Beagle's exact kernel, so
building on the Beagle is simpler.

## Layout

| Path | Contents |
|---|---|
| `docs/` | how it works in detail ([the FPGA and the Beagle](docs/hardware.md), [the software](docs/software.md)) and [example configurations](docs/examples.md) |
| `bridge/` | kbridge: FPGA loader, SPI/PRU drain (on a FlyDog, its own SPI reader thread), the full-band waterfall and DDC snapshots, GPS, shared-memory interface (`kshm.h`) |
| `kweb/` | the web SDR: C++17 server (`src/`), web page (`www/`, with `opus-decoder.min.js` from [wasm-audio-decoders](https://github.com/eshaz/wasm-audio-decoders): libopus in WebAssembly, so Opus plays over plain http), host-side tests (`test/`) |
| `pru/` | PRU firmware: SPI master (`kpru.c`) and lanes receiver (`klanes.c`) |
| `kmod/` | `kodma`: kernel module providing DMA-able DDR rings for the PRUs |
| `gateware/` | the stream FPGA design: KiwiSDR's Verilog plus the new DDC/FIR/packing/link modules in `stream/`; `--flydog` builds it for the FlyDog; `web888/` is the Web-888's |
| `card/web888/` | the Web-888's SD card: its build script, boot loader and kernel settings, device tree and first-start scripts |
| `firmware/` | the prebuilt FPGA images, KiwiSDR, FlyDog and Web-888 ([details](firmware/README.md)) |
| `host/hpsdr/` | kiwi-hpsdr-bridge, the openHPSDR emulator for a PC (or a FlyDog's Pi) |
| `radiod/` | [kiwi.so and web888.so](radiod/README.md): the radiod front-end drivers (`kiwi.c`, `web888.c`), their build script and its tests (`test/`: a fake kbridge, radiod's own filter code) |
| `host/kradio/` | [kradio](host/kradio/README.md): the Kiwi's slices as shared-memory I/Q streams for local programs (radiod's `sharedmem` driver), and the interface, `sharedmem.h` |
| `config/` | the example configuration, systemd units (the FlyDog's PPS and HPSDR bridge units among them), chrony/journald/watchdog snippets, the PPS device-tree overlay |
| `build.sh` | builds the release, the HPSDR bridge and runs the tests (see [Building](#building)) |
| `.github/workflows/release.yml` | on every push to `main`: tests, builds and publishes the release `latest` |
| `tools/` | installer and its downloader (`setup.sh`), service script, Vivado build scripts, Opus build, test programs |
| `upstream/` | files copied from [KiwiSDR](https://github.com/jks-prv/KiwiSDR) (`develop` branch at `2b92ec6`): the stock Verilog (for reference; `gateware/` is the modified copy), and the eCPU firmware source and assembler, unchanged but for `e_cpu/kiwi.gps.asm` (the GPS navigation bits by integrate-and-dump). The eCPU code in use, `upstream/bitstreams/KiwiSDR.rx8.wf3.aout`, is built from `upstream/e_cpu/` (`make ecode`, `build/gen/kiwi.aout`). |
| `third_party/` | [civetweb](https://github.com/civetweb/civetweb) (HTTP/WebSocket) and [pffft](https://bitbucket.org/jpommier/pffft) (FFT) |

## Hard limits of the hardware

See [Bottlenecks](docs/software.md#11-bottlenecks): the ADC's 933 Mbit/s can't leave the board raw; the two links carry 39 + 45 Mbit/s
(84 Mbit/s in total), split across DDCs however you like; the Beagle has one CPU core and 100 Mbit/s Ethernet; the
gateware fills 99.0 % of the XC7A35T's LUTs with 14 DDCs (the FlyDog's image 98.3 %, with 13). A FlyDog has one link, SPI, with a
52 Mbit/s budget ([On a FlyDog SDR](docs/software.md#on-a-flydog-sdr)). A Web-888 has one ADC (HF or VHF, never both) and
one gigabit port, which carries either the whole band or slices to the host.

## Licence

GPL v3, see [LICENSE](LICENSE). Files under `upstream/` and the gateware derived from them are KiwiSDR's (John
Seamons and contributors; the Verilog is GPL v3 or later, see `upstream/_LICENSE`, `upstream/_COPYRIGHT` and each
file's header). `host/hpsdr/` is GPL v3 (its own
`LICENSE`). `third_party/` keeps its own licences (civetweb: MIT; pffft: FFTPACK, BSD-like), as does
`host/krec/ko-nr/third_party/hamnoise` (HamNoise's noise-reduction networks: MIT, e04). `kweb/www/opus-decoder.min.js` is
wasm-audio-decoders' Opus decoder, copied unchanged (MIT, Ethan Halsall; it contains libopus, BSD): see
`kweb/www/opus-decoder.LICENSE.txt`. libopus (BSD) and the GNU PRU toolchain are fetched at build time under their own
licences.
