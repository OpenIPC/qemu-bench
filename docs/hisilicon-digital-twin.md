# A digital twin of a HiSilicon V4 IP camera

Design for running a HiSilicon V4 camera (Hi3516EV200/EV300, Hi3518EV300,
Hi3516DV200 and their Goke rebrands) entirely in emulation, with a world
in front of the lens. The goal is to develop and debug sensor drivers and
the 3A algorithms (AE, AWB) without the camera.

## Where we start

Already in place (`docs/hisilicon-venc.md`):

- **Unmodified vendor firmware runs end to end.** majestic and the SDK's
  `sample_venc` drive the sensor over I2C, VI → VPSS → VEDU, and produce
  decodable H.264 / H.265.
- **The ISP's statistics contract is known**, front end and backend,
  online and offline, from openhisilicon's headers and the driver and
  library objects. The closed `lib_hiae` / `lib_hiawb` close the loop:
  AE settles the exposure, and AWB settles gains that neutralise the light.
- **Runs are deterministic** (`-icount shift=0`), and observable
  (`/proc/umap/isp`, `-global hisi-vi.stats-trace=on`).

What is missing is the world and the physics:

- the scene is eight grey bars computed analytically;
- the sensor is a register file plus an exposure formula;
- the ISP writes statistics but no image: the picture VPSS paints does
  not change with exposure or white balance.

## Architecture

```
            QMP / -global                         gdb, record/replay
                 │                                       │
   ┌─────────────▼────────────┐                          │
   │ hisi-scene (the world)   │  scene image, light level and colour
   │  reflectance grid,       │  (later: timeline, flicker, IR)
   │  per-frame camera state  │◄──────────────┐
   └──────┬──────────────┬────┘               │ exposure, WB gains
          │ radiance      │ display pixels     │ of the current frame
   ┌──────▼─────┐  ┌──────▼──────┐     ┌───────┴──────┐
   │ sensor     │  │ hisi-vpss   │     │ hisi-vi      │
   │ (I2C model)│  │ output      │     │ VI + ISP FE/ │──► STT / registers
   │ exposure,  │──┤ channels    │     │ BE statistics│      │
   │ gain, mode │  └──────┬──────┘     └──────────────┘      ▼
   └────────────┘         ▼                          ISP driver, lib_hiae,
                     hisi-vedu ──► H.264 / H.265      lib_hiawb (guest)
```

The guest is untouched. Everything the twin adds lives behind registers
the vendor stack already drives.

### Layer 1: the scene (`hisi-scene`)

One device per machine, `/machine/scene`. It holds what is in front of
the camera and the camera's per-frame state.

- **Source.**
  - The built-in grey bars, the default; this keeps today's tests.
  - A binary PPM (`P6`, sRGB, decoded to linear).
  - A PFM (linear float, so HDR scenes keep their range).

  Both convert from anything with ImageMagick or ffmpeg and need no
  library in QEMU. Video sources (y4m) come later.
- **Light.** Brightness (`light`, 16-bit raw units a row at ×1 gain for a
  white surface) and colour as the sensor sees it (`light-r`, `light-b`,
  per mille of G).
- **The camera's own light.** With `ircut` 1 (the filter out of the light
  path), `lamp` (0/1) adds `lamp-light` to the light and `ir-ambient` per
  mille of it comes in as infrared; with the filter in, neither reaches the
  sensor. Both are grey, and both are also GPIO inputs of
  the same names, for a machine to wire to the board's pads (Fullhan:
  `lamp-gpio=`, `ircut-gpio=`, docs/fullhan.md). Lamp off and filter in leave
  the light exactly `light`.
- **Runtime control.** Every property is settable while the guest runs:
  `qom-set /machine/scene light 1200`.
- **Interfaces.**
  - Consumers ask for the reflectance grid at a resolution they choose;
    it is cached per size and source.
  - `hisi-vi` publishes the frame's exposure level and the white balance
    gains the driver programmed.
  - `hisi-vpss` turns reflectance into display pixels with them.

### Layer 2: the sensor

Today's catalogue models (`hw/i2c/image-sensor.c`) report exposure,
gain and window through `image_sensor_exposure()`. The twin needs more:

- **Timing:** modes, VTS/HTS to frame rate, and when a write takes effect
  (frame N+1 or N+2, group hold). `hisi-vi` already applies exposure one
  frame late; per-sensor latency belongs in the sensor.
- **Readout:** black level, saturation, noise (shot, read, dark), fixed
  pattern, rolling shutter.
- **A datasheet checker:** warnings for writes real silicon punishes:
  - exposure past VTS − margin;
  - gain outside the table;
  - registers written mid-frame without group hold;
  - streaming before the PLL locks.
- **An I2C log stamped with frame and line,** so a driver's writes are
  seen against the sensor's frame.

### Layer 3: the ISP

- **Statistics from pixels (step 1).** The front end and backend compute
  their statistics from the rendered grid, not from formulas: per-sample
  clipping, zones that straddle edges, histograms of a real distribution.
- **Next, the hardware's own definitions:**
  - black level subtraction;
  - the AE skip and crop;
  - zone weights;
  - the AWB white region (`CR_MM` / `CB_MM`, which decide a zone's count).
- **Pixels.** The backend's pipeline, driven by the driver's registers
  and LUTs (their DDR addresses are known, VIPROC 0x6fc onward):
  - BLC → LSC → WB gains → demosaic → CCM → gamma → CSC.

  Step 1 starts with the part that makes the loop visible: exposure, WB
  gains, a fixed gamma and BT.601, so the encoded video follows AE and
  AWB.

The rule for this layer: statistics must be right at the bit level, while
the image only has to be plausible.

### Layer 4: debugging and analysis

- **Scenarios:** scripted changes of scene and light over time (QMP from a
  test, later a timeline file): lights off, sunrise, a backlit window,
  mains flicker.
- **A per-frame record:**
  - the scene and light;
  - the sensor registers in effect;
  - the statistics written;
  - AE / AWB decisions;
  - the frame encoded.

  From it, plot convergence, overshoot and steady-state error.
  `stats-trace` is the first piece.
- **Determinism and debuggers:**
  - `-icount` and QEMU record/replay make a 3A oscillation exactly
    reproducible;
  - gdbstub covers the kernel drivers;
  - gdbserver in the guest covers majestic and the libraries (the SDK's
    `.a` files carry symbols).
- **Fault injection:** I2C NACKs, dropped frames, late interrupts, a
  sensor that ignores group hold.

## Other families

The scene is not HiSilicon's alone: the Grain Media machines build
`hisi-scene` too and put it at `/machine/scene`, where `gm-isp` measures
it through an OV2715 (`ov2710-sensor`, SensorSync) for the vendor's
in-kernel AE / AWB, and `gm-vcap` paints it. `gm-isp.record` writes this
document's record, so `twin-metrics.py` scores a Grain Media scenario
unchanged (`qemu-boot/test-grainmedia-scenario.sh`, docs/grainmedia.md
"The digital twin").

## Validation against hardware

The twin is trusted once it agrees with a camera:

1. On a real camera, capture raw Bayer and the ISP's statistics block
   under a known light (a grey card, a colour checker, two colour
   temperatures).
2. Feed the same raw to the twin as a scene. The statistics must match bit
   for bit; then compare the AE and AWB trajectories.
3. Calibrate the sensor's colour response (`light-r` / `light-b` per
   illuminant) from the same captures.

## Steps

| Step | What | Where |
|---|---|---|
| 1 | Scene device; statistics from the rendered grid; VPSS paints the scene through exposure, WB and gamma; runtime control over QMP | `hisi-scene.c`, `hisi-vi.c`, `hisi-vpss.c` |
| 2 | Register-accurate SmartSens / GalaxyCore models: timing, write latency, datasheet checker, I2C frame log | `hw/i2c/` |
| 3 | Scenario engine and metrics: timelines, per-frame CSV, convergence checks in CI | tests, `hisi-scene.c` |
| 4 | Differential validation against one real camera | `qemu-boot/`, docs |
| 5 | Backend pixel pipeline from the driver's registers and LUTs | new ISP model |

Each step is one PR, landed before the next starts.

## Step 1 in detail

- **`hisi-scene`** (`qemu/hw/misc/hisi-scene.c`, `include/hw/misc/hisi-scene.h`).
  - A bus-less device created by the HiSilicon machine as `/machine/scene`.
  - Properties (all runtime-settable; `-global hisi-scene.*` at start):
    - `file` (PPM/PFM; empty for the bars);
    - `light`, `light-r`, `light-b`;
    - `lamp`, `lamp-light`, `ircut`, `ir-ambient`.
  - API:
    - `hisi_scene_grid(scene, w, h)` returns linear reflectance, three
      channels, 0..1 (cached);
    - `hisi_scene_set_frame(scene, level, wb_r, wb_b)` records the
      current frame;
    - `hisi_scene_display()` maps a reflectance pixel to display Y / Cb / Cr.
- **`hisi-vi`** renders the grid at an eighth of the sensor's window in
  each direction. Each grid pixel stands for 8 × 8 sensor pixels, i.e. 4
  of the AE's skip samples. All statistics (histograms, AE / AWB zones,
  globals, offline strips) are computed by summing grid pixels. Its
  `light*` properties move to the scene.
- **`hisi-vpss`** paints each channel from the scene at the channel's size:
  - reflectance × the light × the frame's exposure level, scaled to
    0..1 of the sensor's range;
  - × the WB gains, then gamma 1/2.2, then BT.601 limited range;
  - with the frame counter kept in the top twelfth for the stream checks.
- **Tests.**
  - `test-hisi-isp.py` keeps its expected values: with the bars on a grid
    whose bars and zones align they are unchanged.
  - It also loads a PPM scene and changes the light over QMP while the
    machine runs.
  - majestic's end-to-end tests run unchanged.

## Step 2 in detail

- **`sensor-sync`** (`hw/i2c/sensor-sync.c`, `include/hw/i2c/sensor-sync.h`)
  is the timing a model embeds:
  - whether a frame clock drives the sensor;
  - group hold;
  - the frame counter and the frame's start;
  - the frame's length and rows;
  - violations.

  The `image-sensor` interface gains `frame_start()` and `frame_ns()`.
  Latching starts with the first `frame_start()`, so machines whose ISP
  has no frame clock (Ingenic, SigmaStar, Novatek, Xiongmai) keep applying
  writes at once.
- **SmartSens** (`hisi-smartsens`) keeps what the driver wrote and what the
  frame uses.
  - Latched at frame start: the registers `sc2315e_cmos.c` writes every
    frame (exposure 0x3e00–02, gains 0x3e06–09, VTS 0x320e/f, 0x3301,
    0x3632).
  - Group hold: 0x3812, 0x00 opens and 0x30 closes; a group applies at the
    frame start after it closes.
  - Frame length: HTS (0x320c/d) × VTS / `pclk`, by default 74.25 MHz
    (1080p30 at 2200 × 1125, the SC2315E's init table). `hisi-vi` runs its
    frame clock from it, so a driver's frame-rate change or slow shutter is
    a real change of timing.
  - Rules:
    - exposure beyond 2 × VTS − 4 half rows;
    - a frame shorter than its window;
    - window, HTS, MIPI, PLL or bit-depth registers changed while
      streaming (0x0100).
- **GalaxyCore**, the 16-bit parts (GC4653, GC2093, GC2083): exposure,
  gains and VTS latch at frame start (`gc4653_2l_cmos.c`'s list, plus
  GC2083's exposure 0x0d03/04 and gain 0x00b8/b9). The rule is exposure
  beyond VTS − 8. The pixel clock is not modelled yet.
- **Observability.**
  - QOM properties on the sensor: `frame`, `violations`, and the
    `lines` / `vts` in effect.
  - `-d guest_errors` reports each violation with its frame and line.
  - `trace-i2c=on` logs every write, e.g.
    `smartsens-2238: frame 24 line 0: 3e01 = 07`. The vendor ISP's sync
    writes land at line 0, from its frame-start interrupt.
- **Fault injection.** `late-latch=N` on the sensor makes its Nth latch
  that changes a register (counted from reset; `latches` reads the count
  so far) land a frame late, as when a driver's I2C runs past the frame
  boundary. The frame keeps the previous exposure for one more frame.
  It fires once and then reads 0. `trace-i2c=on` logs it.
- **What it found.** majestic's SC2315E (hi3516ev200), SC2335
  (gk7205v200) and GC4653 (hi3516ev300) drivers break no rule. The test
  shows that a driver which does is caught.

## Step 3 in detail

- **Timeline** (`-global hisi-scene.timeline=FILE`, or `qom-set` at
  runtime). One event per line, in seconds of the scene's clock, which
  starts at the first frame the ISP measures (and again whenever a
  timeline is loaded):

  ```
  20 light=150                           # a step
  35..39 light-r=550->1000 light-b=700->400    # a ramp, a step a frame
  50 file=/path/office.ppm               # any scene property
  ```

  Events apply at frame boundaries (`hisi_scene_frame_begin()`, called by
  `hisi-vi` before it measures a frame), through the same property
  setters as QMP.
- **Record** (`-global hisi-vi.record=FILE`): a CSV line for each
  measured frame. The columns are `t, frame, light, light_r, light_b,
  lines, gain, r, g, b, wb_r, wb_b, violations`:
  - the scene's clock and light;
  - what the sensor applied;
  - the statistics' raw means;
  - the WB gains the driver programmed (offline, read from the strips'
    register images);
  - the sensor's violation count.
- **Metrics** (`qemu-boot/twin-metrics.py RECORD`): the segments come from
  the record itself, a new one each time the light stops changing. For
  each segment the tool reports:
  - its steady G level;
  - how long G takes to stay within `--tol` of it;
  - the overshoot after that;
  - the level against the first segment (does AE bring the picture back
    to its target?);
  - R and B × their gains against G at the end (how neutral AWB leaves a
    grey).

  It fails a segment (other than the first, which is boot) that does not
  settle within `--settle-max` seconds, comes back more than `--tol` off,
  leaves white balance more than `--awb-tol` off or has no gains, or is
  too short to measure. With `--timeline`, every change the timeline
  plans must show in the record.
- **`qemu-boot/test-hisi-scenario.sh`** runs majestic through a default
  scenario: a quarter of the light at 20 s, full at 35 s, a warmer light
  (R 0.82 / B 0.52) at 50 s, stopping at 65 s. It runs in CI on
  hi3516ev200, enforcing AE, white balance and the timeline.
  - lib_hiawb froze in some runs (OpenIPC/qemu-bench#252) until
    OpenIPC/openhisilicon#295. The open `open_isp.ko` never moved the
    hardware to the other online statistics buffer, so every other frame
    it read the copy made at boot. When a boot AE step latched a frame
    late, that copy and the live frame passed `AWBSceneFixeCheck` as a
    fixed scene. `late-latch` on the sensor provokes such a step.
  - AE meets the quarter light with exactly 4x the exposure (61 to 244
    rows) and is back at its level within 1 s.
  - Under the warm light AWB moves its gains from
    R x1.64 / B x1.52 to x1.23 / x1.89 over about 5 s, leaving a grey
    within 2 %.

## V5 (Hi3516CV610)

The cv608 / cv610 / cv613 machines run the twin as V4 does, with the V5
layouts (`media_gen = 5`; `docs/hisilicon-venc.md`, "V5").

- **The scene and the ISP.** `hisi-vi` writes the statistics in V5's
  layout. Each frame goes to the addresses latched at its start, because
  the driver reprograms a buffer right after it reads it.
- **The sensor.** The default is the SC4336P, load_hisilicon's.
  - Its 4M mode leaves HTS at reset: 2800, the catalogue's `hts`. At 126
    MHz (`pclk`) VTS 1500 is 30 fps, so VI's frame clock follows the
    driver's VTS.
  - It counts exposure in rows (`exp-rows`; most SmartSens parts count
    half rows). An exposure longer than the frame is a violation.
  - Its digital gain steps its coarse part in 0x3E06.
- **AWB.** lib_awb keeps the gains inside the sensor's calibrated range.
  The SC4336P's calibration puts its grey at R 0.625 / B 0.565 of G, so
  cv6xx scenes start there, and the scenario's warm light is R 0.70 /
  B 0.52, along its colour line. Under hisi-scene's default light, the
  SC2315E's, its AWB barely moves.
- **`test-hisi-scenario.sh --soc hi3516cv610`** (CI) passes.
  - AE settles from boot in 1 s and takes the quarter light with 4x the
    exposure (73 to 289 rows), back at its level 0.4 s after the light
    returns.
  - AWB ends the warm light at -0 % / -1 % of G.
  - 1954 frames in 65 s (30.0 fps), no violations.

## Audio (`hisi-aiao`)

The EV200-class dies (Hi3516EV200 / EV300, Hi3518EV300, Hi3516DV200,
GK7205V200 / V300, GK7202V300, GK7201V200) move audio through the AIAO at
0x100e0000, SPI 42, the kernel's "AIO Interrupt". `aio.ko` programs it and
`ai.ko` / `ao.ko` take the interrupt. Until this model, the EV200 machines
left the window unmapped and the Goke V4 ones had a plain register bank.
AI started, but no frame ever arrived.

The register map comes from `aio.ko`'s HAL symbols. The values come from a
lab GK7201V200 running majestic.

| Offset | Register |
|---|---|
| +0x0000 | interrupt enable: bit n capture channel n, bit 16 + n playback |
| +0x0004 | interrupt status, the same bits |
| +0x0100 + 8n | capture channel n's clocks: NCO increment over 1800 MHz / 2^27 (bits 0-26), then the bit clock's divider (bits 0-3) and bit clocks a frame (bits 4-6) |
| +0x0140 + 8n | the same for playback channel n |
| +0x1000 + 0x100n | capture channel n; +0x2000 + 0x100n playback |
| ch +0x00 | interface: sample width (bits 2-3), channel count (bits 4-5, 7) |
| ch +0x04 | bit 28 start, bit 29 stopped |
| ch +0x7c / +0x80 | ring address, high / low |
| ch +0x84 / +0x88 / +0x8c / +0x94 | ring size, write pointer, read pointer, bytes an interrupt |
| ch +0xa0 / +0xa4 / +0xa8 / +0xac | mask, raw, masked status, write-1-to-clear: bit 0 a transfer, bit 1 full (capture) or empty (playback) |

The board and the twin compared under the same majestic (/proc/umap/ai and
/ao, /proc/interrupts):

| Rate | Capture | Playback | Board, interrupts a second | Twin |
|---|---|---|---|---|
| 8 kHz | 320 B / 20.0 ms, ring 1024 | 640 B / 40 ms | 75 | 73 |
| 16 kHz | 640 B / 20.0 ms, ring 1920 | 640 B / 20 ms | 100 | 96 |
| 48 kHz | 960 B / 9.9 ms, ring 2944 | 640 B / 6.7 ms | 250 | 229 |

The twin's frame times match the board's to 1 %.

- **Capture** is a 1 kHz sine (`-global hisi-aiao.tone=N`). It reaches the
  RTSP track as a clean tone, at the 999.7 Hz peak.
- **Playback** goes to an audiodev:
  ```sh
  -audiodev wav,id=a0,path=out.wav -global hisi-aiao.audiodev=a0
  ```
  With `-global hisi-aiao.mic=on`, capture channel 0 comes from the
  audiodev too.
- **A tone POSTed to majestic's `/play_audio`** comes out at its own pitch
  and length. Afterwards the output holds the clip's last sample, because
  the driver keeps refilling the ring with it. The board's ring reads
  `0xF020F020` after the same clip.
- **Timing.** Transfers keep their own schedule. The device catches up
  whenever the driver reads a pointer or a status, or moves its pointer,
  so a late timer costs latency, not samples.
  - The H.265 encoder (`hisi-vedu`) works in the main loop. Under
    majestic's default 1080p main stream plus substream, the main loop
    runs audio timers 50 ms late at the median and up to 0.5 s late.
  - majestic then sends about a quarter of the audio packets over RTSP,
    although it takes all 50 frames a second from AI.
  - With the video load down (360p at 5 fps, no substream) transfers are
    on time (median 10 us) and RTSP carries 599 of 600 packets.
  - `-global hisi-aiao.trace=on` logs every write and how late each
    transfer landed.
- **Switching capture from mono to stereo while it runs** behaves as on
  the board, including how a streamer copes with a mono frame arriving
  after stereo was asked for. A lab GK7201V200 and the twin fail the same
  way on the same sequence of settings saves.

`qemu/tests/test-hisi-aiao.py` checks the rings, rates and interrupts under
qtest (CI).

### WAV files and the playback heard

- `-global hisi-aiao.out-wav=FILE` writes what the heard playback channel
  sends, sample for sample at the programmed rate in guest time (16-bit,
  the channel's first two slots), whatever the host's audio does. The
  header is kept current, so the file is whole whenever QEMU stops.
- `-global hisi-aiao.in-wav=FILE` is what capture channel 0 records: a
  16-bit PCM WAV, its first channel, at the file's own rate against the
  channel's, looped.
- The heard playback channel, for the audiodev and `out-wav`, is the one
  started last, mono or stereo as programmed.

### Hi3536DV100

The NVR's AIAO is the same block at 0x13040000, SPI 32
(`hi3536dv100.dtsi` audio@13040000). Its `aio.ko` HAL has the same
channel blocks, pointers, interrupt bits and divider codes. Its NCOs
divide 786.432 MHz, not 1800 MHz: `AIAOGetMclkCfg` gives 0x200000 for a
12.288 MHz MCLK, 0x155555 for 8.192 MHz, 0x1d6666 for 11.2896 MHz
(`hisi-aiao.clk-hz`, set from the SoC table's `aiao_clk_hz`). It has
one capture channel (AI device 0, I2S) and two playback channels (AO
device 0, I2S; AO device 1, the HDMI transmitter's input).

Boards that take sound in have a TI TLV320AIC31 on I2C 0 at 0x18. `-M
hi3536dv100,codec=tlv320aic31` adds it (`tlv320aic31`: the datasheet's
two register pages, page select, auto-increment, soft reset to the reset
values, the power status registers). The SDK's `tlv_320aic31.ko` writes
0xaa to its register 2 and reads it back, and refuses to load without
it, so `/dev/tlv320aic31` says the board has an input. The I2C
controller has its interrupt (SPI 10): the kernel's i2c-hibvt sees one in
the device tree and then feeds the TX FIFO from it.

What vigil (an NVR application) does with it, as measured:

| | Programmed | Result |
|---|---|---|
| HDMI sound | AO 1, 48 kHz stereo, 4 KiB transfers | a camera's 1 kHz G.711A tone in `out-wav` at 1000 Hz, 48 kHz stereo |
| Talk | AI 0, 16 kHz, two I2S slots, 1280-byte transfers | `in-wav`'s 440 Hz reaches the camera as G.711A (with the AI channel's user frame depth set; `ai.ko`'s `HI_MPI_AI_GetFrame` returns nothing without it) |

```sh
qemu-system-arm -M hi3536dv100,flash-file=flash.bin,codec=tlv320aic31 -m 512M \
    -kernel uImage -append "mem=160M console=ttyAMA0,115200 rootfstype=squashfs init=/init" \
    -global hisi-aiao.out-wav=hdmi.wav -global hisi-aiao.in-wav=mic.wav ...
```

### Hi3536CV100

The same block at 0x13140000, SPI 40 (`hi3536c.dtsi` audio@13140000;
Dahua's `hi3536c_aio.ko` requests Linux IRQ 72). Its NCOs divide 500 MHz:
`AIAOGetMclkCfg` gives 0x3254e7 for a 12.288 MHz MCLK and 0x218def for
8.192 MHz. Dahua's NVR2XXX-W-4KS2 boards carry a Nuvoton NAU88C10 on I2C 0
at 0x1a (`codec=nau88c10`: the NAU8810's 7-bit register / 9-bit value map,
a write the register shifted left with value bit 8, then bits 7..0;
register 0 the reset; ID 0x1a at 0x3f). The application's libadda resets
and initialises it, then plays AO 0 at 8 kHz (the codec) and AO 1 at
48 kHz (HDMI).

## Open questions

- **Which camera to twin and validate first:** an EV300 or GK7205V200
  board on the desk makes step 4 possible early.
- **Speed and fidelity:** statistics at zone resolution and pictures at
  channel size keep TCG near real time; full-resolution Bayer rendering is
  for later and optional.
- **The focus of driver debugging:** kernel-side sensor control or
  user-side 3A tuning. It decides whether step 2 or step 5 comes next.

## Clock gates

On silicon a block whose CRG clock gate is off does not answer: depending on
the block, a read returns 0 or never completes, and then the CPU hangs without
an oops. Linux turns off every running clock that no driver claimed
(`clk_disable_unused()`), and the vendor modules do not claim theirs. That
hung hi3516ev300_neo on cameras while the same image booted here
(OpenIPC/firmware#3399), for three reasons:

- the CRG was a register file, a gate bit had no effect on its block;
- the gates of the crypto blocks and the OTP started off, unlike after U-Boot,
  so Linux had nothing to turn off;
- no job ran that image's module loader. Without `mem=` on the command line
  the machine adds `mem=32M`, the media memory can not be reserved, and the
  loader fails before it reaches the module that hangs.

`HisiSoCConfig.clk_gates` lists `{CRG offset, bit, block, behaviour}` and
`crg_defaults` what U-Boot leaves. An access to a gated block is reported once
per turn-off on stderr (`hisi-crg: read of otp at 0x100a0028 with its clock
off ...`) and then does what the entry says. `-M <machine>,clock-gating=`
picks `silicon` (default), `warn` (report, then serve the access) or `off`.

Only hi3516ev300 has a table, measured on a camera. To add a SoC, read its CRG
in U-Boot (`md.l 0x12010000 0x90`), then boot the kernel with `init=/bin/sh`
and read each block with its gate cleared and set (`devmem`). An entry without
`.measured` only warns.

- `qemu/tests/test-hisi-clock-gates.py`: the registers and the stall.
- `qemu-boot/test-hisi-neo-modules.py`: `load_hisilicon` of a neo image.
