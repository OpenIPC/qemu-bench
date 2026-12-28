# Molchip (`fy01`, `fy10p`)

Molchip's DVR and NVR SoCs (a Fullhan company): two Cortex-A7 behind a
GIC-400 among DesignWare blocks and Molchip's own DMA, GPIO, timers, RTC,
watchdog and SPI flash controller. They share no memory map with Fullhan's
cameras ([fullhan.md](fullhan.md)), but some of its blocks: the UART, the
AES engine, the eFuse controller, and the FH885xV200's video encoder and
background model. One machine file, `hw/arm/molchip.c`, covers both dies
through a table. Both have the media path of a recorder: decoders, scalers,
display, encoders and sound. Analogue video input is not modelled.

## Machines

| Machine | Chips | DRAM | Boot tested |
|---|---|---|---|
| `fy01` | MC6630 (DVR), MC6830 (NVR) | `0x80000000`, 512 MB | MC6830 NVR dump: vendor application on the HDMI output, a camera's H.264 and H.265 live on it, web and RTSP servers; the MC6630 SDK's demo |
| `fy10p` | MC6850 (NVR) | `0x40000000`, 512 MB | MC6850 NVR dump: `login:`¹; its media drivers with test programs |

Both were booted from whole 16 MiB SPI NOR dumps (owners' reports
r-479sq8v4 and r-4hwu8xin; not distributable, so not in CI): vendor SPL,
U-Boot 2017.09, Linux 4.9.138 on both cores, squashfs root.

¹ The read of that chip has dropouts, in both squashfs images and in the
JFFS2 partition (about 1500 scan messages), so its application does not
start. The kernel modules in it are whole, and FY10P's media blocks were
modelled from them and checked with them.

```sh
cp dump.bin copy.bin        # erases and programs are written back
bash qemu-boot/run-molchip.sh fy01 copy.bin
# a SATA disk, and the application's web server on port 8080
qemu-system-arm -M fy01,flash-file=copy.bin -nographic \
  -drive file=disk.img,if=none,id=d0,format=raw -device ide-hd,drive=d0,bus=ide.0 \
  -nic user,hostfwd=tcp::8080-:80
```

Machine options: `flash-file=`, `flash-type=` (the m25p80 part; default by
the image's size, `mx25l12805d` for 16 MiB), `nand=on` (implied by an image
over 32 MiB, which is taken as data without OOB), `audiodev=`.

With `-kernel` (the SDK's zImage and device tree) FY01 needs the memory the
device tree reserves its media heap in: `mem=256M` on the command line with
the SDK's own.

A SPI NAND boots too: the SPL at 0, U-Boot at `0x20000` (`0x8000` on NOR),
and where the SDK's `bootcmd` looks, the zImage at `0x80000` with the device
tree appended to it, which this U-Boot takes whatever address `bootz` is
given. There the SDK's kernel finds the chip, and a UBIFS written on it is
whole after a restart. In the device tree the `spi_nfc` node has to be on and
the `spi-nor-controller` one off.

## Sources

| Source | What it gave |
|---|---|
| MC6630 SDK V1.3.0 (2021-03): U-Boot 2017.09 (`mach/molchip_fy01.h`, `board/molchip/fy01`), Linux 4.9.138 | FY01's map, the SPL's DDR polls, core release, every driver the models are checked against |
| the two dumps' device trees | interrupts, and FY10P's map |
| the two dumps' register traffic | what the SDK does not cover: FY10P's strap, timers, ROM call and reset |
| the MC6850 dump's kernel modules (SDK build V1.0.0, 2022-03) | FY10P's media blocks |

No public kernel or boot loader source for FY10P was found.

## Differences between the dies

| | FY01 | FY10P |
|---|---|---|
| DRAM / SRAM | `0x80000000` / `0x38B00000` | `0x40000000` / `0x38A00000` |
| MPIDR | `0xF00`, `0xF01` | `0x100`, `0x101` |
| core 1 | AP_AHB `0x10000000`: reset `+0x3C` bit 1, start address `+0x5C` | CPU control `0x02E00000`: `+0x0C` bit 1, `+0x14` |
| UART0 | `0x18300000`, SPI 18 | `0x18400000`, SPI 14 |
| UART0's DMA requests, Rx / Tx | 2 / 3 | 0 / 1 |
| timers, `0x1A000000` | DesignWare APB, 24 MHz (`fh-timer`) | Molchip's, 0x40 apart (`mc-timer`) |
| NAND strap, `0x28000000` | `+0x74` bit 1 | `+0x6C` bit 1 |
| reboot | watchdog | `0x5A5A5A5A` to `0x280000B0`, 1 to `0x280000AC` |
| Ethernet | EQOS at `0x1B900000`, embedded 100M PHY at address 10 | two EQOS, `0x1B800000` and `0x1B900000`, RGMII PHYs |
| SATA | `0x27000000` | `0x20000000`, `0x20400000` |
| GPIO banks | 5, `0x100000` apart | 13, `0x10000` apart |

## Boot

The mask ROM reads the image at flash 0: `PERF`, a load address, a length,
and at `+0x100` the SPL, which it enters in SRAM. The machine does the same
with `flash-file=` and no `-kernel`. The SPL sets up the DDR (the
controller's and PHY's done bits are the `ready` lists in `McSoCConfig`),
reads the strap, and loads U-Boot from `0x8000`. FY10P's SPL then calls the
ROM at `0x264` (Thumb) with the U-Boot image's own `PERF` header in r0; the
ROM jumps to the header's load address, and so does the stub there.

Flash layout of both dumps: `mboot` 448K, `bootenv` 64K, `kernel` 3M,
`rootfs` 2M (squashfs), `nvrfs` 7M (squashfs), `logo` 1.5M, `miscfs` 1.5M
(JFFS2).

## Media (FY01)

All of it runs under the vendor's own drivers and libraries. What was
checked with the SDK's `nvr_sample`, and how:

| Path | Blocks | Checked |
|---|---|---|
| playback, 1 to 4 channels, zoom | `mc-vdu`, `mc-vppu`, `mc-vou`, `mc-hdmi` | screenshots, HDMI and CVBS |
| the UI: GUI layer, cursor, blits | `mc-vppu` (TDE, VDMA), `mc-vou` | screenshots |
| H.265 and H.264 encoding, two channels | `mc-vpu`, `fh-v200-bgm`, `fh-v200-veu` | the recordings, 960x1088 to 1920x1440, decode without errors in ffmpeg |
| snapshots, also while encoding | `mc-vpu`, `mc-jpeg` | the files |
| audio out, analogue and HDMI; audio in | `mc-i2s`, `mc-dma64` | pitch and length of what came out, or was recorded |

| Block | Address | Interrupt (SPI) | Model |
|---|---|---|---|
| VOU, HD and SD | `0x34100000` | 77, 78 | `mc-vou` |
| HDMI transmitter | `0x34200000` | | `mc-hdmi` |
| VPPU, VDMA | `0x30200000`, `0x30300000` | 81, 71; 66 | `mc-vppu` |
| VPU | `0x30D00000` | 80 | `mc-vpu` |
| VDU (Chips&Media Wave5) | `0x24900000` | 79 | `mc-vdu`, over FFmpeg |
| JPEG | `0x24300000` | 82 | `mc-jpeg` |
| VEU (Fullhan's HHE) | `0x38A00000`, job `0x38AC9000` | 75 | `fh-v200-veu` |
| BGM | `0x11806000` | 83 | `fh-v200-bgm` |
| I2S 0 to 3 | `0x19700000`, 1 MiB apart | DMA 10 + 2n in, 11 + 2n out | `mc-i2s` |

**The screens.** The display is a QEMU console, `vou`: head 0 is HDMI (and
VGA), head 1 CVBS. Use any `-display`, `-vnc`, or QMP:

```
{"execute": "screendump", "arguments": {"device": "vou", "head": 1, "filename": "cvbs.ppm"}}
```

**The sound.** I2S 0 and 1 are the analogue codec's, 2 the second input, 3
HDMI's. `-audiodev pa,id=a -M fy01,audiodev=a` plays it;
`-global mc-i2s.out-wav=/tmp/nvr` writes `/tmp/nvr-i2s1.wav` and so on. What
a guest records is a 440 Hz sine (`-global mc-i2s.tone-hz=`, 0 for silence).
The codecs themselves are not there, so the rate they would clock I2S 0 to
2 at is a property, `slave-rate`, 8000 Hz.

**Pictures between blocks.** The compressed formats are the silicon's own
and undocumented. The models pass NV12 where only they look
(`mc-media.h`), and the encoder's 192, 224 or 256-byte tiles in the packing
the Fullhan models use (`fh-v200-tile.h`), which loses a few levels.

**The encoder** writes real streams, with the vendor driver's own parameter
sets, but it is not the vendor's encoder: rates and quality differ, and an
H.264 IDR picture is coded at the resolution of 4x4 blocks
(`hantro-h264.c`), which the P pictures after it sharpen.

The demo's recordings, `.mp4` by name, are `IMKH` and 36 more bytes and then
an MPEG program stream.

## Media (FY10P)

Checked with the vendor's modules from the MC6850 dump and small programs on
their ioctls, not with a vendor application.

| Block | Address | Interrupt (SPI) | Model | Checked |
|---|---|---|---|---|
| VDU, a slice decoder | `0x24100000` | 69 | `mc-vdu2`, over FFmpeg | H.264 and H.265 the same as ffmpeg's |
| VPPU, TDE | `0x24300000`, `0x24200000` | 75, 72 | `mc-vppu` | scaled pictures on the screen |
| VOU, HDMI | `0x34100000`, `0x34200000` | 54 to 56 | `mc-vou`, `mc-hdmi` | screenshots |
| VPU | `0x33000000` | 79 | `mc-vpu`, version 2 | its outputs, masks, overlays |
| VEU | `0x38C00000` | 62 | `fh-v200-veu` | the streams decode in ffmpeg |
| JPEG | `0x26000000` | 73 | `mc-jpeg` | encoded and decoded files |
| BGM, version 3 | `0x26200000` | 70 | `mc-bgm` | a moving block's count, runs and map |
| NNA | `0x39000000` | 76 | `mc-nna` | jobs finish; nothing is computed |
| I2S 0 to 3 | `0x19700000`, 1 MiB apart | DMA | `mc-i2s` | a tone on I2S 0 and 1 |

- **Register lists** (BGM, NNA): a header with the register's word index in
  15:0, the count in 30:24 and "more follow" in bit 31, then the values.
  Every packet starts on 8 bytes.
- **BGM**: `0x98` alone says how many operators run. Bit 16 of `0x7C` does
  not mean the last.
- **JPEG**: its driver waits for bit 17 of `0x24000014` before it resets the
  block.

## Inputs that are not there

| What | How to give it |
|---|---|
| a remote control's key (FY01) | `qom-set /machine/ir scancode 0xe51a4040` |
| keys on the ADC, voltages (FY10P) | `qom-set /machine/adc ch1 700`, 0 to 4095 |
| what a PWM puts out | `qom-get /machine/pwm period[0]`, `duty[0]`, in clocks of 24 MHz |

The MC6850's device tree has both ADC nodes off. The audio codec at I2C
`0x10` (`mc-codec`) is registers only: the sound goes by I2S.

## Devices worth knowing

- **`mc-spic`**, the flash controller: one for NOR and NAND. The address
  length counts dummy bytes. Reads go to the m25p80 as plain READs. An erase
  sends its address as data. A NAND page read with another ECC layout than it
  was written with, or written without ECC, reports uncorrectable; the code is
  a checksum, not the hardware's BCH, so no flipped bit is corrected. A
  two-plane chip is `-global mc-spic.nand-planes=2`.
- **`mc-dma64`**: 32 channels, a table that maps each request line to one.
  The SPL arms channel 31 *before* it starts the flash command, and the
  drivers write the request map *after* they enable the channel, so a
  channel starts on whichever comes last.
- **UART receive** goes by DMA in Linux: one byte per request into a ring in
  on-chip RAM at `0x00100000`, a node of 256 MiB that never ends. The
  driver learns how much has come from the length register, which counts
  down live. U-Boot's console does the same with the UART's interrupts off.
- **UART transmit** goes by DMA too, a byte per request. The request line
  has to go down while the character device is busy, or a console on a
  socket loses characters.
- **A DMA ring** (sound): each finished node raises the transfer interrupt,
  not the list's, which the driver counts on.
- **`fh-timer`**: disabling a channel drops its interrupt. U-Boot's
  `udelay()` relies on it, and an interrupt left over from U-Boot otherwise
  floods the kernel.
- **`axera-eqos`**: the driver writes 0xF to a descriptor tail pointer and
  reads it back to learn the bus width, for the gap between descriptors.
  The pointer drops the bits below 8 bytes.
- **CPU reset**: `arm_load_kernel()` registers it in QEMU. A flash boot does
  not call that, so the machine registers its own.

## Not modelled, or not known

- Analogue video input (VIU), which takes external AHD / TVI receivers.
- Deinterlacing in the VPU. The drivers use it for interlaced 4:2:2 only,
  which only the analogue inputs give.
- Noise reduction and the picture controls. The drivers show the tuning
  registers, about 40 of them, and not the filter. Pictures pass unchanged.
- What the neural network blocks compute. FY10P's NNA walks its lists and
  finishes; no network for it was found, so its arithmetic is not known.
  FY01's VDSP, a Cadence Vision P6, answers requests and runs no code. Both
  leave the output as it was, and say so with `-d unimp`.
- The background models are a threshold, not the chip's gaussians, and
  confidence maps differ from the silicon's.
- Compressed overlays, 10-bit decoder output (8 bits are written), several
  slices in a picture with tiles.
- Guesses: the on-chip RAM's size, FY10P's PHY model (an RTL8211F), the
  decoder version it reports, what a read of a spinlock returns, and the DMA
  requests of its UARTs other than UART0.

`qemu/tests/test-molchip.py` checks the boot ROM, flash, DMA, UART, timers,
GPIO, RTC, watchdog, resets, the second core's release and both chips' media
blocks, without firmware. The decoder, encoder and JPEG parts need `ffmpeg`.
