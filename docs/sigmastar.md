# SigmaStar / MStar ARMv7 (`ssr621q`, `ssd201`, `ssd202d`, `ssc375`, `ssc373`, `ssc359g`, `msc313e`, `ssc029`, `ssc034`, `ssc385`, infinity6 dies)

SigmaStar's (formerly MStar's) Cortex-A7 SoCs share one memory map whatever
the family: DRAM (the MIU0 window) at `0x20000000`, the SPI NOR read window at
`0x14000000`, the A7 private region with the GIC at `0x16000000`, IMI SRAM at
`0xA0000000` and every peripheral behind the RIU at `0x1F000000`. One machine
file (`hw/arm/sigmastar.c`) covers them with a table entry per SoC: the
infinity2m dies, Ifado, infinity3, Iford and the infinity6 dies.

Sources: the vendor infinity2m SDK (`boot_621_release_20200522`: U-Boot
2015.01; `kernel_621_release_20200522`: Linux 4.9.84), the device tree built
into a Xiongmai NBD80S16S-KL NVR's kernel (model `INFINITY2M SSC010A-S01A-S`)
and that NVR's 16 MiB SPI NOR dump, and Daniel Palmer's MStar QEMU work at
[github.com/fifteenhex/qemu](https://github.com/fifteenhex/qemu) (branches
`mstar-clean` and `mstar-miyoo-working`), whose register findings were made on
SSD202D silicon with `contrib/mstarpoker`. The GE and display models are ported
from there; the reset values of the clock, chiptop, efuse and USB banks, the
MIU and l3bridge status bits, the smpctrl mailbox and the timer semantics come
from there too.

## Machines

| Machine | Die | Cores | DRAM | Bond (chiptop +0x120) | Chip ID (`0x1F003C00`) | Boot tested |
|---|---|---|---|---|---|---|
| `ssr621q` | infinity2m | 2× Cortex-A7 | 256 MiB | `0x1B` | `0xF0` | yes: IPL → U-Boot → kernel → Sofia GUI |
| `ssd202d` | infinity2m | 2× Cortex-A7 | 128 MiB | `0x1E` | `0xF0` | — |
| `ssd201` | infinity2m | 2× Cortex-A7 | 64 MiB | `0x1D` | `0xF0` | — |
| `ssc375` | Ifado | 1× Cortex-A7 | 128 MiB | `0x15` | `0xFF` | IPL → U-Boot → DHBoot → kernel → app, two streams, JPEG |
| `ssc373` | Ifado | 1× Cortex-A7 | 64 MiB | `0x14` | `0xFF` | IPL → U-Boot → kernel → app, 3A, OSD, RTSP, H.265 |
| `ssc359g` | Mercury6 | 2× Cortex-A53 (`max` here) | 1 GiB | — | `0xF4`⁶ | IPL → U-Boot → kernel → app, two sensors stitched by the LDC, RTSP H.265 |
| `msc313e` | infinity3 | 1× Cortex-A7 | 64 MiB | — | `0xC2` | IPL → U-Boot → kernel → shell |
| `msc316dc`, `msc316dm` | infinity3 | 1× Cortex-A7 | 128 MiB | — | `0xC2` | IPL → OpenIPC U-Boot: flash, environment, network, SD |
| `ssc029` | Iford | 2× Cortex-A32 (`max` here)² | 128 MiB | `0`³ | `0xF0`³ | IPL → U-Boot → kernel → shell, SDK `preview` to RTSP H.264, Ethernet, SD, USB; no AE |
| `ssc029a` | Iford | 2× Cortex-A32 (`max` here)² | 512 MiB | `0`³ | `0xF0`³ | SDK SPI NAND: IPL → OP-TEE → U-Boot → kernel → shell |
| `ssc029b` | Iford | 2× Cortex-A32 (`max` here)² | 256 MiB | none: `bond=` needed³ | `0xF0`³ | IPL → U-Boot with `bond=0x10` |
| `ssc034a` | Ifliegen | 2× Cortex-A7 | 128 MiB | `0x09`⁵ | `0xF0`⁵ | SDK IPL → TF-A → U-Boot → SDK kernel → shell from NOR and SPI NAND, 2 CPUs, Ethernet, SD, SDK `venc_demo` H.264/H.265 |
| `ssc034b` | Ifliegen | 2× Cortex-A7 | 64 MiB | `0x00`⁵ | `0xF0`⁵ | the same, from its QFN88 IPL |
| `ssc385` | Ifliegen | 2× Cortex-A7 | 64 MiB | `0x00` | `0xAC` | a [stock camera](#stock-ssc385-and-ssc385d-cameras), SC535HAI: IPL → app, main and sub H.265 |
| `ssc385d` | Ifliegen | 2× Cortex-A7 | 128 MiB | `0x01` | `0xAC` | [two of them](#stock-ssc385-and-ssc385d-cameras), OS03A10: the same |

| `ssc325` | infinity6 | 1× Cortex-A7 | 128 MiB⁴ | — | `0xEF` | IPL → vendor U-Boot → OpenIPC login, NOR and SPI NAND |
| `ssc325de` | infinity6 | 1× Cortex-A7 | 256 MiB⁴ | — | `0xEF` | IPL → vendor U-Boot → OpenIPC login from SPI NAND |
| `ssc327de` | infinity6 | 1× Cortex-A7 | 128 MiB | — | `0xEF` | a Raysharp camera's SPI NAND dump to login |
| `ssc333`, `ssc335`, `ssc337` | infinity6b0 | 1× Cortex-A7 | 64 MiB | — | `0xF2` | IPL → vendor U-Boot; `ssc337` to OpenIPC login; `ssc335` a [stock camera](#a-stock-ssc335-camera) to its RTSP streams |
| `ssc335de`, `ssc337de` | infinity6b0 | 1× Cortex-A7 | 128 MiB | — | `0xF2` | IPL → vendor U-Boot |
| `ssc30kd` | infinity6e | 2× Cortex-A7 | 128 MiB⁴ | `0x10` | `0xF1` | IPL → vendor U-Boot |
| `ssc30kq` | infinity6e | 1× Cortex-A7 | 128 MiB⁴ | `0x11` | `0xF1` | IPL → vendor U-Boot; a [stock camera](#a-stock-ssc30kq-camera), with `-m 256M`, to its web page and RTSP streams; [another with two sensors](#an-ssc30kq-camera-with-two-sensors) |
| `ssc338q` | infinity6e | 2× Cortex-A7 | 256 MiB⁴ | `0x10` | `0xF1` | IPL → vendor U-Boot → OpenIPC login |
| `ssc339g` | infinity6e | 2× Cortex-A7 | 512 MiB | `0x3F` | `0xF1` | IPL → vendor U-Boot → kernel → stock app, web page, RTSP H.265 in 4K |
| `ssc377`, `ssc377d`, `ssc377de`, `ssc378de` | infinity6c | 1× Cortex-A35 (`max` here) | 128 MiB⁴ | — | `0xF9` | IPL → vendor U-Boot; `ssc377` to OpenIPC login |
| `ssc377qe`, `ssc378qe` | infinity6c | 1× Cortex-A35 (`max` here) | 256 MiB⁴ | — | `0xF9` | IPL → vendor U-Boot |

⁴ A starting value, not a known size: see [Part defaults](#part-defaults).
The machine warns unless `-m` chooses.

² QEMU has no Cortex-A32: the cores are QEMU's ARMv8 `max` in AArch32,
with an A32 MIDR (`0x410FD011`), as the SDK's OP-TEE uses `LDAEX`/`STLEX`,
which an A7 lacks. CPU1 wakes through smpctrl (bank `0x1020`): the
kernel writes its entry to regs `0x13`/`0x14` and sets bit 2 (wake) and bit 3
(Non-secure) of reg `0x15`. Nothing on the flash reads those, so what parks the
core on silicon is unseen; QEMU starts it in place of that firmware and makes
its redistributor's lines Non-secure, as the IPL does for CPU0.

³ Not from the SDK. The bond is the IPL's DRAM profile, 0-5. The kernel shows
the chip ID as `soc_id` (bank `0x1E00` reg 0) but `mdrv_device_id.h` has no
Iford entry, so `0xF0` remains a placeholder.

⁵ The bond is the IPL's DRAM profile, which it prints: the QFN88 IPL takes
0, 1, 4 and 5, the QFN128 one 9, 10, 13 and 14, and bit 2 changes neither.
Each default is the one profile that matches the part's DRAM size in the SDK
(`ssc034a.128.qfn128`, `ssc034b.64.qfn88`). Nothing in the boot chain reads the
chip ID, so `0xF0` is a placeholder.

⁶ What `ipctool` reads on a stock SSC359G; nothing in the boot chain checks it. See
[SSC359G](#ssc359g-mercury6).

The SSR621Q is the infinity2m die in Xiongmai's 4/8/16-channel NVRs, with
SATA, HDMI and the video decoder bonded out. Its IPL reads the bond strap to
pick the DRAM profile and reports `256MB` and `BIST0_0001-OK` here.

The bond is `0x1B`, which a real SSR621Q's IPL prints as `D-1b`. Xiongmai's
IPL (gf77b33a) sets `miupll_233MHz` for it. The i2m SDK's IPL (g6759541,
the only one in that SDK) knows only `0x1D` and `0x1E`: it prints `unknown
miupll` and goes on here, but on silicon it leaves the DDR unset and hangs
after `cpupll init done`. `bond=0x1E` gives the SSD202D's path.

```
qemu-system-arm -M ssr621q,flash-file=nvr.bin -serial mon:stdio \
    -nic user,net=192.168.1.0/24,host=192.168.1.1 \
    -drive if=ide,index=0,file=hdd.img,format=raw \
    -device usb-tablet,bus=usb-bus.0 -device usb-kbd,bus=usb-bus.1
```

or `FLASH=nvr.bin qemu-boot/run-ssr621q.sh`. `flash-file=` is the board's
whole SPI NOR; erases and programs go back to it, so boot a copy.
`flash-jedec=` overrides the JEDEC ID (default MX25L12835F, `0xC22018`).
`-kernel` boots a kernel directly; the vendor kernel builds its device tree
from the ATAGs (`atags_to_fdt`).

A Xiongmai NVR prints on the kernel console only with `xmuart=0` in the U-Boot
environment (`qemu-boot/sstar-env.py nvr.bin xmuart=0`); without it the flash-file
boot is silent after `Starting kernel`, though the stack still comes up — a
later 16-channel build (NBD80S16S, `V4.03.R11.7601`, App built 2026-04-08) boots
to its full XM services this way, answering DVRIP on `192.168.1.9:34567`.
To watch the whole boot on an image kept byte-for-byte as shipped (no env edit),
`qemu-boot/mstar-nvr-boot.sh --flash nvr.bin` instead boots the vendor `uImage`
with the exact bootargs recovered read-only from the dump's own U-Boot default
environment (the `nor0:` `mtdparts`, `console=ttyS0`, and the expanded
`mma_heap=` reservations), leaving a live console; `--check` self-tests that the
NVR userspace reaches "running".

## Iford (`ssc029`)

Iford is a later generation than the other dies here. Linux is 5.10 and
U-Boot 2021.10, and a good deal has moved. The SDK ships prebuilt NOR images
rather than a flash dump; `qemu-boot/sstar-iford-image.py` lays one out as its
TFTP install scripts would:

```
qemu-boot/sstar-iford-image.py \
    Image/ipc_iford.nor.uclibc-9.1.0-squashfs.ssz029c.128.qfn128_ddr3_demo_aov_defconfig/images \
    iford.bin
qemu-system-arm -M ssc029,flash-file=iford.bin -serial mon:stdio -nic user
```

It boots to a shell on the console. `demo.sh` loads the MI modules with
`printk` silenced, so the kernel goes quiet after
`clk: Not disabling unused clocks`; the prompt comes when it is done. Its
`scsi_mod`, `usb-storage` and `sd_mod` and a read-only `/misc` are the image's
own errors. `sstar_emac.ko` is not in `demo.sh`: `insmod` it, and use a static
address: this kernel has no `AF_PACKET`, so `udhcpc` cannot open its socket.

What differs from the other dies:

| | Iford | Older dies |
|---|---|---|
| Interrupt controller | GICv3, redistributors at `0x16040000`; the IPL itself uses `ICC_MSRE` | GIC-400 |
| Interrupts | `sstar-intc`, 128 `MS_IRQ` from SPI 32, `MS_FIQ` from SPI 160. The driver runs the old registers past their ends: masks `0x54`-`0x5B`, polarity `0x58`-`0x5F`, raw `0x5C`-`0x63`, so polarity is ignored | 64 `MS_IRQ` | `MS_FIQ` from 96 |
| Boot flash | FSP banks `0x100D`/`0x100E` | `0x0016`/`0x0017` |
| Mask ROM | leaves the core in Monitor mode⁴ | Supervisor |
| Secure monitor | `SMF` at `0x20000400`: A32 `CPUACTLR`/`CPUECTLR` (RAZ/WI here) and the bank `0x1121` handshake | Ifado has the handshake |
| Unpacking | `sstar-xzdec`, below | IPL_CUST in software |
| URDMA | UART0 `0x1F220E00`, UART1 `0x1F221C00`, FUART `0x1F220600`; SPIs 67, 92, 80 | Ifado: `0x1F220C00`, `0x1F220E00` |
| I2C | `0x1F222800`, `0x1F222A00`, `0x1F007C00` | `0x1F223000`.. |
| EMAC | X32 view `0x1F304200`, internal PHY `0x1F2A3000` (bank `0x1518`), SPI 51 | `0x1F343C00`, bank `0x0031`, SPI 58 |

⁴ An inference: the IPL sets `SCR.NS`, touches `ICC_HSRE` and clears it again,
which only works in Monitor mode. There is no dump of this ROM.

The boot chain's status bits, in `sstar-riu`: the IPL's DRAM test (bank
`0x1668` reg `0x50` bit 0 starts it, reg `0x59` [2:0] reads 4), the MIU MMU's
reset (bank `0x1659` reg 0 bit 4, done in [13:12]), the FCIEs' reset
(banks `0x1413` and `0x0042`, reg `0x3F`). DRAM size is bank `0x1659` reg
`0x0D`, log2 of MiB, which `mi_sys` checks against `LX_MEM`.

**XZ decoder.** IPL_CUST and U-Boot unpack through a hardware decoder
(banks `0x11D7`-`0x11DC`), fed by BDMA destination port 6. The file format is
the vendor's `sz` tool's (`sstar_sz.sh`, `szsplit`, `szrestore`):

- `sstarXZ`, the block count, the chunk size `0x20`, each block's stored and
  unpacked size as XZ VLIs, padded to 16 bytes;
- then the blocks round-robin, a chunk of each in turn, for the four decoder
  cores; a trailing `SZ`;
- each block is an XZ block (header, LZMA2, padding, CRC32).

**The LZMA is not standard**: a literal is eight direct bits of the range
coder, with no context (`szdec`'s `lzma_literal`). No stock decoder reads
these files. Matches and lengths are as usual; `xz` fails a few bytes in.

**The media path.** The SDK's `amigos/preview` runs to RTSP at
`rtsp://<ip>/video0` with its stock `pad0-venc-file.json`, VIF to ISP in frame
mode (the uClibc binary from
`project/release/chip/iford/ipc-rtos/common/uclibc/9.1.0/release/bin/amigos/preview`;
keep its stdin open, or its menu loop fills the ramfs).

That `preview` is the RTOS build and links no 3A, so nothing runs AE beside it.
`qemu-boot/sstar-iford-3a-host.c` is a small dynamic host for the vendor's own
`libcus3a` and `libispalgo`: `MI_SYS_Init`, `CUS3A_Init`,
`MI_ISP_EnableUserspace3A`. Run beside `preview`, the unmodified algorithms
converge, and follow `qom-set /machine/isp light|light-r|light-b`.

| Stage | State |
|---|---|
| OS04D10 on i2c1, `0x3C`: ID, modes, stream on | modelled (`os04d10`, in the catalogue) |
| MIU MMU, bus masters and the CPU's window at `0x60000000` | modelled, from `hal_miu.c` |
| CMDQ, 8 engines, MI's fences | modelled |
| Sensor to Bayer | modelled in `sstar-iford-isp`: scene × light × the sensor's own rows and gain |
| VIF WDMA, banks `0x1358`, `0x130C`, SPI 56 | modelled: FIFO, events, the frame in DRAM. The 10-bit packing is a guess, as nothing reads it back |
| ISP RDMA | **not modelled**: the ISP works from the sensor's frame directly, in either bind mode |
| 3A statistics, bank `0x131B`, into `ISP0_STATS` | modelled from the Bayer data: AE, AWB, histograms |
| WBG, bank `0x1312` | modelled, driven by the vendor's AWB |
| Demosaic | 2×2 quads, half size |
| Gamma, CCM | **stub**: a fixed 1/2.2 and BT.601. The IQ file's are not read |
| Black level, LSC, NR, sharpening | not modelled |
| SCL output, bank `0x1253` | the ISP's picture, written by nearest neighbour. Crop and filters not modelled |
| SCL to VENC ring (`RING_UNIFIED_DMA`) | not modelled: see below |
| VENC at its firmware interface | the interface is real; no firmware runs, and H.264 comes from `sstar-venc` (libavcodec, or the writer below) |
| Suspend to RAM | modelled: `sstar-rtcpwc`, then the stock IPL's resume path |
| IPU | **stub**: the supply ack and `0x19000000`-`0x1938FFFF` as plain RAM. Nothing computes; `ipu_lfw.bin` in the image is empty |
| H.265 without libavcodec | not modelled |

`prog_aov_aov_demo` gets through `MI_IPU` and `DET` init on that stub, which
proves only that they do not touch the block, and starts its pipeline. It stops
next at the encoder: its VENC takes `RING_UNIFIED_DMA` input, the driver sets
the channel up but never writes the start register, so `__AovGetVencStream`
times out. `MI_IPU_Invoke` has not been reached.

**Suspend.** `sram_suspend_imi` ends by clearing `PWR_EN` in the RTCPWC (bank
`0x0034` reg `0x0F`) and then runs off into its literal pool, as the power has
gone. Here that suspends the machine; the RTC alarm resets it with DRAM and the
RTC domain kept, and the PMPOR flag (bank `0x0600` reg 1 bit 3). `echo +4 >
/sys/class/rtc/rtc0/wakealarm; echo mem > /sys/power/state` returns to the
shell through the unmodified IPL, with CPU1 back. It needs the default host RTC
clock: `-rtc clock=vm` stops while suspended, and the alarm never comes.

Without libavcodec `sstar-venc` has a Baseline H.264 writer, which codes the
real source buffer: Intra16x16 with no residual where a prediction is exact,
I_PCM elsewhere, P_Skip for what stands still. No transform or motion: a lossless
picture, not a bitrate. Frames that change everywhere take several P frames.

The buffers are contiguous only as MIU addresses: a bus master must translate
every page. `sstar-fcie` gained ADMA and `BUSY_END`, which Iford's driver uses
and infinity3's does not; SD reads and writes `mmcblk0`. USB is one EHCI at bank
`0x1424`, SPI 63; the image has no `usb-storage.ko`, `scsi_mod.ko` or `sd_mod.ko`,
so a USB disk cannot work, while a `usb-kbd` enumerates and binds `usbhid`.

## Ifliegen (`ssc034a`, `ssc034b`)

Ifliegen is Iford's register map on two Cortex-A7s and a GIC-400, with its
interrupt lines renumbered (vendor Ifliegen SDK ILSSV01C12: U-Boot 2021.10,
Linux 4.9.84, TF-A SP_MIN 2.5 as the secure monitor). The SDK ships no images
for it, so the image is built from its sources and board files:

```
# U-Boot: ifliegen_ssc034a_s01a_defconfig -> u-boot.xz.img.bin
# kernel: ifliegen_ssc034a_s01a_defconfig, uImage.xz (it must fit 0x310000)
qemu-boot/sstar-ifliegen-image.py project/board/ifliegen/boot \
    u-boot.xz.img.bin uImage.xz rootfs.sqfs ifliegen.bin
qemu-system-arm -M ssc034a,flash-file=ifliegen.bin -serial mon:stdio -nic user

# SPI NAND: ..._spinand_defconfig for both -> u-boot_spinand.xz.img.bin and
# uImage.xz; the squashfs in a UBI image as a static volume "rootfs"
ubinize -o rootfs.ubi -p 0x20000 -m 2048 -s 2048 -O 2048 ubi.cfg
qemu-boot/sstar-ifliegen-image.py project/board/ifliegen/boot \
    u-boot_spinand.xz.img.bin uImage.xz rootfs.ubi ifliegen.nand --nand
qemu-system-arm -M ssc034a,flash-file=ifliegen.nand -serial mon:stdio
```

`--package qfn88` and `-M ssc034b` give the 64 MiB part. Both boot the SDK's
IPL (DDR init and BIST), TF-A, IPL_CUST and U-Boot, then the kernel to a shell
with both CPUs, I2C, the RTC and Ethernet: from NOR with a squashfs root, from
SPI NAND (KERNEL, then the root through `ubiblock1_0`, UBI on `ubia` too).

**SPI NAND.** The NAND IPL has no package variants. Its CIS is what the SDK's
`snigenerator` (whose C source the SDK carries; the script does the same, and
matches it byte for byte) leaves: BL0PBA 10 and BL1PBA 25 in the SNIB and every
SNIF, their CRCs. The SNIF must be a listed part's, as U-Boot's probe writes on
a board: the IPL takes its status-poll timeout from the record, and the generic
one and some parts (GD5F1GQ4U, record 17) leave it zero, so the first poll
times out (`load header fail`). Record 57, a W25N01GV, is the default.

**SD.** The FCIE at bank `0x1413` (`-drive if=sd`) and the SDIO slot's at
`0x1416` (`if=sd,index=1`, INT_IRQ_SDIO, SPI 86). Card detect: `PAD_PM_SD_CDZ`
at bank `0x103E` reg `0x16` bit 0 and `PAD_SD1_IO6` at reg `0x06` bit 0
(`hal_gpio_common.c`), low with a card in. The driver (`kdrv_sdmmc.ko`, a
module in the SDK config) writes with `EN_AUTO_TRIG`: `SD_CTL` bit 12
(`R_CMD_END_AUTO_TRIG_EN`) sends a write's data after its command in the same
job, which `sstar-fcie` now does. Reads and writes go through to the image.

**Encoder.** Not Wave5: the DTS `venc` "vpu-bit" `0x1F34D000` lies in Iford's
RISC firmware window at `0x1F34C800` (mi_venc.ko `DRV_VENC_TOP_RiscHostFwInit`),
`sstar-venc` here, on INT_FIQ_HST_2 (SPI 174), with a 32-bit wrapper page at
`0x1F34E000` as storage (+0x404 [28:27] = 2, buffers in MIU, which
`DRV_VENC_DEV_ImiShareCheck` requires). Its firmware ABI is not Iford's, and
`sstar-venc` (`cmd-ring`) stands in for the firmware:

- **Commands.** The first word written to ctrl+0x04 is the ring's MIU
  address; later writes there are the host's index into its six 0x1B40-byte
  entries, and ctrl+0x08 is the firmware's index. ctrl+0x18 bit 0 is a
  synchronous command, which it clears; ctrl+0x14 reads 2, running.
- **An entry.** Header +0x00 the stream, +0x01 its task, +0x10 the command
  (8 encode), +0x4C/+0x58 luma stride and MIU address, +0x64/+0x70 chroma's,
  +0xD0 the bitstream ring's control block (+0x00 base, +0x08 size, +0x40
  the firmware's write offset). Context +0x19C the codec (1 H.264, 2
  H.265), +0xFC4/+0xFC6 width and height.
- **Results.** Blocks of 0x180 after the ring (ring + 7 × 0x1B40), two per
  stream: +0x00 0 (1-3 make MI drop the picture), +0x0B nonzero, +0x10 the
  stream's MIU address, +0x18 its size in bits, +0x160 status 2. Then
  message 9 in ctrl+0x10 [23:16] on the interrupt. Messages 1 and 3 (from
  5) are "output buffer full" and are not sent.
- **Pictures.** Coded by the model's own encoders (H.265 `hevc-enc`, H.264
  a baseline SPS/PPS and `hantro-h264` I slices), not the firmware's.

The SDK's own `venc_demo` sample (built from `sdk/verify/sample_code` with
GCC 10.3 and the toolchain's glibc, run with the prebuilt glibc-9.1.0
`mi_common`, `mi_sys`, `mi_rgn`, `mi_venc` and their libraries) writes
`venc_demo_case_h265.es` and `venc_demo_case_h264.es` from its 1920×1080
NV12 frame, both decoding to that picture. It needed the BDMA fix below:
`msys_dma_copy` uses BDMA channel 2, whose done interrupt was never wired,
and the input buffer copy waited forever.

**BDMA.** All four channels of the first group share INT_IRQ_BDMA (SPI 72)
here (DTS); the second group (`0x1F201600`, INT_IRQ_BDMA2) is not modelled.
Mercury6 has another engine at that address, `sstar-movedma`.

The kernel builds with
GCC 10.3. The vendor tree needs `scripts/sgs_coding_style_sanitize.py`,
which is missing from U-Boot and needs `/usr/bin/python` in Linux; an empty
script that exits 0 works in both.

What differs from Iford:

| | Ifliegen | Iford |
|---|---|---|
| Cores, interrupt controller | Cortex-A7, GIC-400 (distributor `0x16001000`, CPU interface `0x16002000`), 224 interrupts | Cortex-A32, GICv3 |
| Interrupts | the same `sstar-intc` groups (128 `MS_IRQ` from SPI 32, `MS_FIQ` from 160); UART1 60, URDMA 69/53/92, MIIC0 98, timers `MS_IRQ` 101-103 and level, watchdog 162 | UART1 69, URDMA 67/92/80, timers `MS_FIQ` |
| Console | IPL and kernel print through the URDMA's TX FIFO (reg `0x17` data, `0x1C` status, `0x1D` enable) | the UART |
| Secure monitor | TF-A at the top of DRAM. PSCI `CPU_ON` writes smpctrl `0x13`/`0x14` and `0x15 = 0x0C`; CPU1 starts Secure at TF-A's warm entry | OP-TEE, or none |
| I2C | `0x1F222800`, `0x1F222A00`, `0x1F222C00` | `0x1F222800`, `0x1F222A00`, `0x1F007C00` |
| SD | FCIE banks `0x1413` and `0x1416`, write data by auto-trigger | `0x0042` |
| Encoder | `sstar-venc`, a command-ring firmware ABI | `sstar-venc`, job slots |
| Crypto | the AES and RSA reset-done bits (`0x7F` bit 4, `0x29` bit 3), which its driver waits for at probe | |

U-Boot's `DRAM: 48 MiB` is its
build's `CONFIG_UBOOT_RAM_SIZE`; mstar-88 found SP_MIN stays resident at
`0x23FE0000`, so a U-Boot relocating above it overwrites it.

### Ifliegen media

The camera path from the sensor to H.265 is [Ifado's](#ifado-media) blocks
(CSI, VIF, ISP, JPE, `sstar-ifado-isp` with `ifliegen`) with these
differences, from the vendor modules' sources and the stock cameras below:

- **Scaler.** Ports at banks `0x1253` + n, formats `0x1227` + n, crops and
  covers `0x1215` + n, interrupts and CMDQ events `0x1210` / `0x1211`.
- **CMDQ.** Eight engines in two groups of four, each with an interrupt (SPI
  49 and 77) and a trigger mux. A write command's low type bits raise status
  bits 4 to 7 (`WriteRegCmdqMaskWithInt`, on every die that has them), and
  `mi_isp` collects a finished frame on that interrupt: without it the ISP
  took two frames of four. Polls wait, and see at once what another engine
  writes. A write to an engine's own reg `0x5A` puts a time stamp in its FIFO.
- **The encoder's scaled-down picture ("SCDN").** The sub stream is not a
  scaler port: `mi_venc` binds it to the main one, and the encoder makes its
  picture smaller as it codes it (entry +0x04, sizes +0x16 / +0x18, strides
  +0xF66 / +0xF68, addresses +0xF70 / +0xF78). They share a ring of 144 rows
  for a 640x360 picture, so it is never whole in memory, and the sub stream's
  command is queued before the one that feeds it.
- **The firmware's state**, ctrl+0x14: the host writes 4 (end) or 6 (suspend)
  and waits for 5 or `0xF7`.
- **The firmware's defaults.** While it starts, the firmware fills a buffer the
  driver names (descriptor at ring +0x1E8) with its default rate control, and
  `mi_venc` gives that to a new channel. Left at zero, they fail the
  driver's own check when a VBR channel's parameters are set ("Vbr err advance
  param ... changPos 0"), and majestic stopped there. The model writes
  the values of firmware 3.1.5-20251119, read by running it.
- **The GOP is the firmware's.** The driver gives its length (+0x1014) and may
  force an I picture (+0x03). The result says what each picture was (+0x94, 0
  for an IDR) and what the next will be (+0x98). A player that joins later
  waits for the next IDR.
- **Overlays** (`sstar-gop`, `ifliegen`): one plane for the scaler at bank
  `0x1281`, one for JPEG at `0x1235`, and for the encoder a list of register
  values with each command (entry +0x118, bytes +0x12C). The encoder's list and
  the scaler's plane are tested; JPEG's follows the sources. No camera has
  drawn the last two yet.
- **IPU** (`sstar-ifl-ipu`, `0x18000000`): the CPU drives it, no DLA core. Jobs
  complete and compute nothing, so detection finds nothing.
- **Audio.** BACH counts in 16-byte units with period interrupts.

`-global sstar-venc.dump=PREFIX` writes each channel's stream to
`PREFIX-ctxN.h264` or `.h265`.

### Stock SSC385 and SSC385D cameras

`ssc385d` runs the whole NOR image of an Anjoy MC-J40H (OS03A10,
OpenIPC/firmware#3383), unmodified, from the IPL to the vendor application's
two H.265 streams, 2880x1616 and 640x360. `ssc385` does the same with an
SC535HAI camera's, 2592x1944 and 704x576:

```
qemu-system-arm -M ssc385d,flash-file=cam.bin -icount shift=2,sleep=off \
    -global sstar-venc.dump=/path/cam -display none -serial mon:stdio \
    -nic user,restrict=on
```

- **No web page or RTSP yet.** `mainctrl` checks the camera's serial number
  against the die's 128-bit ID (`uuid=`, OTP2 bank `0x101F` regs
  `0x7C`-`0x7F`) and starts the network only when they agree. That takes the
  camera's own ID, which a flash dump does not hold; until then the streams
  are seen through `dump`.
- **OS03A10.** The driver compares `0x300A`:`0x300B` with `0x5304`. Its
  2560x1440 mode is HTS 1388 x VTS 1728 at 30 fps, so 72 MHz.
- **SC535HAI.** ID `0xCE78`. The driver reads `0x8037` before its mode table
  and gives up unless it is 0. HTS 1500 x VTS 2000 at 30 fps, 90 MHz.

OpenIPC's own image for the OS03A10 board (OpenIPC/firmware release
`test-ssc385d-3383-1`, the full 16 MB one) runs on `ssc385d` too: majestic
streams 2560x1440 H.265 over RTSP and serves `/image.jpg` once root has a
password.

## infinity6 dies

Sources: the vendor Pudding (infinity6, 6b0, 6e) and Maruko (6c) SDKs, chip
IDs from ipctool, and the published `u-boot-<soc>-nor.bin` and
`openipc.<soc>-nor-lite.tgz` of OpenIPC/firmware, the controls every result
here was judged by. Nothing is checked on silicon. The default DRAM of each part
is a convenience, not a datasheet value: use `-m`, the IPL sizes what it finds.

```
qemu-system-arm -M ssc338q,flash-file=full.bin -nographic \
    -nic user,net=192.168.1.0/24,host=192.168.1.107 -drive if=sd,format=raw,file=card.img
```

| | infinity6, 6b0 | infinity6e | infinity6c |
|---|---|---|---|
| CPU, GIC | A7, GIC-400 | 2× A7, GIC-400 | A35 (A7 with its MIDR), GICv3, Monitor at reset |
| IMI | 96 KiB | 184 KiB | 240 KiB |
| Boot strap | PM clkgen `+0x7C` bit 14 | DID key reg `0x70` | DID key reg `0x70` |
| DRAM size the IPL records | MIU `0x1012` reg `0x69` | same | bank `0x1659` reg `0x0D`, log2 MiB; `0x69` is a fixed `0x6000` |
| FSP | `0x0016` | follows `bond=`: `[5:4]` 0 is `0x0016`, else `0x100D` | `0x0016`, software CS, outside size is count + 1 |
| RTC | `sstar-rtc`, bank `0x0012` | RTCPWC with the ISO FSM | RTCPWC, Iford's handshake |
| EMAC PHY bank | `0x0031` | `0x1514` | `0x1518` |
| SD card detect (input pad) | PM GPIO `0x47` bit 2 | PADTOP `0x11` bit 0 | PADGPIO `0x06` bit 0 |
| Console DMA | no | no | URDMA, Iford's bases |

What the boot chain needs, each found by a vendor image failing without it:

- **None of the SSD202D capture.** Its efuse trim at `0x1F004014` sends the
  6b0 IPL into a deliberate `b .`.
- **The MIU BIST writes DRAM.** The IPL runs it on every boot: length in regs
  `0x72`/`0x73`, pattern in `0x74`. IPL_CUST reads a header's compression byte
  from `0x23D0001F` before it has put anything there and takes a zero for a
  chained image, so zeroed DRAM boots into nowhere, and U-Boot's heap does the
  same on a warm reset. The 16-byte length unit is an inference: 63 MiB exactly
  on a 64 MiB part.
- **infinity6c must say Cortex-A35.** `__v7_ca35_setup` in the kernel's
  `proc-v7.S` leaves Monitor mode Non-secure, and it matches MIDR `0x411FD040`
  and no other. In the Secure state the kernel's Group 1 NS interrupts never
  arrive, and it hangs at its first sleep.
- **infinity6e's MMU** (bank `0x1013` regs `0x50`-`0x5B`, 1024 entries, 128 or
  256 KiB pages). `mi_sys` takes the region above DRAM, CPU `0x50000000` on a
  256 MiB part, where QEMU would repeat DRAM from 0, so a window translates it
  and an address with no entry reaches nothing. BDMA goes through it too.
  BDMA's address registers are full words: the 12-bit mask in the IPLs is
  theirs. Masking to 28 bits wraps those clears onto the kernel's page tables.
- **BDMA's channels are 16 registers apart on infinity6 and 6b0**, 32 on 6e
  and 6c: those kernels' `registers.h` put BDMA1-3 at banks `0x100220`,
  `0x100240`, `0x100260`, against `0x100240`, `0x100280`, `0x1002C0`.
  `msys_dma_fill` runs on BDMA1 and sleeps until its interrupt (SPI 73), so
  with the wider spacing an `ssc337`'s first `MI_RGN_Create` (an OSD) never
  returned. `chan-regs` on `sstar-bdma`.

Not modelled: USB beyond one host and BDMA's second group on infinity6c
(`0x1F201600`). The second SD host is bank `0x1410` on every infinity6 die,
`-drive if=sd,index=1`, interrupt `INT_IRQ_SDIO` or, on infinity6c,
`INT_IRQ_FCIE_TOP`; Linux finds its card on `ssc337de` and `ssc338q`. OpenIPC's kernel
for infinity6e has the bond hard-coded to `0x10` (`halSERFLASH.c`), so with
`bond=0` it finds no flash and panics at root mount: U-Boot follows the strap,
that kernel does not.

### Media on infinity6

`ssc325` follows `ssc337` with these differences, each from its `mhal.ko` and
device tree: VIF at bank `0x1319` with frame end on bit 1, not 5; five ISP
interrupt groups that are not contiguous (regs `0x28`, `0x56`, `0x4A`, `0x5B`,
`0x2D`), with frame start and process done on group 0 bits 14 and 15; the CMDQ's
idle on bit 11 alone, since `0x1700` of that word is an error; and an MFE at
`0x1F264E00` and an MHE at `0x1F264800` in place of the Wave5.

Through the real boot chain its closed modules load, the VPE runs and the scaler
draws frames. `mi_vpe` is woken only by the scaler's interrupt and sets its first
buffer after one, so that interrupt follows the scaler's input with or without a
buffer. MJPEG comes out (see below).

H.264 runs on `sstar-mfe` with `riu` linked, through the vendor driver on a
`mitest` pipeline: 997 frames at baseline CAVLC and 1056 at main profile CABAC,
both 0 decode errors with I frames every 30. There is no vendor source for this
generation, so what is here comes from `mhal.ko` and traces. The core is
infinity3's. The size, source and output moved to the `ven` banks: `0x1329` regs
`0x10` start, `0x11`/`0x12` size, `0x15` pitch, `0x20`-`0x23` source; `0x132B`
`0x03`-`0x06` output. Regs `0x01`/`0x02` hold a 216-byte record the driver ends a
frame from, and `0x39` bit 4 marks an I frame, which every slice header of a run
agreed with. CMDQ1 carries the job, waits for the encoder and forces frame done
through `0x1C`.

Limits of this model:

- The reconstruction stays inside the device, per stream, because the layout of
  the reference buffers is not known. It is not migrated.
- The CMDQ does not hold on a wait, so the frame is encoded inline.
- `disable_deblocking_filter_idc` is taken as 0: the driver always sent that.
- Only `mitest` has driven this, without 3A, so the picture is dark.
- The driver logs a few `mfe ref_ring_EndAddr out of range` lines. The ring
  position alternates between two slots and the record's end runs past the ring
  from the second one. The real wrap needs a ring size the model does not know,
  and the stream is not affected.

H.265 runs on `sstar-mhe`, through the same driver and `mitest`: 871 frames under
rate control and 874 at a fixed QP 33, both 0 decode errors, an I frame every
30. It too comes from `mhal.ko` and traces, and it shares the `ven` banks. The
driver feeds VPS, SPS, PPS and the slice header through a packer (`0x1324` regs
`0x49`-`0x4B`) and the hardware appends the slice data, which is
`hevc_enc_slice_data()` here. `0x48` is the QP, the only register that followed
the slice header at both QPs. The bit count is at `0x1325` regs `0x73`/`0x74`, and
the record is at `0x1326` regs `0x65`-`0x67`. The same limits apply as for the
MFE, and:

- `hevc-enc` codes I pictures at 8x8 block resolution, and CUs that changed in a
  P picture as intra, so the picture is coarser than the H.264 path's.
- The coding parameters are fixed to what the driver's SPS and PPS said (CTB 32,
  transform depth 2, no SAO), not read from them.
- `mhe ref_ring_EndAddr out of range` lines appear for the same reason as the MFE's.
- Under rate control the driver logs a few `uiTotalCnt is 0` lines: the record's
  histograms are zero. Whether that changes rate control is not known; QP stayed at
  10 throughout, and the model's P frames are very small.

Boot with the board's U-Boot for this: under `-kernel`, `insmod mi_sys.ko`
sleeps forever on `ssc325`. The cause is not known.

### A stock SSC339G camera

`ssc339g` runs the whole SPI NAND of an Anjoy MC800G (IMX415), unmodified, to
its web page and both RTSP streams, 3840x2160 and 720x480:

```
qemu-system-arm -M ssc339g,flash-file=cam.nand,uuid=0x0123456789AB \
    -icount shift=2,sleep=off -nographic \
    -nic user,restrict=on,net=10.0.0.0/24,hostfwd=tcp:127.0.0.1:8554-10.0.0.9:554
```

`-icount` is needed: against the host's clock the guest is too slow for its own
supervisor, below. `uuid=` is the die's 48-bit ID (bank `0x1018` regs
`0x54`-`0x56`); the firmware checks its serial number and root password with
it, so the login works only with that camera's own value. What the stock
application needs, each found by it failing without:

- **The IPU answering.** Its power switch (bank `0x101E` reg `0x6C`) is polled
  for bit 2 without a timeout, and a network that never loads holds the streams
  back 5 s at start and 20 s a request.
- **Wave5's busy (`0x70`) ending when the command is queued**, not with the
  picture: the driver spins on it. The supervisor, `procman`, restarts the
  camera when `venc0_P0_MAIN` or `divp0_P0_MAIN` stays above 20% of a CPU.
- **The reset button reading released**: `PAD_PM_GPIO4`, PM pad bank `0x003F`,
  bit 0 high as an input. Low is a factory reset and a restart.
- **CMDQ waits for the scaler's frame** (event `0x0004`). `mi_vpe` queues
  several frames' jobs at once; run without waiting, only the last job's
  buffers are ever drawn and the encoder reads the others half written.

### A stock SSC335 camera

`ssc335` runs the whole 8 MiB SPI NOR of an Anjoy MC-J10 (IMX307, 64 MB),
unmodified, to both H.265 streams, 1920x1080 and 640x360:

```
qemu-system-arm -M ssc335,flash-file=cam.bin,flash-jedec=0x207017,uuid=0x0123456789AB \
    -m 64M -icount shift=2,sleep=off -nographic \
    -nic user,restrict=on,hostfwd=tcp:127.0.0.1:8554-:554
```

The part is SSC335 by the board's page on openipc.org; it was not read off the
chip, and the firmware says only `INFINITY6B0 SSC009A-S01A QFN88`. The camera
takes its address by DHCP. As on the SSC339G, `-icount` is needed and `uuid=`
must be the camera's own for its serial number. What the firmware needs beyond
OpenIPC's on `ssc337`, each found by it failing without:

- **The die's ID**, 48 bits at bank `0x0020` regs `0x16`-`0x18`, low word first.
- **The reset button reading released**: `PM_GPIO4`, gpio 66. infinity6b0's pads
  are not the later dies': PADTOP (bank `0x103C`) has the level in bit 0, the
  output in bit 4 and output disable in bit 5; the PM pads (bank `0x000F`) in
  bits 2, 1 and 0, at the registers the kernel's gpio table names. Low is a
  factory reset and a restart.
- **Wave5's sequence query with option `0x02`**, where the newer driver has
  `0x40`: before an instance's first picture it asks about the sequence.
- **Wave5's busy ending when the command is queued**, as on infinity6e. Spinning
  on it held `venc0_P0_MAIN` above 20% of the CPU, and `procman` rebooted.
- **JPEG's interrupt mask at reg `0x1C`.** This driver writes only that one and
  OpenIPC's `ssc337` only `0x22`, so either lets the interrupt out [inferred].
- **The DIVP**, infinity6e's but for its interrupt registers.
- **Scaler ports 1 and 2 and the CMDQ's wait for the frame**, as on infinity6e.
  The encoder is on port 1, a ring of half a frame.

Limits:

- There is no web page: `procman` and `mainctrl` start a `web_server`, but this
  dump has no such file, and nothing listens on port 80.
- Not modelled: the image engine at bank `0x1520`, so no motion detection was
  looked for.
- The jobs in CMDQ engine 1 poll the engine's own reg `0x01` for a value it never
  has, which looks like a delay; the model goes on at once, and `-d unimp` logs it.

### A stock SSC30KQ camera

`ssc30kq` runs the whole 16 MiB SPI NOR of an Anjoy MC-K45 (IMX347, 256 MB),
unmodified, to its web page and both H.265 streams, 2592x1944 and 640x360:

```
qemu-system-arm -M ssc30kq,flash-file=cam.bin,flash-jedec=0x852018,sensor=imx347,uuid=0x0123456789AB \
    -m 256M -icount shift=2,sleep=off -nographic \
    -nic user,restrict=on,net=10.0.0.0/24,hostfwd=tcp:127.0.0.1:8554-10.0.0.9:554
```

The part is SSC30KQ by the board's page on openipc.org; the firmware says only
`INFINITY6E SSC012B-S01A`. As on the SSC339G, `-icount` is needed and `uuid=`
must be the camera's own for its serial number. What it needed beyond the
SSC339G:

- **One core with a GIC for two.** The SMP kernel finds CPU1 in its device tree
  and the core never starts (`CPU1: failed to boot: -38` on silicon). With `-smp
  1` QEMU's GIC reads `GICD_ITARGETSR` as zero, the kernel says `GIC CPU mask not
  found` and loses its interrupts to itself, and the first change of cpufreq
  governor waits for one for ever, before the application opens the camera. So the
  machine has two CPUs, the second always off.
- **The IMX347**, `hisi-imx335.c` with its own ID registers and window: exposure,
  frame length and gain are where the IMX335 has them.
- **The die's revision**, 2: bank `0x001E` reg `0x67`, high byte + 1. All
  infinity6e machines have it now.

The camera itself stretches the sensor's 16:9 picture to its 4:3 main stream.

Limits:

- [Detection](#networks-on-the-ipu-infinity6e) runs at night only, as the camera
  ships, and the test scene has nobody in it.
- The driver's IMX347 HDR modes, two exposures a frame, were not run: the
  camera's settings have WDR off.

### An SSC30KQ camera with two sensors

The same machine runs the 16 MiB SPI NOR of an Anjoy MC-040-4G, unmodified, to
its web page and both H.265 streams, 3840x1080 and 1280x360. The camera has two
GC2053, one on each I2C bus, and joins their pictures side by side;
`sensor2=` is the second one:

```
qemu-system-arm -M ssc30kq,flash-file=cam.bin,flash-jedec=0xc84018,sensor=gc2053,sensor2=gc2053,uuid=0x0123456789AB \
    -m 256M -icount shift=2,sleep=off -nographic \
    -nic user,restrict=on,hostfwd=tcp:127.0.0.1:8554-:554
```

With two sensors the vendor's driver works in frames, not in real time, so
`sensor2=` also turns on:

- **Raw frames to memory.** VIF channel n's writer is bank `0x1308` at reg
  `n * 0x20`; its end is ISP interrupt group 4, three bits a channel. Bit 0 is
  the stored frame, bit 1 the sensor's frame end, on which the driver sends the
  exposure and the frame length to the sensor.
- **The ISP's fetch**, bank `0x130A` reg `0x10` bit 0. Its two groups at
  bank `0x1302` regs `0x50` and `0x54` are CMDQ event `0x0001`.
- **The LDC**, banks `0x143C`/`0x143D`: Mercury6's registers. It joins the two
  pictures.
- **The scaler from memory**, bank `0x122F` its input and `0x1211` reg `0x5D`
  bit 1 its start; its end is CMDQ event `0x0008`. The encoder reads the buffer
  it wrote, not the ISP's picture as it does with one sensor.
- **Grouped I2C DMA writes**, MIIC regs `0x32` and `0x33`: a message for each
  register and value. Sent as one, the frame length never reached the sensor,
  which stayed at 30 frames a second instead of the camera's 15, and the
  driver's work queue overflowed.

The web server opens its port only when the camera has a default gateway. This
camera takes its address by DHCP, and QEMU's `restrict=on` gives no gateway, so
the command above has the streams and no web page. Without `restrict=on` the
application reaches for its cloud services with the camera's identity: run QEMU
in a network namespace of its own instead (`unshare -rn`, `ip link set lo up`),
where the page answers and nothing gets out.

Limits:

- The raw frames in memory are not written. Each sensor has its own view of the
  one test scene, the two overlapping as the LDC expects, painted where the ISP
  writes and lit by the first sensor's exposure.
- Bit 15 of the ISP's second group is taken for "nothing in the ISP", and a frame
  is given 8 ms there. Neither is confirmed on a camera.
- The 4G modem was not tried. [Detection](#networks-on-the-ipu-infinity6e) runs
  at night only, as the camera ships.

### A stock SSC378DE camera

`ssc378de` runs the whole 16 MiB SPI NOR of an Anjoy MC-J86 (SC850SL, 128 MB),
unmodified, to its web page and both H.265 streams, 3840x2160 and 720x480:

```
qemu-system-arm -M ssc378de,sensor=sc850sl,flash-file=cam.bin \
    -m 128M -icount shift=2,sleep=off -nographic \
    -nic user,restrict=on,hostfwd=tcp:127.0.0.1:8554-:554
```

An `ipctool backup` file is not a flash image: `qemu-boot/ipctool-backup2flash.py`
makes one, checking each partition's length and SHA-1. The camera takes its
address by DHCP, so its web page needs a network with a gateway, as for the
camera with two sensors above. `-icount` is needed. The two units tried stream
without `uuid=`, but the firmware checks the die's ID: with none, or with one
that is not the camera's own, it turns the time off and puts "Copyright check
failed" in the title's place. What the firmware needs beyond OpenIPC's on
`ssc377`:

- **CMDQ waits for the frame.** `mi_isp`'s list waits for the ISP to be idle and
  `mi_scl`'s for its own frame, on three lines of the trigger bus (inputs 3, 2
  and 7 of the mux: ISP0_GP_INT2, ISP0_GP_INT1 and SC_LV_TRIG0). With
  waits that never held, the scaler ran about a hundred jobs a frame, its
  threads took the whole CPU, and `procman` restarted the application some
  120 s after boot.
- **The scaler's frame interrupt.** `_MI_SCL_IMPL_Isr` keeps the time of the last
  frame's end, and `MI_SCL_PASS_DequeueOutputTask` puts it on the pictures.
  Without it every picture of the second stream was from time 0.
- **The main stream's ring** is told by scaler regs `0x18`/`0x19`, not by reg
  `0x00` bit 15: 544 rows of 2160.
- **The scaler's pitch**, reg `0x04`: the second stream's 720 pixels are in rows
  of 736 bytes. Taken for 720, the picture came out skewed.
- **The overlay planes.** The second stream's text is on the scaler's plane
  (bank `0x1281`), one two-bit window over the whole picture. The main stream's
  is on the encoder's (bank `0x1687`), whose registers `mi_rgn` does not write
  itself: they are in a command list that goes with each picture, Wave5 regs
  `0x1B0` (start) and `0x1B4` (end), in 16-byte units.
- **The IPU**, which runs the application's person detector:
  [below](#networks-on-the-ipu-infinity6c).
- **The CPU's window on the MIU MMU as an IOMMU**, not as MMIO: the 4K pipeline
  copies its statistics through it every frame.
- **The SC850SL**: its clock and frame length, exposure in whole rows, and the
  SC2310's gain registers with an HCG of 3.125.
- **The reset button reading released** and the pads at bank `0x103E`, and the
  die's ID at bank `0x101F` regs `0x7C`-`0x7F`.

Limits:

- The test scene has nobody in it, so the detector finds nobody. With a
  photograph in its place (a private build: the scene is not an option) the
  application draws its boxes around the people in it, on both units.
- The time and title have not been seen: that needs the unit's own `uuid=`,
  which a flash dump does not hold. What the planes were seen to draw is the
  notice above.
- The overlay planes of the JPEG encoders (banks `0x1235`, `0x1239`) and of the
  LDC are not modelled. This firmware does not write them.
- Each stream has some 14 pictures a second of the guest's time, not the 20 it
  is set to: at `shift=2` the CPU has no idle time left.

### The IPU by die

Two designs, told apart by who runs the network. This is read from drivers,
firmware and network files, not from a datasheet or the silicon, and the order
of the rows is not a release order.

| Die | Runs the network | Base | Interrupt | The graph in its files | Here |
|---|---|---|---|---|---|
| infinity3, infinity2m, infinity6 | no IPU found | - | none | - | - |
| infinity6b0 | no IPU by the kernel, though one driver has code for it: see below | - | none | - | - |
| Mercury6 | a RISC-V, asked through a mailbox | `0x18000000` | SPI 85 | `TFL3` | [computed](#mercury6s-networks) |
| infinity6e | the same | `0x18000000` | SPI 85 | `TFL3` | [computed](#networks-on-the-ipu-infinity6e) |
| infinity6c | the CPU's driver, one core | `0x19000000` | SPI 85 | `SIM2` | [computed](#networks-on-the-ipu-infinity6c) |
| Ifado | the same | through a 512-byte page | SPI 86 | `SIM2` | [computed](#networks-on-ifados-ipu) |
| Ifliegen | the same, two cores | `0x18000000` | SPI 85, 67 | not examined | jobs end, nothing computed |
| Iford | not examined | `0x19000000` | not examined | not examined | plain storage |

- **The boundary** is firm: a mailbox with `ipu_firmware.bin` on one side, job
  registers on the other. It does not follow the names: infinity6e and
  infinity6c are on different sides. A network file is for one side only.
- **infinity6c, Ifado and Ifliegen** have the start, state and interrupt
  registers at the same offsets (`0x24`, `0x68`, `0x6C`-`0x74`). Their weights
  are packed differently, by the chip's need or the compiler's choice.
- **No IPU found** means: no such interrupt or clock in OpenIPC's kernels for
  these dies. infinity6's `mhal.ko` and an infinity2m NVR's have no IPU code
  either.
- **infinity6b0**: everything the kernel says of the hardware is against an
  IPU. Its memory controller's list of clients has none: the slot that is
  `DLA_RW` on infinity6e (group 2, `0xB`) is a dummy, and the dies with an IPU
  (infinity6e, Mercury6, infinity6c) all list it. There is no IPU interrupt
  or clock either, and the vendor's board configurations build no `mi_ipu` for
  it (`INTERFACE_IPU`, on for infinity6e and Mercury6). Still, OpenIPC's
  `mhal.ko` of October 2020 has code to start a RISC-V IPU at `0x18000000`; a
  stock SSC335 camera's of July 2020 has not. It is infinity6e's sequence and
  registers with two writes more, one to the UART clocks (bank `0x1038` reg
  `0x31`) and one to bank `0x103C` reg `0x6D`, and nothing in the package calls
  it. Only a board can show that the silicon has nothing there.
- **A compiled network does not move between infinity6c and Ifado.** Compared:
  two public infinity6c files (`S1.1.6`) and the one a stock SSC375 camera has
  in RAM (`L10.0.3`).
  - `mi_ipu` refuses it by the version in the file: `S1` on infinity6c, `L10`
    on Ifado.
  - The header has the same fields, but packed on infinity6c and not on Ifado,
    so they part after `0xC0` (the version is at `0xDA` and `0xE0`).
  - The commands are in the same container: 16 codes, one a nibble, read from
    the low bit, in the first `0x60` bytes, then the packed length / 16 and the
    count of nibbles. Unpacked, infinity6c's are packets, `0xF00000n1` and n
    words, 13,384 of them in one file from the first word to the last. Ifado's
    have no such packets, and set other registers.
  - Of the infinity6c file's instructions of two words and more, 65% start
    with a form (the low 16 bits) that is nowhere in Ifado's; in the other
    infinity6c file none is missing. So changing the version and the header is
    not enough. That was not tried on a board.

  The network the file was made from can be compiled again, with a compiler
  that has an `L10` target.
- **Not known**: SigmaStar's own generation numbers. The drivers of Ifado and
  Ifliegen call the unit `ipu_v2`; that the mailbox design is v1 is a guess.
  Nor is it known what the commands mean on any die, and so whether the engines
  behind the two interfaces differ. mercury5 was not looked at.

### Networks on the IPU (infinity6c)

What the IPU's commands mean is not known. The file SigmaStar's compiler
writes (`*_sgsimg.img`) also carries the graph they were made from, and
`mi_ipu` loads both, so `sstar-ifado-ipu` runs the graph (`sstar-sim-net.c`).

| What | Where |
|---|---|
| Addresses / 16 of a job | IPU `0x10600`: word 0 the model, word 4 on the input, then the outputs (`Hal_Ipu_SetIO`) |
| Commands | IPU `0x0C`, / 16. The graph lies between the model's address and this one |
| The graph | a FlatBuffer, identifier `SIM2`, laid out like a TensorFlow Lite model with its operator numbers |
| Input | NV12 (tensor field 8 = 5), made RGB (field 11 = 1) by the unit; full-range BT.709, the inverse of the SDK's matrix |
| Outputs | int16, no gaps |

- **A convolution's bias tensor** has rows of one element a filter: int16 bias,
  int16 multiplier, a byte of shift before and a byte of shift after.
  `out = ((sum >> before) + bias) * multiplier >> after`, then the output
  type's range, from 0 up if the tensor's recorded range starts at 0.
- **Weights** are packed as the unit loads them. Option 40 of the convolution
  lists the parts (offset, bytes): groups of filters, and in a group the input
  channels 16, 32 or 48 at a time, padded to 32 bytes. A 3x3 part has four
  filters, eight channels of each in turn; a 1x1 part a filter's channels
  together, but 48 wide ones 16 filters, 16 channels of each in turn. The
  table does not say how many filters and channels a part has, and more than one
  answer can fit its sizes. The file records each filter's smallest and largest
  weight, and the model takes the answer that agrees with them. All 62
  convolutions of the stock detector do (three filters of 2,815 are off by one).
- **Operators**: 1x1 and 3x3 convolution, addition, concatenation, max pool,
  nearest resize, reshape (the custom `Reshape_Alias`) and transpose, one
  picture at a time. A network with anything else, in another input format, or
  too large (128 M values and weights, 16 G multiply-adds) is refused as a whole: `-d unimp` says why, the job
  ends and its outputs are left as they were.
- **Assumed**: that each shift rounds to nearest. A result can differ from the
  silicon's in the last bits.
- **Time**: a job takes `done-us` (5 ms) of the guest's time or, if that is
  longer, until the network has run on a thread of the host. The stock detector,
  800x480, takes 0.2 s. The driver waits 3 s of the guest's time, so when a job
  is 1 s old the machine stops until its network is done.

`qemu/tests/test-sigmastar.py` runs a small network of its own making through
all of this.

### Networks on the IPU (infinity6e)

Mercury6 has the same unit; [what differs](#mercury6s-networks) is below.

Here a RISC-V core stands between the CPU and the unit, and its firmware
(`ipu_firmware.bin`, a TensorFlow Lite interpreter) takes requests through a
mailbox. `sstar-i6e-ipu` answers them in its place; the core is not run. A
request has ten words: the channel, the command and its size, then data.

| Command | Data | What the model does |
|---|---|---|
| 7, 4 | the firmware's place, a log buffer | says yes |
| 6 | a buffer, its size | writes `digits-version`, as the firmware prints it: 32 digits that name the interface, and the version. Both are read from the firmware the guest loaded |
| 0 | the file, a buffer for the tensors' description | loads the network, describes its tensors |
| 1 | | ends the channel |
| 2 | a block of 1984 bytes: inputs at +16, outputs at +1000, 16 bytes each | runs the network |

Addresses are the bus's, the CPU's less `0x20000000`. Without a firmware every
request is refused, as is a network that cannot be run (`-d unimp` says why):
the application goes on without detection.

- **Several channels**: the driver sends for one while another waits, and gives
  up after 10,000 reads of a busy mailbox. Requests are taken at once and
  answered in turn, a run included.
- **The file** (`*_sgsimg.img`) has its graph at `0x2000`, identifier `TFL3`: a
  TensorFlow Lite model again, older than infinity6c's. A second one behind it,
  of another layout, is not read.
- **The description** is 320 bytes a tensor, 61 inputs and then as many outputs:
  rank, bytes a row, bytes, type (2 is int16), whether the application is given
  floats, scale, zero point, shape at +32, name at +64. The rows of an output are
  padded to eight elements. For floats the buffer has twice the size, the unit
  writes int16 to its upper half, and the library converts them.
- **The input** is B, G, R, A.
- **A convolution's bias tensor** is int16 bias and int16 multiplier, each row
  padded to eight; the two shifts are options 35 and 37, for all filters.
- **Weights** are in nested cuts of filters by channels: options 13 and 11, then
  12 and 10 (16 if there is none; the files seen name option 10 wherever there
  are more than 16 channels), then 16 by 16, each row of a pixel padded to 32
  bytes. All 12,065 filters of the stock detector have the smallest
  and largest weight that the file records.
- **Operators** beyond infinity6c's: leaky ReLU, zero points, and an upsampling
  made of a `TILE` and a concatenation that takes its output for another shape.
- **Assumed**: that shifts round to nearest, that the network is given R, G, B
  (it finds people either way, with RGB a little more surely), and that every
  output is floats, which is what both stock applications decode.
- **Time**: a run takes `job-us` (30 ms, assumed) of the guest's time or, if that
  is longer, until the network has run on a thread of the host: 0.35 s for the
  stock detectors, 640x352. When a run is 1 s old the machine stops until it is
  done. A picture that has not changed is not run again. `trace=on` logs the
  requests.

The networks of the MC-K45 and the MC-040-4G detect at night only, as shipped
(`EnableDay="0"`), as does the MC-H12S's. `qom-set /machine/isp light 1` on the monitor makes it night:
the application goes by the brightness its exposure control works out. The test
scene has nobody in it. With a photograph of a street in its place (a private
build: the scene is not an option) both applications get to their "Human shape
detected" alarm. What an alarm does after that was not looked at. The
MC-040-4G squeezes its double-wide picture into the network's input, so people
must be large or wide in the scene for it to find them.

An SSC339G camera, the MC800G, loads its network too; it was not made night
there.

#### Mercury6's networks

From a stock SSC359G camera, the MC-H12S, whose SDK is older:

- **Registers.** The driver tells the RISC-V where the firmware's data is at
  `0x614114`, `0x614118` and `0x61411C`, for infinity6e's `0x6241xx`.
- **The description** has 328 bytes a tensor, eight more at the end, use not
  known. The library belongs to an interface, so the model goes by the
  firmware's 32 digits. With 320 the library read a size of 0 for the second
  output, and `mi_sys` stopped the kernel at it. So with any other digits
  behind these registers the network is refused, and the log names them
  (`-d unimp`).
- **The version** ends in one to four zeros, as the digits behind it are aligned
  to a word. The MC-D80's (`Q_0.1.0_verified_21110517`) has three. Read as
  empty, it made the library close the unit before it had loaded a network.
- **A convolution's bias tensor** has four rows: after bias and multiplier a
  byte a filter of shifts before, and one of shifts after, each row padded to 16
  bytes. They give the scales of all 2,815 filters to 0.003%.
- **Weights** are in the same cuts, 16 channels where option 10 is missing, but
  rows of 3 channels are padded to 4 and rows of 12 to 16. One 3x3 convolution
  has whole filters one after another, nine pixels of 16 channels. Nothing in the
  file tells that order from others: it is the one of five tried with which the
  detector finds people.
- **Operators**: a ReLU in the convolution (option 3), a product with one constant
  for all elements, and nearest-neighbour resizing for the `TILE`.

The network is given 800x480 and takes about 0.25 s of the host's time.

### Networks on Ifado's IPU

The same approach, with another table, another file and another weight order.
All of it was read from the object detector (YOLOv6, 512x288) in an SSC375
camera's vendor firmware and the driver that runs it.

| What | Where |
|---|---|
| Addresses / 16 of a job | IPU `0x10080`: word 0 the constants, word 4 on the input, then the outputs |
| Commands | IPU `0x0C`, / 16 |
| The file | `SGSI`, which the library loads whole: the constants' offset and size at `0x0C` and `0x10`, the commands' offset at `0x44`, the graph at `0x2000` |
| Constants | outside the graph: a buffer's fields 1 and 2 are the offset in the file and the size, 64 bits each |
| Outputs | int16 or float32, no gaps |

No register has the file's address. The model looks for the header in the
4 MiB below the constants and takes the one whose offsets agree with both
addresses.

- **Bias**: as on infinity6c, but the two shifts of a filter are next to each
  other.
- **Weights** come in tiles of option 12 filters by option 10 input channels
  (16 where the option is missing), all channels of the first filters first. A
  tile is made of blocks of 8 filters by 8 channels: for each pixel, 8 filters
  with 8 channels each. Thirteen of the 3x3 convolutions have blocks of 2
  filters by 4 channels instead: 9 pixels of a filter together, 72 bytes
  padded to 80.
- **Checked** without silicon. This file records no ranges, but the scale of a
  filter is its largest weight / 127, so one weight of each must be 127 or
  -127: true for all 5,550 filters of the 69 convolutions, against 3,004 in
  infinity6c's order. The multipliers and shifts give the recorded scales
  within 0.004 %. With the order of a kernel's pixels transposed the detector
  finds nothing.
- **Operators** besides infinity6c's: subtraction, multiplication, sigmoid,
  concatenation on any axis, constants as operands, and SigmaStar's
  `PostProcess_Unpack`, `TFLite_Detection_NMS` and `Fix2Float`. A box is
  `y1, x1, y2, x2`, as the vendor application reads it.
- **Assumed**: rounding to nearest everywhere; the sigmoid as the exact
  function, where the unit probably uses a table; and the NMS as TensorFlow
  Lite's fast one: classes suppress each other, equal scores keep their order,
  the rest of the lists is 0. None of this was compared with silicon.
- **Not run**: the same firmware's sound detector, whose input is int16 and not
  a picture. Its jobs end with the output left as it was, and `-d unimp` says
  so.

The stock application runs both networks for as long as it is up. The test
scene has nobody in it; with a photograph of a street in its place (a private
build: the scene is not an option) the detector finds the people and vehicles.
A run of the detector takes some 0.1 s of the host's time.

### H.264 on the Wave5

These dies' drivers ask for it in the instance register's high half, 3 for AVC.
The model answers with its own baseline CAVLC SPS and PPS, in front of every
IDR, and intra pictures from `hantro-h264.c`, so the stream holds no P slices
and is far larger than silicon's. On `ssc337` the vendor drivers stream it and
`ffmpeg` decodes it without errors. The other dies share the path but have not
been run.

### Media on infinity6e, infinity6b0 and infinity6c

All three run the vendor stack from sensor to H.265 over the network: the
OpenIPC kernel and `osdrv` modules and libraries, with
[waybeam](https://github.com/OpenIPC/waybeam) in front on `ssc338q` and
`ssc377`, a small MI test program on `ssc337`. None of these has a first-boot
gate or needs an EULA acceptance. `chagall.bin` has to be the set's own: the
driver compares the build digits in the image.

| Block | infinity6e, infinity6b0 | infinity6c |
|---|---|---|
| Sensor | `sensor=` on MIIC1, as `ipctool` looks for it; `imx415` on infinity6e (`imx347` runs too), `imx307` on infinity6b0 | the same: `imx415`, or `imx335` (exposure and gain decoded as the IMX415's) |
| VIF | `sstar-vif` with `i6e`, bank `0x1304`: per channel, mask reg `0x0B`, clear `0x0D`, status `0x0E`. The sensor mask, reg `0x08`, reads as the one in force, which on infinity6e follows a write at the next frame: a channel without a sensor keeps reading 0 | `sstar-vif`, bank `0x1308`, Iford's layout |
| ISP top | `sstar-isp`, bank `0x1302`, five interrupt groups. On infinity6b0 group 0 bit 1 too: `mi_vpe` counts frames on it, and drops a realtime channel's first ten against that count, for ever if it does not move | `sstar-isp`, seven groups |
| Picture | `sstar-iford-isp` with `sensor-window`: the scene through the sensor's exposure | the same |
| Scaler output | `sstar-i6e-scl`: bank `0x1213`, `0x1215`; interrupts bank `0x1218`. Ports 1 and 2 too (banks `0x1213` from reg `0x50`, `0x1214`), whole buffers, and on infinity6b0's port 1 a ring | `sstar-iford-scl`, ports 0 to 3 in banks `0x1253`-`0x1256`; the frame's interrupt, bank `0x1211` regs `0x40`-`0x4B`, SPI 52, is `sstar-isp`'s |
| CMDQ | `sstar-cmdq`, Ifado's four banks | twelve, banks `0x1120`, `0x1123`-`0x1129`, `0x1360`-`0x1363`; idle is status bit 27 alone. Waits hold to the frame: `sstar-isp`'s `cmdq-lines` (banks `0x1303`, `0x1304`, `0x1210`) |
| Image engine | not modelled; the DTS has it at banks `0x1520` and `0x1521` | `sstar-ive`, banks `0x1190` and `0x1191`, SPI 87 (`INT_IRQ_IVE`), behind `/dev/mstar_ive0`; SigmaStar's motion library (`libMD_LINUX`) and `libmi_ive` use it |
| MIU MMU | infinity6e: bank `0x1013`; infinity6b0 has none | bank `0x1659` as Iford, init done bit 9, regions in regs 5 and 6, and the CPU's window at `0x60000000` |
| OSD | `sstar-gop` (`i6e`): MI_RGN's planes, eight windows each, and four covers a port, drawn on the scaler's ports and the DIVP's output. infinity6e has three planes (`0x1231`, `0x1234`, `0x1237`), and `0x1218` `0x03` says where each goes; infinity6b0 has a fourth at `0x1220`, the DIVP's, and each has its place. The colour key is a colour, for palette formats too. Not modelled: a window's x offset, mirror and flip, colour inversion, and the LDC's plane | `sstar-gop` (`i6c`): the same registers, the scaler's plane at bank `0x1281` and the encoder's at `0x1687`. `0x1210` `0x0F` bits 11:9 say which port has the scaler's, bank `0x1215` + port reg `0x50` turns it on there, and that bank's regs `0x20` up are the port's covers. The encoder's is set by the list that goes with each picture (Wave5 regs `0x1B0`, `0x1B4`) and drawn on it |
| DIVP | `sstar-i6e-divp`, bank `0x123B` with the crop in `0x123A`, SPI 95: scale, crop, mirror and convert, no rotation. The interrupt mask and clear are regs `0x58`/`0x59` on infinity6e, `0x08`/`0x09` on infinity6b0 | — |
| IPU | infinity6e: `sstar-i6e-ipu` at `0x18000000`, the RISC-V's mailbox: [answers its firmware's requests](#networks-on-the-ipu-infinity6e) | `sstar-ifado-ipu` with `flat`, `0x19000000`, SPI 85: [runs the network's graph](#networks-on-the-ipu-infinity6c) |
| Encoder | `sstar-wave5` at `0x1F345200`: host commands, H.265 from `hevc-enc.c` | `sstar-wave5` at `0x1F34D000`: the same, pictures through a queue, and cascaded channels |
| CPU | Cortex-A7 | QEMU's ARMv8 `max`, saying A35: userland built for the A35 traps on a plain A7 |

VPE to VENC is a **hardware ring**: on `ssc338q` the port's buffer holds 138
lines of a 1280x720 stream and the MIU MMU maps nothing beyond them, and on
infinity6c the ring is at the sensor's pitch and shorter than the frame, so a
frame is never in memory. The scaler gives the frame straight to the encoder
(`sstar_i6e_scl_ring()`, `sstar_iford_scl_ring()`). infinity6b0's ring on
port 0 is a whole frame, which the encoder reads like a whole-buffer bind; both
bind types stream there. A stock camera's is on port 1 and half a frame, 540
lines of 1080: with no MMU to tell by, `"short-ring"` takes a buffer whose
planes are closer than the port's height for one.

infinity6c's scaler has four outputs, one bank each from `0x1253`, laid out
alike: reg `0x00` bit 0 enable, bit 4 start of a frame, bit 15 a hardware
ring (or `0x19` bit 15, the length in `0x18`/`0x19`); `0x02` the width in
16-pixel units, `0x03` the height, `0x04` the pitch in 16-byte units (0 on a
ring), `0x05` the width in pixels, `0x06`/`0x07` the Y buffer in 16-byte units,
the C plane `0x20` registers on. A port in frame mode gets the picture written on its start; a
ring port gets none, since the encoder takes the picture from the scaler.
The start bit does not stay set. OpenIPC's majestic runs its second stream
from port 2.

A raptor image's second stream is a **VENC cascade**: channel 1 is bound to
channel 0 as a ring, and the firmware passes the main's picture to it. The
host names no buffer: picture register `0x144` carries, in its high half,
the encoder instance the picture comes from (bits 31-24) and the one it
goes to (23-16), `0xFF` for none (`MHAL_VENC_Wrapper_EncodeOneFrame` in
`mi.ko`). Each byte is the VPU API instance index (`CodecInst.instIndex`,
kept at `+0x881` of the wrapper's context by
`MHAL_VENC_Wrapper_CreateInstance`), the number the instance register
takes, not the MI channel. An instance naming a next one keeps its source
picture; one naming a previous one encodes that picture at its own size. A
high half of `0x0000` is no cascade: infinity6e's driver writes the index
alone.

Both firmwares' streams, on `-M ssc377d,sensor=imx335`:

| Image | Main | Sub |
|---|---|---|
| OpenIPC `ssc377d` lite with majestic | H.264 2592x1944, through the ring | H.264 1280x720 (or 1280x960, `.video1.size`), scaler port 2 |
| Thingino with raptor (a JL12D2 flash image) | H.264 2592x1944, through the ring | H.264 1280x960, the cascade |

majestic's default H.265 main does not open: it reports a parameter set of
4294967292 bytes, and its SDP has no PPS. Set `.video0.codec h264`; the
image ships with `.video1` off, so set `.video1.enabled true` for the sub.
OpenIPC's `ssc377d` lite image asks for the majestic EULA and a new
password at the first login, and its watchdog reboots the board when
majestic stops: change its settings with `cli -s` (or its API, which saves
`/etc/majestic.yaml`) and boot the copy again.

#### Scripted sessions on a camera's own flash

A camera that has been set up already -- its owner past the first login --
can be dumped whole (`dd` of `/dev/mtd0`, `/dev/mtd1` and the `firmware`
partition, concatenated) and booted here with its own U-Boot, environment
and overlay. `qemu-boot/sstar-shell.py` logs into such a copy and runs a
script of steps against it, rebooting as often as the steps ask:

```bash
SSTAR_SHELL_PASSWORD=... python3 qemu-boot/sstar-shell.py --image dump.bin \
    --serve ./files --sensor imx415 \
    "boot" \
    "sh:curl -s http://10.0.2.100:8000/update.tgz -o /tmp/u.tgz; ls -la /tmp/u.tgz" \
    "detach:sysupgrade --archive=/tmp/u.tgz" "boot" \
    "altboot" "boot"
```

Root's password comes from `SSTAR_SHELL_PASSWORD` or a prompt, never the
command line. The guest has no network but `--serve`'s directory, at
`http://10.0.2.100:8000/` -- a camera's own firmware is not let out -- unless
`--open-net` is given. Each run gets a directory of its own (0700) under
`--work`, with the flash copy and the console log, printed as it starts. `boot`
prints what the kernel said about the boot that just happened; `altboot`
runs U-Boot's `altbootcmd` by hand -- OpenIPC's FAILSAFE boot -- since the boot
counter of the older OpenIPC U-Boot builds does not advance here, so two
failed boots do not reach it. The image is copied, never written.

What it works around, and what to know when reading its results:

- **Input typed while the board is busy right after boot can be lost** --
  the password, or a command's Enter. The login is retried from its prompt,
  and a command that does not start within 20 s gets its Enter again.
- **Stopping majestic can oops in its detection thread** (`Unable to handle
  kernel paging request`, process `npuDetect`) and leave a zombie with
  vendor threads behind, which then holds up `reboot` and `sysupgrade`. The
  script stops it and waits before each; a hang or a zombie *after a stop*
  says nothing about the camera, where the same stop is clean.
- **The emulated sensors are imx415 and imx335.** A dump from a camera with
  another sensor starts no pipeline, and its media heap stays nearly free;
  `fw_setenv sensor imx415` and a reboot give it a 4K pipeline that
  allocates as on hardware.
- **`sysupgrade --archive` run detached sometimes stops before writing**;
  run in the foreground it completes. Compare the flash image's
  `firmware` partition with the archive's `firmware.bin` to tell which.
- **The overlay is jffs2, which cannot rename a file of the squashfs
  below it** ("Invalid argument"); overwrite it instead, and keep large
  copies off it -- it is a few MB.
- **U-Boot's `bootargs` take one command of at most 16 arguments**, and
  OpenIPC's stock command line already uses 15 of them: one word more
  (anything in `extras`) breaks the FAILSAFE boot, and two break the normal
  one, with no kernel output. That is the real U-Boot, not the model; test
  command-line changes here, through `altboot` too, before a camera.

infinity6c's driver (`codec40`) queues pictures: sixteen 256-byte pages in
memory, each an image of registers `0x100`-`0x1FF`, named by `0x16C` at
`INIT_VPU`, with the host's index in `0x1F8` and the firmware's in `0x1F4`. A
picture's results go to memory too, in the buffer `CREATE` names in `0x14C`.
Reg `0x1E8` is bit 24 and an instance number there, not a bitmask. Addresses
are relative to 1 MiB below the configured base, except the sources'.

### 3A, JPEG and audio on the infinity6 family

The vendor's own AE and AWB run on `ssc337`, `ssc338q` and `ssc377`, reading
the statistics this model writes. Two things hold them up on real firmware, and
neither is the model's:

- **`iqfile0.bin` and the API `.bin` are different files.** `libcus3a` loads its
  own IQ file from `<isproot>/iqfile0.bin` and checks its size. Putting
  `configs/<sensor>.bin` there fails that check, and AE then starts with a NULL
  configuration and segfaults in `AE_GetParamFromCfg`.
- **OpenIPC's `sigmastar-osdrv-infinity6c` mixes builds.** Its `mi.ko` is from
  2024-06-18 and its `libcus3a`, `libispalgo` and `libmi_isp` from 2022-09-07.
  They disagree on a structure ("Structure size not match (112, 108)"), so the AE
  limits read back as zeros and AE stays at the floor. The 2024-06-18 set in
  `waybeam`'s `vendor-libs/maruko` works.

The model's part: the AE grid is a fixed 32 x 32 here, with no block count
register. `ssc377` needs frame done on ISP group 0 bit 10, armed by bit 9, for
the statistics to change buffer and `/dev/isp_fe` to wake the 3A.

Measured with `waybeam` from a lossless capture at QEMU's network layer:

| | Mean Y | Lines | Gain | Frames decoded |
|---|---|---|---|---|
| `ssc337` | 32 | 1124 | 1024 | 2056 |
| `ssc338q` | 41 | 1620 | 1024 | 1261 |
| `ssc377` | 45 | 949 | 2043 | 827 |

`ssc338q`'s yellow picture under `waybeam` is not a model error. `waybeam` takes
AWB from the ISP there and runs its own grey-world loop, and the scene averages
blue: the block means are 18/36/88, the loop's target 2012/418, the gains settle
at 2011/428 inside its 3% deadband. With `awbFps: 0` the vendor's AWB keeps it
and gives 2077/1759 on the neutral band. Sensor exposure in this model is linear,
so only the statistics, not the picture's look, are comparable with silicon.

JPEG uses `sstar-i3-jpe`: the family keeps jpe2's registers, the mask moved to
`0x22` and addresses widened, and goes through the MIU MMU. `ssc337` streams
MJPEG through the vendor driver with a correct picture. `ssc338q` answers
`waybeam`'s `/api/v1/snapshot.jpg`, 4 of 4 clean: its driver finishes a picture
from a record the engine writes to memory (regs `0x52`/`0x53`), and the JPEG
channel shares scaler port 0's ring with H.265, so the JPE takes that frame from
the scaler. No register marks a ring; the MMU table does, with pages missing or
wrapping onto pages already used.
A channel bound realtime to a scaler port of its own, as the OpenIPC
`ssc338q` ultimate image's snapshot channel is (3840x2160, port 1, no buffer
programmed), is fed by the scaler directly: the driver sets `0x5F` bit 14 and
leaves the source address at 0, and the JPE takes the scaler's picture
(`sstar_i6e_scl_picture()`). Read as DRAM at 0 instead, the scan overran its
buffer, and `mi_venc` met that with `BUG_ON(!pstInBuf || !pstEncResult)` in
`_MI_VENC_ProcessTaskDone`; now 2080 pictures of about 185 KB in ten minutes,
none full.
`ssc325` streams MJPEG through the vendor driver on a `mitest` pipeline: 1017
frames, with `0x1C` still its interrupt mask (`mask-1c`) and rate mode 6 for
fixed-QP JPEG on that SDK. Without 3A running the picture is dark. One early
frame of 1017 was flat.
`ssc377` has Ifado's JPE (`sstar-jpe`, bank `0x1232`). Its driver starts a
picture from a command list that waits for the frame's end (JPE0_TRIG, input 12
of the mux), then reads the size from the record at `0x61`. It writes the JFIF
header itself, so the model codes the scan from the registers: the size at
`0x01` / `0x02` less the padding of `0x0E`, the quantisers from DRAM at `0x41`.
With `mi_venc` built from opensigmastar and with SigmaStar's own, 640x352
and 1280x1088 pictures decode without an error, alone and beside H.264 or
H.265. A second program after the first crashes SigmaStar's modules in
`_MI_VIF_IMPL_FrameStartCallback`, with JPEG or without.

Audio capture reaches `waybeam` on `ssc337`, `ssc338q` and `ssc377`: a 1 kHz tone
at amplitude 8000 with no RTP gaps. `mi_ai` reads the ring as two interleaved
channels. `ssc377`'s DMA counts 16-byte units and goes through the MIU MMU; with
8-byte units the tone overwrote the kernel.

Playback (AO) is modelled on infinity6 and 6b0: `mi_ao`'s reader, DMA 1 in the
same bank, which is infinity3's BACH reader (`sstar-i3-bach`) as `mhal.ko`'s
`HalAudDma*` program it for index 1. The rate is `0x02` [7:4], mono `0xEE` bit
15, and the reader drains at that rate on the virtual clock into the machine's
`audiodev`:

```
qemu-system-arm -M ssc337,flash-file=cam.bin,audiodev=snd0 \
    -audiodev wav,id=snd0,path=out.wav ...
```

Checked against an `ssc337` + SC2336 camera running OpenIPC, its registers read
idle and while a 3 s, 440 Hz clip played through the HTTP `/play_audio`
endpoint: the same rate, mono, buffer (`0x86` `0x2000`), thresholds (`0x8A` 0,
`0x8C` `0x1FD8`), enables (`0x80` bits 1 and 10) and flags (`0x90` bits 2 and 3
while it plays, 4 latched once it has drained). The twin, booting that
camera's own flash, plays the clip into `out.wav`: 2.97 s of 440 Hz at the
clip's amplitude. Two differences from infinity3's model, both from the camera:
RD_OVERRUN is set at any level against a zero threshold, so the comparison is
"at or over", and bit 7, which `HalAudDmaGetFlags` also reads, never sets. Not
run on infinity6e or 6c: there `playback` is off and the reader's registers are
storage.

On that camera's firmware the streamer runs here only with `jpeg` and
`video0` off: the JPEG channel never finishes a picture, and with video on
the streamer crashes (SIGSEGV) a moment after the encoder's first output.
Neither is investigated yet; audio in and out run with both off.

## Part defaults

Where each default comes from. OpenIPC/firmware's defconfigs name the vendor
SKU of each part; the SDK's device trees and board configs give the SKU's
sizes. **Unknown** means no source ties a size to that part. Those machines
print a warning naming the evidence unless `-m` sets the size.

| Part | SKU | DRAM | Status | Source | Package / bond |
|---|---|---|---|---|---|
| `ssr621q` | SSC010A | 256 MiB | sourced | retail U-Boot `LX_MEM=0xFF00000`; vendor `ssc010a-s01a-2Gb` DTS | bond `0x1B`, printed by a real SSR621Q's IPL (`D-1b`) |
| `ssd202d` | SSC010A | 128 MiB | sourced | kernel `mstar_get_package_type`: SSC010A is `QFN_DDR3_128MB`; DTS `0x07E00000` | QFN, bond `0x1E` from the capture |
| `ssd201` | SSC011A | 64 MiB | partly | DTS `0x03E00000`; that SSD201 is SSC011A is inferred | bond `0x1D` from the capture |
| `ssc375` | SSC032B | 128 MiB | sourced | retail Dahua `mem=128M` | bond `0x15`, WB1G DDR3 in its IPL |
| `ssc373` | SSC032A | 64 MiB | sourced | retail Tiandy `LX_MEM=0x4000000`, DTB model `IFADO SSC032A-S01A` | bond `0x14`, printed by a real SSC373's IPL (`D-14`) |
| `msc313e` | | 64 MiB | sourced | SDK `image_QFN64M-MSC313E`; datasheet "up to 512Mb" | QFN, not read |
| `msc316dc` | | 128 MiB | sourced | SDK `image_QFN128M-MSC316DC` | QFN, not read |
| `msc316dm` | | 128 MiB | partly | OpenIPC U-Boot only; the SDK has no MSC316DM image | **unknown** |
| `ssc029` | | 128 MiB | partly | the model's MIU size register; not rechecked against the SDK | bond `0` picks a DRAM profile |
| `ssc029a` | | 512 MiB | sourced | SDK `ssc029a.512.bga12_ddr4`; its IPL sizes it to 512 MiB | BGA, any bond |
| `ssc029b` | | 256 MiB | sourced | SDK `ssc029b.256.bga11_ddr3` | BGA; the IPL takes `0x10`-`0x1D`, `0x34`-`0x35`, `0x50`-`0x5D`: **unknown** which |
| `ssc034a` | | 128 MiB | sourced | SDK `ssc034a.128.qfn128`; the IPL prints `QFN128 DDR3 4x 1G` | QFN128, bond `0x09` (inferred, see ⁵) |
| `ssc034b` | | 64 MiB | sourced | SDK `ssc034b.64.qfn88`; the IPL prints `QFN88 DDR2 4x 512M` | QFN88, bond `0x00` (inferred, see ⁵) |
| `ssc325` | SSC009A | 128 MiB | **unknown** | vendor DTS `0x07E00000`, nothing else | **unknown**, not read |
| `ssc325de` | SSC009B | 256 MiB | **unknown** | vendor DTS `0x0FE00000`, nothing else | **unknown**, not read |
| `ssc333`, `ssc335`, `ssc337` | 6b0 SSC009A | 64 MiB | sourced | vendor DTS `0x04000000` | **unknown**, not read |
| `ssc335de`, `ssc337de` | 6b0 SSC009B | 128 MiB | sourced | vendor DTS `0x08000000` | **unknown**, not read |
| `ssc30kd`, `ssc338q` | SSC012B | 128, 256 MiB | **unknown** | SDK builds 128 and 256 | QFN128, bond `0x10` (`CHIP_BOUND_QFN128`) |
| `ssc30kq` | SSC012B | 128 MiB | **unknown** | SDK builds 128 and 256; stock Anjoy MC-K45 and MC-040-4G have 256 | QFN128, bond `0x11`, as that camera's IPL prints it (`D-11`) |
| `ssc339g` | SSC013A | 512 MiB | read | `LX_MEM` of a stock Anjoy MC800G | BGA, bond `0x3F`, read on that camera |
| `ssc377`, `ssc377d` | SSC027A | 128 MiB | **unknown** | SDK builds 64 and 128 | QFN88 in the SDK's names, not read |
| `ssc377de`, `ssc378de` | SSC027D | 128 MiB | **unknown** | SDK builds 128 and 256 | QFN128 in the SDK's names, not read |
| `ssc377qe`, `ssc378qe` | SSC027D | 256 MiB | **unknown** | SDK builds 128 and 256 | QFN128 in the SDK's names, not read |

The 64 MiB `ssc325` used to have was a guess, and the vendor's device trees
disagree with it. Vendor trees state DRAM less 2 MiB (`ssc010a` too), but they
are explicitly "replaced with LX_MEM" and name a SKU, not a part. So `ssc325`
stays unknown at their size.

## SPI NAND

An image starting with an SNI (`MSTARSEMIUSFDCIS`) on an infinity6 family
machine gets a SPI NAND on the FSP in place of the NOR, and the boot straps to
match. `sstar-fsp` holds page + spare for every page in `flash-file`, so
bad-block marks survive. `tools/sstar-nand-image.py` lays out the published
images (`u-boot-*-nand.bin`, `rootfs.ubi.*`), which carry no spares:

    tools/sstar-nand-image.py flash.nand u-boot-ssc337de-nand.bin rootfs.ubi.ssc337de
    qemu-system-arm -M ssc337de,flash-file=flash.nand -nographic

- **Straps.** Each reader has its own, in the vendor's sources. On infinity6
  and 6b0 U-Boot reads PM clkgen `+0x7C` [14:10] (`BIT4|BIT0`) and the kernel
  DID key reg `0x70` (`BIT2`); on infinity6e both read DID key reg `0x70`
  (`BIT4`). The kernel binds `ms-spinand` only if its own strap says NAND.
- **The ROM's part.** Inferred, no dump exists. It finds an SNI at a block
  start, takes the IPL from BL0PBA or BL1PBA past a block marked bad, and leaves
  page 0 at `0xA0010000` and page 1 at `0xA0010A00`: the IPLs of all three dies
  read their geometry from those copies.
- **The chip.** Page read, cache read by RIU or BDMA, load, execute, block
  erase, features. Bits only clear, and BP bits set at power-on refuse writes.
  `flash-nand-id=` overrides the ID; otherwise it is what the SNI names, or a
  GD5F1GQ4U (`0xC8F1`) for a generic SNI, whose ID is `0xEE 0xEE` and a version.
- **Faults for testing.** `-global sstar-fsp.ecc-flip-page=`, `ecc-err-page=`
  and `fail-block=` make the status report a corrected read, an uncorrectable
  read, or a failed erase or program. The data stay as stored: there is no ECC
  computation behind the status field.
- **A held page load.** `HAL_SPINAND_PROGRAM_BY_BDMA` opens a load in one fire
  with the software chip select off, and enables it only for the next. The model
  keeps a load selected until a later fire without it, or the driver's release.
  That is inferred from the driver working on silicon, not from a document.

Tested from the published images: `ssc325`, `ssc325de`, `ssc337de` and
`ssc338q` to login, `ssc30kq` to `OpenIPC #`; `nand` erase, write, read and
`cmp` on `ssc337de`, the bytes checked in the raw file; `markbad` surviving a
reboot; `ecc error` on an uncorrectable page; `MTD Erase failure` on a failing
block.

Geometry comes from the SNI, so a 4 KiB page part works, at register level only.
infinity6c gets the strap (DID key reg `0x70` BIT4, from its U-Boot and kernel).
No published NAND image exists for it; the Maruko SDK's own SPI NAND chain runs
to U-Boot, and a firmware written by a NAND U-Boot to `openipc-ssc377 login:`.

## Boot

The mask ROM checks for `IPL_` at offset 4 of the flash (through the XIU
window), copies the IPL (size at +8) to IMI at `0xA0000000` with BDMA and
enters it with its stack at `0xA000D000` (Daniel Palmer's notes on the SSD202D
ROM). A synthetic ROM does the same: it repeats the ROM's own register writes
(watchdog off, timer 0 free-running, the UART pad mux), sets the stack and
jumps to the IPL QEMU has placed in IMI. `-bios rom.bin` runs a real ROM dump
instead, which loads the IPL itself through the DID strap, the FSP and BDMA.

The synthetic ROM knows the flash only. **A machine with a card and neither
`flash-file=`, `-kernel` nor `-bios` runs nothing**: the ROM area is zeros and
the card sees no command, which says nothing of what a chip does. Whether a
mask ROM reads a card takes a dump of it to tell. No infinity6 dump has been
run here; its size, 32 KiB, is from the version tag an SSC325 shows at
`0x7FE0`. The infinity6 kernel's `soc.c` names two NOR straps in DID key reg
`0x70`, `STORAGE_SPI_NOR` (BIT5) and `STORAGE_SPI_NOR_SKIPSD` (BIT4), so that
ROM probably has a card source, in a form not known. To run a kernel from a
card, go through a U-Boot in the flash image (`fatload`, `bootm`); OpenIPC's
saves its environment to the flash on its first start, so give it a copy.

On Ifado and infinity6c the synthetic ROM also refuses, with an error, an IPL
that a chip is expected to refuse:

- its size (+8, 16 bits) must be inside the flash and hold the end mark;
- the half-word at +0xC must be the CRC-16/MODBUS of `0x10` up to the size;
- the last four bytes of the size must be `_LPI`.

There is no dump of either ROM. **All three rules are inferred**: every vendor
IPL seen of the two dies keeps them, three of Ifado and four of infinity6c.
What a chip has shown: an SSC375A camera refused a loader with `E:CDSPI HDR
ERR` before any of its code ran, and took it once three things had changed. It
got the end mark, `0x10`-`0x1F` free as the vendors' jump leaves them, and 29488
bytes, where it had been shorter than any vendor's. Which of them the ROM minded
is not known.
No refusal has been seen on an infinity6c. The content of
`0x10`-`0x1F` and the 12 zero bytes the vendors have before the mark are not
checked. The other dies' images are taken with `IPL_` alone.

The IPL brings up the PLLs and the MIU, sizes DRAM by the wrap of the 512 MiB
window, loads `IPL_CUST`, which unpacks U-Boot (XZ) into DRAM. The NVR's U-Boot
reads the romfs partition, takes `/boot/uImage` out of the squashfs and boots
it.

**Xiongmai console.** Xiongmai's U-Boot steers the kernel console by the
`xmuart` environment variable, passed in a custom ATAG: unset (or `1`) and the
kernel prints nothing on UART0; `xmuart=0` puts the console on UART0.
`qemu-boot/sstar-env.py` sets it in a copy of a dump:

```
qemu-boot/sstar-env.py nvr.bin xmuart=0
```

(the environment is at flash `0x40000`, 64 KiB, CRC32 + `name=value` pairs).
U-Boot takes a valid block instead of its built-in defaults, so when the
dump's block is blank the script starts from those defaults, unpacked from
the U-Boot image in the dump.
The U-Boot console is password protected.

## Memory map

| Address | Block | Model |
|---|---|---|
| `0x00000000` | mask ROM, 16 KiB; 32 KiB on infinity6 | synthetic ROM, or `-bios` |
| `0x14000000` | SPI NOR read window (XIU) | `sstar-fsp` |
| `0x16000000` | A7 private region: GIC-400 (distributor +0x1000, CPU interface +0x2000) | `a15mpcore_priv` |
| `0x1F000000` | RIU: banks of 128 16-bit registers on a 4-byte stride | `sstar-riu` under the models below |
| `0x1F001000` | ISP (bank `0x0008`): byte-wise SPI master | `sstar-fsp` |
| `0x1F002C00` / `0x1F002E00` | FSP sequencer / QSPI (banks `0x0016`, `0x0017`) | `sstar-fsp` |
| `0x1F006000` | watchdog + 3 PIU timers (bank `0x0030`) | `sstar-timer` |
| `0x1F006200` | EMAC internal PHY (banks `0x0031`-`0x0033`) | RIU storage, read through by `sstar-emac` |
| `0x1F200400` | BDMA, 4 channels (bank `0x1002`) | `sstar-bdma` |
| `0x1F201200` | main interrupt controller (bank `0x1009`) | `sstar-intc` |
| `0x1F204000` | smpctrl: CPU1 boot mailbox (bank `0x1020`) | machine |
| `0x1F220400`, `0x1F221000`, `0x1F221200`, `0x1F221400` | FUART, UART0 (console), UART1, UART2 | `sstar-uart` |
| `0x1F225000` | display top: timing, vsync (bank `0x1128`) | `mstar-disp` |
| `0x1F246800` | GOP 1, the plane the NVR's fbdev uses (banks `0x1234`/`0x1235`) | `mstar-disp` |
| `0x1F280A00` | MOP video plane (bank `0x1405`) | `mstar-disp` |
| `0x1F281200` | GE 2D engine (bank `0x1409`) | `mstar-ge` |
| `0x1F284800`, `0x1F285000`, `0x1F286400` | UHC0-2: EHCI hosts (banks `0x1424`, `0x1428`, `0x1432`) | `sstar-uhc` |
| `0x1F2A2000` | EMAC, RIU view (16-bit halves) | `sstar-emac` |
| `0x1F343C00` | EMAC, X32 view (32-bit) | `sstar-emac` |
| `0x1F345000` | SATA AHCI, one port | `sysbus-ahci` |
| `0x20000000` | DRAM, mirrored through the 512 MiB MIU0 window and the 512 MiB after it (the Xiongmai U-Boot writes its logo at `0x4DD00000`) | RAM |
| `0xA0000000` | IMI SRAM, 64 KiB | RAM |

A register `r` of RIU bank `b` is at `0x1F000000 + b * 0x200 + r * 4`; its
high byte is at `+1`. `sstar-riu` keeps every bank no model claims as storage
(firmware read-modify-writes clock gates, pad muxes and PLL words) and answers
the bits the boot chain waits on: MIU init done and BIST done (bank `0x1012`
regs `0x00`, `0x70`), the l3bridge flush done (`0x1022` reg `0x10`), the
chiptop bond strap, the UTMI calibration done (`0x1421`/`0x1425`/`0x1429` reg
`0x1E`), and the internal PHY's link and IDs. Writing `0x79` to PM_SLEEP reg
`0x2E` resets the machine (U-Boot's `reset_cpu`).

Debugging aids: `-d unimp` reports the first access to each unmodelled bank
and any register read 64k times in a row ("hot poll": firmware waiting on
hardware that is not there); `-global sstar-riu.trace=0x1234,0x1235` logs
every access to the listed banks.

## Interrupts

Peripheral lines are GIC SPIs of the same number as the vendor DTS gives
them; the main interrupt controller only masks them on the way. SPIs 32-95
are its level "IRQ" group (mask at reg `0x54`, polarity `0x58`), SPIs 96-127
its edge "FIQ" group (mask `0x44`, polarity `0x48`, write-1-to-clear status
`0x4C`). Lines come out masked.

| SPI | Device |
|---|---|
| 37 | FSP |
| 50 | SATA |
| 52, 82 | MOP vsync (`INT_IRQ_DISP0`: mi_disp, shared by fbdev), display top vsync |
| 53 | video decoder (VPU) |
| 57 | GE |
| 58 | EMAC |
| 63, 65, 87 | UHC2, UHC1, UHC0 |
| 66, 67, 71, 79 | UART0, UART1, UART2, FUART |
| 72, 73, 93, 94 | BDMA 0-3 |
| 96, 97, 98, 108 | timer 0, timer 1, watchdog, timer 2 |

The ARM generic timer runs at 6 MHz (the DTS `clock-frequency`); the PIU
timers count the 12 MHz crystal, timer 0 the 432 MHz MPLL divided by
`DIVIDE + 1` once the IPL switches it (clkgen `0x1F207004 = 0x30`, divide 35).
Reading a counter's low half latches its high half: U-Boot takes any step
back for a 32-bit wrap.

## Boards

The `msc313e` machine takes other infinity3 boards through its options. The
firmware expects the board's own sensor and RAM: with the wrong sensor an
app gives up (Anjoy's reboots, Raysharp's dies under its watchdog), and with
too little RAM the kernel's CMA pool wraps onto low memory and corrupts it.
A board's real values are in its dump: the sensor from `Sensor_id_table` in
the `libdrv_ms_cus_*.so` it ships, the RAM from the kernel's `Memory:` line.

| Board | Options | Result |
|---|---|---|
| Jabsco C3001, C301-M15 | `sensor=jxf22` (the default) | login, app runs |
| Anjoy YM200J, YM200J2 | `sensor=imx307` | YM200J: H.264 over RTSP; AE converges |
| Anjoy MC300E10 (its "SC32xx" name notwithstanding) | `sensor=sc2315e` | no reboot, AE converges |
| Raysharp MSC316D (RS-CH228M2NN) | `sensor=sc2310,rtc=ds1338 -m 128M` | video pipeline runs, AE converges |
| MSC316DC | `sensor=imx323 -m 128M` | video pipeline runs; picture saturates, AE does not settle |

`rtc=ds1338` puts a DS1307-family RTC at 0x68 (0xD0 in 8-bit) on the first
I2C bus, where the Raysharp app reads its time. The Anjoy `CRY` driver
(`/dev/cry`) reads "failed" on every board here and the firmware runs on.

## Devices

- **SPI NOR** (`sstar-fsp`). One generic 3-byte-address NOR behind the four
  faces of the controller. The FSP runs up to three commands, each its own
  chip select, from one write buffer into one read buffer; its "outside"
  write buffer takes page data from BDMA (U-Boot's `HAL_FSP_Write_BDMA`:
  WREN; PP addr + 256 bytes; RDSR).
- **BDMA** (`sstar-bdma`). MIU ↔ MIU/IMI, memory fill, SPI → memory (how the
  ROM loads the IPL), MIU → FSP.
- **EMAC** (`sstar-emac`). An AT91RM9200-style EMAC: TX by TAR/TCR, RX on a
  ring of 8-byte descriptors with the length including the FCS, MStar's "RX
  delay" interrupt (J104 bit 7 enables, J108 bit 15 pending) because the
  vendor kernel never enables RCOM. The RIU view splits each register in two
  16-bit words; U-Boot writes the low half first, so commands fire on the
  high half. DMA addresses are MIU bus addresses. The internal PHY answers at
  MDIO address 0 and through its RIU bank, with the link up at 100 Mbit/s full
  duplex.
- **USB** (`sstar-uhc`). Each UHC is QEMU's `fusbh200-ehci-usb` (the same
  register layout: PORTSC at `0x30`, the bus monitor `bmcs` at `0x40`) behind
  the RIU's 16-bit halves. The controllers take physical and MIU bus
  addresses alike. `usb-bus.0` is the vendor's `Sstar-ehci-1` (UHC0),
  `usb-bus.1` `Sstar-ehci-2`, `usb-bus.2` `Sstar-ehci-3`. `usb-tablet`,
  `usb-kbd` and `usb-storage` attach as USB 2.0 devices. Each 16-bit half
  (or byte) is written through at once, merged with the live rest of the
  register minus its write-1-to-clear bits: U-Boot's USB stack writes
  single halves, and finds a `usb-storage` stick on `usb-bus.1`.
- **SATA**. QEMU's `sysbus-ahci`, one port, `-drive if=ide,index=0`. The NVR
  formats a blank disk at boot (its own WFS filesystem, no partition
  table). The vendor driver passes MIU bus addresses, and runs the PRD high words through the
  same subtraction (`0` becomes `0xE0000000`), so the bus masters' address
  space repeats there.
- **Display** (`mstar-disp`). GOP 1 is composited over the MOP video windows
  and scanned out to a graphic console, sized from the GOP stretch window
  (1280×1024 on the NVR); RGB565, ARGB1555, ARGB4444, ARGB8888 and ABGR8888.
  The NVR's Sofia draws its GUI in ARGB1555 through the GE, with the GOP's
  transparent colour (reg `0x00` bit 11, key in regs `0x24`/`0x25`: black)
  keyed so the live view shows through. The MOP has 16 windows, `0x40`
  bytes apart from bank `0x1406`: NV12 address (regs 2-5, 16-byte units),
  the rectangle on screen (6-9), pitch (`0x0A`), source size (`0x0B`,
  `0x0C`) and source/destination ratios in 1/4096ths (`0x0D`, `0x0E`); the
  9-split puts each channel in a 426×340 cell.
- **Video decoder** (`sstar-vpu`). A Chips&Media WAVE511 at `0x1F344800`,
  modelled at its firmware's mailbox (no firmware runs; `chagall.bin` is
  loaded and ignored): boot, decoder instances, the bitstream ring,
  INIT_SEQ and DEC_PIC with their interrupts and result reports, decoded by
  libavcodec (H.264, HEVC). The SigmaStar driver differs from mainline
  Linux's `wave5` in where the completions and the queue status are read
  and in passing an output buffer with each DEC_PIC, which the firmware's
  scaler fills (NV12, at the size the display window wants) and the result
  hands back with the picture's VLC buffer; the file's header comment has
  the register-level detail, read off `mi_vdec.ko`. `qemu/setup.sh` builds
  the decoding in when pkg-config finds libavcodec and libavutil
  (`libavcodec-dev`); without them the device still runs the protocol, but
  finds no sequence in any stream. `-global sstar-vpu.trace=on` logs the
  mailbox and each decoded picture.
- **GE** (`mstar-ge`). Always idle with an empty command queue; executes
  bitblt, rectangle fill and line, and raises its job-done interrupt.

## Live view

The NVR shows an RTSP camera's stream once one is on its network.
`qemu-boot/fake-ipcam.py` is such a camera: ONVIF and RTSP on the host,
streaming a lossless synthetic H.264 test pattern (colour bars, a frame
counter, a moving box) that it encodes itself, with no encoder library.
`CAMERA=1` makes the run script start it and put it at `192.168.1.10`:

```bash
CAMERA=1 FLASH=nvr.bin HDD=disk.img bash qemu-boot/run-ssr621q.sh
```

Then, in the GUI, open the digital channel page (数字通道配置: the first
boot's setup wizard offers it after its device search, as 继续添加; the
dump's login is `ucxe` / `3hfrxa`) → `+` on channel 1 → protocol `RTSP`,
address `192.168.1.10`, port `554` → OK (the on-screen keyboard; the USB
keyboard does not reach these fields). The NVR logs in, plays both
streams, and the first cell of the live view shows the pattern. The
channel is kept in the flash, so later boots reconnect on their own.
Discovery (ONVIF WS-Discovery, Xiongmai's broadcast) needs multicast,
which SLIRP does not carry; the camera answers ONVIF too, for adding it
as an ONVIF device by address.

Sofia does not always start feeding a camera's stream to the decoder
after boot: `/proc/mi_modules/mi_vdec/mi_vdec0` then shows the channel
started but `SendCnt` 0, the cell keeps its "H.265+" placeholder, and
another boot is the cure.

## SSC375 (Ifado)

Source: the 16 MiB NOR of a Dahua IPC-HDW1433V-A-IL2 (kernel DTB model
`IFADO SSC032B-S01A`, Linux 4.9.84, U-Boot 2021.10, Dahua DHBoot 2.0),
read against the newer vendor FSP-QSPI driver in the Iford/Pcupid kernel
(linux-chenxing-vendor-slop, `drivers/sstar/fsp_qspi/hal/iford`), the
infinity2m SDK's AESDMA HAL, and the Maruko (SSC37X / infinity6c) SDK
`Maruko-ILS00_TINY_V1.4.0`, whose I2C and clock drivers are the same
generation. One Cortex-A7, the infinity memory map, and:

```
qemu-system-arm -M ssc375,flash-file=cam.bin -serial mon:stdio \
    -nic user,restrict=on
```

`sensor=` picks the image sensor on MIIC1 at `0x30` (the DTB's sensorif
`snr0_mipi_i2c = <1>`): `sc431hai`, the board's and the default (ID
`0xCD6B` in `0x3107`/`0x3108`, as its `sc431hai_mipi.ko` reads it), or
`none`. It is the generic `hisi-smartsens` model. OpenIPC's image has a
driver for `sc4336p` as well.

majestic runs on both Ifado machines
([OpenIPC/majestic#506](https://github.com/OpenIPC/majestic/issues/506)) under
`-icount shift=2,sleep=off`: H.265 and H.264 over RTSP, a sub-stream and
`/image.jpg`, 1920x1080 on `ssc373` and 2560x1440 on `ssc375`. The scene is
the ISP model's own (`-global sstar-iford-isp.light=N`, 8000 by default), not
`hisi-scene`. When the frame rate drops, look at the exposure first: majestic
lengthens the frame once 33 ms at its gain limit is too dark, and with the
SC2337P the default light is just below that (27 fps; 30 at 20000).

`uuid=` is the die's unique ID, which the kernel's `msys_read_uuid` reads
from OTP2 (bank `0x0022`, regs `0x7C`-`0x7F` at `0x1F0045F0`, low word
first). The Ifliegen SDK's Ifado header puts OTP2 at bank `0x101F`, but
the shipped kernel does not read it there. Unset, the ID reads as zero,
and sonia logs `sigmastar SSC378Q id is all zero!`. Dahua's analytics
licence (`/mnt/mtd/forever/License.dat`) is signed for the camera's own
ID, so it loads only when given that camera's value, e.g.
`-M ssc375,flash-file=cam.bin,uuid=0x0123456789ABCDEF`.

- **IPL.** It runs from IMI past 64 KiB (stack `0xA00155E0`), so IMI is
  the kernel's `IMI_SIZE`, 240 KiB, here. It picks the DRAM profile from the bond strap, `0x10`-`0x19`
  (QFN88 WB512M/ESMT512M/ETRON512M DDR2, NTC1G/WB1G/PM1G DDR3); `0x15`, WB1G
  DDR3, gives the board's 128 MiB. Its SMF stub sets bank `0x1121` reg
  `0x37` bit 2 and waits for reg `0x38` to read 3 (`smf-ack`).
- **NOR.** The boot chain rewrites the active NRI record at flash `0x8000`
  to match the JEDEC ID it reads (W25Q128 by default), with Quad Page
  Program (`0x32`) and the extended address register (`0xC5`/`0xC8`), and
  resets the flash (`0x66`/`0x99`) before reading its status. The FSP-QSPI
  has a software chip select (QSPI `0x0A`): the opcode and address go in one
  fire and the 256 data bytes from BDMA, through the outside buffer, in the
  next, the sequencer waiting for them (`sstar-fsp` `sw-cs`). U-Boot loads
  the NRI records only when the boot strap at PM clkgen `0x1F001C7C` [14:10]
  says SPI NOR (`0x7800` here).
- **DHBoot** checks the kernel and the device tree with SHA-256 and a
  2048-bit RSA public key through the engines at bank `0x1122`
  (`sstar-crypto`); the signatures verify, so the images are the board's.
- **Kernel.** cpufreq waits for the CPU PLL's LPF glide (bank `0x1032` reg
  `0x5D` bit 0; `0x1032BA` in the Maruko `cpu_dvfs()`), and the clock
  driver divides by the PLLs' LPF words while nothing has set them: the CPU
  PLL's current word (regs `0x60`/`0x61`) resets to `0x374BC6`, 1 GHz, and
  the IPU PLL (bank `0x1035`) to what the kernel's `hal_clk_ipupll_init`
  programs. The NVR's SATA, display, video decoder and GE are not there:
  Ifado's video encoder sits inside the VPU's window at `0x1F34D000`.
- **I2C.** `sstar-i2c` is the MIIC master at `0x1F223000`, `0x1F223200` and
  `0x1F222E00` (SPIs 68, 69, 92), from the Maruko `hal_iic_reg.h`: byte mode
  (START, data, read trigger, STOP, the write-1-to-clear flag at `0x04`)
  and the DMA mode the `dma-enable` nodes use (command bytes, then the
  buffer in DRAM, done flag `0x24`, count `0x2C`). Before each transfer the
  driver reads the SCL/SDA pads through GPIO (PADTOP bank `0x103E`, one
  register per pad, bit 0 the level); pads in their function mode read high
  (`gpio-bank`). The consoles are `dma-enable`: UART0/1 and the FUART move
  bytes through URDMA rings (`sstar-uart` `urdma`, SPIs 93, 94 and 80; on
  this die 93/94 are not BDMA's). The TX interrupt bits differ from
  infinity2m: enable/clear/status are bits 10/11/14 of URDMA `0x0D`.
- **Media.** See [Ifado media](#ifado-media).
- **Audio input.** `sstar-bach` (bank `0x1502`, SPI 74) is the BACH
  capture DMA, DMA 0 to the driver. `HalBachReadReg` bank index 0 is RIU
  bank `0x1502`, 1 is `0x1503`, 2 is `0x1504` and 3 is `0x1034`. `0x92`
  holds address [14:3], latch (bit 12), read trigger (a change of bit 13)
  and run (bit 15). `0x94` is address [29:15], `0x96` the size, `0x98`
  the bytes read, `0x9A` the threshold and `0x9E` the latched level, all
  in 8-byte units. The ring fills with a 1 kHz tone at the
  rate and channel count the driver programs; playback empties its ring at
  the same pace.
  `_AudDmaIrq` acts only on a flag (`0x90`) whose enable (`0x80`) is set:
  bit 5 (level at or above the threshold) with bit 11, or bit 1 (overrun)
  with bit 14. Any other condition leaves the interrupt unmasked, and it
  storms the CPU: an RCU stall at about 43 s in `sstar_urdma_task`.
- **Reset button.** The camera's reset key is `PAD_SAR_GPIO0` (gpio 81,
  `pdc` prints it in hex: `keyScanGpio : 51`). Its level is bit 8 of PM SAR
  register `0x12`, which reads high as an input (`sstar-adclp`, input
  `adc0`); read low, the button is held, and sonia does a factory
  reset and reboots.
- **Pads and their interrupts** (`sstar-gpio`, `/machine/gpio`). PADTOP bank
  `0x103E` has a register for each pad, GPIO 24 at `0x19` and GPIO 42 at
  `0x31`, so numbers above 23 are not register numbers. An input reads high
  unless `qom-set /machine/gpio gpioN off` pulls it low. The GPI controller,
  bank `0x103D` and SPI 88, has an edge interrupt for each register number:
  mask `0x00`, clear `0x0C`, falling `0x12`, status `0x30`. The card detects
  (GPIO 22, SPI 119; GPIO 6, SPI 116) and SAR_GPIO0-3 (SPI 120-123) have
  interrupts of their own as well. With a card in slot 0, `gpio22 on` takes
  it out: the SDK's driver reports it removed.
- **Status.** The rootfs mounts and Dahua's userspace starts (`CHIP=SSC375`);
  `sonia` finds the sensor, the 3A thread runs on the statistics events, and
  the network services come up: the RTSP server on 554 answers `OPTIONS`
  through a `hostfwd`. Frames flow VIF → ISP → scaler → encoder with no
  stalls for minutes: both streams in H.264 and then the H.265 the app
  switches to, and the JPEG snapshots. The encoded streams decode on the
  host (the `dump` files), and sonia takes them from the encoder
  (`MediaApp` stops reporting `bitrate:0` for streams 0 and 1), for its
  RTSP server on port 554; `MI_AI_Read` returns microphone frames. A
  300 s boot encodes about 7500 frames with no `MI ERR`. sonia takes
  JPEG snapshots only on demand, so the snapshot channel times out
  ("process data exceed timeout") after the first frames. Open: the
  on-device analytics, which fail their licence check (`invalidLicense`)
  and leave their YUV queue full. The CMDQ read pointer must equal the
  write pointer when caught up, the ring's end included, or
  `MHal_cmdq_CheckBufferAvailTimeout` sees a full ring. U-Boot starts
  the watchdog with 60 s, so a boot that stalls before Linux services
  it resets.

## SSC373 (Ifado)

Source: the 8 MiB NOR of a Tiandy TC-C320N v2 (OpenIPC/coupler#78; DTB
model `IFADO SSC032A-S01A`, IPL `dd5f78e` built `ifado_nor_h6`, U-Boot
2021.10, Linux 5.10.117 from SigmaStar's `rel_i6dc` SDK). The SSC375's die
with 64 MiB of DDR2 and SigmaStar's later kernel. The guest writes to its
flash file, so boot a copy of the dump:

```
cp dump.bin cam.bin
qemu-system-arm -M ssc373,flash-file=cam.bin -serial mon:stdio \
    -nic user,restrict=on,net=192.168.2.0/24,host=192.168.2.1,hostfwd=tcp:127.0.0.1:8554-192.168.2.2:554
```

- **Flash.** IPL at `0` (`0x9000`), CIS at `0x9000`, IPL_CUST at
  `0x11000`, U-Boot (an LZMA uImage) at `0x16000`, the environment at
  `0x30000` (CRC over 4 KiB, not the PNI's 64 KiB), the kernel uImage at
  `0x40000` with an xz cpio initramfs `0x1A0000` into it, jffs2 rootfs
  and config. The U-Boot appends `console=null` unless the environment
  has `debugmode=1`: the kernel is silent otherwise.
- **Bond.** `0x14`, measured: the boot log of a Tiandy C2500710V2.0 with 64 MiB
  prints `D-14` (openipc.org/cameras/boards/tiandy-c2500710v2-0), and the
  SSC373 on its photo has 22 pins a side, QFN88. This agrees with CHIPTOP
  `0x48` [5:4], the package (0 QFN68, 1 QFN88, 2 QFN128). The IPLs also know
  `0x00` and `0x04`, QFN68 with 64 MiB; no such chip has been seen. An
  SSC375A camera prints `0x18`, with 64 MiB of DDR2.
- **Network.** The 5.10 EMAC driver takes the internal PHY through
  phylib's Generic PHY, which reports the link down while BMCR's AN
  restart reads set: BMCR reset and AN restart self-clear on every die
  (`sstar-riu`). The application sets 192.168.2.2 statically. `ifconfig`
  adds up the MAC's statistics registers, which clear on read.
- **IVE** (`sstar-ive`, banks `0x1520`/`0x1521`, SPI 85): `sstar_mi.ko`'s
  `ive_hal_*` drive infinity3's registers. Without it the application's
  `MI_IVE` jobs time out every 5 s.
- **Media.** The SC2337P (`sensor=sc2337p`, the default) on MIIC1; the rest
  is [Ifado media](#ifado-media). Under
  `-icount shift=2,sleep=off` the application streams 1920x1080 and
  704x576 H.265 with its clock and channel name in the picture, and its AE
  and AWB settle within 80 frames.

Without `-icount` the guest's time runs on while a loaded host starves it:
the application resets its sensor when four reads of a stream time out. The
pipeline drops frames and goes on by itself, but a guest whose watchdog thread
gets no time for 10 s is reset, as a camera would be. Use `-icount` for
anything that has to come out the same twice.

### Ifado media

There is no source for the media drivers. The models follow the stock
`sstar_mi.ko` of an SSC373 and an SSC375 camera: what it polls, waits for
and writes. Everything here is checked against that code in the emulator
only; where the silicon's arithmetic cannot be read from a driver it is
marked as assumed.

- **Camera path** (`sstar-ifado-isp`). One frame clock, the sensor's own
  (HTS x VTS / pixel clock), drives VIF (`0x1308`), the ISP (`0x1302`-`0x1304`)
  and the scaler (`0x1213`, `0x1215`, `0x1218`, port 2 at `0x123A`/`0x123B`).
  - CSI MACs, banks `0x153B` and `0x153E`: received lines and pixels at
    `0x7E`/`0x7F`, and two interrupt groups on SPI 65, errors (mask `0x03`,
    force, clear, status `0x0C`) and reports (`0x06`, `0x0E`). A frame raises
    report 6, virtual channel 0 done. They are masked after reset [assumed:
    the stock module never masks them and does not count any], so
    `echo 0 0 > /proc/mi_modules/mi_sensor/debug_hal/csi_rpt_mask` is what
    shows them, in `csi_ints` next to it.
  - VIF `0x08`-`0x0A`: bit 0 masks a channel, bit 15 is the mask in force,
    taken over at a frame boundary. The stop path polls it.
  - ISP `0x0E`: bit 0 masks the input, bit 8 is the value in force, taken
    over at vsync, or at once while `0x0C` bit 13 is set. The driver opens
    the mask, has the CMDQ wait for the idle event (bank `0x1304` `0x70` bit 6,
    raised at the end of a frame), and closes it again.
  - Three scaler ports write NV12 or YUYV, port 2 RGB565 and ARGB8888 too:
    whole frames, or the line ring the encoders read in realtime.
  - Bank `0x1219` crops the stream for ports 0 and 1 (enable, input width and
    height, x, width, y, height): port 0's at reg `0x00`, port 1's at `0x10`.
    With `0x1218` `0x03` bit 15 clear port 1's scaler, cropped at `0x08`,
    shrinks the stream for port 2 first.
  - Port 2 is the DIP (`sstar-i6e-divp`, banks `0x123A`-`0x123C`), the
    infinity6e's scaler: with bit 15 of `0x123A` `0x7C` clear it reads its
    picture from memory (SPI 95, CMDQ line 7) with crop, mirror, flip and
    format conversion. That is the driver's scaler device 1. A mirror turns
    the chroma pairs as well: inferred from the driver, which swaps U and V
    back when it sets one.
  - `MI_ISP` port 1 is the ISP's own DMA: bank `0x134E`, an engine of `0x20`
    registers a plane; `0x134F` reg `0x02` the format (bit 0 swaps U and V,
    1 Y and chroma, 3 4:2:0, 5 two planes 4:2:2, 7 packed); a window at
    `0x133E` `0x50`. Its done is event bit 15 of `0x1302` `0x5D`.
  - VIF's write DMA, bank `0x1358`, is one engine of `0x20` registers a
    channel. Reg `0x01` [5:4] of 1 makes its buffers a queue of five, which
    VIF ports use; at 0 the last address pushed (reg `0x00` bit 4) serves
    every frame, as the raw picture of the tuning server has it. Finished
    frames wait in a FIFO at `0x1A`-`0x1F` (address, time in ticks of 12 MHz /
    256, id and flags) until reg `0x0C` bit 7 drops them; reg `0x0C` [13:8]
    picks what `0x0E` shows. The sample is in bank `0x1350`, `0x00` and `0x02`:
    0 / 1 / 2 / 3 = 8 / 10 / 16 / 12 bits, 4 more counts the width in fours.
    12 bits sit at the top of 16; narrower samples are packed from the lowest
    bit up, which nothing but this model's own reader confirms.
  - Its interrupts are bank `0x130C`, SPI 84: eight groups of mask, force,
    clear and final, raw status at `0x20`; group 0 is a frame's end, 1 the
    line count, 5 a frame's start, a bit per channel. Assumed: a frame
    start is reported without a buffer, the other two only with one.
  - The ISP takes its picture from memory while `0x1302` `0x10` bit 1 is set:
    the read DMA at bank `0x1368`, laid out like the writer, starts on reg
    `0x00` bit 8, its sample size in `0x1364` `0x00`. Then the sensor's clock no
    longer starts the ISP. One pixel a clock of 288 MHz is assumed.
  - Bank `0x130D` loads the ISP's tables (gamma, ALSC, WDR) from DRAM, and
    the command list waits for its end, event bit 15 of `0x1303` `0x60`.
    The tables are kept and read back, but do not change the picture.
- **Statistics** (`sstar-iford-isp`). AE has a fixed 32 x 32 grid (its count
  registers read 0) and a histogram grid of its own, 96 x 90; AWB as on Iford.
- **CMDQ** (`sstar-cmdq`). A wait names lines of the trigger bus; the mux at
  `0x60` picks what each is (scaler, ISP groups, JPEG, codec). infinity6c has
  a mux for every four engines, in the first of them, with inputs of its own
  (`mux-i6c`); the JPEG encoder's, two of the ISP's and the scaler's are
  followed there. The ring's end
  register is its last 16 bytes, on Iford and infinity6c too: taken as the
  byte after, the model lost two commands at every wrap.
  - A line that rises lets the queue run before any other timer, an overdue
    one included. After a pause of the host a frame's end and the next vsync
    are both overdue, and the driver's list has to mask the ISP's input
    between them. When the vsync came first, the ISP took a frame too many,
    its idle ended the next frame's wait, and the pipeline stood still for good.
  - **Not modelled**: the driver's 1 s limit for a wait (status bit 8) and the
    interrupts of a write (bits 4 to 7). The driver recovers from a wait that
    never ends by the first, so here the guest hangs: VIF stopped before the
    rest, or `isp_reset` written while streaming.
- **Interrupts nothing raises.** The PWM groups' hold and round (SPI 47; the
  PWM banks are storage), MIU protection (81), the RIU timeouts (104, 118),
  EMAC ESD (117) and the USB device controller (64), which is not modelled.
- **Encoder** (`sstar-venc`, bank `0x1A68` up, SPI 53) answers the RISC-V
  firmware's mailbox: boot, jobs, the status block, output buffers. Program
  register `0x8C` is 0 for an IDR and `0x55555555` otherwise; `0x88`
  [15:14] is a counter, not the picture type. The main stream's job has a
  second output, scaled down (`0xB044`-`0xB098`), from which the SSC373
  camera encodes its sub stream. `0x0300` [6:5] of 2 asks for that output
  alone, when the driver has no room for the stream: the frame is not coded
  and is no reference. Streams are real when QEMU is built with
  libavcodec and its libx264 / libx265, else an access unit delimiter.
  `-global sstar-venc.dump=PREFIX` keeps them as `PREFIX-ctxN.h264` / `.h265`.
- **JPEG** (`sstar-jpe`, bank `0x1237`, SPI 61). The driver writes the JFIF
  header to DRAM; the model takes tables and size from it and codes the
  scan, or from the registers when no header is to be copied. The fire bit
  is a pulse.
- **OSD** (`sstar-gop`): four windows of ARGB1555 / 4444 / 8888, RGB565, I8,
  I4 or I2 with palette, constant alpha and colour key, for the scaler
  (`0x1231`/`0x1232`, the port in the mux at `0x121A` `0x6C`) and the encoder
  (`0x1683`/`0x1684`); cover windows for each port (`0x122D`, `0x123D`) and for the
  encoder (`0x1687`). The encoder's are programmed by a command list its
  RISC-V core runs before the frame: program register `0xD4` << 4 points at
  the frame's parameters, whose words at `0x106` and `0x10A` are the list's
  start and end >> 4. Assumed: the RGB matrix (BT.601) and rounding.
- **IPU** (`sstar-ifado-ipu`): a job runs the network's graph
  ([Networks on Ifado's IPU](#networks-on-ifados-ipu)). The commands
  themselves are not decoded.
- **Crypto** (`sstar-crypto`): AES ECB / CBC / CTR through the DMA at
  `0x1122` `0x50`, SHA-1 / 256 with continuation (state in, length so far),
  RSA and the random generator (`0x02`, ready in `0x03`).
- **SAR** (`sstar-adclp`, bank `0x0014`, SPI 75): the channels are properties
  of `/machine/adc` (`adc0` up, 10 bits); a pad nobody drives reads full
  scale, a released button.
- **MSPI** (`sstar-mspi`, `0x1F222000` / `0x1F222200`, SPI 70 / 71): FIFO and
  BDMA transfers on an SSI bus.

- **IVE** (`sstar-ive`, SPI 85). The driver hands nine operations to the
  engine (threshold, its two 16-bit forms, AND, OR, XOR, add, subtract, SAD)
  and leaves the others to the CPU.

Not modelled: YUV pictures and lossy frame compression at the ISP's input,
HDR's second exposure, interlaced fields.

[`tools/sstar-media/run.py`](../tools/sstar-media/run.py) loads media
modules, stock or rebuilt, in a small guest and runs a script on them:

```
SSTAR_MEDIA_CONF=conf.json tools/sstar-media/run.py --preset NAME \
    --out DIR --add ./prog --sh './prog'
```

A scenario passes when every module loaded, the script returned 0 and the
log has no oops. `files/` has what the guest handed out with `host put`,
`qemu.log` what the models refused. The configuration names the QEMU binary,
the modules and libraries, and stays outside the repository.

## SSC359G (Mercury6)

Source: the 16 MiB NOR of an Anjoy MC-D80, a dual-sensor 180° camera
(DTB `SSC016A`, IPL `a0090c8`, U-Boot 2015.01, Linux 4.9.227 from the
Maruko/Mercury6 SDK). Two GC5623 sensors (2304x1944, I2C1 and I2C2, 7-bit
`0x31`) feed one MIPI group; the LDC stitches them into a 4352x1952
panorama that the scaler crops to 4096x1944 for the main H.265 stream and
scales to 1024x480 and 800x480. The dump is an owner's and is not in CI.
The guest writes to its flash file, so boot a copy:

```
cp dump.bin cam.bin
qemu-system-arm -M ssc359g,flash-file=cam.bin -icount shift=0,sleep=off \
    -serial mon:stdio \
    -nic user,net=192.168.1.0/24,host=192.168.1.1,hostfwd=tcp:127.0.0.1:8554-192.168.1.13:554
```

`-icount` is needed: without it the VIF clock is real time, the two
sensors' pictures cannot be drawn at 30 fps on a host CPU, and the
driver's sensor monitor reports "Sensor is abnormal" and restarts the
pipeline. With `sleep=off` idle guest time costs no wall time; the
pipeline runs at 29.9 fps of guest time and about 8 fps of wall time on a
recent x86 core (`sleep=on`: about 6).

- **CPU and interrupts.** Two Cortex-A53 in AArch32 (`max` with MIDR
  `0x410FD034`: the kernel's `__v7_setup` leaves cores outside its table
  Secure), GICv3 without security extensions. MS_IRQ runs to SPI 127
  over two banks: `0x1009` for 0-63 and `0x1015` for 64-95, the same
  registers (`sstar-intc` `bank2-lines`); MS_FIQ from SPI 128.
- **Memory.** 1 GiB (`mmap.ini`); the stock `LX_MEM` gives Linux 512 MiB
  and MI_SYS logs the mismatch, which is the vendor's. Mercury6's MMU
  pages are 512 KiB, so region 3 is at MIU `0x60000000`; the LPAE kernel
  also reaches the MIU at CPU `0x1_0000_0000` + MIU, which `mi_ldc`'s
  table buffer uses.
- **Peripherals.** Plain 8250 UARTs (SPI 66, 67, 79, 114), I2C at
  `0x1F223000`/`200`/`400`, SDIO bank `0x1413` and FCIE bank `0x1410`,
  EMAC0 as infinity6c's and an EMAC1 without a PHY. The FSP writes its
  outside length as is (no infinity6c `+1`). The reset button is
  `PAD_PM_GPIO2` in the PM pad bank `0x003F`; it reads released (high),
  or the application factory-resets and reboots after 3 s.
- **VIF.** `DrvVif_ITU_TDM_ISR` (SPI 89): channel groups in banks
  `0x1304`-`0x1307`, four bits a channel, mask `0x60`, clear `0x6A`,
  status `0x70`. Bit 0 is the frame start and bit 1 VREF falling, the end
  of the active lines (`sstar-vif` `end-events`): mhal completes a ring
  buffer at the start and queues the next at the end, and `mi_vif` keeps
  only two buffers in flight, so raising both together dropped every
  other frame. Each ring entry carries a second address that programs
  sensor 2's DMA: VIF dev 8 has no buffers of its own, and its row in
  `/proc/mi_modules/mi_vif/mi_vif0` reads 0 fps by design. Fences: set /
  get at `0x18`/`0x19`, `0x1A`/`0x1B`, `0x38`/`0x39`, `0x3A`/`0x3B` in
  banks `0x1308` and `0x130B`; a buffer is done once the next is queued.
- **ISP.** The sensor-frame-done bits are ISP top status groups 5 and 6
  (bits 1, 4, 7, 10 a pipe), where mhal applies shutter and gain from its
  work queue; without them the queue fills ("Add ShutterGain WQ fail").
  `sstar-iford-isp` draws both sensors (`views`) every VIF frame, each
  through the lens the LDC's calibration describes (below).
- **LDC** (`sstar-m6-ldc`, banks `0x12F0`/`0x12F1`, SPI 107): a frame is
  12 blocks, each a CMDQ kick of `0x12F1:01` bit 0, done at `0x12F1:38`
  bit 10. Input block at `0x12F1:0C`-`0F`, view (32-byte units) at
  `05`/`06`, pitch `0B`; output size at `0x12F0:0F`/`10`, Y and UV
  (8-byte units) at `24`-`27`, pitches `4C`/`4D`; `0x12F1:54` counts
  frames. The warp map (`HAL_LDC_SetBlockAttrEx`): a POS table at
  `0x12F1:10`/`11` (160 bytes: 48 output-grid columns, every 16 px, then
  32 rows: 0, 48, then every 64) and a DELTA table at `03`/`04` (the POS
  table + `0xA0`): 16-byte records of four signed (dy, dx) pairs in 1/16
  pixel, record k of row pair g holding grid points (2k+1, 2g+1),
  (2k, 2g+1), (2k+1, 2g), (2k, 2g), 21 records a row pair. Output pixel
  (u, v) of a block reads its sensor at (ix + u + dx/16, iy + v + dy/16),
  the deltas interpolated bilinearly. Sensor B's view is sensor A's +
  2304x1944; its last block wraps to B's left edge and lands in the
  columns the scaler crops. From the first whole frame the model inverts
  the maps into each sensor's lens, so the sensors see fisheye pictures
  and the stitched panorama comes out straight.
- **Scaler.** `sstar-m6-scl`: the write DMAs of banks `0x1223`-`0x1225`
  (reg 1 bit 0 kicks, size `04`/`05`, Y `08`/`09`, UV `10`/`11`, stride
  `30`) from the input in bank `0x1212` and the crop in banks
  `0x1217`-`0x1219` (below). The
  CMDQ's idle is bit 11 alone, as on infinity6: with bit 12 also taken
  as idle, `mi_scl` waited 1.1 s per frame.
- **Scaler, ISP realtime path** (SCL device 0: write DMAs 0-2 in banks
  `0x1220`-`0x1222`). `sstar-i6e-scl` with `m6`, mapped on the scaler top,
  bank `0x1210`. A port's reg 1 bit 15 enables it and bit 0 asks for one
  frame (the hardware clears it, as an SSC359G reads `0x800e` while
  streaming). At each ISP frame an asked-for port gets the ISP's picture
  as NV12 at its size and stride, or with reg 3 bit 15 as 4 bytes a pixel:
  bits 9:8, 11:10 and 13:12 are the bytes of G, B and R, the stride is in
  pixels, and the second address is the first plus 16 bytes. A stock
  MC-H12S takes its detector's 800x480 ARGB8888 so, from port 2 (`0xA100`).
  Then its bit is set in the RT done
  register (bank `0x121B` reg `0x58`, active ports in `0x59`), the RT
  interrupt group (SPI 52; mask regs `0x40`-`0x42`, flags `0x46`-`0x48`,
  clear `0x49`-`0x4B`, a pulse) takes vsync `0x1` and done `0x200`, and
  the CMDQ event group (mask `0x20`, force `0x21`, flag `0x22`, clear
  `0x23`) takes WDMA0 done `0x100`, cleared again at the next frame. With
  no CMDQ (on the camera `mi_isp` and `mi_scl` run without one)
  `HalUtilityAddWaitCmd` polls that flag before each task: without it
  every task waited out its 2 s timeout.
- **ISP frame done.** `HalIspCheckIrqMapTable` takes group 0 bit 10
  (WDMA420 done) as `FRAMEDONE`, unless bit 12 (ISPIF vsync) is set in the
  same read. `sstar-isp` `end-events0` raises bit 10 half a frame after
  the frame's start events, so `mi_isp` counts its frames, its realtime
  tasks complete, and stopping the pipeline no longer waits for ever in
  `MI_SYS_IMPL_FlushInputPortTasks`.
- **CMDQ.** Eight engines, banks `0x1120` and `0x1123`-`0x1129`
  (`mhal` `gHalRegCmdCtlBase`); engines 4-7 interrupt on SPI 119
  (`INT_IRQ_CMDQ_1`, `sstar-cmdq` `irq-split`). `mhal.ko`'s
  `gstCmd0TrigEvt` names the events: `0x0001` ISP_TRIG, `0x0002` ISP_VSYNC,
  `0x0020` JPE_TRIG, `0x0400` / `0x0800` / `0x1000` / `0x2000` WDMA 0 to 3
  done. `wait-events` has the two the model stops at, the others are run
  past. WDMA_0_DONE is the realtime scaler's: `mi_scl` queues several frames'
  jobs at once, each with its buffers, and each waits there for its frame.
  A wait for the JPE's event stops the engine until the JPE's frame
  done (`sstar-i3-jpe` `cmdq-event`); a write of event bits to the
  engine's reg `0x54` drops those already raised. The JPEG driver queues
  that wait before the writes that end its job, so the engine reads busy
  (no idle bit) while it waits.
- **JPEG encoder.** `sstar-i3-jpe` at bank `0x1262` (`0x1F2C4000`, SPI
  61), driven through CMDQ engine 4: the picture's result is the dump
  record at `0x52`/`0x53`, written at frame done.
- **Encoder.** The Wave5 as `venc3` (`mhal` `codec3_*`): direct
  `ENC_PIC` commands, done instances posted as slots (byte n the
  instance, bit 24+n valid) in `0x1E4`/`0x1E8`/`0x1F0`/`0x1FC`, header or
  picture from `0x164` bit 1. BUSY clears once a command is taken; a
  picture completes at about 300 Mpixel/s (26 ms for 4096x1944), coded
  with the full residual on a worker thread meanwhile. With `trace` the
  model logs every non-zero register `0x000`-`0x1FC` at `INIT_VPU`, which
  is how the stock driver's buffer layout was compared with ours.
- **Open.** The audio path is not checked. The chip ID `0xF4` is what a
  stock SSC359G reads too.

### A stock SSC359G camera

`ssc359g` also runs the whole SPI NAND of an Anjoy MC-H12S (IMX577, 512 MB),
unmodified, to its web page and both H.265 streams, 4000x3000 and 720x480:

```
qemu-system-arm -M ssc359g,flash-file=cam.nand,sensor=imx577,uuid=0x0123456789AB \
    -m 512M -icount shift=2,sleep=off -nographic \
    -nic user,restrict=on,net=10.0.0.0/24,hostfwd=tcp:127.0.0.1:8554-10.0.0.9:554
```

A dump read without the spares becomes `cam.nand` with
`tools/sstar-nand-image.py --dump`. It must start at the chip's first byte: the
stock kernel's `mtd0` starts at `0x140000`, and the ROM's flash info is before
it. U-Boot reads that part (`nand read.e`). As on the SSC339G, `-icount` is
needed and `uuid=` (bank `0x101F` regs `0x7C`-`0x7F` here) must be the camera's
own for its serial number and login. What this camera needs beyond the MC-D80:

- **The IPL found through the PNI.** The SNI's two IPL blocks are 0. The page
  after it, the PNI, has the partitions: a count at `0x0C`, then 8-byte
  records from `0x10`, first block, blocks a copy, type (3 the IPL), backups.
  Here block 10.
- **The scaler's second interrupt.** Bank `0x1210` has four groups of masks
  (`0x40`-`0x42`) and flags (`0x46`-`0x48`), `0x10` registers apart, over one
  set of flags with one clear (`0x49`-`0x4B`). Group 0 is the realtime device,
  SPI 52, done `0x0200`; group 2 the memory-fed one, SPI 91, done `0x0800`.
  The CMDQ events have the same groups 4 registers apart from `0x20`, done
  `0x0100` and `0x0400`. The model raises the second done 500 us after the
  kick [assumed].
- **The scaler's input crop**, banks `0x1217`-`0x1219` for the memory-fed
  device's outputs: reg `0x10` bit 0 on, `0x11`/`0x12` source size, `0x13` x,
  `0x14` width, `0x15` y, `0x16` height (`HalSclHwSetSizeConfig`). Bank
  `0x1292`, taken for it before, is an overlay layer's window. The MC-D80
  image was not at hand to run again with this.
- **MoveDMA** (`sstar-movedma`, bank `0x100B`, SPI 92), a copy of lines at two
  pitches. `mi_rgn` draws its overlays with it and holds its lock until the
  interrupt, so without it the application stops at the first one.
- **Scatter-gather transmit.** The EMAC's driver pushes a frame's parts into a
  512-entry FIFO (RIU view `0x2C4`/`0x2C8` address, `0x2CC` length, bit 11 the
  last part, bit 12 rising the push; `0x2E4` bit 4 on). `TAR` then holds only
  a tag.
- **The CMDQ ring's last 16 bytes.** The end pointer is `start + size - 16`,
  and every driver here but infinity6's fills those two commands as well.
  Wrapping at the end pointer lost one now and then; when it was a fence,
  `mi_sys` said "CMDQ is idle while u16LastKickOffFence is not written out".
- **The IVE** (`0x1F232000`, SPI 77) and **the IPU's mailbox**, whose stop
  registers are at `0x611020`/`0x611120`.
  [Detection](#networks-on-the-ipu-infinity6e) runs at night only, as the
  camera ships.

The VIF and ISP run at 30 frames/s, as on the other SigmaStar machines; the
camera runs this sensor at 25.

## MSC313E (infinity3)

Sources: the vendor I3 SDK `MSC3XX_SDK_V_1711291828-I3` (U-Boot 2015.01,
Linux 3.18.30, whose `infinity3.dtsi` and `drivers/mstar` give the map,
and its prebuilt `image_QFN64M-MSC313E` flash image), the MSC313E
datasheet, linux-chenxing.org's infinity3 and boot ROM pages, and an
8 MiB W25Q64 dump of a retail MSC313E camera (JX-F22 sensor, U-Boot
2015.01-svn129, a Linux 3.18.30 built two months after the SDK's).

```
qemu-system-arm -M msc313e,flash-file=cam.bin -serial mon:stdio \
    -nic user,restrict=on,net=192.168.1.0/24,host=192.168.1.1,hostfwd=tcp::8554-192.168.1.32:554
```

The SPI NOR's JEDEC ID follows the image's size (W25Q128's maker and
type with the capacity byte of the file: an 8 MiB dump is a W25Q64,
`0xEF4017`); `flash-jedec=` overrides it.

The infinity3 keeps the infinity map: the same GIC SPI numbers
(`drivers/mstar/include/infinity3/irqs.h`: UART0 66, EMAC 58, FSP 37,
timers 96/97/108, watchdog 98), UARTs, FSP, BDMA, EMAC and timers, so
those models serve it unchanged. What differs:

- **Boot.** The mask ROM looks for the IPL at NOR `0x4000`, not 0
  (`ipl_offset`); the first 16 KiB are blank on both images. The IPL
  sizes DRAM by the wrap (`64MB`) and does not read the bond strap. The
  MXP partition table follows it (`0x20000` in the SDK image, `0x3000` in
  the camera's), and `IPL_CUST` finds U-Boot through it.
- **SD host reset.** `Hal_SDMMC_Reset` and the IPL ("[HSD] IP Reset
  Switch", its table at IPL `0x7670`) clear reg `0x3F` bit 0 of the FCIE
  banks `0x1410` and `0x1402` and wait for bits [3:1] (the MIU, MIE and MCU
  reset states) to read `0b111`, then set it and wait for them to clear
  (`sstar-riu` `infinity3`; `sstar-fcie` for `0x1410`). Unanswered, each
  step times out after about 1.2 s with "Low Fail" / "High Fail" and the
  boot goes on.
- **SD card** (`sstar-fcie`, banks `0x1410`-`0x1411` at `0x1F282000`, SPI
  51): SDIO0, the FCIE5 on its SDIO port that the vendor U-Boot and kernel
  use for the slot (`drivers/mstar/sdmmc`, `hal_sdmmc_v5.c`). A job runs on
  the `SD_CTL` write with `JOB_START`: the command from the CMD FIFO (reg
  `0x20`, `0x40 | index` then the argument MSB first) to the card, its
  response back into the FIFO (the index or `0x3F` first), `CMD_END`, or
  `CMD_NORSP` with no answer; the data by DMA between the card and DDR
  (`DMA_ADDR`, MIU addresses) or, with `DEST_R2N`, 64 bytes at a time
  through the CIFD (bank `0x1411`); `DATA_END`. DAT0-3 read high: the card
  is never busy. ADMA is Iford's; this driver does not use it. The card is
  `-drive if=sd,format=raw,file=sd.img`; PM_SD_CDZ (PM GPIO `0x47` bit 2, active
  low) reads "card in" then, else the drivers report no card at once.
  The vendor U-Boot's `mmc info`, `fatls`, `fatload` and `mmc write`/`read`
  work against it (its FAT wants a partition table: an MBR with one FAT
  partition).
- **RTC** (`sstar-rtc`, bank `0x0012` at `0x1F002400`, SPI 76): the
  infinity PM RTC of `drivers/mstar/rtc/ms_rtc.c`, a seconds counter with
  load and latch requests the hardware clears (the driver spins on them
  with no timeout: the boot hung there) and a match alarm. It starts at
  the host's time. infinity2m and later have the RTCPWC instead.
- **RTCPWC on infinity2m** (`sstar-rtcpwc` with `iso-fsm`, bank `0x0034` at
  `0x1F006800`): the flags and data of Iford's RTCPWC behind another
  handshake, from `drivers/sstar/rtc/ms_rtcpwc.c`. The driver steps reg 3
  through 000, 001, 011, 111, 101, 001, 000; reg 8 bit 3 acks each step and
  reads as the state's parity, and the command crosses as the sequence ends.
  The driver retries that sequence forever under a spinlock, so a wrong ack
  hangs the kernel rather than warning. SW0 starts at the driver's magic
  `0xBABE` and the base at the machine's RTC time, as on a board that kept
  its battery. Its alarm and power off are not modelled: this driver has
  the alarm compiled out and takes no interrupt, and what reg `0x0F` and
  the registers at `0x30` do on this die is not known.
- **Scaler gamma SRAMs** (`sstar-vip-gamma`, `sstar-rgb-gamma`). The SCL
  driver loads the VIP's YUV gamma curves through an indirect port at
  bank `0x1226` regs `0x40`-`0x4F` and the RGB ones through two ports at
  bank `0x1211` regs `0x7A`-`0x7F` (`Hal_VIP_SRAMDumpGammaYUV` /
  `...GammaRGB` in `scl/infinity3/src/mxlib/hal/vip/halvip.c`). Outside
  CMDQ mode it reads each entry back, and on a mismatch waits up to 2 s
  for a scaler frame end, ten times per entry. The camera's kernel loads
  them that way at probe: without the SRAMs its boot sits in the SCL
  probe for hours. The SDK kernel's boot gets past the probe without them.
- **Image sensor** (`sensor=jxf22`, the default, or `none`): a JX-F22 at
  `0x40` on MIIC1 (`0x1F223200`, SPI 69; MIIC0 at `0x1F223000`, SPI 68 is
  the other bus; the MIIC is Ifado's `sstar-i2c`). The camera's
  `libdrv_ms_cus_JXF22.so` checks `Sensor_id_table`, `0x0A` = `0x0F` and
  `0x0B` = `0x22` (`hisi-jxf22`, the SOI model of `hisi-f37.c`). The ISP
  reads its exposure from the registers that driver writes: rows in
  `0x02`/`0x01` (29.63 us each, at most the frame length `0x23`/`0x22`
  less 4), gain in `0x00` (2^[6:4] x (1 + [3:0]/16), 1x-15.5x), the
  window in `0x24`-`0x26` (1920x1080).
- **ISP and CSI** (`sstar-i3-isp`, `/machine/isp`: ISP0 top bank
  `0x1302`, SPI 57; the menuload bank `0x1306`; the CSI MAC bank `0x1204`,
  SPI 65), from `drivers/mstar/isp/infinity3` and its `infinity3e_reg_isp*`
  field maps. Three interrupt groups (1: `0x28` mask, `0x29` force,
  `0x2A` clear, `0x2B` final, `0x2C` raw; 2: packed in `0x2D`-`0x2F`; 3:
  `0x4A`-`0x4E`), mask 1 = masked. While group 1's vsync is unmasked,
  each frame raises ISPIF_VSYNC (group 1 bit 14). It is as long as the
  sensor's registers make it, with the rows outside its window, less 40, as
  the gap between frames (SC5235: 6.1 ms at 18 fps, SC4236: 3.7 ms at 25, as
  the driver measures on cameras), or 30 a second
  with a tenth for the gap where the sensor's clock is not known. The gap is
  the time the scaler driver has to re-arm a single-frame DMA: too late, and
  the main stream misses a frame. At 60 %
  it makes the picture and the statistics and raises AE/AWB done and the
  AE block row; at 90 % the frame end (group 3 bits 4, 5 and 8), the
  frame-done count in `0x7A` [14:8] (which the scaler driver reads too)
  and the CSI's VC0 report bit. It drives the scaler's frame start and
  end.

  The picture is made from the sensor's. The sensor sees a fixed scene
  (the test pattern of the other targets, the OpenIPC logo and its sliding
  dot in an 80 % white on a navy gradient, as linear reflectances) under
  tungsten light (its R and B 0.82 and 0.40 of G), and
  puts out 10-bit Bayer, black at 64, from its exposure rows and gain.
  The ISP runs the stages the camera application turns on (found by
  tracing its register writes): OBC (ISP1 `0x67`-`0x6D`), the AE digital
  gain (`0x6E`/`0x6F`), the white-balance gains (WBG1, ISP6 bank `0x1308`
  `0x48`-`0x4F`, which the 3A drives; WBG0 is off), the 12-to-10 Bayer
  gamma and the 10-to-10 RGB gamma from the tables the menuload copies
  from DRAM (SRAMs 3-5 and 10-12; `0x07` bit 0 queues a table, bit 1
  starts, `0x00` bit 11 is done), a 2x2 demosaic (one RGB pixel a quad:
  960x540 out of 1920x1080), and the RGB-to-YCbCr matrix in ISP0
  `0x3C`-`0x45`, into which the 3A folds its colour correction. LSC,
  defect and noise filters, false colour and the HSV tables are passed
  through (off, or nothing to do on a noise-free scene). The statistics
  come from the data after OBC, before white balance: per block the mean
  R, G, B (and Y for AE) as 8 bits, in the block grid and at the DMA
  bases userspace sets in ISP3 (bank `0x1305`): 128x80 AE blocks of 4
  bytes and 128x90 AWB blocks of 3, and two luma histograms (ISP3
  `0x60`-`0x74`: each window counts its blocks by Y / 2 into 128 16-bit
  bins, at the histogram base + 240 and + 496). The histograms are not
  optional: libCamAlgo's AE scans window 0's bins down for the top
  non-empty one with an 8-bit index that wraps, so with all of them
  empty `ISP_workqueue` spins there at 100 % CPU for good and the
  pipeline never starts (an OpenIPC image's majestic did; the camera
  dump's application streamed without them). The vendor AE and AWB
  converge on them: on the camera dump the exposure settles at 1686 rows (gain
  1.125x), the white logo at full scale over the dark navy, and
  the WB gains at R 1.21, B 2.53, which make the white neutral (1/0.82,
  1/0.40). `qom-set /machine/isp light|light-r|light-b`
  changes the light while running (level in 1/1000 LSB a row; R and B
  per mille of G): less light brings more exposure and gain, daylight
  (530, 680) moves the gains to R 2.00, B 1.48.
  `pixels=off` (`-global sstar-i3-isp.pixels=off`) skips the picture,
  `trace=on` logs the register writes and a line a frame (exposure,
  gains, mean Y/Cb/Cr). Without a sensor, or with the ISP off, the
  statistics read mid grey and there is no picture. A quad row equal to
  the one above is copied, not recomputed: 1080p costs ~0.75 ms a frame
  on the scene (10.6 ms worked out in full).
- **CMDQ** (`sstar-cmdq` `infinity3`, bank `0x1120`, SPI 49). The scaler
  driver queues its register changes while streaming (a size change:
  the camera application rescales the main picture to 1280x720 for the
  encoder) and starts the engine at the next frame end (`0x03` bit 1);
  done is status `0x44` bit 2, on which the driver signals
  CHANGESIZEDONE. Without it the resize ioctl times out every 100 ms while
  the VSRC component holds its port mutex, and the main picture never
  reaches the encoder: the application reboots after 40 s without a
  frame.
- **H.264 encoder** (`sstar-mfe`, banks `0x1324`/`0x1325` at
  `0x1F264800`, SPI 60): `mfev5/mfe6`. The driver writes SPS, PPS and the
  whole slice header itself and pushes the bits through the FDC packer
  (`0x46`-`0x48`); the model appends the slice data, CAVLC or CABAC as
  `0x03` bit 13 says (the camera app streams Main profile, CABAC). Slice
  QP, deblocking control and chroma QP offset come from the registers
  the driver fills from the same values; `cabac_init_idc` is always 0.
  `0xF5`/`0xF6` report the sum of the macroblocks' qsteps (all at the
  frame's, `0x27`), which the `msb2` rate control averages with when its
  MB rate control is on: read as 0, the next I frame's `msb2_enc_conf`
  divides by zero.
  I frames are Intra16x16 without residual where a V, H or DC prediction
  is exact, I_PCM elsewhere; P frames are P_Skip where the picture is
  within 2 of the reference in every sample (`skip-tolerance`), I_PCM
  elsewhere, up to an eighth of the picture a frame (the rest stay
  P_Skip, and the next frame carries on where this one stopped): without
  that, an exposure or white-balance step of the ISP's 3A changes every
  macroblock and makes a P frame of over 1 MiB, which overflows the
  driver's buffer (`mfe-enc buffer full`) and breaks the RTSP stream. A
  P_Skip macroblock decodes to the reference's samples, and so does the
  model's picture. The model deblocks as a decoder does
  and writes that to the reconstruction buffer, the next P frame's
  reference, so FFmpeg decodes to it bit for bit; `sstar-mfe.dump=DIR`
  appends the frames to `DIR/mfe-<w>x<h>.h264`, a file per size. The CABAC
  coder is `sstar-cabac.h`, shared with `sstar-vhe`.
- **JPEG encoder** (`sstar-i3-jpe`, bank `0x1320` at `0x1F264000`,
  SPI 61): jpe2's `_EncFire()` (`hal_jpe_ios.c`). The Q tables go in
  through a table port that the driver reads back entry by entry,
  transposed (entry `i` is raster `[(i & 7) * 8 + (i >> 3)]`). The first
  `frame_start` of each fire comes before the soft reset, with the last
  picture's settings, so the model encodes on a timer that the reset
  cancels. The engine writes the scan only, ending in `FF D9`; the
  application writes the headers with the Annex K tables, and the model
  codes with those. It reads the size back as the write pointer minus the
  start address, which `0x3B` bit 13 swaps into the same registers. The
  driver waits for the interrupt with no timeout, so every start raises
  one.
- **H.265 encoder** (`sstar-vhe`, a Hantro H2 v3, conf bank `0x1328` at
  `0x1F265000`, swregs from `0x1F265200`, SPI 53): `vhe/h2v3`. Each
  32-bit swreg is two RIU words, at `8 * i` and `8 * i + 4`. The driver
  puts VPS/SPS/PPS in front itself and points `BASE_OUTBS_ADDR` past them;
  the core writes the slice NALs, the size goes to swreg9 and swreg1 to
  `IRQ | FRAME_RDY`. The slice header follows the parameter sets
  `h265_enc.c` writes, and the registers give the rest. The slice data
  comes from a small CABAC encoder in the model: DC intra CUs with a
  coded residual in I frames, and in P frames skip or zero-vector merge
  CUs with a residual. It reconstructs as a decoder does, deblocking
  included (SAO is off in every slice), and writes the result to the
  reconstruction buffer, which the next P frame reads as its reference.
  FFmpeg decodes the streams to the model's reconstruction bit for bit.
- **Audio** (`sstar-i3-bach`, banks `0x1502`/`0x1503`, SPI 74), the
  playback reader and capture writer DMAs of the ALSA driver
  (`drivers/mstar/sound/infinity.c`, `infinity_pcm.c`). Levels,
  thresholds and sizes are 8-byte units; the CPU reports what it wrote or
  read by inverting TRIG (`0x82`/`0x92` bit 13) with the amount in
  `0x88`/`0x98`. The interrupt is level and the ISR works by masking:
  playback's period tick is the live underrun (level under buffer -
  period), capture's the live overrun (over one period), re-armed by the
  writer underrun (under 256 bytes); the reader's EMPTY and the writer's
  FULL latch until their clear and are the XRUNs. Time is the virtual
  clock at the programmed rate (`0x02`: reader 8-48 kHz, writer 8/16/32/48
  kHz; `0xEE` mono). Capture is a 1 kHz tone, delivered a period at a
  time (the driver only re-arms its period interrupt once the level has
  dropped under 256 bytes); its level includes the 64-byte local buffer
  the driver takes off. Playback goes to the machine's `audiodev`
  (`-audiodev pa,id=snd0 -M msc313e,audiodev=snd0`), if any. A raw-ioctl
  `aplay`/`arecord` stand-in on the camera's kernel runs 16 kHz mono and
  48 kHz stereo streams with no XRUN and one (playback) or two
  (capture) interrupts a period.
- **GPIO, SAR, PM-sleep interrupts** (`sstar-i3-gpio`): PADGPIO bank
  `0x103C` (in bit 0, out bit 4, output disabled bit 5), PM GPIO bank
  `0x000F` (in bit 2, out bit 1, output disabled bit 0) and the SAR pads
  (bank `0x0014` regs `0x11`/`0x12`), per `gpio/infinity3/mhal_gpio.c`.
  Outputs read back what they drive; inputs read high (pull-ups), so
  `PM_SD_CDZ` says "no card" (`-global sstar-i3-gpio.sd-card=on` puts one
  in). The PM-sleep controller (PMSLEEP bank `0x000E` regs `0x00`-`0x0F`,
  cascaded into MS_IRQ 2, GIC SPI 34; `irqchip/infinity3/irqchip.c`)
  latches PM pad edges at their polarity (pad register bit 7), masks (bit
  4) and clears (bit 6) them, and is high only while a final status bit
  in `0x04`/`0x05`/`0x0E` is set: the vendor handler `BUG()`s otherwise.
  The SAR ADC converts at once.
- **Day and night** (`-M msc313e,daynight=day|night`, default day;
  `qom-set /machine daynight night` while running). `PAD_PM_IRIN` (gpio
  78, the DTS `ircut` UIO device's input, PM-sleep hwirq 22) reads high by
  day and low by night, and its edges raise the interrupt the driver
  flips between rising and falling. The camera application decides from
  the SAR instead: `jco_server`'s `encode_infrared` reads `/dev/sar`
  channel 2 (register `0x42`) and calls night below `dwTurnOnLux` (50,
  hysteresis 3), so that channel reads `0x3FF` by day and `0x008` by
  night. On the camera dump it logs `eDayOrNight:0 change to night:1` and
  back as the property changes, and drives the IR-cut motor on gpio
  98/99.
- **Not there**: SATA, the display, the VPU and GE are infinity2m NVR
  blocks, and Ifado's own media models sit at other banks. The IVE is not
  modelled, nor the scaler's own crop, filters and VIP stages (the camera
  application leaves its VIP gammas off and its CCM at the identity).

**The camera dump.** Its U-Boot environment has `bootcmd` set and
bootargs with `init=/bin/sh`, so the board, as dumped, boots to a bare
`sh-4.0#`; U-Boot arms the watchdog with 60 s and the kernel's driver
re-arms it, so with nothing feeding `/dev/watchdog` it resets every minute,
as the real one would. `exec /init` at that prompt runs the firmware's own
init (`init.rc`, `rcS`, `/ipc/etc/auto_run.sh`), which starts the camera
application `jco_server`: it finds the sensor, runs its ISP and 3A,
scales and encodes the main picture to 1280x720 H.264, feeds the
watchdog, takes its address from its saved configuration (`192.168.1.32`)
and serves HTTP (thttpd, port 80) and RTSP (live555, port 554,
`stream1`, `stream2`). Use `restrict=on`: without it the application
reaches out to its vendor's cloud servers through SLIRP's NAT. Its EMAC
driver prints `probe of emac failed with error -1` after `register_netdev`
(the board's LED GPIOs); `eth0` works.

The vendor SDK's own `one.bin` (`project/I3/image/image_QFN64M-MSC313E`)
is not a full flash image: the SDK's flashing script writes it and then
saves the U-Boot environment, so on its own it stops at the `MStar #`
prompt, on a board as under QEMU.

### IVE

`sstar-ive`, banks `0x1520` and `0x1521`, interrupt 56, runs all 24 operations of
the I3 SDK's `mdrv_ive_io_st.h` in driver order, from the vendor's `hal_ive.c`.
What each computes comes from `mi_ive_datatype.h`. The sources do not settle the
following, so these are assumptions, listed at the top of `sstar-ive.c`: frame
edges repeat, CSC coefficients are Q8, magnitude is `|Gx| + |Gy|`, angle is 256
steps, integral "both" packs a 28-bit sum under the square sum, and an 8-bit SAD
is the 16-bit one >> 8. No vendor program has driven it: the SDK kernels here
carry no IVE driver, so the checks replay the HAL's register order.

The second SD host is the FCIE at bank `0x1402`, `INT_IRQ_FCIE`,
`-drive if=sd,index=1`. The vendor DTS leaves it unused.

### MSC316

`msc316dc` and `msc316dm` are the same die with 128 MiB. Their IPL ("IPL_EFUSE",
`gd156225`) reads efuse `0x1F004014`, which `msc313e`'s does not. The SSD202D
capture in the default register table holds `0x0809` there and sends it round
the DDR set-up: it prints `D-ff` and never writes the PHY, yet still boots, since
the model needs no training. So these machines take no capture, and it prints
`D-02.` and programs the DDR itself:

| | `msc316dc` | `msc313e` |
|---|---|---|
| Banner | `D-02.` | `D-01.` |
| PHY (bank `0x1010`) writes | 93 | 94 |
| MIU (bank `0x1012`) writes | 141 | 142 |
| DDR PLL (regs `0x18`, `0x19`) | `0x8F5C`, `0x001E` | `0x8000`, `0x0029` |
| Timing (`0x1012` regs `0x01`-`0x05`) | `03A3 000E 1538 20DD 2D76` | `0392 000D 1B28 1E99 2777` |
| BIST length (`0x1012` reg `0x73`) | `0x007E` | `0x003E` |

The size comes from the wrap: `-m 64M` gives `64MB`. U-Boot then caps at the 128
MiB it was built for, so `-m 256M` shows `256MB` from the IPL and 128 MiB from
U-Boot. The model does no DDR training, so none of these values is checked
against anything but the IPL's own tables. `msc313e` itself still takes the
SSD202D capture: its IPL does not read that fuse.

`-M msc316dm,lens=ms41929` adds the lens chip of an SC5235 camera
(OpenIPC/majestic#527) on MSPI0, as `/machine/lens-chip` (`an41908`). Its
driver sends every byte bit-reversed, because MSPI sends the high bit first;
the chip's reset is on gpio 98 and VD_FZ on 99, where other boards have the
IR-cut motor. Here the filter is on the chip's DC output: register `0x2C` takes
6 to put it in and 5 to take it out, as seen on the camera, then 4. `ircut`
reads `closed` or `open`, and `ircut-moves` counts the pulses. The travel of the
two motors is not known: 20000 units each, a round figure.

## Not modelled

- HDMI TX: no EDID, so the NVR falls back to its default output mode.
- The DIVP/DIP scalers but infinity6e's (the VPU's own scaler serves the live view) and the
  remaining GOPs (GOP 0 is programmed but not scanned out).
- SAR ADC, the MMU block (`HAL_MMU_Reset timeout`), audio output and the
  infinity2m's audio.
- infinity (MSC313, MSC316 without E) and mercury5 parts.
  The I3 SDK's kernel also has `infinity.dtsi`; Daniel Palmer's
  `mstar-miyoo-working` branch has the mercury5 map.
- On infinity3, the SAR ADC and the FUART's URDMA.
