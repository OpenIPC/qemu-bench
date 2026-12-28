# Fullhan (`fh8852v200`, `fh8856v200`, `fh865x`, `ftc203`, `fh8626v200`, `fh8852v201`, `fh885xv100`, `fh8626v100`, `fh8632`)

Fullhan's IP-camera SoCs. Every generation keeps one memory map -- DDR at
`0xA0000000` and mostly DesignWare peripherals behind Fullhan's own PMU --
so one machine file (`hw/arm/fullhan.c`) covers them all with a table entry
per die. The generations differ in the CPU, the DMA engine, the interrupt
controller and numbering, and a few blocks.

## What the SDKs and dumps cover

| Generation | Parts | Source | Kernel | Boot image |
|---|---|---|---|---|
| FH885xV200 | FH8852V200, FH8856V200, FH8858V200 | SDK `FH885XV200_IPC_V1.1.0` (+ FP13), dumps of an FH8852V200 and an FH8856V200 camera, OpenIPC `fh8852v200` | 4.9.129 (board files) | ROM loads U-Boot |
| FH865x | FH8652, FH8656, FH8658 | the FH885xV200 SDK's `#ifdef`s and chip-ID table, an FH8652 camera dump | 4.9.129 (board files, Cortex-A7) | ROM loads a ramboot (DDR sizing), it loads U-Boot |
| FT-C203 | FT-C203W (Wyze Window Cam) | the stock 4.9.129 kernel's tables and modules, worked through in OpenIPC/qemu-bench#427 | 4.9.129 (board file `FT_C203S`, Cortex-A7) | ROM loads a ramboot, it loads U-Boot, both signed and AES-encrypted |
| FH8626V200 | FH8626V200 (the FT-C203 die) | a Yoosee / Gwell SC-B3's `/proc` and U-Boot reads (OpenIPC/firmware#3149); peterheinrich-zhaw/cleanFirmwarePoC, an open loader, U-Boot and Linux for a Tuya ZS2031-T | 4.9.129 stock (board file); 6.18 open (device tree) | ROM loads the 2nd stage into SRAM, it loads U-Boot |
| FH885x V100 | FH8852, FH8856 | SDK `FH8856_IPC_V1.2.0`, an FH8852 camera dump, OpenIPC `fh8852v100` | 3.0.8 | ROM loads U-Boot (dumps) or a ramboot (SDK images) |
| FH8626V100 | FH8626V100 | a camera dump only (its kernel's kallsyms, IKCONFIG and resource tables) | 3.0.8 | ROM loads U-Boot |
| FH8632 | FH8632, FH8632v2 (mach `FH8833`) | SDK `FH8632_IPC_V1.0` + FP62 patch | 3.0.8 | ROM loads an SPL, it loads U-Boot |

`FH8630D_RT_V1.0` (an RT-Thread SDK) is not covered.

## Machines

| Machine | CPU | DDR | Interrupts | DMA | Chip ID (PMU) | Boot tested |
|---|---|---|---|---|---|---|
| `fh8852v200` | ARM1176JZF-S | 64 MB | DW ICTL | AXI | `0x19112201`, 0x33C = `0x000001` | dump, OpenIPC |
| `fh8856v200` | ARM1176JZF-S | 128 MB | DW ICTL | AXI | `0x19112201`, 0x33C = `0x100001` | dump |
| `fh8858v200` | ARM1176JZF-S | 128 MB | DW ICTL | AXI | `0x19112201`, 0x33C = `0x410001` | —¹ |
| `fh8652` | Cortex-A7 | 64 MB² | GIC-400 at `0x30000000` | AXI | `0x20031601`, 0x33C = `0xC` | dump |
| `fh8656` / `fh8658` | Cortex-A7 | 128 MB² | GIC-400 | AXI | `0x20031601`, `0x8` / `0x4` | —¹ |
| `ftc203` | Cortex-A7 | 64 MB | GIC-400 | AXI | `0x20102801`, 0x33C = `0x10003` | `-kernel`⁴ |
| `fh8626v200` | Cortex-A7 | 64 MB | GIC-400 | AXI | `0x20102801`, 0x33C = `0x20003`⁵ | dump, open firmware |
| `fh8852v201` | Cortex-A7 | 64 MB | GIC-400 | AXI | `0x20102801`, 0x33C = `0x3`⁶ | dump |
| `fh8852v100` | ARM1176JZF-S | 64 MB | DW ICTL | AHB | `0x17092901`, 0x004 = `0xC` | dump, OpenIPC |
| `fh8856v100` | ARM1176JZF-S | 128 MB | DW ICTL | AHB | `0x17092901`, 0x004 = `0x7840D` | dump³, OpenIPC |
| `fh8626v100` | ARM1176JZF-S | 64 MB | DW ICTL | AHB | `0x18112301` | dump |
| `fh8632` | ARM1176JZF-S | 64 MB | DW ICTL | AHB | `0x46488302`, 0x054 = `0x37` | SDK images |

¹ Same die and models as a tested sibling; no image was at hand.

⁴ The camera's ramboot and U-Boot are encrypted for its eFuse key (see
"The mask ROM" below), so its stock kernel runs with `-kernel`.

⁵ From the stock kernel's chip table (an SC-B3 owner's dump, report
r-7ewsfx47): chip `0x20102801`, package `0x00020003` under mask
`0x00FFFFFF`, model `0x8626A200`. The same table lists FT-C203's package
`0x00010003` as FH8636. PMU 0x004 reads `0x8503` on the boards.

⁶ Not a V200 part: the FT-C203 die again. A Huishi / Vatilon H41's stock
U-Boot (board MF5XGS3N-V1, owner report r-nsnsfacf) lists FH8852V201 as chip
`0x20102801`, package `0x00000003` under mask `0x00FFFFFF`, model
`0x8852A201`, 512 Mbit (and FH8852V202 as package `0x00200003`). That U-Boot
and its 4.9.129 kernel are ARMv7: on the ARM1176 `fh8852v200` the U-Boot
takes an Undefined Instruction before its UART is up, and its exception path
resets through mask-ROM calls (`blx 0xc24`) the ROM stand-in does not have, so
it recurses silently. On `fh8852v201` the dump boots to `IPCam login:` and its
application finds the GC2053 (`sensor=gc2053`; the stock `gc2063_mipi` driver
takes either). The application then exits about 50 s in, which makes its
`run.sh` reboot; and the stock GMAC driver finds the internal PHY but
registers no `eth0`. The pads (OpenIPC/ipctool#319) are not V200's: pads 9 and
10 are absent and from pad 11 on each carries what FH865x has two pads earlier.
A second FH8852V201 camera (a WS03T, report r-riyqme7z, OpenIPC/ipctool#333)
has a CV2003: with `sensor=cv2003` its dump's application prints what it does
on the camera, `addr=0x6a,pid1=2,pid2=3` and `detected sensor cv2003_mipi`.
Without one it tries 0x6C too and then reboots.

³ A Vatilon PB1 (board IF56N), sold as "FH8856V200": its U-Boot drives the
AHB DMAC and its kernel is 3.0.8 (`FH8856 board init`), so it is this
machine; on `fh8856v200` the U-Boot waits forever on the AXI DMAC's
RawTfr. A PB4 dump of the same vendor is a V200 and boots on
`fh8856v200`.
² Not seen on a dump; `-m` overrides it.

```
qemu-system-arm -M fh8856v200,flash-file=dump.bin -nographic -nic user
```

`flash-file=` is the camera's whole SPI NOR, booted the way the mask ROM
does. Erases and programs are written back to it, so boot a copy. The flash
is QEMU's m25p80 as a part the vendor drivers know, by image size (8 MiB
`w25q64`, 16 MiB `mx25l12805d`; the V200 cameras' Boya BY25Q64AS is in no
vendor table of theirs); `flash-type=` overrides it. It has to be the
camera's own chip when the erase size differs: the FH8626V100 vendor kernel
erases a W25Q64 in 64 KiB blocks and a `by25q64as` (`0x684017`, QEMU patch
0038) in 4 KiB ones, finds a JFFS2 laid out for the other empty and formats
the camera's settings away. An `ipctool backup` records it as `block: 4K`;
`qemu-boot/ipctool-backup2flash.py` turns such a backup into the raw image.
`-drive if=mtd` works instead of `flash-file=`. `-kernel` boots a kernel directly with ATAGs for machine
number 9999, which every Fullhan board file uses. `-drive if=sd,index=N`
puts a card in SD slot N.

## Memory map

| Address | Block | Model | Notes |
|---|---|---|---|
| `0x00000000` | mask ROM | synthetic (below) | |
| `0x10000000` | SRAM | RAM | 136 KiB (V200 / FH865x), 32 KiB before |
| `0x30000000` | Cortex-A7 MPCore (GIC-400) | `a15mpcore_priv` | FH865x only |
| `0xA0000000` | DDR | RAM | |
| `0xE0200000` | interrupt controller | `fh-intc` | DW APB ICTL; not on FH865x |
| `0xE0300000` | DMA controller | `fh-axi-dmac` / `fh-ahb-dmac` | |
| `0xE0600000` | Ethernet | `xm-dwmac` | Synopsys GMAC, normal descriptors |
| `0xE0700000` | USB | `dwc2-usb` | DWC2 OTG core, host mode |
| `0xE2000000` / `0xE2200000` | SD0 / SD1 | `hisi-himci` | DW MMC, IDMAC |
| `0xE7000040` | PTS counter | `fh-pts` | FH8632 only |
| `0xE8200000` | AES / DES engine | `fh-aes` | |
| `0xF0000000` | PMU | `fh-pmu` | |
| `0xF0200000` / `0xF0B00000` / `0xF0100000` | I2C0-2 | `fh-i2c` | |
| `0xF0300000` / `0xF4000000` | GPIO0 / GPIO1 | `fh-gpio` | GPIO 0-31 / 32-63 |
| `0xF0500000` / `0xF0600000` / `0xF0640000` | SPI0-2 | `fh-spi` | FH8626V100: SPI0 `0xF0E00000`, SPI1 `0xF0500000` |
| `0xF0700000` / `0xF0800000` / `0xF1300000` | UART0-2 | `fh-uart` | |
| `0xF0C00000` | timers | `fh-timer` | |
| `0xF0D00000` | watchdog | `fh-wdt` | |
| `0xF1200000` | SADC | `fh-sadc` | three register layouts |
| `0xF1500000` | RTC | `fh-rtc` | `v1` on FH8632 |
| `0xF1600000` | eFuse | `fh-efuse` | |

The rest of `0xE0000000-0xF8000000` (ISP, video encoders, JPEG, the ARC
coprocessor's blocks, the DDR controller) reads as zero.

Interrupt numbers (`fh8856v200/chip.h`, the V100 `fh8856.h`, `fh8833.h`,
the FH8626V100 kernel's resources):

| Source | V200 / FH865x | V100, FH8632 | FH8626V100 |
|---|---|---|---|
| WDT, timers | 2, 3 | 2, 3 | 2, 3 |
| I2C0-2 | 11, 12, 46 | 11, 12 | 9, 10, 11 |
| GMAC | 44 | 15 | 13 |
| SD0, SD1 | 42, 43 | 17, 18 | 14, 15 |
| DMAC | 23 | 23 | 21 |
| SPI0-2 | 28, 21, 38 | 28, 21, 22 | 17, 16 |
| UART0-2 | 30, 31, 41 | 30, 31 | 18, 19, 20 |
| GPIO0, GPIO1 | 26, 40 | 26, 40 | 26, 40 |
| RTC | 33 | 33 | 33 |
| USB | 39 | 27 | 27 |
| AES, SADC | 16, 20 | 16, 20 | 24, 25 |

On FH865x the same numbers are GIC SPIs (the timer is interrupt 35).

## Boot

### The mask ROM

The start of the NOR is the ROM's boot header, `2BL*OABD`, version, image
and parameter counts and the header's size at +0x14 (0x180-0x300 on most
cameras, 0x400 on a PB4 that lists ten DDR parts), then 64-byte records from
0x100 up to that size: a name, and at record +0x20 size, +0x24
flash offset, +0x28 load address, +0x2C entry, +0x30 type. The parameter
records (type 0x23 or 0x43, named for the DDR part) point at register
scripts for the fitted DDR (16-byte {address,
value, mask, op} entries for the PMU PLLs and the DDR controller at
`0xED000000`); QEMU's DDR needs no training, so they are skipped. The ROM
loads and enters the image of type 0x10:

- U-Boot itself, at `0xA0800000`, on most cameras;
- FH8632's SPL at `0xA0400000`, which then reads the root header for the
  type-0x12 `Uboot` and its mkimage header and loads it (`spi_spl_load.c`)
  -- run as is;
- on FH865x and in the V100 SDK's images, a ramboot in SRAM, which trains
  the DDR, sizes it by probing for address aliases and loads the U-Boot
  record (type 0x11 or 0x12). QEMU's RAM has no aliases, so the stand-in
  loads that U-Boot itself.

Images built for secure boot (the SDK's `mkflashimgv4` with
`EnableCrypto=Yes`, described in the FH8856 SDK's encrypted-boot document)
sign each code record with RSA-2048. The record's +0x38 is the payload's
length, +0x3C the signature's (0x100), and its size is their sum rounded up
to 0x80. Unsigned images leave both 0 in code records; parameter records keep
`BistSize` at +0x38. With `Encrypt=Yes` the payload is also AES ciphertext,
under a key and IV burned into the SoC's eFuse (entries 0-15 and 16-31,
mode in the control bits at entry 48, locked by entry 63). The ROM decrypts
the ramboot and the ramboot decrypts U-Boot. The flash holds neither key nor
IV, so an encrypted record cannot run under QEMU: the CPU executes ciphertext
from its entry (an Undefined Instruction on the first word of the Wyze image
below) and the UARTs stay silent. The header does not say whether a signed record
is encrypted, so the stand-in warns when the record it loads is signed and
loads it anyway. The kernel and rootfs of such an image may still be plain,
and boot with `-kernel` (OpenIPC/qemu-bench#427, a Wyze Window Cam on an
FH865x marked FT-C203W).

The stand-in puts a `ldr pc, [pc, #-4]` and the entry at 0 and fills the
rest of the ROM with ones: FH8632's U-Boot prints before `serial_init()` has
set its UART pointer, so through a NULL one, polling "USR" at 0x7C.

Having read the NOR, the ROM leaves the flash's select (a port A GPIO,
`flash_cs_gpio`) an output, driven high. A flash boot starts `fh-gpio` that
way (its `porta-dr` / `porta-ddr` properties): the open FH8626V200 loader
only writes the data bit, and an input reads high, which would never select
the flash.

### U-Boot

All the vendor U-Boots are 2010.06. They keep the environment at `0x40000`
(64 KiB, CRC over 0xFFFC bytes). The V200 ones choose its medium from the
PMU's boot strap, `0xF0000330`: 1 SPI NAND, 2 SPI NOR (the model's), 3 / 4
eMMC on SD0 / SD1 -- with anything else they print `bad CRC, using default
environment`. They read the flash through SPI0 with the AXI or AHB DMAC
(below), probe the Ethernet PHY, and most try a TFTP update (`netupdate`)
before `sf read` and `bootm`. Some stop autoboot on one key only, whatever
they print: the Vatilon PB1's on a capital `H` (its abortboot compares with
0x48).

### OpenIPC

OpenIPC publishes `fh8852v200`, `fh8852v100` and `fh8856v100` lite bundles
but no Fullhan bootloader: on a camera it is installed on the vendor U-Boot,
from its console -- `tftp` each file to `0xA1000000`, `sf erase` and
`sf write` it at 0x50000 (kernel) and 0x250000 (rootfs) -- which runs the
same under QEMU with `-nic user,tftp=<dir>` (OpenIPC/firmware#1610).
`qemu-boot/fh-openipc-flash.sh` does the same -- a dump's boot region, the
OpenIPC kernel and rootfs at OpenIPC's 8 MiB layout
(`256k(boot),64k(env),2048k(kernel),5120k(rootfs),-(rootfs_data)`, which
the vendor U-Boot's own matches), and an environment with OpenIPC's
`bootargs`/`bootcmd`:

```
bash qemu-boot/fetch-openipc-lite.sh fh8852v200 qemu-boot
bash qemu-boot/fh-openipc-flash.sh dump.bin fh8852v200 qemu-boot
qemu-system-arm -M fh8852v200,flash-file=qemu-boot/openipc-fh8852v200-nor-8mb.bin \
    -nographic -nic user,restrict=on
```

The MTD device is `spi_flash` under the 3.0.8 kernels and `spi0.0` under
4.9 and FH8626V100's 4.19 and 7.3. OpenIPC's kernels have no RAM disk driver, so
`-initrd` cannot carry the SquashFS; `qemu-boot/test-fullhan-boot.sh` (the
CI's) boots `-kernel` with the rootfs in a synthetic NOR image and checks
the login prompt, a DHCP lease and the JFFS2 overlay written back to the
image. The image's env partition holds a valid U-Boot environment, as a
camera's does: with no `/etc/fw_env.config`, OpenIPC's `fw_printenv` looks
for one by CRC, and when there is none it CRCs 64-256 KiB at every 4 KiB of
the flash -- seconds per call under TCG, a dozen calls before login.

FH8626V100 has had two firmwares. Since OpenIPC/firmware#3404 (2026-12-27)
its release is Linux 7.3 with majestic on openfullhan's `fh_media` and
`fh_audio`. It boots with the machine's defaults: the GMAC gets its lease,
and `load_fullhan` finds the GC2053 on I2C0. A second boot in the test runs
majestic and fetches `/image.jpg` and `/video.mp4` inside the guest, both
1920x1080. majestic needs `video0.size` set to 1920x1080 there, as on a
camera (OpenIPC/majestic#518). That kernel splits its `firmware` partition
itself and ignores `mtdparts=`: the rootfs is still `mtdblock3`, but
`rootfs_data` is `mtdblock5` and starts at the first erase block after the
SquashFS. The image has no ARC firmware.

The firmware before it, Linux 4.19 with V4L2 drivers, is what the rest of
this section and the FH8626V100 blocks below describe where they say 4.19,
`fh8626-3ad` or `fh8626-encoder`. Get it from a dated nightly
(`fetch-openipc-lite.sh fh8626v100 DIR nightly-20261226-69a0349`); the test
tells the two apart by the kernel version in the uImage, and CI runs both.
It reaches login in under 20 s, booted with
`sensor=gc1054`, its DT's sensor; the test checks that `fh8626-3ad` starts
on it (**Image sensor**, below). Its kernel builds no Ethernet driver (the board it was brought up on is Wi-Fi only), so the
DHCP check is skipped there, and it boots with `mem=64M` and `osmem=64M`
in that environment (its DT reserves CMA and the ARC's memory up to the
top of 64 MB, and `load_fullhan` writes `osmem` and reboots until it reads
64M). A second boot there runs a script as PID 1 -- written into
rootfs_data with its clients, since the kernel command line holds 1024
bytes -- that starts the ARC and echoes 64 messages through it (**ARC**,
below), then starts `fh8626-3ad` and streams 100 frames from `/dev/video0`
while the daemon's AE and AWB work on the ISP's statistics (**ISP**,
below). Mind the host CPU: that
kernel never issues WFI (`fh8626_idle()` is empty), so a guest at idle
still takes a whole host core. The first login asks the camera's owner to accept majestic's EULA.

## Devices

**PMU** (`fh-pmu`). Mostly storage. The chip-ID registers per die (0x000;
0x004 the V100 package, 0x33C the V200 one; 0x054 FH8632's variant), the
DDR size in Mbit (0x334), the NOR boot strap (0x330). The DDR size, the
V200 chip info (0x33C) and the eFuse trims a loader copies (0x340-0x348,
0x364) take a write only while their bit in 0x32C is set (1, 3, 4, 5, 6,
13), as the FH885xV200 and FH865x ramboots write them. The DDR size and
the chip info come out of reset filled, as the loader QEMU stands in for
leaves them (`-kernel`, or a ramboot QEMU skips), except on FH885xV200
when the boot ROM starts U-Boot itself, with no ramboot: then they are 0,
as on the chip, and U-Boot has to fill them (OpenIPC/u-boot#337). The trim
words start at 0, what a blank eFuse gives. The V200 machines' package
IDs (0x004) are their DDR scripts' (0x7850F, 0x7850B, 0x78507). The block resets
(0x040-0x04C, FH8626V100 0x04C-0x058) read back finished; clearing bit 31
of the first is the system reset, bit 18 restarts the timers. PTSLO/PTSHI
(0x22C/0x230) latch a 1 MHz count on a write of 1. WDT_CTRL bit 8 pauses
the watchdog. The timers' clock (`tmr-clk`) is computed the way the
kernels compute it: from the system PLL's P output (PLL2 on V200 / FH865x,
PLL0 on V100; VCO = 24 MHz x M / (N + 1), / (P + 1) / DIVVCO), / (CLK_DIV5
[27:24] + 1) / (CLK_DIV5[23:16] + 1) -- or on FH8632 / FH8626V100 from PLL1
= 24 MHz x M / N / 2^OD, / 10 (FH8632's `tmr0_clk` prediv; FH8626V100's
kernel has none, `tmr-prediv` 1) / (CLK_DIV5[23:16] + 1). The reset values
give 1 MHz, which the U-Boots also program; the V100 and FH865x kernels
set 50 MHz through the same divider. FH8626V100 is the exception: PLL1 / 6
(`dw_100m_clk`) / (CLK_DIV5[7:0] + 1), as OpenIPC's 4.19
`clk-fh8626v100.c` computes it -- the only source that names the field;
no FH8626V100 SDK, and no dump here to read DIV5 from. [7:0] resets to 9:
10 MHz, which the vendor 3.0.8 kernel runs at without touching the
divider, and the 4.19 kernel sets its DT's 50 MHz. Counting [23:16]
instead left that kernel's clock at 10 MHz while it reckoned 50: guest
time ran 5x slow, a 10 s wait took 55 s, and the watchdog it fed on that
time reset the machine after login.

**Interrupt controller** (`fh-intc`). The DW APB ICTL: enable, mask, force,
raw / status / final status in low/high pairs. The 4.9 kernel's handler
calls `find_first_bit()` on FINALSTATUS (0x30), and ARM's loads bytes, so
byte reads at any offset work.

**Timers** (`fh-timer`). DW APB timers, 0x14 apart: a disabled channel reads
0 (both drivers wait for it), periodic and free-running modes, interrupt
mask, EOI, and the block-wide status at 0xA0. The channels share one
interrupt: the V200 kernels tick on channel 0, the older ones on channel 1.

**UART** (`fh-uart`). A 16550 with registers four bytes apart plus the
DesignWare USR (0x7C), which the vendor drivers poll instead of LSR: TX FIFO
empty and not full, RX FIFO not empty / full from the 16550's FIFO.
On FH8626V100 each UART also answers across the rest of its 1 MB APB slot,
the 0x100-byte window repeating (`uart_slot_mirror`). OpenIPC's 4.19
FH8626 kernel needs this. Its `DEBUG_LL` UART is PHYS 0xF0700000 /
VIRT 0xFE020000, which `head.S` maps with a single 1 MB section, so until
`paging_init()` takes over, the early console writes THR and polls LSR at
0xF0720000. Without the mirror that read hit the unimplemented periph
space (0), and the kernel spun before printing a line. The camera boots,
so the hardware answers there, and the FH8626 DTS puts every peripheral
alone in its 1 MB slot.

**ARC** (`fh-arc`, FH8626V100). OpenIPC's 4.19 kernel drives the ARC600
itself (`drivers/remoteproc/fh8626_arc.c`), with a firmware built from
source (OpenIPC/firmware `general/package/fh8626-arc-firmware`,
`/lib/firmware/fh8626-arc.elf`). That firmware announces one RPMsg
endpoint, `rpmsg-arc-echo` at 1024, and echoes what it is sent, polling
split virtqueues in the shared pool at 0xA3FC0000.
The kernel loads the ELF into the reserved 0xA3F00000 and writes four boot
words at PMU 0x2000 (`sr entry, [INT_VECTOR_BASE]`, `j entry`). It then
releases the reset (PMU 0x1C4 bit 18) and sets run (PMU 0x2010 bit 4).
With both set the core starts at 0xF0002000, those words' physical
address, and sees the ARM's physical map. The doorbells are plain PMU
registers: 0x1E4 to the ARC (a write wakes the core at once) and 0x1F0
bits 1:0 to the ARM (vrings, crash), which raise IRQ 32 while set.
The core is an interpreter for ARCompact's 32-bit formats, decoded as the
ARC600 decodes them:
- Bcc/B, BL and BRcc;
- LD and ST, with sizes, sign extension and write-back;
- the ALU operations in all four operand formats, with long immediates,
  conditions and flags;
- the barrel shifter;
- LR/SR, J/JL and SYNC.

That is everything the firmware is built from. A 16-bit instruction, a
delay slot or a reserved opcode takes the instruction-error exception
(vector 0x10); the firmware reports it to the ARM as a crash. `mips`
(default 2) sets its rate; a slice that stores nothing is taken as
polling and backs off to 10 ms until a store or the doorbell.
Run on the release, the kernel's `remoteproc0` comes up and the firmware
announces its channel. Through `rpmsg_char` (bound by `driver_override`;
`qemu-boot/fh-rpmsg-echo.c`), 64 messages of 1 to 496 bytes come back
unchanged, and the firmware's own diagnostics read ECHO_RUNNING with no
error.

**Vendor ARC services** (`fh-vbus`, FH8626V100). The stock cameras load an
RT-Thread image instead (`rtthread_arc_human_detect.bin`, 16-bit code with
a kernel of its own), which `fh-arc` does not run: its services are
answered in C. `fh-vbus` sits between the PMU and `fh-arc` and looks at what
the ARM loaded. An image with VBUS reads its rings' address and size from
its own last two words, and that pair of loads is what identifies it and
finds the rings; anything else is passed on to `fh-arc`.
- `rtvbus.ko` maps 64 KiB at 0xA3E00000 as two rings of 255 128-byte blocks
  and rings PMU 0x1E4 / 0x1F0 (IRQ 32). The ARC marks both rings ready with
  `0xA4B7C9F8` at +0x7C.
- Channel 0 opens and closes the others by name. A message is `{code,
  cookie, length, data, 0xA753357A}`, answered with the return value for
  the code; one over 1020 bytes takes several packets.
- `v_score` and `v_venc` (`media_process.ko`) are opened with an empty call.
  Their commands (macroblock resize, confidence map, smart tables) are not
  computed and return -1; the IF26C53 camera never sends one.
- `H264_CB` (`enc.ko`) is accepted and answered neutrally.
- The codes are the driver's file operations: 0 open, 1 close, 2 read and
  3 write (data in the message), 4 and 11 control (`{command, arguments}`,
  the arguments alone come back), 7 and 8 read and write by DMA.
- `audio_serv` (`vbus_ac.ko`) is the codec. Capture is a tone
  (`-global fh-vbus.tone=HZ`, 1000), a period at a time as on the wire;
  playback is paced by the same clock, and `-global fh-vbus.out-wav=FILE`
  keeps it. The application's 8 kHz, 40 ms periods reach RTSP as PCMU.
  As in the firmware, a read gets a whole period whatever size it asked for
  (`vbus_ac.ko` reads into a buffer of its own), and a close stops nothing:
  an application that dies leaves its codec running, and its images and
  detectors taken, until the ARC is reset. The first open after the last
  close only forgets the clocking (commands 22 and 25).
- `usr_vbus_serv` is the application's person detector: Y8 images (create,
  fill, crop, free), a detector with its models, detect, and the merge of
  overlapping boxes. Nothing is detected: `hd-boxes` is what the first
  model finds, and the picture is read for `hd-luma` only, its mean, which
  shows a wrong address. `hd-detects` counts the calls:

  ```
  qom-set /machine/vbus hd-boxes 100,600,800,350,90    # x,y,w,h per mille, %
  qom-get /machine/vbus hd-detects
  ```

  A box out of range is refused. The IF26C53's application asks only while
  it sees motion and keeps only a box that meets the moving area, here the
  test scene's box at 70-84 % of the height; one elsewhere is dropped
  without a word. Fill (0x44F), border, resize and the tracker are not
  there.

`qemu-boot/test-fullhan-vendor.sh --flash nor.bin` boots an IF26C53's dump
and checks both RTSP streams (20 frames/s), sound, web page, snapshot,
motion alarm, detector and that it does not reboot. It is not in CI: a dump
holds its camera's passwords.

The protocol is read from `rtvbus.ko` and from the image; the channel
numbers and message counts are as on a real IF26C53.

**CSI-2 receiver** (`fh-csi`, FH8626V100). The DesignWare CSI-2 host at
0xF1100000 and Fullhan's wrapper at 0xF1000000, as `fh8626-csi.c` drives
them: storage, which that driver only writes (but for the wrapper's
read-modify-write). Its output is whether the host, its PHY and the D-PHY
are out of reset (0x08, 0x40, 0x44), which the ISP takes as frames
passing; error and packet status and the PHY test read-back are not
modelled.

**ISP** (`fh-isp`, FH8626V100), with the VPU inside its register window,
at 0xE8400000, IRQ 5. No SDK or register manual describes the part; OpenIPC's
`fh8626-isp.c` / `fh8626-vpu.c` are the only description, and the model
gives them the frames, interrupts and statistics they are written for.
Frames flow while the ISP runs (0x18), its input is open (0x68 bit 0), the
CSI is up and the sensor streams, at the sensor's frame length.
- **At a frame's start:** the status (0x04, write one to clear; 0x08
  enables) gets PICTURE_START, bit 14 (the second stage's, which the
  vendor's `isp.ko` counts) and VPU_START. Each VPU channel with its
  write enable set in 0x2C latches its Y and CbCr addresses
  (0x9AC / 0x9B0 + 12c), as does the statistics target (0x1D8). That
  matches `vpu_chan_irq()`: the address written at an interrupt applies to
  the next frame.
- **At its end, after the active rows:** each open channel gets the frame,
  linear NV12 at its output size and stride. With 0x24 bit 13 set, the zone
  statistics go to the target: four 4 KiB banks, one per Bayer site in
  physical order, of 16x16 {sum, count, max, min} cells. The nine AWB blocks
  go to 0xAE0 and, with bit 16 set, the 24x16 motion bitmap to 0x1F4.
  The block means of channel 0's picture go to 0x600 (Y, a byte a block)
  and 0x608 (a Cb / Cr pair) if those are set: `isp.ko` puts the block size
  in 0x5FC (0, 1, 2 for 16, 8, 4) and the strides in 0x604 / 0x60C. An
  IF26C53 ends them for every picture, also for those the channel drops.
  The order in a pair and the rounding are assumed.
  Then FRAME_END, bit 1, VPU_END and, with means, bit 10.
The pixels are a synthetic scene:
- **Content:** a grey gradient, six colour bars, a lamp that clips, and a
  box that moves every frame.
- **Light:** on the GC1054's white locus as `fh8626-3ad`'s AWB tables give
  it (R/G 0.739, B/G 0.399, the warmer neighbour of its starting point).
- **Level:** reflectance times rows times analog gain times the ISP's
  digital gain (0x168[12:3], Q6), clipped at 12 bits.
- **Frames:** white-balanced by 0x224 / 0x228 (Q9, per site), with an
  approximate gamma.

The delays are those `fh8626-3ad`'s README measured on a GC1054 board: a
sensor write shows in the statistics published three frame events later,
the ISP gain two. So the daemon's loops close.
On the release, streaming 100 frames with the daemon running:
- AE takes the exposure from 500 rows to the 25 frames/s maximum (891)
  and adds about 1.2x of analog gain;
- AWB moves from 512/512 to 693/1282, the light's inverse (512 / 0.739,
  512 / 0.399).

Everything else in the pipeline -- noise filters, tone curves, colour
matrix, NR3D and its history DMA, the second statistics bank (0x1E8), the
VPU's logo and mask overlays and register-load lists, overflow -- is
storage. The light is the GC1054's in front of any sensor, so the vendor's
white balance, which is calibrated for the IF26C53's GC2053, leaves its
picture pink.

**H.264 encoder** (`fh-pae`, FH8626V100), at 0xE7000000, IRQ 4, as
OpenIPC's `fh8626-pae-hw.c` drives it. It codes Main profile with CABAC,
one reference and one slice per picture.
- **Registers:** the engine reset is acknowledged at 0x20. The driver
  pushes its slice header through the TAE FIFO (0x3B0 / 0x3D0) and starts
  the picture with 0x10000000 on 0x3D0. The engine raises bit 0 of 0x08
  and reports at 0x3110 the bits it wrote.
- **Frame parameters:** they are in the machine's SRAM at 0x10007E00, as
  the driver lays them out: size, QP, slice type, deblocking and the input
  and ring addresses in 1 KiB units. The engine is on a bus that starts at
  DDR (the DT's `dma-ranges`), so 0 there is 0xA0000000 (`dma-base`).
- **Output:** the slice NAL's payload goes into the ring from byte 16,
  behind the start code and NAL header the driver writes there itself. The
  vendor's `enc.ko` shares a ring between its channels and gives each
  picture a window in it: byte offset and size / 16 at TAE 0xA4 / 0xA8,
  taken by 0x00100000 on 0x3D0.
  That is the driver's header bits, then slice data from the shared
  encoder (`hantro-h264.c`: I_16x16, P_Skip, P_L0_16x16 with motion search),
  with emulation prevention.
- **Reference:** each context keeps its own deblocked reconstruction, keyed
  by its reference-ring address, so contexts sharing the engine predict
  from their own picture. Only a picture the guest got becomes one, so a
  reset or a full window does not put the stream out of step. The engine's
  reference, motion and macroblock buffers in guest memory are not written,
  and CABAC state saved at SRAM 0x7A00 is left alone: every slice starts
  from `cabac_init_idc` 0.
- **Time:** a thread codes the picture, so the guest runs on meanwhile; it
  is done after 10 ms, or when the thread is. An IF26C53 reports 41 ms for
  1920x1088 and 5 ms for 640x368.

**JPEG encoder** (`fh-jpeg`, FH8626V100), at 0xE8300000, IRQ 8, as
`fh8626-jpeg.c` drives it. The HW ID at 0x00 reads 0x00038401, which the
driver checks at probe and after every picture.
- **Output:** a whole JFIF: SOI, the quantisers from 0x80 (zigzag order),
  SOF0 at the coded size (the driver patches in the displayed one), the
  Annex K Huffman tables the driver loads, the scan from the shared encoder
  (`jpeg-enc.c`), and EOI. Its length goes to 0x0C, with bit 0 of 0x04
  set.
- **Rotation:** the input is read turned by ENC_CTRL[9:8], 90 degrees
  clockwise per step.
- **Size:** the height may be a multiple of 8 only: `jpeg.ko` codes the
  IF26C53's 640x360 snapshot as it is.

On the release, 20 camera frames through `fh8626-encoder` with a GOP of 10
decode in ffmpeg as Main profile 1280x720, IDR every tenth frame. Each
frame's mean luma is within 8 of the captured picture's, and the JPEG
decodes at 1280x720. The 24 MiB CMA pool the DT gives the camera and both
encoders does not hold all their buffers at once, so the test closes the
H.264 encoder before it opens the JPEG one.

**SPI** (`fh-spi`). A DW SSI. SPI0 on V200 has Fullhan's "SPIC" additions:
CCFGR (0xF4) with the data phase's wire count, a byte swap and 32-bit
frames, XIP registers, and a 4 KiB data window at +0x1000 where every word
is DR. Flash reads go RX-only: the command in TX-only mode, then CTRLR1 + 1
frames clocked in on a dummy DR write -- in 16-bit frames with the swap on,
so each frame is the next two bytes in memory order. The chip selects are
GPIOs (GPIO 6 on V200 and FH865x, GPIO 54 before), wired to the flash
through the controller's `cs-gpio` input. QEMU's flash models count
fast-read dummies in cycles, one transfer each, where these drivers send
one dummy byte: the controller follows the command from the select on and
clocks the dummy byte of 0x0B / 0x3B / 0x6B as 8. The RX request line goes
to the DMAC while the RX FIFO holds data.

**AXI DMAC** (`fh-axi-dmac`). DW_axi_dmac in linked-list mode: 64-byte
descriptors (SAR, DAR, BLOCK_TS, LLP, CTL), CHEN with write-enable bits,
per-channel interrupt status / signal enables. U-Boot drains SPI0 on
handshake 4 from the data window, one descriptor per 4 KiB with the source
address reloaded (the kernels' SPI drivers read by PIO). Transfers
run in a bottom half: the kernel counts channels by enabling each with
nothing programmed and reading CHEN back.

**AHB DMAC** (`fh-ahb-dmac`). DW_ahb_dmac (a `dw_dmac` fork): channels 0x58
apart, RAW / STATUS / MASK / CLEAR per interrupt kind, `{sar, dar, llp,
ctllo, ctlhi}` descriptors with DONE written back, and the encoded
parameter words the kernel sizes its channels from (FH_PARAMS bit 28 must
say they are there). V100's U-Boot reads the flash with it on handshake 2.

**I2C** (`fh-i2c`). The DW I2C master: DATA_CMD with read / STOP / RESTART
bits, FIFO depths in COMP_PARAM_1, an absent target aborting with
`7B_ADDR_NOACK`.

**Image sensor** (`sensor=`, on I2C0). Only the chip ID and a register file
that takes the init tables: enough for detection, no pixels. The vendor
apps link their sensor drivers in and probe `/dev/i2c-0` in turn
(FH885xV200: GC2063 at 0x37, GC4653 at 0x10 then 0x29, MIS2006 at 0x30;
the V100 board and FH8626V100 apps GC2053 / GC2093 / GC1054 / JX-F37 /
MIS2006), and write what they found to `sensor.conf` on the custom
partition; OpenIPC's `ipcinfo -s` and majestic probe the same bus.

| `sensor=` | Address | Registers | ID | Default on |
|---|---|---|---|---|
| `gc4653` | 0x29 | 16-bit | 0x03F0/1 = 0x46 0x53 | FH885xV200 |
| `gc2063` | 0x37 | 8-bit | 0xF0/1 = 0x20 0x63 | FH865x |
| `gc2053` | 0x37 | 8-bit | 0xF0/1 = 0x20 0x53 | V100, FH8626V100, FH8852V201 |
| `gc2083` | 0x37 | 16-bit | 0x03F0/1 = 0x20 0x83 | |
| `gc2093` | 0x37 | 16-bit | 0x03F0/1 = 0x20 0x93 | |
| `gc1054` | 0x21 | 8-bit | 0xF0/1 = 0x10 0x54 | |
| `mis2006` | 0x30 | 16-bit | 0x3000/1 = 0x20 0x06 | |
| `cv2003` | 0x35 | 16-bit | 0x3003/2 = 0x20 0x04; 0x307A = 0x02, 0x3138 = 0x03 | |
| `mis4001` | 0x30 | 16-bit | 0x3000/1 = 0x13 0x11 | |
| `f37` | 0x40 | 8-bit | 0x0A/B = 0x0F 0x37 | |
| `jxk05` | 0x40 | 8-bit | 0x0A/B = 0x05 0x05 | |
| `none` | | | | FH8632 |

The GalaxyCore parts are `galaxycore-sensor`; a 16-bit one answers 0 to a
read after a single address byte, so ipctool's 8-bit probe falls through
to its 16-bit one. Detection is as far as the vendor apps get: the V200
`ipcam` prints `detected sensor gc4653_mipi`, then fails `FH_SYS_Init`
(the media devices need the ARC, below) and reboots the camera.

OpenIPC's FH8626V100 4.19 kernel (the release until 2026-12-27, see
**OpenIPC** above) has its own open media drivers instead,
and its DT names the sensor: a GC1054 at I2C0 0x21, feeding the CSI
(0xF1100000, wrapper 0xF1000000) and the ISP (0xE8400000). Boot that
release with `sensor=gc1054`; the default GC2053 is the vendor dump's.
With the GC1054 present, `fh8626-capture` registers its media graph:
`fh8626-isp`, `fh8626-csi` and `gc1054 0-0021` subdevices, the camera,
logo and VPU video nodes. Then `fh8626-3ad`, the ISP's 3A daemon, finds
them and starts: it reads the ISP's gain range and tuning controls, then
waits for statistics, which arrive once something streams (**ISP**,
below). Without the sensor the capture driver's async notifier never
completes, no subdevice appears, and the daemon gives up after 10 s.
On this release nothing streams by itself: `divinus` needs the vendor
SDK's `libvmm.so`, which this image does not ship, and exits. OpenIPC's
H.264 and JPEG encoders (`fh8626-encoder`, `fh8626-jpeg`, V4L2 mem2mem)
probe and encode on `fh-pae` and `fh-jpeg` (**H.264 encoder**, **JPEG
encoder**, below).
For the GC1054 the sensor model decodes what OpenIPC's `gc1054.c` writes:
rows in page 0's 0x03:0x04, the gain as page 1's bracket 0xB6 times the
Q6 step in 0xB1:0xB2 (the driver's bracket table), the frame as 720 + VB
(0x07:0x08) + 16 rows of 1732 clocks at 38.8 MHz (25 frames/s at the
driver's default), streaming once page 3's 0x10 has its MIPI bit.

For the GC2083 (`sensor=gc2083`; the Tenda CP3 V2.2's, behind the
`gc2083` driver of OpenIPC/linux#248) the model follows the GC2083
datasheet: shutter 0x0D03:0x0D04 and frame length 0x0D41:0x0D42 in rows,
latched at a frame's start; a row of 2 x 0x0D05:0x0D06 clocks at the
100 MHz of the 24 MHz reference setting, so 1125 rows of 2962 clocks are
30 frames/s; the gain the column gain 0xB8:0xB9 times the pregain
0xB1:0xB2, both Q6; the 1920x1080 window from 0x0195..0x0198; streaming
once 0x023E has its MIPI bit (the init tables write 0x99 last). The
analog PGA (0x00D0, 0x0DC1) has no curve in the datasheet and is not
modelled: the drivers' gain tables step the column gain with it up to
about 53x, and their last six steps (59x to 148x) raise the PGA alone,
which the model does not see. No OpenIPC release has a GC2083 DT yet, so
the boot test cannot run it; with #248's kernel it does (below).

Running #248's kernel: build `fh8626_defconfig` with
`ARM_APPENDED_DTB`, `ARM_ATAG_DTB_COMPAT` and
`ARM_ATAG_DTB_COMPAT_CMDLINE_FROM_BOOTLOADER` (OpenIPC's kernel config
has them) and the media drivers built in, append
`fh8626v100-tenda-cp3-v22.dtb` to the zImage, wrap it with `mkimage`
(load and entry 0xA0008000) and boot it like the release, on
`fh8626v100,sensor=gc2083`, with `gc2083.ko` (a module only) from a
`rootfs_data` slot. `fh-v4l2-capture.c` built with `-DWIDTH=1920
-DHEIGHT=1080` captures 100 frames and encodes 20 to H.264 and one to
JPEG at 1080p. The client hands camera buffers to the encoders as
dma-bufs (`VIDIOC_EXPBUF`), as a streamer does: their own MMAP input
buffers would not fit the 28 MiB CMA pool beside three 1080p capture
buffers and the H.264 references. The JPEG engine then encodes the
camera buffer in place, which #248's larger capture planes allow.

`-global fh-isp.light=N` sets the scene's light to N % of the default
(100: a grey card at 891 rows and 1x reads 2/3 of full scale), so AE has
something to make up: on the GC2083 at 25 % `fh8626-3ad` raises the
analogue gain to 3.5x; at 4 % it takes the frame to 2700 lines (12.5
frames/s) and the gain to 8x, then adds ISP digital gain.

The GC2083's frame delays are not known: its datasheet gives no latch
timing, and the public drivers disagree. SigmaStar's declares shutter
and gain delays of 2 (as for its GC2053 and GC2093); the xmedia
gk7206v100 one in openhisilicon gives exposure and gain 2 but VMAX 3,
while that tree's other GalaxyCore drivers give VMAX 1, 2 or 3. The model
latches exposure, gain and frame length together at a frame's start.
`-global galaxycore-sensor.vts-delay=N` (1 or 2, GC2083 only) holds the
frame length back N frames more, as a what-if for an AE loop's write
order, not as the chip's behaviour; with `-d guest_errors` the sensor
reports an exposure that runs past its frame. With OpenIPC/firmware
#2888's `fh8626-3ad` at `light=4`, entering slow shutter: no violation
at 0 or 1 (it writes a longer frame one frame before the exposure that
needs it), one at 2 (`exposure 2692 rows beyond the frame (VTS 1125 -
8)`, for one frame).

**USB** (`dwc2-usb`). QEMU's DWC2 in host mode; `-device usb-storage`,
`usb-net` and the rest plug into its root port (behind QEMU's hub). The
4.9 kernels run it under mainline dwc2 (`fh_usb`; a module, `dwc2.ko`, in
OpenIPC). The 3.0.8 kernels' `fh_otg` (a dwc_otg fork) checks each of its
parameters against GHWCFG2-4 / HPTXFSIZ and gives up (-22) unless the core
could do them, and always runs the host channels with descriptor DMA: on
V100, FH8626V100 and FH8632 the machine sets those registers to an OTG core
with a UTMI PHY, dedicated FIFOs and DescDMA, and patch 0014 adds host
descriptor DMA to the model. With the FH8626V100 kernel (`cdc_ether`
built in) and `-device usb-net`, `usb0` pings the host; the OpenIPC
kernels have no class drivers built in, but enumerate devices.

`-device mt7601u-wifi,netdev=w[,ssid=S][,psk=P][,channel=N][,trace=on]` is a
MediaTek MT7601U (148f:7601) with an access point behind it, open or
WPA2-PSK CCMP, for MediaTek's own driver (`mt7601sta.ko`, OpenIPC/mt7601u).
The chip's firmware does not run: the model answers the MCU commands itself.
Not modelled: the radio (every channel hears the access point), A-MPDU,
transmit status and power save; the mainline `mt7601u` driver has not been
tried. A board's Wi-Fi power GPIO does not switch the device either.
`qemu-boot/test-fullhan-wifi.sh` boots an OpenIPC `fh8856v100` release that
carries the driver, joins the network as a camera does, and unloads the
driver twice (OpenIPC/firmware#3270).

**RTC** (`fh-rtc`). The V200 / FH865x / V100 block is a wrapper around a
core reached by command (INT_STATUS bit 5 core idle, CMD, RD_DATA,
WR_DATA); the core's registers go up to the twelve words of the temperature
LUT at index 9, so the register field is bits 8:4. FH8632's `v1` block has
its registers direct, a SYNC register and a set-up magic in USER_REG. Both
pack the time as days since 1970 in 31:17, hours, minutes and seconds, and
run from `-rtc base=`.

**Watchdog** (`fh-wdt`). DW WDT: sticky enable, response mode (interrupt
first, reset on the second expiry), 2^(16 + TOP) clocks, kick 0x76, paused
by the PMU.

**Ethernet** (`xm-dwmac`). The fh_gmac drivers are Synopsys GMAC with
normal descriptors, the MAC block where `xm-dwmac` has it. They accept only
the PHYs on their list (IP101G `0x02430C54`, RTL8201, the internal EPHY
`0x441400`), attach the generic PHY code to MDIO address 0, and take 4 off
every received length; so the PHY is an IP101G at address 0 and the core
keeps the FCS. The V100 U-Boot's driver ("FH EMAC") polls with the CPU's
interrupts off: each poll sets SR, scans all 32 RX descriptors for one it
owns and clears SR again. `xm-dwmac` delays only the first SR after the
ring is set up (which Linux's `stmmac_open()` needs); later starts take a
waiting frame at once, or a U-Boot TFTP download stalls for good.

**AES** (`fh-aes`). The engine `fh_aes.c` registers with the kernel
crypto API (`ecb/cbc/ctr/ofb/cfb(aes)`, DES and 3DES, priority 100) and
as Fullhan's cipher device: control word (bit 0 decrypt, 3:1 the cipher,
6:4 the mode, bit 7 take the IV), key and IV as big-endian words, a DMA
source / destination / length and a done interrupt. The driver feeds a
request in 2 KiB transfers and loads the IV with the first only, so the
chaining value carries over (and reads back from LAST_IV). The ciphers are
QEMU's; keys the eFuse would load are not modelled.

**SADC** (`fh-sadc`). The eight-input ADC behind the light sensor and
buttons. Three layouts: `version` 1 (V100, FH8632: CMD, CONTROL's input
mask, a done bit), 2 (FH8626V100's `CONFIG_FH_SADC_V21`, the same behind a
MODEL register) and 3 (V200 / FH865x: enable, update, a done bit per
input). A conversion takes 100 us and returns the input's level, the
`chN` properties of `/machine/sadc`, which `qom-set` moves at run time
(`cat /proc/driver/sadc` shows them in mV).

**eFuse** (`fh-efuse`). Command register (load, program, read, check) with
a done bit per operation in STATUS0; blank fuses. FH865x's ramboot reads it.

## QEMU patches this family needs

- `0012-arm-ccsidr-missing-cache-reads-l1d.patch`: FH865x's U-Boot writes
  CSSELR from a register still holding a delay loop's count (Level 3)
  before its last D-cache clean, and counted ways from the 0 QEMU returned
  forever. CCSIDR for a cache that is not there now reads the L1 D-cache's.
- `0013-m25p80-clear-wel-after-program-erase.patch`: the 3.0.8 kernels'
  m25p80 waits for SR to read neither WIP nor WEL after every erase and
  program; the model never cleared WEL, so each took the 40 s timeout and
  JFFS2 put every freshly erased block on its bad list.
- `0014-dwc2-ghwcfg-props-host-descriptor-dma.patch`: `ghwcfg2/3/4` and
  `hptxfsiz` properties, and host-mode descriptor DMA for non-isochronous
  channels (descriptor write-back, EOL / last / short-packet halts, BNA,
  silent NAK retries, interrupt channels run in the frames their FrameList
  entry names) -- what `fh_otg` needs.
- `0034-m25p80-puya-p25q64h-xmc-xm25qh64c.patch`: the two NORs FH8626V200
  boards carry. The open firmware's loader and U-Boot (`SPI_FLASH_PUYA`
  only) stop on any other ID. XMC's `0x20 0x40` / `0x20 0x70` parts take
  the Winbond command set, not Micron's configuration registers.

## FH885xV200: the media stack and majestic

On the FH885xV200 machines (`fh8852v200`, `fh8856v200`, `fh8858v200`) the
OpenIPC image runs as on a camera: its own `load_fullhan` loads `vmm`,
`xbus_rpc` with the ARC625 firmware, the softcore `media_process`, `isp`,
`vpu`, `enc` and `jpeg`, and majestic streams, snapshots, follows the SADC
light sensor and records and plays sound through the vendor's SDK
libraries. The blocks are modelled at the interfaces those drivers program;
none of the vendors' firmware runs.

**ARC625** (`fh-xbus`, `/machine/xbus`, IRQ 32). The firmware
(`rtthread_arc_FH885xV200.bin`) is not interpreted -- `fh-arc` has no 16-bit
ARCompact, delay slots, zero-overhead loops, XMAC or interrupts -- its
services are answered in C. Started through PMU 0x078 bit 22 and 0x2010
bit 4 (`arc-rst-reg`, `arc-rst-bit`), it lays out its xbus sysinfo at
0xBFFFE000 (magic 0x5B5BB5B5, four rings: rshell out / in, TX, RX) and posts
its address in PMU 0x1F0, which is then the doorbell to the ARM ("xbpk"
packets: header, sum checksum, sequence-matched replies). DDR repeats up to
0xBFFFFFFF, as on the die, so the firmware's 0xBFF80000 is the top 512 KiB.
Services:

- vbus "v_score" / "v_venc" for `media_process.ko`: the softcore version
  (0x091C70B3); the background model's confidence map (0x00A04302,
  computed, **BGM** below); and the VEU CTU table (0x017C4305) -- written
  for smart mode, answered at once and followed by "HEVC_CB", which is the
  only thing that kicks the VEU, for H.264 too;
- the internal audio codec for `libacw_mpi` (module 1): Init hands out the
  codec memory at 0xBFFF9000 (AI and AO rings, the 2 KiB swap buffer),
  Set_Config per direction (8-48 kHz, 16-bit LPCM, periods of 32-2048
  samples), AI / AO enable, the levels. GetFrame returns a period of a
  `tone` Hz sine (1 kHz) with the PMU's PTS; SendFrame's samples drain at
  their rate into `out-wav`. Both wait, as the firmware's queue does, up to
  290 ms for data or room: the back-pressure that paces a player.
  Any other call comes back with its arguments echoed whole and ret 0,
  and does nothing else: the HPF, AEC and noise-reduction controls are
  acknowledged, not modelled.
  FH8626V200's library sends its controls (op 19 noise reduction, op 23
  HPF / AEC / the AO controls) wanting a reply exactly as long as the
  request, and `xbus_rpc.ko` fails any other length with `0x804F0007`.

- the human detector for `libhd_rpc` (`VB_ODET_*`, RPCs 0x010942NN
  through `/dev/rtxbus`, ioctl 0x20000000 `{u32 min reply, u16 max reply,
  u16 request, payload}`): create (an 88-byte `FH_ODET_cfg_t` whose model
  addresses are DDR addresses, then the vmm work buffer the library took,
  `maxW * maxH * 5 / 2`; the reply `{cmd, ret, handle}`), destroy, detect
  (`{handle, imgY8 {DDR address, w, h, stride}, subImgY8, n, model ids}`;
  the reply 88 bytes a model: eight `{x, y, w, h, confidence}`, the count,
  the id), and the thresholds and windows, acknowledged. Nothing is
  detected: the boxes are `hd-boxes` (`"x,y,w,h,conf;..."`, per mille of
  the picture, settable with `qom-set /machine/xbus hd-boxes ...`), and the
  picture itself is read, its mean luma in `hd-luma`, so a caller handing
  the wrong address shows. `test-fullhan-majestic.sh --detect` drives it.
  This module's commands share top byte 1 with the audio codec's, so they
  are routed by their top 16 bits before the audio part sees them.

The firmware's code stays where the ARM loaded it and nothing guards it:
`fw-guard` keeps it as loaded and, should the ARM write over it, says where
and stops answering. That is a real hazard: `load_fullhan` gave the vmm
pool the end of a 64 MB chip (`mem=32M` → `0xA2000000,32M`), the ARC's
512 KiB included, and the last block majestic allocates there, the JPEG
channel's 1.76 MB output buffer, ended 128 KiB into the firmware's code --
a snapshot over 1.63 MB would overwrite it. The firmware now ends the pool
a megabyte short of the DDR, and on a 64 MB chip lowers `mem=` in the
bootargs to 31M, once, so that pool is still the 32M majestic needs
(`0xA1F00000,32M`; a 31M pool cannot hold the JPEG channel).

**ISP** (`fh-v200-isp`: ISPP 0xE8400000 IRQ 7, ISPF / ISPB 0xE8500000
IRQ 8). The frame clock, no pixels: ISPP start and end (ISPP+0x08 bits 0
and 11) at the sensor rate (`fps`, 25) while ISPP+0x10 and +0x48 bit 0 are
set, the measured input `DetectPicSize` reads (ISPP+0x92C..0x938); the ISPF
and ISPB passes as the kernel kicks them (ISPF+0x08 / +0x704 bits 1:0 = 01),
each applying its register list from DDR (ISPF+0x50 / +0x720) and raising
start and end; in direct mode (ISPF+0x48 = 1, a picture the VPU takes in one
block) the front end follows the ISPP without a kick. The ISPB's start
starts the VPU.

Each frame is lit as the sensor exposed it -- rows x gain x the scene's
`light`, then the ISP's digital gain (ISPF+0x728, 0x200 = 1.0) and its
white balance (ISPF+0x748 R / Gr, +0x74C Gb / B) -- and the vendor's AE and
AWB run on statistics measured on the scene at that exposure, after the
digital gain and before the white balance, where the ISPB has them:

| Statistic | Where | Layout |
|---|---|---|
| AE 3 x 3 | ISPF+0x9A00 | 9 sums, 9 counts; `isp.ko` copies them at each ISPF end |
| Luma histogram | ISPF+0x9800 | 33 x 64 bits: count [21:0], sum [63:30] |
| Global 16 x 16 | DMA to ISPF+0x744 at the back end's end | planes R, Gr, Gb, B of 0x4000: {sum, count, max, min}; grid in ISPF+0x738 |
| AWB blocks | DMA to ISPF+0x990 (ISPP+0x10 bit 11) | {R, G, B, count}, 16-bit 12.4 means; grid in ISPF+0x974 |

`isp.ko` points the two DMA targets at the next of three buffers by MMIO
at every back end's end. The back end's register list spans them too, but
with the addresses the library wrote at setup, so the model leaves them
out of the list: applied, every frame's statistics went to one buffer and
the AE read black from the other two, its luma flipping between 4 and 255
at full gain. With ISPP+0x10 bit 11 clear the library reads the front
end's AWB blocks (ISPP+0x364) instead, which are not modelled.

On the default scene the AE settles at 31 lines and 1x gain (`isp_avelum`
87), and the AWB on R 1.82 / B 1.43, the inverse of the light's tint
(`light-r` 550, `light-b` 700). Dimming the scene (`qom-set /machine/scene
light N`) walks it as on a camera: the shutter first (312 lines at a tenth
of the light), then sensor gain at the shutter ceiling, then ISP gain.
The GC4653's gain is its table's analog step (0x02B8:0x02B9) times its
digital gain (0x020E:0x020F, Q6): Fullhan's `libgc4653_mipi` stops the table
at 9.48x and does the rest digitally, and read without it the twin's picture
stopped brightening there however far the AE went. `light` is whole units,
so a night darker than `light 1` takes a darker scene file: a PFM of the
default bars at a tenth of their reflectance needs the AE's full gain there.

`isp.ko` resets the whole ISP when its interrupts come out of the
hardware's order -- a frame end that finds the next start already pending,
a start whose pass never ended, a back end kicked while the VPU still has
the last frame -- and counts each in `/proc/driver/isp` ("ISP Soft Reset
Total Count"). On the SoC its handler runs microseconds after an edge;
here it can take longer than a frame while the host paints one, and the
model used to fire on its timers regardless: about six resets a second,
and one frame in six reached the encoders. So an event waits until the
guest has cleared the one before it in its status register, and a frame
starts only once the last one is over as the guest sees it -- the ISPP's
end, the back-end kick that follows the front end, the back end, and the
VPU, which says so on its `busy` line. Frames come late, never out of
order; about 15 a second reach the VPU on this host. A guest that stops
answering for ten seconds (its interrupt off, the driver gone) gets the plain
sensor clock back until it has caught up.

**VPU** (`fh-v200-vpu`, 0xEC000000, IRQ 9). Programmed through "packages",
command lists in DDR the block applies at each frame start and the driver
reads back (0xEC must name the package that ran, the enables and sizes what
it configured, or it drops the frame); start (status bit 8) before done
(bit 0), the done only after the driver has taken the start. Each enabled
channel is painted from `/machine/scene` through the VI window and the
scale, the frame number as 16 squares along the top, as NV12 or in the tile
modes majestic asks for (TILE224). The silicon's tile compression is not
documented; `fh-v200-tile.h` is the twin's: 64 x 4 luma at 4 / 5 / 6 bits
and 32 x 2 Cb and Cr at 4 bits (code k for 16k, so 128 -- no colour --
survives; replicating the bits as for luma made it 136, and every tiled
picture came out magenta) fill a 192 / 224 / 256-byte unit exactly,
and the VEU and JPEG models read it back. Rendering the scene is most of a
frame's cost, so a channel's picture is rendered again only when the scene,
the frame's level, tint or white balance, or the channel's window and scale
change; otherwise only the frame number is redrawn.

**VEU** (`fh-v200-veu`: RAM 0xE70C0000, mailbox 0xE7080000, top 0xE7000000,
lambda 0xE7046000; IRQ 4). Its own ARC's firmware is not run either: after
the boot pulse (0xE7080030 bit 4) the model says it runs (status bit 1);
each doorbell (0xE7080014 bit 0) takes the job struct at 0xE70C7500 --
codec, IDR or P, QP, input, stream buffer -- codes the picture with
`hantro-h264.c` / `hevc-enc.c` under the parameter sets the driver wrote
before the last IDR (kept per channel with the reconstruction), writes the
NAL with its 16-byte prefix after them and the results and NAL table back.
`dump-dir` writes each channel's stream. In smart mode a P picture's QP
follows the CTU table at F+0x1D0 (**BGM**, below).

**BGM** (`fh-v200-bgm`, 0xE8606000, IRQ 14): the background model behind
the encoder's smart mode (`FH_SMART_H264` / `FH_SMART_H265`, majestic's
`videoN.gopMode: smart`), which needs `bgm.ko` -- without it the encoder
counts every frame "Unreal Bgm" in `/proc/driver/enc` and waits 100 ms on
each. FH885xV200 runs the driver's v1 engine (IP version 32 in
`media_process.ko`'s chip table; FH865x's v3 engine at 0xE8600000 is not
modelled). The data path, each step where the drivers put it:

1. The VPU writes the VI picture's luma over 8 (320 x 180 for 2560 x 1440)
   while 0x88 bit 21 is set, to 0xE024, lines 0xE028 apart (0xE020 picks
   4, 8 or 16); `bgm.ko` takes it through the media bind.
2. `bgm.ko` kicks the block (0x2C = 1) on a 160-byte package whose register
   image 0x38 points at: the current, previous and background pictures and
   the output buffers. The block writes a 2-bit foreground plane (fgA: off
   the background by more than the threshold at 0x50; fgB: fgA grown by a
   pixel), the run tables of both, a difference plane, and the counts at
   0xBC..0xCC, then raises done (status bit 7). The vendor's engine keeps
   gaussians per pixel; the twin's is that threshold. From the counts the
   driver picks the GOP from its `Gop-TH` table (380 frames on a still
   scene) and refreshes its background.
3. The ARC's 0x00A04302 turns the planes into the confidence map, a byte
   per 16 x 16 of the encoded picture, 0 static to 7 moving: the vendor's
   algorithm, from the ARM copy `media_process.ko` carries but never calls
   (`fh-bgm-confid.h`: components of the runs, fgA or fgB per rect, 2 x 2
   to a macroblock, a [1 2 1] blur).
4. The ARC's 0x017C4305 builds the frame's CTU table (176 bytes a 64 x 64
   CTU) from this map and the last, and `FH_VENC_SetBkgQP`'s values (8 and
   38 by default, the driver sends them per texture class). The vendor's
   record is a bitfield layout only its VEU reads; the twin's says what the
   SDK documents -- a background macroblock (confidence at most 1 in both
   maps) is coded at the QP plus `bkg_delta_qp`, no higher than
   `bkg_max_qp` -- as a delta per 16 x 16 under the mark "TWQP".
5. The VEU takes the deltas from F+0x1D0: H.264 as `mb_qp_delta`, H.265 as
   `cu_qp_delta` per quantization group, each with the skip threshold that
   goes with the QP. The coders' QP scale is the twin's own (`hevc-enc.c`
   codes at most QP 22), so the deltas are applied on it.

Measured (`fh8856v200`, `--mem 36`, the 64 MB pool `bgm.ko` needs room in,
majestic main stream H.264 2560 x 1440, the default still scene): with
`gopMode: smart` `/proc/driver/bgm` finishes every kick (2046 of 2046),
"Unreal Bgm" stays at 1, I pictures come 380 frames apart instead of 25,
and about 13 900 of the 14 400 macroblocks are background at +8; P
pictures are 9% smaller than in normal mode (2732 against 3003 bytes). The
scene has no sensor noise, so its background already costs nearly
nothing -- what is left is the frame number along the top, foreground in
the map. At a background refresh the driver sometimes codes two or three
I pictures a few frames apart rather than one; whether the silicon does
too is not known.

**JPEG** (`fh-v200-jpeg`, 0xE8300000, IRQ 13). The block writes the whole
file -- SOI, the two DQTs, SOF0 at 0x8C, the DHT from the payload the driver
loads at 0x400, SOS, the scan, EOI -- from NV12 or the VPU's tiles.

`qemu-boot/test-fullhan-majestic.sh` runs it all from outside:

```
bash qemu-boot/test-fullhan-majestic.sh [--majestic BIN] --night-adc --audio \
    [--mem MB] [--overlay DIR] [--shell] [--lamp-gpio N] [--ircut-gpio N]
```

Both RTSP streams decode 50 pictures and `/image.jpg` is the main stream's
size; with `--night-adc` the SADC's channel 0 (`qom-set /machine/sadc ch0`)
moves `night_adc_raw` and day / night through a 320 / 1400 mV dead band
(OpenIPC/majestic#411's wiring); with `--audio` `/audio.pcm` carries the
tone and a clip POSTed to `/play_audio` comes out in the wav, with
`speakerPin` 4 up while it plays (OpenIPC/majestic#410). The guest prints
`isp.ko`'s reset count to the console every 10 s, and the first count
printed after the other checks must be 0. `--shell` leaves
the twin running for work by hand. The image's majestic from before those
two issues fails exactly the ADC and audio checks.

**The camera's own lamp and IR-cut filter.** `--lamp-gpio N` and
`--ircut-gpio N` (the machine's `lamp-gpio=` / `ircut-gpio=`) wire those pads
to `/machine/scene`: with the filter out (pad high, a single-pad filter as
majestic drives `irCutPin1` alone) a lit lamp adds `lamp-light` (40 by
default) to the scene's light, and the scene's own infrared, `ir-ambient` per
mille of its light (0 by default), comes in too. With the filter in, neither
reaches the sensor; a lamp wired without a filter has the filter out for good.
Both are grey to the sensor. A pad shared with the other or with the flash
select is refused. A night under
the lamp then reads as one does on a camera -- far brighter than the same
scene in colour -- which is what a day/night policy has to see through
(OpenIPC/majestic#474). Measured on `fh8856v200` with majestic's
`backlightPin: 50`, `irCutPin1: 51` and a uniform grey scene at `light=2`:
grey 34 holds the AE's night target (avelum 44) at 70.7x in colour, and the
same scene under the lit lamp reads 10.9x, avelum 88. Unwired, and with the
lamp off and the filter in, the scene's light is exactly `light`.

There is no Fullhan U-Boot to run, so the harness stands in for it: the
NOR's env partition holds `bootargs` (`mem=` from `--mem`, 32 by default),
every boot takes its command line from there, and a reboot the guest asks
for boots it again with what the guest left in the environment -- which is
how `load_fullhan`'s own `mem=` change is checked. The photocell's level
survives the reboot, and a twin that reboots three times fails as a reboot
loop. A unix socket's path is limited to 107 bytes, so under a deeper work
directory the console and monitor sockets go in a short one of their own,
named in `$WORK/sockets`.

## FH865x: the same media blocks

`fh8652` / `fh8656` / `fh8658` get the same ARC625 (`fh-xbus`, GIC SPI 32)
and V200 media blocks. The FH8652 dump's `load_modules_FH8652.sh` loads
`xbus_rpc.ko fn=rtthread_arc_FH865X.bin fa=0xbff80000`, the same address
as V200, and its module maps hardware interrupt 64 (SPI 32 on the GIC).
`media_process.ko` names the V200's VEU, VPU and JPEG bases. Without the ARC,
`xbus_rpc.ko` failed with `Operation not permitted`, every media module
after it on unknown symbols, and the vendor application rebooted the camera
(OpenIPC/qemu-bench#427: a Wyze Window Cam's stock kernel stops at the same
place). With it, that dump's Longse application loads every module, initialises the ISP on
the GC2063, starts both encoder channels and stays up.

The FH865x `enc.ko` writes an SPS with `scaling_list_enabled_flag` set and
no list data (the default matrices); the V200 build does not. `hevc-enc`
accepts that SPS: the 8x8 defaults are 16 at DC and 4x4 is flat, so its
DC-only intra blocks scale as before, and `scale_m()` applies the defaults
to AC and inter residuals.

The application asks the VPU for `VPU_VOMODE_BLK` (0), the macroblock
format. Its line registers then hold the pitch of a row of macroblocks:
O+0x04 = width × 16 for luma, O+0x0C = width × 8 for chroma (`0x5000` /
`0x2800` at 1280x720). The VEU reads the same buffer, with F+0x1E8 being
the number of macroblocks per row. The twin paints BLK as NV12 with those
pitches divided by 16 and 8. The buffer is the same size and the strides
are what its VEU and JPEG models read, so the 1280x720 stream carries the
scene: 2931 pictures, I and P, all decodable, in a 160 s run.

### FT-C203

`ftc203` is the Wyze Window Cam's SoC, marked FT-C203W and called
`FT_C203S` by its kernel (machine 9999). It is an FH865x die: every MMIO base
and interrupt of its board file is FH8652's, so it is `FH865X_COMMON` with its
own identity. The stock kernel's `ft_get_chip_info()` table gives chip ID
`0x20102801` and package `0x00010003` at 0x33C (mask `0x00FFFFFF`), model
`0xC203A100`, which is what `ft_is_c203s()` tests. Gwell's stock kernel for
the same die (`fh8626v200` below) names that package FH8636, model
`0x8636A100`. Wyze's stock FT-C203 `media_process.ko` accepts
chip IDs `0x20102801` and `0x21072701` only; on `fh8652` it stops at
`Fail to Detect Chip info[0x20031601,0x0]`. The default sensor is `sc2336p`,
the one the stock application names; the APP partition also carries
SC231HAI tables.

Its `enc.ko` registers the encoder's interrupts with the ARC before it
opens. `ft_veu_register_interrupt()` sends softcore call `0x00144307` with five
numbers from the media IRQ base 0x20 (`0x24 0x25 0x26 0x29 0x20`), wants a
status of 0 or more back, and keeps the five returned words for the
unregister call (`0x00144308`). `fh-xbus` answers both with the words as
sent. `hhe_sys_init()` also hands the ARC 128 bytes of the encoder's memory
layout (`0x00804306`, `ft_veu_core_init_mem()`), answered 0; the driver
does not check the answer.

The five numbers are the VEU's lines (SPI 4-6), SPI 9 and SPI 0: the ARC
runs the VEU, and the ARM talks to it through two PMU words. FH8652's driver
writes each job (0x3C0 bytes) into the VEU's RAM at 0xE70C7500 and rings its
mailbox; FT-C203's `hhe_sync_fw_cfg()` copies it to DDR instead, to a buffer
whose address it handed the ARC in `0x00804306`, and when the ARC calls back
(`HEVC_CB`) `hhe_kickoff_fw()` writes 0 and then `0x10000` to PMU 0x1D8.
`hhe_handle_irq`, on hwirq 41 (SPI 9), reads PMU 0x1DC, acts on bits 30, 7
and 0 (bit 0 a frame done), and writes what it read back to 0x1D8 with
those three cleared (`0x1` is acknowledged with `0`).

On `ftc203` the ARC stand-in (`fh-xbus`) keeps that address. Bit 16 written
to 0x1D8 (`fh-pmu` `veu-done-reg`, "veu-kick") makes it copy the job into
the VEU's RAM and ring the VEU, as FH8652's driver does; when the VEU is
done (`fh-v200-veu` `done-via-arc`) it copies the job, with its results,
back to DDR and sets 0x1DC bit 0, which drives SPI 9 while any of the three
bits is set. A write to 0x1D8 takes out of 0x1DC the bits it leaves clear.
The driver reads the results' NAL table from a DDR buffer of its own too,
whose address is word 8 of the `0x00804306` data (`hhe_fw_get_result()`):
the stand-in copies the VEU's table (0xE70C7B00, 0x100 bytes) there before
it sets bit 0. The mailbox at 0xE7080000 keeps the boot and ping answers.

SPI 9 is the VPU's line on FH8652, but the FT-C203 kernel has no `vpu.ko`:
its `isp.ko` holds the VPU and requests SPI 7 alone for the ISP (plus the
loop buffers' 15 and 22, and the MIPI wrapper's 18). `isp_interrupt` reads
one cause word, ISPP+0x04, and writes what it read back: bit 16 is the
picture start the application's "wait pic_start" (ioctl `0x40046906`)
sleeps on, bit 17 the VPU (`vpu_hook_interrupt`), bits 1 and 0 statistics.
On `ftc203` (`fh-v200-isp` `ft-cause`) the ISPP's frame start sets bit 16,
its frame end bit 0, and the VPU's interrupt, which has no line of its own
there, sets bit 17 on its rising edge; all drive SPI 7, and no frame end is
posted in ISPP+0x08, as nothing there takes one. Bit 0 is the path that
wakes the application's "wait pic_end": without it a stock boot timed out
there twice in 55 s, with it never (OpenIPC/qemu-bench#427). A pause
between a start and its end posts no end. Bit 1 is not modelled.

The FT-C203 driver never writes ISPP+0x10 or +0x48, the gates the
FH885xV200 SDK's `Isp_PkgEnable` sets (a stock boot traced with
`-global fh-v200-isp.trace=on`, which prints every write to the ISP with the
virtual time). `isp_driver_start_isp()` writes 5 to ISPP+0x34 and then its
control word to ISPP+0x100; the pause writes 0 to +0x100 and then 4 to
+0x34. The trace passes through 5 / 0 and 4 / 0 while it recovers from its
reset, then 5 / 4, before settling at 5 / 5, so on `ftc203` the frame clock
runs while bit 0 of both is set, and one clock carries on across a pause.
`isp_core_reset()` sets ISPP+0x40 bit 1 and polls ISPP+0x44 bit 1, which
reads done. The stock application also turns the loop buffer on
(`cirbuf_on` to `/proc/driver/vpu`) for its 1920x1080 main stream, which
needs the handshake below.

FT-C203's ARC firmware (`rtthread_arc_FT-C20X_v3.bin`, in the APP
partition) keeps a larger audio pool than FH885xV200's: 0x9000 at
0xBFFF5000, the AI and AO rings, a raw ring of 14 records of 0x520 at
+0x4000 and the swap buffer at +0x8800. The application reads the
microphone from the raw ring: raw setup `0x01000018`, then
`0x01008001`, which answers `{cmd, ret, the first record, the count}` with
a whole batch or nothing. A record is a 0x20 header (the samples, 1,
whether a second plane follows, a flag, the 64-bit PTS) and 10 ms of
samples at +0x20. AI on clamps the batch to a third of the ring, and the
writer keeps one record more than a batch free. `fh-xbus` `raw-audio`
(on `ftc203`) answers all of that from the firmware's own handlers. Before
it, `0x01008001` got its payload back with status 0, so the application
read 320 bytes from address 0, its audio thread died, the process with
it, and the watchdog rebooted the camera about 2.5 s after the encoder
started. Both stock revisions (1.3.0.29 and 1.3.0.63) now run without a
reboot.

FT-C203 never writes the VPU at 0xEC000000, nor the ISPF / ISPB block whose
back-end kick hands the twin's VPU its frame on the other machines: its
`isp.ko` drives the VPU in the ISP's window, as FH8626V200's open driver
does (`fh-v200-isp` `window`, on `ftc203` too). A stock boot traced with
`-global fh-v200-isp.trace=on` turns on two channels with ISPP+0x30 =
`0x0036DF83`, bit 20 + c for channel c, each with its block at 0xF00 +
0x38 c and its buffers at 0x1350 + 0xC c (Y, CbCr, strides):

- channel 1, 640x360, to DDR in the media pool, its buffers moved on at
  every frame end (cause bit 0, with bit 1, ISPF END, as FT-C203 enables
  it; `isp_interrupt` gives bit 1 to the VPU's hook);
- channel 0, 1920x1080, to Y 0xA0000000 and CbCr 0xA01FE000: the loop
  buffer's window.

The VPU and the VEU see that window through the loop block (0xE7400000),
which maps it onto a ring of rows in DDR (+0x30 / +0x34 the luma ring,
+0x40 / +0x44 the chroma's; +0x28 / +0x2C the window's Y and CbCr, +0x38 /
+0x3C their sizes, +0x04 / +0x08 its geometry, +0x18 bit 31 the block on).
The CPU sees DDR there, the kernel's: painting it took the kernel down
within a second. The twin paints and encodes a frame at once, which a ring
of 640 rows cannot hold, so every V200 machine gives the ISP window and the
VEU a bus of their own (`fh-media-bus`, the `media-bus` link of the ISP,
VPU and VEU). While a loop block is on, the VPU maps 8 MiB of RAM of the
block's own over that bus at its window, from +0x28 to the end of the
CbCr; while it is off, nothing is mapped, so a firmware that never turns
one on keeps its buffers at those addresses (FH8626V200's open driver).
The ISP asks the VPU whether a channel's buffer is in a live window. The
rings are not written.

The hand-off, from a stock boot traced in gdb (`isp.ko` at its stable load
address):

1. Each frame end with a window channel on posts cause bit 17, the VPU's
   done, and `vpu_hook_interrupt` arms the loop buffer
   (`vpu_loopbuf_setstartwrset`: +0x60 the rows to wait for, a fifth of the
   frame, `loopbuf_kickpct`).
2. The loop block interrupts on SPI 15 (22 for the JPEG engine's block at
   0xE8700000) with +0x14 bit 8, "the rows asked for are written", which
   the driver writes back to clear; it reads +0xC4, the rows written so far.
   The twin writes the frame at once, so its rows are all written: +0xC4 is
   the window's height.
3. `vpu_handle_loopbuf_irq` hands the frame to the encoder
   (`vpu_send_loopbuf2veu`), and `enc.ko`'s `hhe_encode_frame` stages its
   job (0x00804306) and asks the ARC for the frame's CTU table
   (0x01A04305, 0x1A0 bytes of picture and ROI settings, the per-frame
   kick). The ARC answers with "HEVC_CB", as `media_process_no_sc.ko`'s
   `softcore_gen_hhe_ctu_info()` ends in `ft_hevc_callback()`, and the ARM
   rings the VEU through the PMU as above.
4. The VEU reads the window (F+0x174 / +0x178 = 0xA0000000 / 0xA01FE000,
   NV12, stride 1920) through the media bus.

`-global fh-v200-vpu.trace=on` prints every write to the loop blocks with
the virtual time. Bit 17 drives SPI 7 like the ISP's own causes, since
FT-C203's VPU has no line of its own. With all of it, the stock
application's channel 0 encodes: 1920x1080 High-profile H.264 that decodes
without error, the twin's frame number rising along the top.

The vendor AE runs on the ISP's global statistics, which the hardware
DMAs at every frame end to the address in ISPP+0x4EC (`ispp_set_stat_addr()`
points it 0x2030 into each 0x60C8-byte stat buffer): 16 x 16 windows of R,
Gr, Gb and B, each {sum, cnt, max, min}, raw 12-bit before the white
balance (the SDK's `GLOBE_STAT`). With nothing written there it read
black and opened up to 7180 lines at 1x gain, and the picture clipped
(mean luma about 220). The window now writes them from the scene at the
exposure the frame is lit with, and the AE settles (mean luma about 64 on
the default scene).

Its parameter sets ask for the default scaling matrices: the SPS has
`seq_scaling_matrix_present_flag` with every list absent (fall-back rule A,
Default_4x4_Intra / _Inter), so a decoder weighs an intra DC by 6, not 16.
The shared H.264 coder (`hantro-h264.c`) takes the 4x4 lists from the SPS
and PPS (rules A and B) and quantises and reconstructs with them; the 8x8
lists are read past, as it never uses the 8x8 transform.

Open on FH865x: the 1920x1080 stream. With `cirbuf_on` the load script
gives channel 0 to the loop buffer. `vpu_loopbuf_init_cfg()` points the
channel at a window from 0xA0000000 (loop +0x14 / +0x18) that the loop block
(0xE7400000) maps onto a ring of macroblock rows in DDR (+0x1C / +0x20,
36 rows), enabled by +0x40 bit 0. The VEU then consumes rows as the
"last block" interrupts (15 / 22) hand them over. That handshake is not
modelled: the VPU leaves such a channel unpainted (0xA0000000 is the
kernel's memory), and the channel submits no jobs.

## FH8626V200: the FT-C203 die, and an open firmware

`fh8626v200` is the FT-C203 die under Fullhan's own name
(OpenIPC/firmware#3149). The issue's evidence comes from a Yoosee / Gwell
SC-B3 running its stock 4.9.129 kernel:

- every GIC SPI its `/proc/interrupts` lists is FT-C203's, the VEU's frame
  done from the ARC on SPI 9 (`veu-sw-irq`) included;
- every base its `/proc/iomem` lists is FT-C203's;
- its U-Boot reads the GIC at `0x30001000` / `0x30002000`;
- on a Tuya ZS2031-T board, PMU `0x000` reads `0x20102801` and `0x004`
  reads `0x00008503`.

So the machine is `FH865X_COMMON` with FT-C203's identity and ARC-run VEU.
`sensor=` defaults to `sc2336` (SC-B3, pid `0xCB3A` at `0x30`). The NOR
defaults to an XMC XM25QH64C (`0x204017`); the ZS2031-T board needs
`flash-type=p25q64h`, a Puya P25Q64SH (`0x856017`). QEMU patch 0034 adds
both parts, and treats XMC's `0x20 0x40` IDs as Winbond-like, not Micron.

peterheinrich-zhaw/cleanFirmwarePoC (GPLv3) is an open firmware for the
part, and `qemu-boot/build-fh8626v200-open.sh` builds its 8 MiB image at a
pinned commit. It boots on the twin like this:

- The ROM stand-in loads its 2nd stage (record "ram", type 0x10) into SRAM
  `0x10008000`.
- The 2nd stage reads U-Boot 2026.07 over SPI0 to `0xA0000000`.
- U-Boot reads the chip ID and `bootz`s Linux 6.18 with an appended device
  tree and a BusyBox initramfs.
- Linux takes its tick from the Cortex-A7's generic timer: the crystal's
  24 MHz, which `fullhan.c` sets as `cntfrq` on every Cortex-A7 die. Its
  PPIs come wired by the MPCore block. The stock kernels use the DW timers
  instead.
- U-Boot's own delays read the DW timer at an assumed 50 MHz (`timer.c`:
  "verify"). The PMU gives the 1 MHz the stock kernels report for
  `tmr0_clk`, so its 2 s countdown would take 100 s. The test stops it
  with a key.

Its camera driver, `fh8626-camera`, runs the ISP and the VPU in the ISP's
window without the vendor modules or the ARC. `fh-v200-isp`'s `window`
mode (set by this machine) answers it as follows:

- The core resets (ISPP `+0x40` bits 0 then 1) read done at `+0x44`.
- `+0x08` is a write-only interrupt enable. With bit 1 set, each frame end
  posts cause bit 1 (ISPF END) in `+0x04` on SPI 7. Bits 0, 16 and 17 keep
  FT-C203's behaviour, unmasked; its `isp.ko` never writes `+0x08`.
- Channel 0 (`+0x30` bit 20) is painted as NV12 when the frame ends:
  - The image is the scene (`hw/misc/fh-v200-pic.h`, shared with
    `fh-v200-vpu`), with the frame number along the top.
  - The channel's 0x38-byte block at `0xF00` is laid out like the VPU's at
    `0x1000`, and the VI window is at `+0x04` / `+0x0C`.
  - It goes to the Y / CbCr addresses at `0x1350` / `0x1354` with the
    strides at `0x1358`, as they were latched at the frame's start. The
    driver points the channel at the next buffer from its ISPF END handler.
- Each frame is lit as the SC2336 exposed it (rows × gain × the scene's
  `light`), through the white balance at `+0x570` / `+0x574` (B, G / G, R;
  `0x200` = 1.0). The frame clock is the sensor's.

The driver's AE and AWB measure the NV12 frames themselves, so they close
the loop on the scene. In `qemu-boot/test-fh8626v200-boot.sh` (CI job
`boot-fh8626v200-open`, which builds the image once per pinned commit and
caches it) they settle
at their target luma (110) with neutral chroma at 28 fps with no frame
dropped. When QMP triples the scene's light, AE brings the picture back to
110 with a shorter exposure (48 → 15 rows). MJPEG through `fh-v200-jpeg`,
which fits the driver as it is, gives a 1920x1088 JPEG of the scene.

Not covered yet:

- The stock Yoosee / Gwell firmware's video. An SC-B3 owner's dump
  (report r-7ewsfx47) boots from flash through its unsigned ramboot record
  and U-Boot 2010.06 to Linux 4.9.129, which prints `CHIP: FH8626V200`.
  Its `isp.ko` drives the loop buffer as FT-C203's does, with a 2304x1296
  main channel at Y 0xA0000000 / CbCr 0xA02D9000 and both loop blocks on
  for it. Before the loop windows followed the blocks, the twin painted
  that channel over the kernel's text, the application stalled decoding
  its OSD glyphs (the first PNG with a `gAMA` chunk ran into the damaged
  kernel), and the watchdog the application had armed for 67 s reset the
  camera about 70 s after power-on. It now runs: OSD, IR-cut, person
  detection and the Wi-Fi scan start, and the loop blocks interrupt each
  frame. Channel 2 (512x288, ISPP+0x30 bit 22) is the person
  detector's RGB888 plane: `isp.ko`'s `VOMODE_NAME` table reads BLK,
  SCAN, TILE192, TILE224, TILE256, RGB888, YUYV, and its
  `/proc/driver/vpu` shows the channel in RGB888 (mode 5). Its luma
  stride is the width times 4 and it has no chroma size; the address is
  at 0x1368 and the stride at 0x136C [31:16] (`vpu_set_chn_addr` /
  `vpu_set_chn_stride`). The window paints it as 32-bit pixels converted
  from BT.601. The byte order is not in the driver, so R, G, B, 0xFF is
  a stand-in. Two things that look like gaps are the firmware's own
  doing. The encoder is on demand: the application opens a channel
  (`VirVencChnCtl`) only for a client, a viewer or a recording, and
  `/proc/driver/enc` reads `[HW: not start]` until one asks.
  Recording to a card (`-drive if=sd,index=0`; the card mounts at
  `/mnt/disc1`) follows the paired account's settings. The JPEG
  snapshot at start-up is a self-test: the hardware encodes it
  (`/proc/driver/jpeg` FINISH CNT 1), then the application writes
  `test_snap.jpg` into its working directory, `/`, the read-only
  squashfs, and gets EROFS. Its ARC firmware,
  `rtthread_arc.bin` (226036 bytes), is not the FT-C20X build, whose
  raw-audio calls `fh-xbus` answers on `ftc203` (`raw_audio`), so this
  machine leaves that off. Its `audio_init` now runs to the end, AI / AO
  sync included: it stopped at `FH_AC_AI_HPF_Ctrl failed with 804f0007`
  while `fh-xbus` cut control replies to 12 bytes (see the ARC section
  above). The controls themselves (HPF, AEC, noise reduction) are
  acknowledged, not modelled: the microphone's tone is not filtered.
- The PWM at `0xF0400000` (SPI 36), the two stepper units at
  `0xF0E00000` / `0xF0F00000` (SPI 34 / 35), the MIPI wrapper, CSI-2
  host and D-PHY at `0xF1000000` / `0xF1100000` / `0xF1700000`, and the
  NNA. All of these read as zero. The open firmware's steppers, IR-cut and
  LEDs are plain GPIOs.

## Not modelled

The FH885xV200's ARC625 firmware and VEU firmware themselves (their
services are answered, above), and on V100 the vendor ARC's rtvbus: there
`media_process.ko` fails and `media_process_no_sc.ko`, shipped alongside,
loads without it. FH8626V100 has both ARC firmwares, the vendor's as
services (**Vendor ARC services**) and OpenIPC's as code (**ARC**).

Also: PWM (registers read as zero; the drivers only program it), the IR
receiver, the internal Ethernet PHY's training. The V100 U-Boot reads the
RTC through an older register layout than the kernel and is left with
whatever the v2 block answers.
